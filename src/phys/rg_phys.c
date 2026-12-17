#include "rg_phys.h"

#include <math.h>
#include <string.h>

#include "../core/mem/rg_mem.h"

/* Physics foundation.
 *
 * A game physics layer, not a simulator: spheres, capsules and boxes against
 * terrain and each other, fixed sub-steps, no solver matrix. Everything lives in
 * arrays carved out of one allocation at create time, so a step never touches
 * the heap and never chases a pointer.
 *
 * Determinism comes from iteration order, not from any randomness: bodies are
 * visited by slot index, each body's neighbours are sorted ascending before they
 * are resolved, and contact arrays are resolved deepest first.
 *
 * Contacts are reported as {normal, depth, point} where the normal points out of
 * the surface and towards the body being pushed, so a resolver always moves the
 * body along +normal by depth.
 */

#define RG_PHYS_DEFAULT_BODIES 1024u
#define RG_PHYS_DEFAULT_CELL 8u
#define RG_PHYS_DEFAULT_HASH 4096u
#define RG_PHYS_MAX_BODIES 65535u
#define RG_PHYS_MAX_SUBSTEPS 8u
#define RG_PHYS_MAX_CELLS_PER_BODY 8u
#define RG_PHYS_MAX_CONTACTS 16u
#define RG_PHYS_PAIR_SLOTS 8u
/* Surface distance under which two shapes count as touching. Without it a body
 * resting exactly on a surface would flicker in and out of contact every
 * sub-step. */
#define RG_PHYS_TOUCH_TOLERANCE 0.02f
/* Closing speeds below this are treated as inelastic so resting stacks settle
 * instead of jittering. */
#define RG_PHYS_RESTITUTION_SPEED 0.75f
/* A sleeping body that a static has been built through wakes instead of staying
 * buried: shallow contact is normal resting, deeper contact is a move. */
#define RG_PHYS_WAKE_PENETRATION 0.05f
#define RG_PHYS_SLEEP_SPEED 0.08f
#define RG_PHYS_SLEEP_TIME 0.4f
#define RG_PHYS_MIN_FEATURE 0.05f
#define RG_PHYS_TERRAIN_STEP_METRES 0.5f
#define RG_PHYS_TERRAIN_MAX_STEPS 4096u
#define RG_PHYS_GROUND_COSINE 0.6f /* ~53 degrees */
#define RG_PHYS_BOX_CORNERS 8u
/* Cost multiplier on the downward escape face for a centre buried inside a box. */
#define RG_PHYS_ESCAPE_DOWN_COST 2.0f

typedef struct {
	rg_shape shape;
	rg_vec3 position;
	rg_vec3 previous_position;
	rg_quat rotation;
	rg_vec3 velocity;
	rg_vec3 angular_velocity;
	rg_vec3 force;
	float inv_mass;
	float friction;
	float restitution;
	float linear_damping;
	float sleep_timer;
	uint32_t generation;
	uint32_t layer;
	uint32_t collides_with;
	bool alive;
	bool use_gravity;
	bool kinematic;
	bool grounded;
	bool sleeping;
} rg_phys_slot;

typedef struct {
	uint32_t body;
	int32_t next;
} rg_phys_cell;

struct rg_phys_world {
	rg_phys_config config;
	rg_phys_slot *slots;
	uint32_t capacity;
	uint32_t live_count;
	uint32_t *free_stack;
	uint32_t free_count;
	uint32_t *cell_head;
	rg_phys_cell *cells;
	uint32_t cell_count;
	uint32_t cell_capacity;
	/* Bodies too wide for the grid are tested against everything instead of
	 * being silently dropped from the cells they do not fit in. */
	uint32_t *big_bodies;
	uint32_t big_count;
	uint32_t big_capacity;
	/* Per-query neighbour scratch, sized for the worst case so a body touching
	 * many others never loses pairs to a fixed array. */
	uint32_t *neighbours;
	uint32_t neighbour_capacity;
	rg_phys_terrain_fn terrain;
	void *terrain_user;
	uint32_t kinematic_count;
	bool cells_stale;
	/* Set when geometry that cannot move itself may have appeared underneath a
	 * sleeping body, so the wake check has something to look at. */
	bool statics_changed;
};

/* Shared with the character controller by declaration; both files are the only
 * users of this private interface. */
typedef struct {
	rg_vec3 normal;
	float depth;
	rg_vec3 point;
} rg_phys_contact;

/* --- helpers --- */

static uint32_t clamp_u32(uint32_t value, uint32_t lo, uint32_t hi)
{
	if (value < lo) {
		return lo;
	}
	if (value > hi) {
		return hi;
	}
	return value;
}

static uint32_t next_pow2(uint32_t value)
{
	uint32_t result = 1u;

	if (value > 0x80000000u) {
		return 0x80000000u;
	}
	while (result < value) {
		result <<= 1;
	}
	return result;
}

static rg_vec3 body_up(const rg_phys_slot *slot)
{
	return rg_quat_up(slot->rotation);
}

static float capsule_half_segment(const rg_shape *shape)
{
	float half = shape->height * 0.5f - shape->radius;

	return half > 0.0f ? half : 0.0f;
}

static rg_capsule body_capsule(const rg_phys_slot *slot)
{
	rg_vec3 up = body_up(slot);
	rg_vec3 half = rg_v3_scale(up, capsule_half_segment(&slot->shape));

	return rg_capsule_make(rg_v3_sub(slot->position, half), rg_v3_add(slot->position, half),
			       slot->shape.radius);
}

static rg_vec3 box_half_extents(const rg_shape *shape)
{
	rg_vec3 half = shape->half_extents;

	if (!(half.x > 0.0f) || !(half.y > 0.0f) || !(half.z > 0.0f)) {
		half = rg_v3_splat(shape->radius > 0.0f ? shape->radius : 0.5f);
	}
	return half;
}

static float shape_extent_along(const rg_phys_slot *slot, rg_vec3 axis)
{
	switch (slot->shape.kind) {
	case RG_SHAPE_BOX: {
		rg_vec3 half = box_half_extents(&slot->shape);
		rg_vec3 right;
		rg_vec3 up;
		rg_vec3 forward;

		rg_quat_basis(slot->rotation, &right, &up, &forward);
		return fabsf(rg_v3_dot(right, axis)) * half.x +
		       fabsf(rg_v3_dot(up, axis)) * half.y +
		       fabsf(rg_v3_dot(forward, axis)) * half.z;
	}
	case RG_SHAPE_CAPSULE:
		return capsule_half_segment(&slot->shape) * fabsf(rg_v3_dot(body_up(slot), axis)) +
		       slot->shape.radius;
	case RG_SHAPE_SPHERE:
	default:
		return slot->shape.radius;
	}
}

/* A platform that moves into a body must push it out through the face the body
 * was standing on. Once the body's centre is inside the platform box, the
 * nearest-face rule would find the bottom instead and drag it down through the
 * world, so the direction the body came from wins when the two disagree. */
static bool recover_from_below(const rg_phys_slot *slot, const rg_phys_slot *other,
			       rg_phys_contact *contact)
{
	rg_vec3 up;
	rg_vec3 half;
	rg_vec3 top_center;
	float extent;
	float top;
	float lowest;
	float depth;

	if (other->shape.kind != RG_SHAPE_BOX || contact->normal.y > -0.5f) {
		return false;
	}
	up = rg_quat_up(other->rotation);
	if (up.y < 0.9f) {
		return false;
	}

	half = box_half_extents(&other->shape);
	top_center = rg_v3_add(other->position, rg_v3_scale(up, half.y));
	top = rg_v3_dot(top_center, up);
	extent = shape_extent_along(slot, up);
	lowest = rg_v3_dot(slot->position, up) - extent;
	/* The body has to have been on top of the platform before it moved: compare
	 * with the platform's own previous top, or a platform that jumped far in one
	 * step would never qualify. */
	if (rg_v3_dot(slot->previous_position, up) - extent <
	    rg_v3_dot(other->previous_position, up) + half.y - RG_PHYS_WAKE_PENETRATION) {
		return false;
	}

	depth = top - lowest;
	if (depth <= 0.0f) {
		return false;
	}

	contact->normal = up;
	contact->depth = depth;
	contact->point = rg_v3_add(slot->position, rg_v3_scale(up, -extent));
	return true;
}

static rg_aabb slot_bounds(const rg_phys_slot *slot)
{
	switch (slot->shape.kind) {
	case RG_SHAPE_CAPSULE: {
		rg_capsule capsule = body_capsule(slot);
		rg_vec3 min = rg_v3_min(capsule.a, capsule.b);
		rg_vec3 max = rg_v3_max(capsule.a, capsule.b);

		return rg_aabb_from_center_half(
			rg_v3_scale(rg_v3_add(min, max), 0.5f),
			rg_v3_add(rg_v3_scale(rg_v3_sub(max, min), 0.5f),
				  rg_v3_splat(capsule.radius)));
	}
	case RG_SHAPE_BOX: {
		rg_vec3 half = box_half_extents(&slot->shape);
		rg_vec3 right;
		rg_vec3 up;
		rg_vec3 forward;
		rg_vec3 extent;

		rg_quat_basis(slot->rotation, &right, &up, &forward);
		extent = rg_v3_add(
			rg_v3_add(rg_v3_scale(rg_v3_abs(right), half.x),
				  rg_v3_scale(rg_v3_abs(up), half.y)),
			rg_v3_scale(rg_v3_abs(forward), half.z));
		return rg_aabb_from_center_half(slot->position, extent);
	}
	case RG_SHAPE_SPHERE:
	default:
		return rg_aabb_from_center_half(slot->position,
						rg_v3_splat(slot->shape.radius));
	}
}

static float slot_min_feature(const rg_phys_slot *slot)
{
	switch (slot->shape.kind) {
	case RG_SHAPE_BOX: {
		rg_vec3 half = box_half_extents(&slot->shape);

		return rg_min_f(half.x, rg_min_f(half.y, half.z));
	}
	case RG_SHAPE_CAPSULE:
	case RG_SHAPE_SPHERE:
	default:
		return slot->shape.radius;
	}
}

static bool slot_is_movable(const rg_phys_slot *slot)
{
	return slot->inv_mass > 0.0f && !slot->kinematic;
}

static bool layer_matches(const rg_phys_slot *a, const rg_phys_slot *b)
{
	return (a->layer & b->collides_with) != 0u && (b->layer & a->collides_with) != 0u;
}

static bool terrain_sample(const rg_phys_world *world, float x, float z, float *out_height,
			   rg_vec3 *out_normal)
{
	if (!world->terrain) {
		return false;
	}
	return world->terrain(world->terrain_user, x, z, out_height, out_normal);
}

/* --- narrow phase --- */

/* Normal points from the second shape towards the first. */
static bool contact_sphere_sphere(rg_vec3 ca, float ra, rg_vec3 cb, float rb,
				  rg_phys_contact *out)
{
	rg_vec3 delta = rg_v3_sub(ca, cb);
	float distance = rg_v3_length(delta);
	float contact_distance = ra + rb;

	if (distance > contact_distance + RG_PHYS_TOUCH_TOLERANCE) {
		return false;
	}
	if (distance < 1e-6f) {
		out->normal = rg_v3(0.0f, 1.0f, 0.0f);
		out->depth = contact_distance;
		out->point = cb;
		return true;
	}

	out->normal = rg_v3_scale(delta, 1.0f / distance);
	out->depth = contact_distance - distance;
	out->point = rg_v3_add(cb, rg_v3_scale(out->normal, rb));
	return true;
}

static bool contact_sphere_box(rg_vec3 center, float radius, rg_vec3 box_position,
			       rg_quat box_rotation, rg_vec3 half, rg_phys_contact *out)
{
	rg_quat inverse = rg_quat_conjugate(box_rotation);
	rg_vec3 local = rg_quat_rotate_vec3(inverse, rg_v3_sub(center, box_position));
	rg_vec3 closest = rg_v3(rg_clamp_f(local.x, -half.x, half.x),
				rg_clamp_f(local.y, -half.y, half.y),
				rg_clamp_f(local.z, -half.z, half.z));
	rg_vec3 delta = rg_v3_sub(local, closest);
	float distance = rg_v3_length(delta);
	rg_vec3 local_normal;
	float depth;

	if (distance > radius + RG_PHYS_TOUCH_TOLERANCE) {
		return false;
	}

	if (distance > 1e-6f) {
		local_normal = rg_v3_scale(delta, 1.0f / distance);
		depth = radius - distance;
	} else {
		/* Centre inside the box: leave along the shallowest face, but treat the
		 * downward face as further away than it measures. A static dropped on a
		 * body would otherwise squeeze it out through the floor and under the
		 * terrain, where it can never be pushed back. */
		float px = half.x - fabsf(local.x);
		float py = half.y - fabsf(local.y);
		float pz = half.z - fabsf(local.z);
		float cost_x = px;
		float cost_y = local.y >= 0.0f ? py : py * RG_PHYS_ESCAPE_DOWN_COST;
		float cost_z = pz;

		if (cost_x <= cost_y && cost_x <= cost_z) {
			local_normal = rg_v3(local.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
			depth = px + radius;
		} else if (cost_y <= cost_z) {
			local_normal = rg_v3(0.0f, local.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
			depth = py + radius;
		} else {
			local_normal = rg_v3(0.0f, 0.0f, local.z >= 0.0f ? 1.0f : -1.0f);
			depth = pz + radius;
		}
	}

	out->normal = rg_quat_rotate_vec3(box_rotation, local_normal);
	out->depth = depth;
	out->point = rg_v3_add(center, rg_v3_scale(out->normal, -radius));
	return true;
}

static bool contact_capsule_capsule(rg_capsule a, rg_capsule b, rg_phys_contact *out)
{
	float s;
	float t;
	rg_vec3 pa;
	rg_vec3 pb;

	rg_closest_segment_segment(a.a, a.b, b.a, b.b, &s, &t);
	pa = rg_v3_lerp(a.a, a.b, s);
	pb = rg_v3_lerp(b.a, b.b, t);
	return contact_sphere_sphere(pa, a.radius, pb, b.radius, out);
}

static bool contact_capsule_box(rg_capsule capsule, rg_vec3 box_position, rg_quat box_rotation,
				rg_vec3 half, rg_phys_contact *out)
{
	rg_sphere probes[3];
	rg_phys_contact best;
	bool found = false;
	uint32_t probe;
	rg_vec3 middle = rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);

	probes[0] = rg_sphere_at(capsule.a, capsule.radius);
	probes[1] = rg_sphere_at(middle, capsule.radius);
	probes[2] = rg_sphere_at(capsule.b, capsule.radius);

	memset(&best, 0, sizeof(best));
	for (probe = 0; probe < 3; probe++) {
		rg_phys_contact candidate;

		if (!contact_sphere_box(probes[probe].center, probes[probe].radius, box_position,
					box_rotation, half, &candidate)) {
			continue;
		}
		if (!found || candidate.depth > best.depth) {
			best = candidate;
			found = true;
		}
	}

	if (found) {
		*out = best;
	}
	return found;
}

/* Corner sampling both ways: for game-scale boxes this finds the deepest face
 * contact without a full SAT, and it degrades gracefully at edges. */
static bool contact_box_box(rg_vec3 pa, rg_quat qa, rg_vec3 ha, rg_vec3 pb, rg_quat qb,
			   rg_vec3 hb, rg_phys_contact *out)
{
	rg_quat inverse_b = rg_quat_conjugate(qb);
	rg_quat inverse_a = rg_quat_conjugate(qa);
	rg_vec3 best_normal = rg_v3(0.0f, 1.0f, 0.0f);
	rg_vec3 best_point = pa;
	float best_depth = -1.0f;
	bool found = false;
	uint32_t corner;

	for (corner = 0; corner < RG_PHYS_BOX_CORNERS; corner++) {
		rg_vec3 sign = rg_v3((corner & 1u) ? 1.0f : -1.0f, (corner & 2u) ? 1.0f : -1.0f,
				     (corner & 4u) ? 1.0f : -1.0f);
		rg_vec3 corner_a = rg_v3_add(pa, rg_quat_rotate_vec3(qa, rg_v3_mul(sign, ha)));
		rg_vec3 local = rg_quat_rotate_vec3(inverse_b, rg_v3_sub(corner_a, pb));
		float px = hb.x - fabsf(local.x);
		float py = hb.y - fabsf(local.y);
		float pz = hb.z - fabsf(local.z);
		float depth;
		rg_vec3 local_normal;

		if (px <= 0.0f || py <= 0.0f || pz <= 0.0f) {
			continue;
		}
		if (px <= py && px <= pz) {
			depth = px;
			local_normal = rg_v3(local.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
		} else if (py <= pz) {
			depth = py;
			local_normal = rg_v3(0.0f, local.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
		} else {
			depth = pz;
			local_normal = rg_v3(0.0f, 0.0f, local.z >= 0.0f ? 1.0f : -1.0f);
		}
		if (depth > best_depth) {
			best_depth = depth;
			best_normal = rg_quat_rotate_vec3(qb, local_normal);
			best_point = corner_a;
			found = true;
		}
	}

	for (corner = 0; corner < RG_PHYS_BOX_CORNERS; corner++) {
		rg_vec3 sign = rg_v3((corner & 1u) ? 1.0f : -1.0f, (corner & 2u) ? 1.0f : -1.0f,
				     (corner & 4u) ? 1.0f : -1.0f);
		rg_vec3 corner_b = rg_v3_add(pb, rg_quat_rotate_vec3(qb, rg_v3_mul(sign, hb)));
		rg_vec3 local = rg_quat_rotate_vec3(inverse_a, rg_v3_sub(corner_b, pa));
		float px = ha.x - fabsf(local.x);
		float py = ha.y - fabsf(local.y);
		float pz = ha.z - fabsf(local.z);
		float depth;
		rg_vec3 local_normal;

		if (px <= 0.0f || py <= 0.0f || pz <= 0.0f) {
			continue;
		}
		if (px <= py && px <= pz) {
			depth = px;
			local_normal = rg_v3(local.x >= 0.0f ? -1.0f : 1.0f, 0.0f, 0.0f);
		} else if (py <= pz) {
			depth = py;
			local_normal = rg_v3(0.0f, local.y >= 0.0f ? -1.0f : 1.0f, 0.0f);
		} else {
			depth = pz;
			local_normal = rg_v3(0.0f, 0.0f, local.z >= 0.0f ? -1.0f : 1.0f);
		}
		if (depth > best_depth) {
			best_depth = depth;
			best_normal = rg_quat_rotate_vec3(qa, local_normal);
			best_point = corner_b;
			found = true;
		}
	}

	if (!found) {
		return false;
	}
	out->normal = best_normal;
	out->depth = best_depth;
	out->point = best_point;
	return true;
}

static bool shape_contact(const rg_shape *shape_a, rg_vec3 position_a, rg_quat rotation_a,
			  const rg_shape *shape_b, rg_vec3 position_b, rg_quat rotation_b,
			  rg_phys_contact *out)
{
	rg_phys_contact contact;
	bool hit = false;

	memset(&contact, 0, sizeof(contact));

	if (shape_a->kind == RG_SHAPE_SPHERE) {
		switch (shape_b->kind) {
		case RG_SHAPE_SPHERE:
			hit = contact_sphere_sphere(position_a, shape_a->radius, position_b,
						    shape_b->radius, &contact);
			break;
		case RG_SHAPE_CAPSULE: {
			rg_vec3 up = rg_quat_up(rotation_b);
			rg_vec3 half = rg_v3_scale(up, capsule_half_segment(shape_b));
			rg_capsule capsule = rg_capsule_make(
				rg_v3_sub(position_b, half), rg_v3_add(position_b, half),
				shape_b->radius);
			rg_vec3 normal;

			hit = rg_capsule_sphere_contact(capsule, rg_sphere_at(position_a, shape_a->radius),
							&normal, &contact.depth);
			contact.normal = normal;
			contact.point = rg_v3_add(position_a, rg_v3_scale(normal, -shape_a->radius));
			break;
		}
		case RG_SHAPE_BOX:
			hit = contact_sphere_box(position_a, shape_a->radius, position_b, rotation_b,
						 box_half_extents(shape_b), &contact);
			break;
		default:
			break;
		}
	} else if (shape_a->kind == RG_SHAPE_CAPSULE) {
		rg_vec3 up = rg_quat_up(rotation_a);
		rg_vec3 half = rg_v3_scale(up, capsule_half_segment(shape_a));
		rg_capsule capsule_a =
			rg_capsule_make(rg_v3_sub(position_a, half), rg_v3_add(position_a, half),
					shape_a->radius);

		switch (shape_b->kind) {
		case RG_SHAPE_SPHERE: {
			rg_vec3 normal;

			hit = rg_capsule_sphere_contact(
				capsule_a, rg_sphere_at(position_b, shape_b->radius), &normal,
				&contact.depth);
			contact.normal = rg_v3_neg(normal);
			contact.point = position_b;
			break;
		}
		case RG_SHAPE_CAPSULE: {
			rg_vec3 up_b = rg_quat_up(rotation_b);
			rg_vec3 half_b = rg_v3_scale(up_b, capsule_half_segment(shape_b));
			rg_capsule capsule_b = rg_capsule_make(
				rg_v3_sub(position_b, half_b), rg_v3_add(position_b, half_b),
				shape_b->radius);

			hit = contact_capsule_capsule(capsule_a, capsule_b, &contact);
			break;
		}
		case RG_SHAPE_BOX:
			hit = contact_capsule_box(capsule_a, position_b, rotation_b,
						  box_half_extents(shape_b), &contact);
			break;
		default:
			break;
		}
	} else if (shape_a->kind == RG_SHAPE_BOX) {
		switch (shape_b->kind) {
		case RG_SHAPE_SPHERE:
			hit = contact_sphere_box(position_b, shape_b->radius, position_a, rotation_a,
						 box_half_extents(shape_a), &contact);
			contact.normal = rg_v3_neg(contact.normal);
			break;
		case RG_SHAPE_CAPSULE: {
			rg_vec3 up_b = rg_quat_up(rotation_b);
			rg_vec3 half_b = rg_v3_scale(up_b, capsule_half_segment(shape_b));
			rg_capsule capsule_b = rg_capsule_make(
				rg_v3_sub(position_b, half_b), rg_v3_add(position_b, half_b),
				shape_b->radius);

			hit = contact_capsule_box(capsule_b, position_a, rotation_a,
						  box_half_extents(shape_a), &contact);
			contact.normal = rg_v3_neg(contact.normal);
			break;
		}
		case RG_SHAPE_BOX:
			hit = contact_box_box(position_a, rotation_a, box_half_extents(shape_a),
					      position_b, rotation_b, box_half_extents(shape_b),
					      &contact);
			break;
		default:
			break;
		}
	}

	if (!hit) {
		return false;
	}
	if (contact.depth < 0.0f) {
		contact.depth = 0.0f;
	}
	*out = contact;
	return true;
}

/* --- queries against the world --- */

static bool shape_raycast(const rg_phys_slot *slot, rg_ray ray, float max_distance, float *out_t,
			  rg_vec3 *out_normal)
{
	rg_vec3 direction = ray.direction;

	if (slot->shape.kind == RG_SHAPE_SPHERE) {
		rg_sphere sphere = rg_sphere_at(slot->position, slot->shape.radius);
		float t;

		if (!rg_sphere_ray(sphere, ray, max_distance, &t)) {
			return false;
		}
		*out_t = t;
		*out_normal = rg_v3_normalize(
			rg_v3_sub(rg_v3_add(ray.origin, rg_v3_scale(direction, t)), slot->position));
		return true;
	}

	if (slot->shape.kind == RG_SHAPE_BOX) {
		rg_vec3 half = box_half_extents(&slot->shape);
		rg_quat inverse = rg_quat_conjugate(slot->rotation);
		rg_vec3 local_origin = rg_quat_rotate_vec3(inverse, rg_v3_sub(ray.origin, slot->position));
		rg_vec3 local_direction = rg_quat_rotate_vec3(inverse, direction);
		float t_min = 0.0f;
		float t_max = max_distance;
		int hit_axis = -1;
		float hit_sign = 1.0f;
		int axis;

		for (axis = 0; axis < 3; axis++) {
			float origin = axis == 0 ? local_origin.x
						 : (axis == 1 ? local_origin.y : local_origin.z);
			float dir = axis == 0 ? local_direction.x
					      : (axis == 1 ? local_direction.y : local_direction.z);
			float extent = axis == 0 ? half.x : (axis == 1 ? half.y : half.z);
			float t1;
			float t2;

			if (fabsf(dir) < 1e-8f) {
				if (origin < -extent || origin > extent) {
					return false;
				}
				continue;
			}
			t1 = (-extent - origin) / dir;
			t2 = (extent - origin) / dir;
			if (t1 > t2) {
				float swap = t1;
				t1 = t2;
				t2 = swap;
			}
			if (t1 > t_min) {
				t_min = t1;
				hit_axis = axis;
				hit_sign = dir > 0.0f ? -1.0f : 1.0f;
			}
			if (t2 < t_max) {
				t_max = t2;
			}
			if (t_min > t_max) {
				return false;
			}
		}

		if (hit_axis < 0) {
			/* Inside the box: report a hit right here with the normal of the
			 * face the ray would leave through, which is what a ground probe
			 * fired from inside a prop needs to hear. */
			float px = half.x - fabsf(local_origin.x);
			float py = half.y - fabsf(local_origin.y);
			float pz = half.z - fabsf(local_origin.z);
			rg_vec3 local_normal;

			if (px <= py && px <= pz) {
				local_normal = rg_v3(local_origin.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
			} else if (py <= pz) {
				local_normal = rg_v3(0.0f, local_origin.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
			} else {
				local_normal = rg_v3(0.0f, 0.0f, local_origin.z >= 0.0f ? 1.0f : -1.0f);
			}
			*out_t = 0.0f;
			*out_normal = rg_quat_rotate_vec3(slot->rotation, local_normal);
			return true;
		}
		if (t_min > max_distance) {
			return false;
		}
		{
			rg_vec3 local_normal =
				rg_v3(hit_axis == 0 ? hit_sign : 0.0f, hit_axis == 1 ? hit_sign : 0.0f,
				      hit_axis == 2 ? hit_sign : 0.0f);

			*out_t = t_min;
			*out_normal = rg_quat_rotate_vec3(slot->rotation, local_normal);
		}
		return true;
	}

	{
		float half_segment = capsule_half_segment(&slot->shape);
		rg_quat inverse = rg_quat_conjugate(slot->rotation);
		rg_vec3 local_origin = rg_quat_rotate_vec3(inverse, rg_v3_sub(ray.origin, slot->position));
		rg_vec3 local_direction = rg_quat_rotate_vec3(inverse, direction);
		float radius = slot->shape.radius;
		float best = max_distance;
		rg_vec3 best_normal = rg_v3(0.0f, 1.0f, 0.0f);
		float a = local_direction.x * local_direction.x + local_direction.z * local_direction.z;
		float b = 2.0f * (local_origin.x * local_direction.x +
				  local_origin.z * local_direction.z);
		float c = local_origin.x * local_origin.x + local_origin.z * local_origin.z -
			  radius * radius;
		float discriminant = b * b - 4.0f * a * c;

		if (a > 1e-9f && discriminant >= 0.0f) {
			float t = (-b - sqrtf(discriminant)) / (2.0f * a);
			float y = local_origin.y + t * local_direction.y;

			if (t >= 0.0f && t < best && fabsf(y) <= half_segment) {
				best = t;
				best_normal = rg_v3_normalize(
					rg_v3(local_origin.x + t * local_direction.x, 0.0f,
					      local_origin.z + t * local_direction.z));
			}
		}

		{
			uint32_t cap;
			for (cap = 0; cap < 2; cap++) {
				rg_vec3 center = rg_v3(0.0f, cap == 0 ? half_segment : -half_segment, 0.0f);
				rg_vec3 delta = rg_v3_sub(local_origin, center);
				float tb = rg_v3_dot(delta, local_direction);
				float cc = rg_v3_dot(delta, delta) - radius * radius;
				float disc = tb * tb - cc;

				if (disc < 0.0f) {
					continue;
				}
				disc = sqrtf(disc);
				{
					float t = -tb - disc;
					if (t < 0.0f) {
						t = -tb + disc;
					}
					if (t >= 0.0f && t < best) {
						best = t;
						best_normal = rg_v3_normalize(
							rg_v3_add(delta, rg_v3_scale(local_direction, t)));
					}
				}
			}
		}

		if (best >= max_distance) {
			return false;
		}
		*out_t = best;
		*out_normal = rg_quat_rotate_vec3(slot->rotation, best_normal);
		return true;
	}
}

static bool terrain_raycast(const rg_phys_world *world, rg_ray ray, float max_distance, float *out_t,
			    rg_vec3 *out_normal)
{
	float step;
	float previous = 0.0f;
	uint32_t steps;
	uint32_t index;

	if (!world->terrain) {
		return false;
	}
	/* A fixed half-metre step finds ridges a 5 m step would leap over; the cap
	 * keeps a kilometre-long probe from turning into a million samples. */
	step = RG_PHYS_TERRAIN_STEP_METRES;
	if (max_distance / step > (float)RG_PHYS_TERRAIN_MAX_STEPS) {
		step = max_distance / (float)RG_PHYS_TERRAIN_MAX_STEPS;
	}
	if (step < 0.05f) {
		step = 0.05f;
	}
	steps = (uint32_t)(max_distance / step) + 1u;

	{
		float height;

		if (!terrain_sample(world, ray.origin.x, ray.origin.z, &height, NULL)) {
			return false;
		}
		if (ray.origin.y <= height) {
			*out_t = 0.0f;
			*out_normal = rg_v3(0.0f, 1.0f, 0.0f);
			return true;
		}
	}

	for (index = 1; index <= steps; index++) {
		float t = step * (float)index;
		rg_vec3 point;
		float height;

		if (t > max_distance) {
			t = max_distance;
		}
		point = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, t));
		if (!terrain_sample(world, point.x, point.z, &height, NULL)) {
			if (t >= max_distance) {
				break;
			}
			continue;
		}
		if (point.y <= height) {
			/* Bisect the crossing so the reported hit is not quantised to the
			 * march step. */
			float low = previous;
			float high = t;
			uint32_t iteration;

			for (iteration = 0; iteration < 12u; iteration++) {
				float middle = (low + high) * 0.5f;
				rg_vec3 probe = rg_v3_add(ray.origin,
							  rg_v3_scale(ray.direction, middle));
				float probe_height;

				if (terrain_sample(world, probe.x, probe.z, &probe_height, NULL) &&
				    probe.y <= probe_height) {
					high = middle;
				} else {
					low = middle;
				}
			}
			*out_t = high;
			if (out_normal) {
				rg_vec3 point_at = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, high));
				float unused_height;

				if (!terrain_sample(world, point_at.x, point_at.z, &unused_height,
						    out_normal)) {
					*out_normal = rg_v3(0.0f, 1.0f, 0.0f);
				}
			}
			return true;
		}
		previous = t;
		if (t >= max_distance) {
			break;
		}
	}
	return false;
}

bool rg_phys_raycast(const rg_phys_world *world, rg_ray ray, float max_distance,
		     uint32_t layer_mask, rg_phys_hit *out_hit)
{
	rg_phys_hit hit;
	rg_vec3 direction;
	float closest;
	uint32_t index;

	if (!world || !out_hit || !(max_distance > 0.0f)) {
		return false;
	}
	direction = rg_v3_normalize(ray.direction);
	if (rg_v3_length_sq(direction) < 0.5f) {
		return false;
	}
	ray.direction = direction;

	memset(&hit, 0, sizeof(hit));
	closest = max_distance;

	for (index = 0; index < world->capacity; index++) {
		const rg_phys_slot *slot = &world->slots[index];
		rg_aabb bounds;
		float t;
		rg_vec3 normal;

		if (!slot->alive || (slot->layer & layer_mask) == 0u) {
			continue;
		}
		bounds = slot_bounds(slot);
		if (!rg_aabb_ray(bounds, ray, closest, &t)) {
			continue;
		}
		if (!shape_raycast(slot, ray, closest, &t, &normal) || t > closest) {
			continue;
		}
		closest = t;
		hit.hit = true;
		hit.distance = t;
		hit.normal = normal;
		hit.point = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, t));
		hit.body = (slot->generation << 16) | (index + 1u);
	}

	{
		float terrain_t;
		rg_vec3 terrain_normal = rg_v3(0.0f, 1.0f, 0.0f);

		if (terrain_raycast(world, ray, closest, &terrain_t, &terrain_normal) &&
		    terrain_t <= closest) {
			closest = terrain_t;
			hit.hit = true;
			hit.distance = terrain_t;
			hit.normal = terrain_normal;
			hit.point = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, terrain_t));
			hit.body = RG_BODY_NONE;
		}
	}

	if (!hit.hit) {
		return false;
	}
	*out_hit = hit;
	return true;
}

uint32_t rg_phys_overlap_sphere(const rg_phys_world *world, rg_sphere sphere, uint32_t layer_mask,
				rg_body *out_bodies, uint32_t max_bodies)
{
	uint32_t written = 0;
	uint32_t total = 0;
	uint32_t index;

	if (!world) {
		return 0;
	}

	for (index = 0; index < world->capacity; index++) {
		const rg_phys_slot *slot = &world->slots[index];
		rg_phys_contact contact;

		if (!slot->alive || (slot->layer & layer_mask) == 0u) {
			continue;
		}
		if (!shape_contact(&slot->shape, slot->position, slot->rotation, &(rg_shape){
					   RG_SHAPE_SPHERE, sphere.radius, rg_v3_splat(0.0f), 0.0f },
				   sphere.center, rg_quat_identity(), &contact)) {
			continue;
		}
		if (out_bodies && written < max_bodies) {
			out_bodies[written++] = (slot->generation << 16) | (index + 1u);
		}
		total++;
	}

	/* The count is what was written, so it is always safe to iterate. Callers
	 * that need the true total can compare against max_bodies: a saturated
	 * return means there were at least that many. */
	return out_bodies ? written : total < max_bodies ? total : max_bodies;
}

bool rg_phys_ground_probe(const rg_phys_world *world, rg_vec3 point, float max_distance,
			  rg_phys_hit *out_hit)
{
	rg_ray ray;

	ray.origin = point;
	ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
	return rg_phys_raycast(world, ray, max_distance, 0xffffffffu, out_hit);
}

/* --- world lifecycle --- */

bool rg_phys_world_create(rg_phys_world **out_world, const rg_phys_config *config)
{
	rg_phys_world *world;
	uint32_t index;

	if (!out_world) {
		return false;
	}
	*out_world = NULL;

	world = rg_calloc(1, sizeof(*world));
	if (!world) {
		return false;
	}

	world->config.max_bodies = config && config->max_bodies
					   ? clamp_u32(config->max_bodies, 1u, RG_PHYS_MAX_BODIES)
					   : RG_PHYS_DEFAULT_BODIES;
	world->config.cell_size =
		config && config->cell_size >= 1u ? config->cell_size : RG_PHYS_DEFAULT_CELL;
	world->config.hash_size = next_pow2(
		config && config->hash_size >= 64u ? config->hash_size : RG_PHYS_DEFAULT_HASH);
	world->config.gravity = config ? config->gravity : rg_v3(0.0f, -9.81f, 0.0f);
	if (rg_v3_length_sq(world->config.gravity) < 1e-8f) {
		world->config.gravity = rg_v3(0.0f, -9.81f, 0.0f);
	}

	world->capacity = world->config.max_bodies;
	world->cell_capacity = world->capacity * RG_PHYS_MAX_CELLS_PER_BODY;
	world->slots = rg_calloc(world->capacity, sizeof(rg_phys_slot));
	world->free_stack = rg_malloc((size_t)world->capacity * sizeof(uint32_t));
	world->cell_head = rg_malloc((size_t)world->config.hash_size * sizeof(uint32_t));
	world->cells = rg_malloc((size_t)world->cell_capacity * sizeof(rg_phys_cell));
	world->big_capacity = world->capacity;
	world->big_bodies = rg_malloc((size_t)world->big_capacity * sizeof(uint32_t));
	world->neighbour_capacity = world->capacity;
	world->neighbours = rg_malloc((size_t)world->neighbour_capacity * sizeof(uint32_t));

	if (!world->slots || !world->free_stack || !world->cell_head || !world->cells ||
	    !world->big_bodies || !world->neighbours) {
		rg_phys_world_destroy(world);
		return false;
	}

	for (index = 0; index < world->capacity; index++) {
		world->free_stack[index] = index;
	}
	memset(world->cell_head, 0xff, (size_t)world->config.hash_size * sizeof(uint32_t));
	world->free_count = world->capacity;
	world->cells_stale = true;
	*out_world = world;
	return true;
}

void rg_phys_world_destroy(rg_phys_world *world)
{
	if (!world) {
		return;
	}
	rg_free(world->slots);
	rg_free(world->free_stack);
	rg_free(world->cell_head);
	rg_free(world->cells);
	rg_free(world->big_bodies);
	rg_free(world->neighbours);
	rg_free(world);
}

void rg_phys_set_terrain(rg_phys_world *world, rg_phys_terrain_fn query, void *user)
{
	if (!world) {
		return;
	}
	world->terrain = query;
	world->terrain_user = user;
}

static rg_phys_slot *slot_resolve(const rg_phys_world *world, rg_body body)
{
	uint32_t index = body & 0xffffu;

	if (index == 0u || index > world->capacity) {
		return NULL;
	}
	index -= 1u;
	if (!world->slots[index].alive || world->slots[index].generation != (body >> 16)) {
		return NULL;
	}
	return &world->slots[index];
}

rg_body rg_phys_add(rg_phys_world *world, const rg_phys_body_desc *desc)
{
	uint32_t index;
	rg_phys_slot *slot;
	uint32_t generation;

	if (!world || !desc || world->free_count == 0u) {
		return RG_BODY_NONE;
	}

	index = world->free_stack[--world->free_count];
	slot = &world->slots[index];
	/* 16 bits of generation live in the handle above the slot index, so the
	 * counter has to stay inside them: letting it grow past 0xffff would spill
	 * out of the handle and hand back ids that alias a live body. */
	generation = slot->generation + 1u;
	if (generation > 0xffffu) {
		generation = 1u;
	}
	memset(slot, 0, sizeof(*slot));
	slot->generation = generation;

	slot->shape = desc->shape;
	if (slot->shape.kind == RG_SHAPE_BOX) {
		slot->shape.half_extents = box_half_extents(&slot->shape);
	}
	if (slot->shape.kind == RG_SHAPE_CAPSULE && slot->shape.height < 2.0f * slot->shape.radius) {
		slot->shape.height = 2.0f * slot->shape.radius;
	}
	slot->position = desc->position;
	slot->previous_position = desc->position;
	slot->rotation = rg_quat_normalize(desc->rotation);
	slot->velocity = desc->velocity;
	slot->inv_mass = desc->mass > 0.0f ? 1.0f / desc->mass : 0.0f;
	slot->friction = desc->friction >= 0.0f ? desc->friction : 0.6f;
	slot->restitution = desc->restitution > 0.0f ? desc->restitution : 0.0f;
	slot->linear_damping = desc->linear_damping >= 0.0f ? desc->linear_damping : 0.0f;
	slot->use_gravity = desc->use_gravity;
	slot->kinematic = desc->kinematic;
	slot->layer = desc->layer ? desc->layer : 1u;
	slot->collides_with = desc->collides_with ? desc->collides_with : 0xffffffffu;
	slot->alive = true;
	world->cells_stale = true;
	world->statics_changed = true;
	if (slot->kinematic) {
		world->kinematic_count++;
	}
	world->live_count++;

	return (slot->generation << 16) | (index + 1u);
}

void rg_phys_remove(rg_phys_world *world, rg_body body)
{
	rg_phys_slot *slot;

	if (!world) {
		return;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return;
	}
	slot->alive = false;
	world->cells_stale = true;
	world->statics_changed = true;
	if (slot->kinematic && world->kinematic_count > 0u) {
		world->kinematic_count--;
	}
	world->free_stack[world->free_count++] = (uint32_t)(slot - world->slots);
	world->live_count--;
}

bool rg_phys_alive(const rg_phys_world *world, rg_body body)
{
	return world && slot_resolve(world, body) != NULL;
}

bool rg_phys_state(const rg_phys_world *world, rg_body body, rg_phys_body_state *out_state)
{
	const rg_phys_slot *slot;

	if (!world || !out_state) {
		return false;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return false;
	}
	out_state->position = slot->position;
	out_state->rotation = slot->rotation;
	out_state->velocity = slot->velocity;
	out_state->angular_velocity = slot->angular_velocity;
	out_state->grounded = slot->grounded;
	out_state->sleeping = slot->sleeping;
	return true;
}

bool rg_phys_teleport(rg_phys_world *world, rg_body body, rg_vec3 position, rg_quat rotation)
{
	rg_phys_slot *slot;

	if (!world) {
		return false;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return false;
	}
	slot->position = position;
	slot->previous_position = position;
	slot->rotation = rg_quat_normalize(rotation);
	slot->sleeping = false;
	world->cells_stale = true;
	slot->sleep_timer = 0.0f;
	return true;
}

bool rg_phys_set_velocity(rg_phys_world *world, rg_body body, rg_vec3 velocity)
{
	rg_phys_slot *slot;

	if (!world) {
		return false;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return false;
	}
	slot->velocity = velocity;
	slot->sleeping = false;
	slot->sleep_timer = 0.0f;
	return true;
}

void rg_phys_apply_force(rg_phys_world *world, rg_body body, rg_vec3 force)
{
	rg_phys_slot *slot;

	if (!world) {
		return;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return;
	}
	slot->force = rg_v3_add(slot->force, force);
	slot->sleeping = false;
}

void rg_phys_apply_impulse(rg_phys_world *world, rg_body body, rg_vec3 impulse)
{
	rg_phys_slot *slot;

	if (!world) {
		return;
	}
	slot = slot_resolve(world, body);
	if (!slot) {
		return;
	}
	slot->velocity = rg_v3_add(slot->velocity, rg_v3_scale(impulse, slot->inv_mass));
	slot->sleeping = false;
	slot->sleep_timer = 0.0f;
}

void rg_phys_apply_force_at(rg_phys_world *world, rg_body body, rg_vec3 force, rg_vec3 world_point)
{
	/* Rotation is not integrated in this layer, so the lever arm produces no
	 * torque here; consumers that want attitude changes drive the quaternion
	 * themselves. The linear part still lands, which is what a wheel or thruster
	 * actually needs. */
	(void)world_point;
	rg_phys_apply_force(world, body, force);
}

uint32_t rg_phys_body_count(const rg_phys_world *world)
{
	return world ? world->live_count : 0u;
}

/* --- broadphase --- */

static uint32_t cell_hash(int32_t x, int32_t z, uint32_t mask)
{
	return (((uint32_t)x * 73856093u) ^ ((uint32_t)z * 19349663u)) & mask;
}

static int32_t cell_coord(float value, uint32_t cell_size)
{
	float scaled = floorf(value / (float)cell_size);

	if (scaled < -1073741824.0f) {
		return -1073741824;
	}
	if (scaled > 1073741823.0f) {
		return 1073741823;
	}
	return (int32_t)scaled;
}

static void broadphase_rebuild(rg_phys_world *world)
{
	uint32_t mask = world->config.hash_size - 1u;
	uint32_t index;

	memset(world->cell_head, 0xff, (size_t)world->config.hash_size * sizeof(uint32_t));
	world->cell_count = 0;
	world->big_count = 0;
	world->cells_stale = false;

	for (index = 0; index < world->capacity; index++) {
		const rg_phys_slot *slot = &world->slots[index];
		rg_aabb bounds;
		int32_t min_x;
		int32_t max_x;
		int32_t min_z;
		int32_t max_z;
		int32_t z;

		if (!slot->alive) {
			continue;
		}
		bounds = slot_bounds(slot);
		min_x = cell_coord(bounds.min.x, world->config.cell_size);
		max_x = cell_coord(bounds.max.x, world->config.cell_size);
		min_z = cell_coord(bounds.min.z, world->config.cell_size);
		max_z = cell_coord(bounds.max.z, world->config.cell_size);

		if (max_x - min_x >= (int32_t)RG_PHYS_MAX_CELLS_PER_BODY ||
		    max_z - min_z >= (int32_t)RG_PHYS_MAX_CELLS_PER_BODY) {
			/* A 40 m platform spans more cells than the grid is worth: keep it
			 * on the wide list and let the queries test it directly. Dropping
			 * its cells instead would lose every pair it takes part in. */
			if (world->big_count < world->big_capacity) {
				world->big_bodies[world->big_count++] = index;
			}
			continue;
		}

		for (z = min_z; z <= max_z; z++) {
			int32_t x;

			for (x = min_x; x <= max_x; x++) {
				uint32_t cell_index;
				uint32_t hash;

				if (world->cell_count >= world->cell_capacity) {
					break;
				}
				hash = cell_hash(x, z, mask);
				cell_index = world->cell_count++;
				world->cells[cell_index].body = index;
				world->cells[cell_index].next = (int32_t)world->cell_head[hash];
				world->cell_head[hash] = cell_index;
			}
		}
	}
}

/* --- contact resolution --- */

static void apply_contact_velocity(rg_phys_slot *slot, const rg_phys_contact *contact,
				   rg_vec3 gravity, float dt, float friction_scale)
{
	float normal_speed = rg_v3_dot(slot->velocity, contact->normal);

	if (normal_speed < 0.0f) {
		float restitution =
			-normal_speed > RG_PHYS_RESTITUTION_SPEED ? slot->restitution : 0.0f;

		slot->velocity = rg_v3_sub(
			slot->velocity,
			rg_v3_scale(contact->normal, (1.0f + restitution) * normal_speed));
	}

	{
		float normal_component = rg_v3_dot(slot->velocity, contact->normal);
		rg_vec3 tangent_velocity =
			rg_v3_sub(slot->velocity, rg_v3_scale(contact->normal, normal_component));
		float speed = rg_v3_length(tangent_velocity);

		if (speed > 1e-5f && slot->friction > 0.0f) {
			/* Coulomb limit against the normal load the contact carries:
			 * mu * g * cos(slope) is exactly what stops a crate on a slope
			 * shallower than atan(mu) and lets it go steeper. A shape resting on
			 * several contacts shares its load between them, so the caller passes
			 * 1/contact_count: eight box corners must not add up to eight times
			 * the friction the material actually has. */
			float normal_load = rg_v3_length(gravity) * fabsf(contact->normal.y);
			float remaining =
				speed - slot->friction * normal_load * dt * friction_scale;

			if (remaining < 0.0f) {
				remaining = 0.0f;
			}
			slot->velocity = rg_v3_add(rg_v3_scale(contact->normal, normal_component),
						   rg_v3_scale(tangent_velocity, remaining / speed));
		}
	}

	if (contact->normal.y > RG_PHYS_GROUND_COSINE) {
		slot->grounded = true;
	}
}

static void add_terrain_contact(rg_phys_world *world, rg_vec3 point, float radius,
				rg_phys_contact *contacts, uint32_t *sources, uint32_t *count,
				uint32_t max)
{
	float height;
	rg_vec3 normal = rg_v3(0.0f, 1.0f, 0.0f);
	float signed_distance;
	rg_phys_contact *contact;

	if (*count >= max) {
		return;
	}
	if (!terrain_sample(world, point.x, point.z, &height, &normal)) {
		return;
	}
	signed_distance = (point.y - height) * normal.y - radius;
	if (signed_distance >= RG_PHYS_TOUCH_TOLERANCE) {
		return;
	}

	contact = &contacts[*count];
	contact->normal = normal;
	contact->depth = signed_distance < 0.0f ? -signed_distance : 0.0f;
	contact->point = rg_v3_sub(point, rg_v3_scale(normal, radius));
	sources[*count] = UINT32_MAX;
	(*count)++;
}

static void gather_accept(rg_phys_world *world, uint32_t index, uint32_t other,
			  rg_phys_contact *contacts, uint32_t *sources, uint32_t *count,
			  bool statics_only)
{
	const rg_phys_slot *slot = &world->slots[index];
	const rg_phys_slot *other_slot;
	rg_phys_contact contact;
	uint32_t existing;

	if (other == index || other >= world->capacity) {
		return;
	}
	other_slot = &world->slots[other];
	if (!other_slot->alive) {
		return;
	}
	if (statics_only && slot_is_movable(other_slot)) {
		return;
	}
	if (!layer_matches(slot, other_slot)) {
		return;
	}
	for (existing = 0; existing < *count; existing++) {
		if (sources[existing] == other) {
			return;
		}
	}
	if (*count >= RG_PHYS_MAX_CONTACTS) {
		return;
	}
	if (!shape_contact(&slot->shape, slot->position, slot->rotation, &other_slot->shape,
			   other_slot->position, other_slot->rotation, &contact)) {
		return;
	}
	recover_from_below(slot, other_slot, &contact);
	contacts[*count] = contact;
	sources[*count] = other;
	(*count)++;
}

static uint32_t gather_contacts(rg_phys_world *world, uint32_t index, rg_phys_contact *contacts,
				bool statics_only)
{
	const rg_phys_slot *slot = &world->slots[index];
	rg_aabb bounds = slot_bounds(slot);
	uint32_t mask = world->config.hash_size - 1u;
	int32_t min_x = cell_coord(bounds.min.x, world->config.cell_size);
	int32_t max_x = cell_coord(bounds.max.x, world->config.cell_size);
	int32_t min_z = cell_coord(bounds.min.z, world->config.cell_size);
	int32_t max_z = cell_coord(bounds.max.z, world->config.cell_size);
	uint32_t sources[RG_PHYS_MAX_CONTACTS];
	uint32_t count = 0;
	uint32_t big;
	int32_t z;

	switch (slot->shape.kind) {
	case RG_SHAPE_SPHERE:
		add_terrain_contact(world, slot->position, slot->shape.radius, contacts, sources, &count,
				    RG_PHYS_MAX_CONTACTS);
		break;
	case RG_SHAPE_CAPSULE: {
		rg_capsule capsule = body_capsule(slot);
		rg_vec3 middle = rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);

		add_terrain_contact(world, capsule.a, capsule.radius, contacts, sources, &count,
				    RG_PHYS_MAX_CONTACTS);
		add_terrain_contact(world, middle, capsule.radius, contacts, sources, &count,
				    RG_PHYS_MAX_CONTACTS);
		add_terrain_contact(world, capsule.b, capsule.radius, contacts, sources, &count,
				    RG_PHYS_MAX_CONTACTS);
		break;
	}
	case RG_SHAPE_BOX: {
		rg_vec3 half = box_half_extents(&slot->shape);
		uint32_t corner;

		for (corner = 0; corner < RG_PHYS_BOX_CORNERS; corner++) {
			rg_vec3 sign = rg_v3((corner & 1u) ? 1.0f : -1.0f,
					     (corner & 2u) ? 1.0f : -1.0f,
					     (corner & 4u) ? 1.0f : -1.0f);
			rg_vec3 corner_point = rg_v3_add(
				slot->position,
				rg_quat_rotate_vec3(slot->rotation, rg_v3_mul(sign, half)));

			add_terrain_contact(world, corner_point, 0.0f, contacts, sources, &count,
					    RG_PHYS_MAX_CONTACTS);
		}
		break;
	}
	default:
		break;
	}

	for (z = min_z; z <= max_z; z++) {
		int32_t x;

		for (x = min_x; x <= max_x; x++) {
			uint32_t hash = cell_hash(x, z, mask);
			int32_t cell = (int32_t)world->cell_head[hash];

			while (cell >= 0) {
				uint32_t other = world->cells[cell].body;

				cell = world->cells[cell].next;
				gather_accept(world, index, other, contacts, sources, &count,
					      statics_only);
			}
		}
	}
	for (big = 0; big < world->big_count; big++) {
		gather_accept(world, index, world->big_bodies[big], contacts, sources, &count,
			      statics_only);
	}

	/* Deepest first, so the largest correction lands before the small ones and
	 * whatever penetration is left after the pass is minimal. */
	{
		uint32_t i;

		for (i = 1; i < count; i++) {
			rg_phys_contact key = contacts[i];
			uint32_t key_source = sources[i];
			uint32_t j = i;

			while (j > 0 && contacts[j - 1].depth < key.depth) {
				contacts[j] = contacts[j - 1];
				sources[j] = sources[j - 1];
				j--;
			}
			contacts[j] = key;
			sources[j] = key_source;
		}
	}

	return count;
}

static uint32_t neighbour_bodies(rg_phys_world *world, uint32_t index, rg_aabb bounds,
				 uint32_t *out, uint32_t max)
{
	uint32_t mask = world->config.hash_size - 1u;
	int32_t min_x = cell_coord(bounds.min.x, world->config.cell_size);
	int32_t max_x = cell_coord(bounds.max.x, world->config.cell_size);
	int32_t min_z = cell_coord(bounds.min.z, world->config.cell_size);
	int32_t max_z = cell_coord(bounds.max.z, world->config.cell_size);
	const rg_phys_slot *slot = &world->slots[index];
	uint32_t found = 0;
	uint32_t big;
	int32_t z;

	for (z = min_z; z <= max_z; z++) {
		int32_t x;

		for (x = min_x; x <= max_x; x++) {
			uint32_t hash = cell_hash(x, z, mask);
			int32_t cell = (int32_t)world->cell_head[hash];

			while (cell >= 0) {
				uint32_t other = world->cells[cell].body;
				const rg_phys_slot *other_slot;
				uint32_t existing;
				bool duplicate = false;

				cell = world->cells[cell].next;
				if (other <= index || other >= world->capacity) {
					continue;
				}
				other_slot = &world->slots[other];
				if (!other_slot->alive || !layer_matches(slot, other_slot)) {
					continue;
				}
				for (existing = 0; existing < found; existing++) {
					if (out[existing] == other) {
						duplicate = true;
						break;
					}
				}
				if (duplicate || found >= max) {
					continue;
				}
				out[found++] = other;
			}
		}
	}

	/* Wide bodies live outside the cells, and the same other <= index rule keeps
	 * each pair resolved exactly once. */
	for (big = 0; big < world->big_count; big++) {
		uint32_t other = world->big_bodies[big];
		uint32_t existing;
		bool duplicate = false;

		if (other <= index || other >= world->capacity) {
			continue;
		}
		if (!world->slots[other].alive || !layer_matches(slot, &world->slots[other])) {
			continue;
		}
		for (existing = 0; existing < found; existing++) {
			if (out[existing] == other) {
				duplicate = true;
				break;
			}
		}
		if (duplicate || found >= max) {
			continue;
		}
		out[found++] = other;
	}

	/* Ascending body index, so pair resolution order is a function of the world
	 * state alone. */
	{
		uint32_t i;

		for (i = 1; i < found; i++) {
			uint32_t key = out[i];
			uint32_t j = i;

			while (j > 0 && out[j - 1] > key) {
				out[j] = out[j - 1];
				j--;
			}
			out[j] = key;
		}
	}
	return found;
}

static void resolve_pair(rg_phys_slot *a, rg_phys_slot *b)
{
	rg_phys_contact contact;
	float weight_a;
	float weight_b;
	float total_weight;

	if (!shape_contact(&a->shape, a->position, a->rotation, &b->shape, b->position, b->rotation,
			   &contact)) {
		return;
	}
	if (!recover_from_below(a, b, &contact)) {
		rg_phys_contact mirrored = contact;

		if (recover_from_below(b, a, &mirrored)) {
			contact.normal = rg_v3_neg(mirrored.normal);
			contact.depth = mirrored.depth;
			contact.point = mirrored.point;
		}
	}

	weight_a = slot_is_movable(a) ? a->inv_mass : 0.0f;
	weight_b = slot_is_movable(b) ? b->inv_mass : 0.0f;
	total_weight = weight_a + weight_b;
	if (total_weight <= 0.0f) {
		return;
	}

	if (a->sleeping && !b->sleeping && rg_v3_length_sq(b->velocity) > 0.0f) {
		a->sleeping = false;
		a->sleep_timer = 0.0f;
	}
	if (b->sleeping && !a->sleeping && rg_v3_length_sq(a->velocity) > 0.0f) {
		b->sleeping = false;
		b->sleep_timer = 0.0f;
	}

	if (contact.depth > 0.0f) {
		rg_vec3 correction = rg_v3_scale(contact.normal, contact.depth / total_weight);

		a->position = rg_v3_add(a->position, rg_v3_scale(correction, weight_a));
		b->position = rg_v3_sub(b->position, rg_v3_scale(correction, weight_b));
	}

	{
		rg_vec3 relative = rg_v3_sub(a->velocity, b->velocity);
		float normal_speed = rg_v3_dot(relative, contact.normal);
		float impulse = 0.0f;

		if (normal_speed < 0.0f) {
			float restitution = -normal_speed > RG_PHYS_RESTITUTION_SPEED
						    ? rg_min_f(a->restitution, b->restitution)
						    : 0.0f;

			impulse = -(1.0f + restitution) * normal_speed / total_weight;
			a->velocity =
				rg_v3_add(a->velocity, rg_v3_scale(contact.normal, impulse * weight_a));
			b->velocity =
				rg_v3_sub(b->velocity, rg_v3_scale(contact.normal, impulse * weight_b));
		}

		{
			rg_vec3 tangent = rg_v3_sub(relative, rg_v3_scale(contact.normal, normal_speed));
			float tangent_speed = rg_v3_length(tangent);

			if (tangent_speed > 1e-5f && impulse > 0.0f) {
				float friction_limit = (a->friction + b->friction) * 0.5f * impulse;
				float friction_impulse =
					rg_min_f(tangent_speed / total_weight, friction_limit);
				rg_vec3 direction = rg_v3_scale(tangent, 1.0f / tangent_speed);

				a->velocity = rg_v3_sub(a->velocity,
							rg_v3_scale(direction, friction_impulse *
										weight_a));
				b->velocity = rg_v3_add(b->velocity,
							rg_v3_scale(direction, friction_impulse *
										weight_b));
			}
		}
	}
}

/* --- integration and stepping --- */

static uint32_t choose_substeps(const rg_phys_world *world, float dt)
{
	float fastest = 0.0f;
	float smallest = 1e9f;
	uint32_t index;
	float travel;
	float limit;
	float steps;

	for (index = 0; index < world->capacity; index++) {
		const rg_phys_slot *slot = &world->slots[index];
		float speed;
		float feature;

		if (!slot->alive || !slot_is_movable(slot) || slot->sleeping) {
			continue;
		}
		speed = rg_v3_length(slot->velocity);
		if (speed > fastest) {
			fastest = speed;
		}
		feature = slot_min_feature(slot);
		if (feature < smallest) {
			smallest = feature;
		}
	}

	if (fastest <= 0.0f) {
		return 1u;
	}
	if (smallest < RG_PHYS_MIN_FEATURE) {
		smallest = RG_PHYS_MIN_FEATURE;
	}

	travel = fastest * dt;
	limit = 0.5f * smallest;
	steps = travel / limit + 1.0f;
	if (!(steps > 1.0f)) {
		return 1u;
	}
	if (steps > (float)RG_PHYS_MAX_SUBSTEPS) {
		return RG_PHYS_MAX_SUBSTEPS;
	}
	return (uint32_t)steps;
}

static void integrate(rg_phys_world *world, float dt)
{
	uint32_t index;

	for (index = 0; index < world->capacity; index++) {
		rg_phys_slot *slot = &world->slots[index];
		rg_vec3 acceleration;

		if (!slot->alive || slot->sleeping) {
			continue;
		}
		slot->previous_position = slot->position;
		if (slot->kinematic) {
			slot->position = rg_v3_add(slot->position, rg_v3_scale(slot->velocity, dt));
			continue;
		}
		if (slot->inv_mass <= 0.0f) {
			continue;
		}

		acceleration = rg_v3_scale(slot->force, slot->inv_mass);
		if (slot->use_gravity) {
			acceleration = rg_v3_add(acceleration, world->config.gravity);
		}
		slot->velocity = rg_v3_add(slot->velocity, rg_v3_scale(acceleration, dt));
		slot->position = rg_v3_add(slot->position, rg_v3_scale(slot->velocity, dt));
	}
}

static void resolve_static_contacts(rg_phys_world *world, float dt)
{
	rg_phys_contact contacts[RG_PHYS_MAX_CONTACTS];
	uint32_t index;

	for (index = 0; index < world->capacity; index++) {
		rg_phys_slot *slot = &world->slots[index];
		uint32_t count;
		uint32_t contact_index;
		float scale;

		if (!slot->alive || !slot_is_movable(slot)) {
			continue;
		}

		if (slot->sleeping && !world->statics_changed && world->kinematic_count == 0u) {
			/* Nothing that cannot move itself has changed, so the contact state
			 * that put this body to sleep still holds: skip the solve entirely,
			 * which is the whole point of sleeping. */
			continue;
		}

		count = gather_contacts(world, index, contacts, true);
		if (slot->sleeping) {
			/* A static built through a sleeping body, or a kinematic platform
			 * rising into one, has to wake it: otherwise the body stays buried
			 * and never runs a solve again. Resting contact is shallower than
			 * this and leaves it asleep. */
			if (count > 0u && contacts[0].depth > RG_PHYS_WAKE_PENETRATION) {
				slot->sleeping = false;
				slot->sleep_timer = 0.0f;
			} else {
				continue;
			}
		}

		slot->grounded = false;
		scale = count > 0u ? 1.0f / (float)count : 1.0f;
		for (contact_index = 0; contact_index < count; contact_index++) {
			const rg_phys_contact *contact = &contacts[contact_index];

			if (contact->depth > 0.0f) {
				slot->position = rg_v3_add(
					slot->position, rg_v3_scale(contact->normal, contact->depth));
			}
			apply_contact_velocity(slot, contact, world->config.gravity, dt, scale);
		}
	}
}

static void resolve_body_pairs(rg_phys_world *world)
{
	uint32_t index;

	for (index = 0; index < world->capacity; index++) {
		rg_phys_slot *slot = &world->slots[index];
		rg_aabb bounds;
		uint32_t found;
		uint32_t neighbour;

		if (!slot->alive || slot->sleeping) {
			continue;
		}
		bounds = rg_aabb_grow(slot_bounds(slot), RG_PHYS_TOUCH_TOLERANCE);
		found = neighbour_bodies(world, index, bounds, world->neighbours,
					 world->neighbour_capacity);
		for (neighbour = 0; neighbour < found; neighbour++) {
			resolve_pair(slot, &world->slots[world->neighbours[neighbour]]);
		}
	}
}

static void update_sleep(rg_phys_world *world, float dt)
{
	const float quiet_speed = RG_PHYS_SLEEP_SPEED * RG_PHYS_SLEEP_SPEED;
	uint32_t index;

	for (index = 0; index < world->capacity; index++) {
		rg_phys_slot *slot = &world->slots[index];

		if (!slot->alive || !slot_is_movable(slot) || slot->sleeping) {
			continue;
		}
		if (slot->grounded && rg_v3_length_sq(slot->velocity) < quiet_speed &&
		    rg_v3_length_sq(slot->force) < 1e-6f) {
			slot->sleep_timer += dt;
			if (slot->sleep_timer >= RG_PHYS_SLEEP_TIME) {
				slot->sleeping = true;
				slot->velocity = rg_v3(0.0f, 0.0f, 0.0f);
			}
		} else {
			slot->sleep_timer = 0.0f;
		}
	}
}

void rg_phys_step(rg_phys_world *world, float dt)
{
	uint32_t substeps;
	uint32_t substep;
	float step;
	uint32_t index;

	if (!world || !(dt > 0.0f) || !rg_isfinite_f(dt)) {
		return;
	}

	substeps = choose_substeps(world, dt);
	step = dt / (float)substeps;

	for (substep = 0; substep < substeps; substep++) {
		integrate(world, step);
		broadphase_rebuild(world);
		resolve_static_contacts(world, step);
		resolve_body_pairs(world);
		update_sleep(world, step);
	}

	/* Damping belongs to the frame, not to the sub-step: applied inside the loop
	 * a body would damp harder whenever another body's speed forced more
	 * sub-steps. */
	for (index = 0; index < world->capacity; index++) {
		rg_phys_slot *slot = &world->slots[index];

		if (slot->alive && slot->linear_damping > 0.0f && slot_is_movable(slot) &&
		    !slot->sleeping) {
			slot->velocity = rg_v3_scale(
				slot->velocity, 1.0f / (1.0f + slot->linear_damping * dt));
		}
	}

	world->cells_stale = true;
	world->statics_changed = false;

	/* Forces are per-frame accumulators: a consumer that applies a thruster once
	 * per frame gets that force spread over every sub-step, not multiplied by
	 * them. */
	for (index = 0; index < world->capacity; index++) {
		world->slots[index].force = rg_v3(0.0f, 0.0f, 0.0f);
	}
}

/* --- feature hooks --- */

/* Hard ceiling on what one wheel may push with, expressed as an acceleration:
 * a spring driven past this is unstable long before it is realistic. */
#define RG_PHYS_SUSPENSION_ACCEL_LIMIT 200.0f
#define RG_PHYS_AIR_DENSITY 1.225f

float rg_phys_suspension_force(float rest_length, float current_length, float stiffness,
			       float damping, float velocity_along_normal, float mass)
{
	float compression = rest_length - current_length;
	float force;

	if (!(compression > 0.0f)) {
		return 0.0f;
	}

	force = stiffness * compression - damping * velocity_along_normal;
	if (force < 0.0f) {
		return 0.0f;
	}
	if (mass > 0.0f) {
		float limit = mass * RG_PHYS_SUSPENSION_ACCEL_LIMIT;

		if (force > limit) {
			force = limit;
		}
	}
	return force;
}

rg_vec3 rg_phys_thrust_force(rg_quat attitude, float thrust)
{
	return rg_v3_scale(rg_quat_up(attitude), thrust);
}

rg_vec3 rg_phys_drag_force(rg_vec3 velocity, float coefficient, float cross_section_area)
{
	float speed = rg_v3_length(velocity);
	float magnitude = 0.5f * RG_PHYS_AIR_DENSITY * coefficient * cross_section_area * speed *
			  speed;

	if (!(magnitude > 0.0f) || speed <= 0.0f) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return rg_v3_scale(velocity, -magnitude / speed);
}

bool rg_phys_wheel_probe(const rg_phys_world *world, rg_vec3 hub, rg_vec3 down,
			 float rest_length, float radius, rg_phys_hit *out_hit)
{
	rg_ray ray;
	float direction_length = rg_v3_length(down);

	if (!world || !(rest_length > 0.0f) || direction_length < 1e-6f) {
		return false;
	}
	ray.origin = hub;
	ray.direction = rg_v3_scale(down, 1.0f / direction_length);
	return rg_phys_raycast(world, ray, rest_length + radius, 0xffffffffu, out_hit);
}

/* --- character support ---
 *
 * The character controller lives in rg_phys_character.c and drives the capsule
 * itself; these four calls are the whole private interface between the two
 * files. They are declared here with external linkage on purpose so the mover
 * stays a separate translation unit. */

static rg_shape capsule_to_shape(rg_capsule capsule)
{
	rg_shape shape;

	shape.kind = RG_SHAPE_CAPSULE;
	shape.radius = capsule.radius;
	shape.half_extents = rg_v3_splat(0.0f);
	shape.height = rg_v3_distance(capsule.a, capsule.b) + 2.0f * capsule.radius;
	return shape;
}

bool rg_phys_i_capsule_contact(rg_phys_world *world, rg_capsule capsule,
			       rg_phys_contact *out_contact)
{
	rg_shape shape = capsule_to_shape(capsule);
	rg_vec3 center = rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);
	rg_aabb bounds = rg_aabb_from_center_half(
		center, rg_v3_add(rg_v3_scale(rg_v3_sub(rg_v3_max(capsule.a, capsule.b),
							rg_v3_min(capsule.a, capsule.b)),
					      0.5f),
				  rg_v3_splat(capsule.radius)));
	uint32_t mask = world->config.hash_size - 1u;
	int32_t min_x;
	int32_t max_x;
	int32_t min_z;
	int32_t max_z;
	rg_phys_contact best;
	bool found = false;
	uint32_t seen[32];
	uint32_t seen_count = 0;
	rg_vec3 probes[3];
	uint32_t probe;
	int32_t z;

	if (world->cells_stale) {
		broadphase_rebuild(world);
	}
	min_x = cell_coord(bounds.min.x, world->config.cell_size);
	max_x = cell_coord(bounds.max.x, world->config.cell_size);
	min_z = cell_coord(bounds.min.z, world->config.cell_size);
	max_z = cell_coord(bounds.max.z, world->config.cell_size);

	memset(&best, 0, sizeof(best));
	probes[0] = capsule.a;
	probes[1] = center;
	probes[2] = capsule.b;

	for (probe = 0; probe < 3; probe++) {
		float height;
		rg_vec3 normal = rg_v3(0.0f, 1.0f, 0.0f);
		float signed_distance;

		if (!terrain_sample(world, probes[probe].x, probes[probe].z, &height, &normal)) {
			continue;
		}
		signed_distance = (probes[probe].y - height) * normal.y - capsule.radius;
		if (signed_distance >= RG_PHYS_TOUCH_TOLERANCE) {
			continue;
		}
		{
			float depth = signed_distance < 0.0f ? -signed_distance : 0.0f;

			if (!found || depth > best.depth) {
				best.normal = normal;
				best.depth = depth;
				best.point = rg_v3_sub(probes[probe],
						       rg_v3_scale(normal, capsule.radius));
				found = true;
			}
		}
	}

	for (z = min_z; z <= max_z; z++) {
		int32_t x;

		for (x = min_x; x <= max_x; x++) {
			uint32_t hash = cell_hash(x, z, mask);
			int32_t cell = (int32_t)world->cell_head[hash];

			while (cell >= 0) {
				uint32_t other = world->cells[cell].body;
				const rg_phys_slot *other_slot = &world->slots[other];
				rg_phys_contact contact;
				bool duplicate = false;
				uint32_t existing;

				cell = world->cells[cell].next;
				if (!other_slot->alive || slot_is_movable(other_slot)) {
					continue;
				}
				for (existing = 0; existing < seen_count; existing++) {
					if (seen[existing] == other) {
						duplicate = true;
						break;
					}
				}
				if (duplicate || seen_count >= 32u) {
					continue;
				}
				seen[seen_count++] = other;
				if (!shape_contact(&shape, center, rg_quat_identity(), &other_slot->shape,
						   other_slot->position, other_slot->rotation,
						   &contact)) {
					continue;
				}
				if (!found || contact.depth > best.depth) {
					best = contact;
					found = true;
				}
			}
		}
	}

	if (found) {
		*out_contact = best;
	}
	return found;
}

uint32_t rg_phys_i_capsule_touch_bodies(rg_phys_world *world, rg_capsule capsule,
					rg_body *out_bodies, uint32_t max_bodies)
{
	rg_shape shape = capsule_to_shape(capsule);
	rg_vec3 center = rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);
	rg_aabb bounds = rg_aabb_from_center_half(
		center, rg_v3_add(rg_v3_scale(rg_v3_sub(rg_v3_max(capsule.a, capsule.b),
							rg_v3_min(capsule.a, capsule.b)),
					      0.5f),
				  rg_v3_splat(capsule.radius)));
	uint32_t mask = world->config.hash_size - 1u;
	int32_t min_x = cell_coord(bounds.min.x, world->config.cell_size);
	int32_t max_x = cell_coord(bounds.max.x, world->config.cell_size);
	int32_t min_z = cell_coord(bounds.min.z, world->config.cell_size);
	int32_t max_z = cell_coord(bounds.max.z, world->config.cell_size);
	uint32_t found = 0;
	int32_t z;

	if (world->cells_stale) {
		broadphase_rebuild(world);
	}

	for (z = min_z; z <= max_z; z++) {
		int32_t x;

		for (x = min_x; x <= max_x; x++) {
			uint32_t hash = cell_hash(x, z, mask);
			int32_t cell = (int32_t)world->cell_head[hash];

			while (cell >= 0) {
				uint32_t other = world->cells[cell].body;
				const rg_phys_slot *other_slot;
				rg_phys_contact contact;
				uint32_t existing;
				bool duplicate = false;

				if (other >= world->capacity) {
					cell = -1;
					continue;
				}
				other_slot = &world->slots[other];

				cell = world->cells[cell].next;
				if (!other_slot->alive || !slot_is_movable(other_slot)) {
					continue;
				}
				for (existing = 0; existing < found; existing++) {
					if (out_bodies[existing] ==
					    ((other_slot->generation << 16) | (other + 1u))) {
						duplicate = true;
						break;
					}
				}
				if (duplicate || found >= max_bodies) {
					continue;
				}
				if (!shape_contact(&shape, center, rg_quat_identity(), &other_slot->shape,
						   other_slot->position, other_slot->rotation,
						   &contact)) {
					continue;
				}
				out_bodies[found++] = (other_slot->generation << 16) | (other + 1u);
			}
		}
	}
	return found;
}

rg_vec3 rg_phys_i_gravity(const rg_phys_world *world)
{
	return world ? world->config.gravity : rg_v3(0.0f, -9.81f, 0.0f);
}
