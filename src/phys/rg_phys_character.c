#include "rg_phys.h"

#include <math.h>
#include <string.h>

/* Capsule character movement.
 *
 * The mover is collide-and-slide over a world-upright capsule: try the whole
 * displacement, depenetrate, keep the tangential part and repeat a few times.
 * Walkable contacts (normal above the slope limit) are stood on; steeper ones
 * are walls. A wall contact under a low enough obstacle triggers the step-up
 * probe: lift by step_height, advance past the obstacle edge, then drop back onto
 * whatever the ground probe finds. That probe is what makes stairs and kerbs
 * feel like ramps instead of cliffs, and it is the only reason this file is
 * separate from rg_phys.c.
 *
 * The capsule axis stays world-vertical, so a character never tips over and
 * ground snapping is a pure vertical shift.
 *
 * World access goes through four private calls implemented in rg_phys.c, so this
 * file needs no view of the body table.
 */

/* Mirrors the private contact type in rg_phys.c. */
typedef struct {
	rg_vec3 normal;
	float depth;
	rg_vec3 point;
} rg_phys_contact;

bool rg_phys_i_capsule_contact(rg_phys_world *world, rg_capsule capsule,
			       rg_phys_contact *out_contact);
uint32_t rg_phys_i_capsule_touch_bodies(rg_phys_world *world, rg_capsule capsule,
					rg_body *out_bodies, uint32_t max_bodies);
rg_vec3 rg_phys_i_gravity(const rg_phys_world *world);

#define RG_CHARACTER_DEFAULT_RADIUS 0.35f
#define RG_CHARACTER_DEFAULT_STEP 0.45f
#define RG_CHARACTER_DEFAULT_SLOPE 0.7853982f /* 45 degrees */
/* Newtons the capsule applies to a dynamic body it walks into. Above about
 * 550 N a 70 kg body starts sliding on ground it would otherwise grip. */
#define RG_CHARACTER_DEFAULT_PUSH 800.0f
#define RG_CHARACTER_SLIDE_ITERATIONS 4u
#define RG_CHARACTER_TERMINAL_SPEED 60.0f
#define RG_CHARACTER_MIN_MOVE 1e-5f
/* Extra lift and drop around a step so the probes clear the ledge edge. */
#define RG_CHARACTER_STEP_PROBE 0.02f
#define RG_CHARACTER_STEP_ADVANCE_MAX 0.25f
#define RG_CHARACTER_STEP_CLEARANCE 0.02f
#define RG_CHARACTER_PUSH_BODIES 8u
#define RG_CHARACTER_PROBE_LIFT 0.01f
/* How far below the feet still counts as standing on the ground. */
#define RG_CHARACTER_GROUND_TOLERANCE 0.05f
/* Step-up only makes sense while moving along the ground, not while falling
 * past a wall. */
#define RG_CHARACTER_STEP_HORIZONTAL_SHARE 0.3f

static rg_capsule capsule_translated(rg_capsule capsule, rg_vec3 offset)
{
	capsule.a = rg_v3_add(capsule.a, offset);
	capsule.b = rg_v3_add(capsule.b, offset);
	return capsule;
}

static rg_vec3 capsule_center(rg_capsule capsule)
{
	return rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);
}

static float capsule_bottom(rg_capsule capsule)
{
	return rg_min_f(capsule.a.y, capsule.b.y) - capsule.radius;
}

static bool character_walkable(const rg_phys_character *character, rg_vec3 normal)
{
	return normal.y >= cosf(character->max_slope_radians);
}

static bool contact_blocks(rg_phys_world *world, rg_capsule capsule,
			   const rg_phys_character *character)
{
	rg_phys_contact contact;

	if (!rg_phys_i_capsule_contact(world, capsule, &contact)) {
		return false;
	}
	if (!character_walkable(character, contact.normal)) {
		return true;
	}
	return contact.depth > RG_CHARACTER_STEP_PROBE;
}

/* Moves a lifted capsule forward by `advance` and drops it onto whatever the
 * ground probe finds. The probe point sits ahead of the capsule so it lands on
 * the ledge instead of on the floor the capsule is already standing on. */
static bool character_step_settle(rg_phys_world *world, rg_phys_character *character,
				  rg_capsule raised, rg_vec3 direction, float advance,
				  float start_bottom)
{
	rg_capsule halfway = capsule_translated(raised, rg_v3_scale(direction, advance * 0.5f));
	rg_capsule forward = capsule_translated(raised, rg_v3_scale(direction, advance));
	rg_vec3 forward_center;
	rg_vec3 probe_point;
	rg_phys_hit hit;
	float settle_y;
	rg_capsule settled;

	/* The midway test is what stops a long step from skipping a thin wall. */
	if (contact_blocks(world, halfway, character) || contact_blocks(world, forward, character)) {
		return false;
	}

	forward_center = capsule_center(forward);
	probe_point = rg_v3_add(forward_center, rg_v3_scale(direction, character->shape.radius));
	if (!rg_phys_ground_probe(
		    world, rg_v3(probe_point.x, capsule_bottom(forward) + RG_CHARACTER_PROBE_LIFT,
				 probe_point.z),
		    character->step_height + 2.0f * RG_CHARACTER_STEP_PROBE, &hit)) {
		return false;
	}
	if (!character_walkable(character, hit.normal)) {
		return false;
	}
	/* Nothing to climb if the probe found the floor we started on, and nothing
	 * to climb if the ledge is taller than a step. */
	if (hit.point.y <= start_bottom + RG_CHARACTER_STEP_PROBE) {
		return false;
	}
	if (hit.point.y - start_bottom > character->step_height + RG_CHARACTER_STEP_PROBE) {
		return false;
	}

	settle_y = hit.point.y - capsule_bottom(forward);
	if (settle_y > 0.0f) {
		return false;
	}
	settled = capsule_translated(forward, rg_v3(0.0f, settle_y, 0.0f));
	if (contact_blocks(world, settled, character)) {
		return false;
	}

	character->shape = settled;
	character->grounded = true;
	character->ground_normal = hit.normal;
	character->velocity.y = 0.0f;
	return true;
}

/* Tries to climb a low obstacle in the way of `remaining`. On success the
 * capsule has been moved and true is returned. */
static bool character_try_step_up(rg_phys_world *world, rg_phys_character *character,
				  rg_vec3 remaining, float wall_depth)
{
	rg_vec3 horizontal = rg_v3(remaining.x, 0.0f, remaining.z);
	float horizontal_length = rg_v3_length(horizontal);
	float max_advance = rg_min_f(character->shape.radius, character->step_height);
	float first;
	float start_bottom;
	rg_vec3 direction;
	rg_capsule raised;

	if (character->step_height <= 0.0f || horizontal_length < RG_CHARACTER_MIN_MOVE) {
		return false;
	}
	if (horizontal_length < RG_CHARACTER_STEP_HORIZONTAL_SHARE * rg_v3_length(remaining)) {
		return false;
	}

	direction = rg_v3_scale(horizontal, 1.0f / horizontal_length);
	start_bottom = capsule_bottom(character->shape);
	raised = capsule_translated(
		character->shape, rg_v3(0.0f, character->step_height + RG_CHARACTER_STEP_PROBE, 0.0f));
	if (contact_blocks(world, raised, character)) {
		return false;
	}

	/* A step needs the capsule to get far enough forward to be carried by the
	 * ledge, which is more than one frame of walking at slow speeds: try this
	 * frame's move, then quarterly and full advances up to the capsule radius. */
	first = rg_max_f(horizontal_length, wall_depth + RG_CHARACTER_STEP_CLEARANCE);
	if (first > max_advance) {
		first = max_advance;
	}
	if (character_step_settle(world, character, raised, direction, first, start_bottom)) {
		return true;
	}
	if (first < max_advance) {
		float middle = 0.5f * (first + max_advance);

		if (character_step_settle(world, character, raised, direction, middle, start_bottom)) {
			return true;
		}
		if (character_step_settle(world, character, raised, direction, max_advance,
					  start_bottom)) {
			return true;
		}
	}
	return false;
}

void rg_phys_character_init(rg_phys_character *character, rg_vec3 position, float radius,
			    float height)
{
	float actual_radius;
	float total_height;
	float half_segment;

	if (!character) {
		return;
	}

	memset(character, 0, sizeof(*character));
	actual_radius = radius > 0.0f ? radius : RG_CHARACTER_DEFAULT_RADIUS;
	total_height = rg_max_f(height, 2.0f * actual_radius);
	half_segment = total_height * 0.5f - actual_radius;

	character->shape.radius = actual_radius;
	character->shape.a = rg_v3(position.x, position.y - half_segment, position.z);
	character->shape.b = rg_v3(position.x, position.y + half_segment, position.z);
	character->step_height = RG_CHARACTER_DEFAULT_STEP;
	character->max_slope_radians = RG_CHARACTER_DEFAULT_SLOPE;
	character->gravity_scale = 1.0f;
	character->push_force = RG_CHARACTER_DEFAULT_PUSH;
	character->ground_normal = rg_v3(0.0f, 1.0f, 0.0f);
}

rg_vec3 rg_phys_character_move(rg_phys_world *world, rg_phys_character *character,
			       rg_vec3 displacement, float dt)
{
	rg_vec3 start_center;
	rg_vec3 remaining;
	uint32_t iteration;

	if (!world || !character || !(dt > 0.0f) || !rg_isfinite_f(dt)) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}

	start_center = capsule_center(character->shape);
	character->was_grounded = character->grounded;
	character->ground_normal = rg_v3(0.0f, 1.0f, 0.0f);

	if (character->grounded) {
		if (character->velocity.y < 0.0f) {
			character->velocity.y = 0.0f;
		}
	} else {
		rg_vec3 gravity = rg_v3_scale(rg_phys_i_gravity(world), character->gravity_scale);

		character->velocity.y += gravity.y * dt;
		if (character->velocity.y < -RG_CHARACTER_TERMINAL_SPEED) {
			character->velocity.y = -RG_CHARACTER_TERMINAL_SPEED;
		}
	}

	remaining = rg_v3_add(displacement, rg_v3(0.0f, character->velocity.y * dt, 0.0f));
	character->grounded = false;

	for (iteration = 0; iteration < RG_CHARACTER_SLIDE_ITERATIONS; iteration++) {
		rg_capsule trial;
		rg_phys_contact contact;

		if (rg_v3_length_sq(remaining) < RG_CHARACTER_MIN_MOVE * RG_CHARACTER_MIN_MOVE) {
			remaining = rg_v3(0.0f, 0.0f, 0.0f);
			break;
		}

		trial = capsule_translated(character->shape, remaining);
		if (!rg_phys_i_capsule_contact(world, trial, &contact)) {
			character->shape = trial;
			remaining = rg_v3(0.0f, 0.0f, 0.0f);
			break;
		}

		if (character_walkable(character, contact.normal)) {
			/* Ground: ride the surface. The move is spent here, which is what
			 * makes walking up a slope cost no extra input. */
			character->shape = capsule_translated(
				trial, rg_v3_scale(contact.normal, contact.depth));
			character->grounded = true;
			character->ground_normal = contact.normal;
			remaining = rg_v3(0.0f, 0.0f, 0.0f);
			break;
		}

		if (character_try_step_up(world, character, remaining, contact.depth)) {
			remaining = rg_v3(0.0f, 0.0f, 0.0f);
			break;
		}

		/* Wall: depenetrate, drop the normal part of the move, keep sliding. */
		{
			float into = rg_v3_dot(remaining, contact.normal);

			character->shape = capsule_translated(
				trial, rg_v3_scale(contact.normal, contact.depth));
			if (into >= 0.0f) {
				remaining = rg_v3(0.0f, 0.0f, 0.0f);
				break;
			}
			remaining = rg_v3_sub(remaining, rg_v3_scale(contact.normal, into));
		}
	}

	if (rg_v3_length_sq(remaining) > 0.0f) {
		/* Iterations exhausted: take the rest only if the way is clear. */
		rg_capsule trial = capsule_translated(character->shape, remaining);
		rg_phys_contact contact;

		if (!rg_phys_i_capsule_contact(world, trial, &contact)) {
			character->shape = trial;
		}
	}

	if (!character->grounded) {
		/* A zero-length move never touches anything, and a wall contact can hide
		 * the floor the capsule is standing on, so the feet probe decides. */
		rg_vec3 center = capsule_center(character->shape);
		rg_vec3 normal;
		rg_phys_hit hit;

		if (rg_phys_ground_probe(
			    world,
			    rg_v3(center.x, capsule_bottom(character->shape) + RG_CHARACTER_PROBE_LIFT,
				  center.z),
			    RG_CHARACTER_GROUND_TOLERANCE, &hit) &&
		    character_walkable(character, hit.normal)) {
			character->grounded = true;
			normal = hit.normal;
			character->ground_normal = normal;
			if (character->velocity.y < 0.0f) {
				character->velocity.y = 0.0f;
			}
		}
	}

	character->ground_time = character->grounded ? 0.0f : character->ground_time + dt;
	character->velocity.x = (capsule_center(character->shape).x - start_center.x) / dt;
	character->velocity.z = (capsule_center(character->shape).z - start_center.z) / dt;

	/* Shove anything dynamic the capsule ended up inside: scientists get pushed
	 * aside instead of stopping the robot. The impulse is force times time, so a
	 * heavy body takes less of a shove per newton than a light one, and the
	 * bodies' own contacts push them apart afterwards. */
	{
		rg_body bodies[RG_CHARACTER_PUSH_BODIES];
		uint32_t count = rg_phys_i_capsule_touch_bodies(world, character->shape, bodies,
								RG_CHARACTER_PUSH_BODIES);
		rg_vec3 center = capsule_center(character->shape);
		uint32_t index;

		for (index = 0; index < count; index++) {
			rg_phys_body_state state;
			rg_vec3 delta;
			rg_vec3 direction;

			if (!rg_phys_state(world, bodies[index], &state)) {
				continue;
			}
			delta = rg_v3(state.position.x - center.x, 0.0f, state.position.z - center.z);
			if (rg_v3_length_sq(delta) < 1e-8f) {
				continue;
			}
			direction = rg_v3_normalize(delta);
			rg_phys_apply_impulse(world, bodies[index],
					      rg_v3_scale(direction, character->push_force * dt));
		}
	}

	return rg_v3_sub(capsule_center(character->shape), start_center);
}

void rg_phys_character_snap_ground(rg_phys_world *world, rg_phys_character *character,
				   float snap_distance)
{
	rg_phys_hit hit;
	rg_vec3 center;
	float bottom;
	float drop;

	if (!world || !character || !(snap_distance > 0.0f)) {
		return;
	}
	if (character->grounded || character->velocity.y > 0.0f) {
		return;
	}

	center = capsule_center(character->shape);
	bottom = capsule_bottom(character->shape);
	if (!rg_phys_ground_probe(
		    world, rg_v3(center.x, bottom + RG_CHARACTER_PROBE_LIFT, center.z),
		    snap_distance + RG_CHARACTER_PROBE_LIFT, &hit)) {
		return;
	}
	if (!character_walkable(character, hit.normal)) {
		return;
	}

	drop = hit.point.y - bottom;
	if (drop > 0.0f || drop < -snap_distance) {
		return;
	}

	character->shape = capsule_translated(character->shape, rg_v3(0.0f, drop, 0.0f));
	character->grounded = true;
	character->ground_normal = hit.normal;
	character->ground_time = 0.0f;
	if (character->velocity.y < 0.0f) {
		character->velocity.y = 0.0f;
	}
}
