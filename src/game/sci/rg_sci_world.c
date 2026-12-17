#include "rg_sci_world.h"

#include <math.h>
#include <string.h>

/* Health everyone starts with. It is a constant of this module rather than a
 * config field because the only thing a per-person maximum would buy is a HUD
 * that disagrees with the body count. */
#define MAX_HEALTH 100.0f
/* Damage that reads as one full-severity blow: heavy enough that a healthy
 * person survives it, so the flinch curve stays under the death threshold
 * rg_sci_anim_hit uses at 0.75. */
#define HEAVY_BLOW 40.0f
/* Distance at which a person counts as having reached the thing they walked to.
 * Wider than a doorframe because eight people converge on the same waypoint and
 * separation stops them from ever sharing the exact point. */
#define ARRIVE_RADIUS 1.6f
/* Closest two people will stand. Roughly a shoulder width plus a forearm, which
 * is what keeps a squad from reading as one body with eight heads. */
#define PERSON_SEPARATION 0.95f
#define SPAWN_SEPARATION 1.1f
#define SPAWN_ATTEMPTS 8u
/* How fast a person can turn on the spot, radians per second. Fast enough to
 * reorient in a step, slow enough that a reversal shows the weight shift. */
#define TURN_RATE 7.0f
/* Ring people stand on around the robot when they shelter behind it. */
#define CROWD_RADIUS 1.6f
/* Beyond this a rally is a jog: they run to the robot instead of strolling. */
#define JOG_DISTANCE 6.0f
/* Torso plus one capsule per leg is the whole hit shape. */
#define CAPSULE_MAX 3

enum {
	SALT_SPAWN_ANGLE = 0x5701u,
	SALT_SPAWN_RADIUS = 0x5702u,
	SALT_DEATH_ROLL = 0x5703u
};

typedef struct {
	rg_sci_humanoid body;
	rg_sci_anim_state anim;
	rg_sci_anim_input anim_in;
	/* Evaluated bone transforms for the current pose; the skinning matrices below
	 * are their product with the bind pose and are read straight off this. */
	rg_transform bones[RG_SKELETON_MAX_BONES];
	rg_mat4 skin[RG_SKELETON_MAX_BONES];
	/* The hit shape in rest space, feet at the origin: a capsule from the pelvis
	 * to the crown and one from hip to ankle per leg. Built once at spawn from the
	 * rig's own joint table so a 1.58 m person and a 1.94 m person both get a
	 * capsule that matches their mesh; a query only rotates it by the yaw and
	 * translates it. */
	rg_capsule capsule[CAPSULE_MAX];
	uint32_t capsule_count;
	/* The readout is the authority. Position, yaw, health, mode and life are what
	 * the HUD, the aliens and the renderer read, so they live in the record those
	 * readers share rather than in a private copy that could drift from it. */
	rg_sci_draw_state draw;
	uint32_t waypoint; /* the route index being walked to */
	uint32_t station;  /* station being worked at, or RG_SCI_STATION_NONE */
	float dwell;	   /* seconds left standing at the current waypoint */
} person;

struct rg_sci_world {
	rg_sci_world_config config;
	rg_sci_roster roster;
	person *people;
	rg_sci_ground ground;
	uint32_t count;
	uint32_t alive;
	uint32_t deaths;
	uint32_t last_death_index;
	rg_vec3 last_death_position;
	bool has_death;
	/* What create reserved for this squad, so the squad's share of the arena is a
	 * property of the world rather than a number that only existed inside create. */
	size_t reserved_bytes;
};

static rg_vec3 flat_vec(rg_vec3 v)
{
	v.y = 0.0f;
	return v;
}

static float flat_distance(rg_vec3 a, rg_vec3 b)
{
	return rg_v3_length(flat_vec(rg_v3_sub(a, b)));
}

static float ground_height(const rg_sci_world *world, float x, float z)
{
	if (!world->config.height) {
		return 0.0f;
	}
	return world->config.height(world->config.height_user, x, z);
}

static float wrap_angle(float angle)
{
	while (angle > RG_PI) {
		angle -= RG_TAU;
	}
	while (angle < -RG_PI) {
		angle += RG_TAU;
	}
	return angle;
}

/* Yaw that faces from `from` towards `to`. Yaw 0 faces -Z, so the forward vector
 * is (-sin yaw, 0, -cos yaw) and this is the inverse of that. */
static float yaw_towards(rg_vec3 from, rg_vec3 to, float fallback)
{
	rg_vec3 direction = flat_vec(rg_v3_sub(to, from));

	if (rg_v3_length_sq(direction) < 1e-8f) {
		return fallback;
	}
	return atan2f(-direction.x, -direction.z);
}

static float turn_towards(float current, float target, float max_step)
{
	float delta = wrap_angle(target - current);

	return wrap_angle(current + rg_clamp_f(delta, -max_step, max_step));
}

/* --- spawn ----------------------------------------------------------------- */

/* Where person `slot` stands relative to their anchor waypoint. The base angle is
 * theirs alone (the squad is spread around the ring of the route, not drawn from
 * a stream), and the genome only jitters that share, so spawn order never changes
 * who ends up where. */
static rg_vec3 spawn_offset(const rg_sci_world *world, uint32_t slot, uint32_t attempt)
{
	const rg_sci_genome *genome = &world->roster.people[slot];
	float band = RG_TAU / (float)world->count;
	float angle = band * (float)slot +
		      (rg_sci_genome_hash01(genome, SALT_SPAWN_ANGLE, attempt) - 0.5f) * band;
	float radius = world->config.spawn_radius *
		       (0.35f + 0.65f * sqrtf(rg_sci_genome_hash01(genome, SALT_SPAWN_RADIUS,
								  attempt)));

	if (attempt + 1u >= SPAWN_ATTEMPTS) {
		/* Last try. The jitter has nowhere left to move, so the ring is widened
		   instead: two people must never share a spot even when the roster is
		   larger than the route and the spawn radius is tiny. */
		radius = rg_max_f(radius, SPAWN_SEPARATION * (float)(1u + slot % 3u));
	}
	return rg_v3(cosf(angle) * radius, 0.0f, sinf(angle) * radius);
}

static rg_vec3 spawn_point(const rg_sci_world *world, uint32_t slot, rg_vec3 anchor,
			   uint32_t attempt)
{
	const rg_sci_world_config *config = &world->config;
	rg_vec3 candidate = rg_v3_add(anchor, spawn_offset(world, slot, attempt));

	if (config->spawn_radius > 0.0f &&
	    flat_distance(anchor, config->spawn_center) <= config->spawn_radius) {
		/* The squad is put down inside one disc, so jitter around a waypoint that
		   sits inside it may not walk a person out of the disc the ship landed in. */
		rg_vec3 from_center = flat_vec(rg_v3_sub(candidate, config->spawn_center));
		float distance = rg_v3_length(from_center);

		if (distance > config->spawn_radius) {
			candidate = rg_v3_add(
				config->spawn_center,
				rg_v3_scale(from_center, config->spawn_radius / distance));
		}
	}
	candidate.y = 0.0f;
	return candidate;
}

static bool spawn_is_clear(const rg_sci_world *world, uint32_t built, rg_vec3 candidate)
{
	uint32_t i;

	for (i = 0; i < built; i++) {
		if (rg_v3_distance(world->people[i].draw.position, candidate) < SPAWN_SEPARATION) {
			return false;
		}
	}
	return true;
}

/* --- hit shape ------------------------------------------------------------- */

static bool skeleton_has_bone(const rg_skeleton *skeleton, uint32_t bone)
{
	return bone < skeleton->count;
}

static void build_capsules(person *p)
{
	const rg_skeleton *skeleton = &p->body.skeleton;
	float radius;
	uint32_t side;

	p->capsule_count = 0;
	if (!skeleton_has_bone(skeleton, RG_SCI_BONE_PELVIS) ||
	    !skeleton_has_bone(skeleton, RG_SCI_BONE_HEAD) || !(skeleton->height > 0.0f)) {
		return;
	}

	radius = 0.0f;
	for (uint32_t bone = RG_SCI_BONE_PELVIS; bone <= RG_SCI_BONE_HEAD; bone++) {
		radius = rg_max_f(radius, skeleton->bones[bone].radius);
	}
	if (!(radius > 0.0f)) {
		/* A rig without bone radii must not turn its people into unhittable
		   lines; the capsule keeps a plausible body width instead. */
		radius = 0.05f;
	}
	p->capsule[p->capsule_count++] =
		rg_capsule_make(rg_skeleton_rest_position(skeleton, RG_SCI_BONE_PELVIS),
				rg_v3(0.0f, skeleton->height, 0.0f), radius);

	for (side = 0; side < 2; side++) {
		uint32_t thigh = side ? RG_SCI_BONE_THIGH_R : RG_SCI_BONE_THIGH_L;
		uint32_t shin = side ? RG_SCI_BONE_SHIN_R : RG_SCI_BONE_SHIN_L;
		uint32_t foot = side ? RG_SCI_BONE_FOOT_R : RG_SCI_BONE_FOOT_L;

		if (!skeleton_has_bone(skeleton, foot)) {
			continue;
		}
		radius = rg_max_f(skeleton->bones[thigh].radius, skeleton->bones[shin].radius);
		if (!(radius > 0.0f)) {
			radius = 0.05f;
		}
		p->capsule[p->capsule_count++] = rg_capsule_make(
			rg_skeleton_rest_position(skeleton, thigh),
			rg_skeleton_rest_position(skeleton, foot), radius);
	}
}

/* Rest-space capsule to world space: the same yaw the mesh is drawn with, so a
 * target the robot paints is the body the robot can see. */
static rg_capsule person_capsule(const rg_sci_draw_state *draw, rg_capsule local)
{
	float c = cosf(draw->yaw);
	float s = sinf(draw->yaw);

	rg_vec3 a = rg_v3(c * local.a.x + s * local.a.z, local.a.y, -s * local.a.x + c * local.a.z);
	rg_vec3 b = rg_v3(c * local.b.x + s * local.b.z, local.b.y, -s * local.b.x + c * local.b.z);

	return rg_capsule_make(rg_v3_add(a, draw->position), rg_v3_add(b, draw->position),
			       local.radius);
}

/* Exact ray/capsule: the cylinder body plus the two cap spheres, nearest hit. A
 * ray cast at a walking scientist has to hit the thin part of a leg as reliably
 * as the chest, and a closest-point approximation misses grazing hits. */
static bool capsule_ray(rg_capsule capsule, rg_ray ray, float max_distance, float *out_t)
{
	rg_vec3 axis = rg_v3_sub(capsule.b, capsule.a);
	float height = rg_v3_length(axis);
	rg_vec3 direction = rg_v3_normalize(ray.direction);
	rg_ray unit_ray;
	float best = max_distance;
	bool hit = false;
	float t;

	if (rg_v3_length_sq(ray.direction) < 1e-12f) {
		return false;
	}
	unit_ray.origin = ray.origin;
	unit_ray.direction = direction;

	if (rg_sphere_ray(rg_sphere_at(capsule.a, capsule.radius), unit_ray, best, &t)) {
		best = t;
		hit = true;
	}
	if (rg_sphere_ray(rg_sphere_at(capsule.b, capsule.radius), unit_ray, best, &t)) {
		best = t;
		hit = true;
	}

	if (height > RG_EPSILON) {
		rg_vec3 normal = rg_v3_scale(axis, 1.0f / height);
		rg_vec3 to_origin = rg_v3_sub(ray.origin, capsule.a);
		float along = rg_v3_dot(to_origin, normal);
		float slope = rg_v3_dot(direction, normal);
		rg_vec3 perp_origin = rg_v3_sub(to_origin, rg_v3_scale(normal, along));
		rg_vec3 perp_direction = rg_v3_sub(direction, rg_v3_scale(normal, slope));
		float a = rg_v3_dot(perp_direction, perp_direction);

		if (a > RG_EPSILON) {
			float b = 2.0f * rg_v3_dot(perp_origin, perp_direction);
			float c = rg_v3_dot(perp_origin, perp_origin) - capsule.radius * capsule.radius;
			float discriminant = b * b - 4.0f * a * c;

			if (discriminant >= 0.0f) {
				float root = sqrtf(discriminant);
				uint32_t i;

				for (i = 0; i < 2u; i++) {
					float candidate = i == 0u ? (-b - root) / (2.0f * a)
								  : (-b + root) / (2.0f * a);
					float axial = along + candidate * slope;

					if (candidate >= 0.0f && candidate <= best &&
					    axial >= 0.0f && axial <= height) {
						best = candidate;
						hit = true;
					}
				}
			}
		}
	}

	if (hit && out_t) {
		*out_t = best;
	}
	return hit;
}

/* --- behaviour ------------------------------------------------------------- */

static uint32_t station_at(const rg_sci_world_config *config, rg_vec3 waypoint)
{
	uint32_t i;

	for (i = 0; i < config->station_count && i < RG_SCI_MAX_STATIONS; i++) {
		if (flat_distance(config->stations[i].position, waypoint) <=
		    config->stations[i].radius) {
			return i;
		}
	}
	return RG_SCI_STATION_NONE;
}

/* Where a frightened person runs: the nearest station, or the robot when the
 * robot is closer. The robot's goal is a ring around it rather than the robot
 * itself, because eight people aiming at one point would pile into the body
 * they are trying to hide behind. */
static rg_vec3 shelter_point(const rg_sci_world *world, rg_vec3 position,
			     const rg_sci_world_input *input)
{
	const rg_sci_world_config *config = &world->config;
	rg_vec3 target = input->robot_position;
	float best = flat_distance(position, input->robot_position);
	bool crowd = true;
	uint32_t i;

	for (i = 0; i < config->station_count && i < RG_SCI_MAX_STATIONS; i++) {
		float distance = flat_distance(position, config->stations[i].position);

		if (distance < best) {
			best = distance;
			target = config->stations[i].position;
			crowd = false;
		}
	}

	if (crowd) {
		rg_vec3 away = flat_vec(rg_v3_sub(position, input->robot_position));
		float length = rg_v3_length(away);

		if (length > RG_EPSILON) {
			target = rg_v3_add(input->robot_position,
					   rg_v3_scale(away, CROWD_RADIUS / length));
		}
	}
	return target;
}

static void step_person(rg_sci_world *world, person *p, const rg_sci_world_input *input,
			float dt, rg_vec3 push)
{
	const rg_sci_world_config *config = &world->config;
	rg_vec3 position = p->draw.position;
	rg_vec3 target = position;
	rg_vec3 direction = rg_v3(0.0f, 0.0f, 0.0f);
	float speed = 0.0f;
	float moved = 0.0f;
	bool on_route = false;
	bool threatened = false;
	uint32_t mode = RG_SCI_ANIM_IDLE;

	if (!p->draw.alive) {
		/* The collapse plays out where they fell: nothing steers a body. */
		p->anim_in.position = position;
		p->anim_in.velocity = 0.0f;
		p->anim_in.wanted = RG_SCI_ANIM_DEATH;
		p->anim_in.tracking = false;
		p->anim_in.look_at = position;
		p->draw.mode = RG_SCI_ANIM_DEATH;
		rg_sci_anim_update(&p->anim, &p->anim_in, dt);
		return;
	}

	/* What this person wants this tick: shelter, regroup, or walk the route. A
	 * dwell is part of the route routine, so a threat or a rally suspends it and
	 * they pick it up where they left it. */
	threatened = input->threat &&
		     flat_distance(position, input->threat_position) <= config->awareness_radius;
	on_route = !threatened && !input->rally;

	if (on_route && p->dwell > 0.0f) {
		/* A finished dwell hands the person to the next waypoint before anything
		   else is decided, so the walk target is never the waypoint they just
		   spent the dwell standing on. */
		p->dwell -= dt;
		if (p->dwell <= 0.0f) {
			p->dwell = 0.0f;
			p->station = RG_SCI_STATION_NONE;
			p->waypoint = (p->waypoint + 1u) % config->route_count;
		}
	}

	if (threatened) {
		target = shelter_point(world, position, input);
		speed = config->run_speed;
	} else if (input->rally) {
		target = input->rally_point;
		speed = flat_distance(position, target) > JOG_DISTANCE ? config->run_speed
								      : config->walk_speed;
	} else if (p->dwell > 0.0f) {
		speed = 0.0f;
	} else {
		target = config->route[p->waypoint];
		speed = config->walk_speed;
	}

	if (speed > 0.0f) {
		rg_vec3 to_target = flat_vec(rg_v3_sub(target, position));
		float distance = rg_v3_length(to_target);

		if (distance <= ARRIVE_RADIUS) {
			if (on_route) {
				p->station = station_at(config, config->route[p->waypoint]);
				p->dwell = config->route_dwell[p->waypoint];
				if (!(p->dwell > 0.0f)) {
					p->dwell = 0.0f;
					p->station = RG_SCI_STATION_NONE;
					p->waypoint = (p->waypoint + 1u) % config->route_count;
				}
			}
			speed = 0.0f;
		} else {
			/* Stop short of the target by half the arrival radius, not by the
			   whole of it: a step that shrinks to zero on the boundary would park
			   the walker a float's width outside the radius and keep them there
			   walking in place forever. Half leaves the arrival test always true
			   on the tick after the last real step. */
			float step = rg_min_f(speed * dt, rg_max_f(distance - ARRIVE_RADIUS * 0.5f,
								  0.0f));

			direction = rg_v3_scale(to_target, 1.0f / distance);
			position = rg_v3_add(position, rg_v3_scale(direction, step));
			moved = step;
		}
	}

	if (moved > 0.0f) {
		mode = speed >= config->run_speed ? RG_SCI_ANIM_RUN : RG_SCI_ANIM_WALK;
	} else if (on_route && p->station != RG_SCI_STATION_NONE) {
		mode = RG_SCI_ANIM_WORK;
	}

	/* Facing follows the body's work: the way they are walking, the station they
	 * are crouched over, or the waypoint they are about to leave for. */
	if (moved > 0.0f) {
		p->draw.yaw = turn_towards(
			p->draw.yaw,
			yaw_towards(position, rg_v3_add(position, direction), p->draw.yaw),
			TURN_RATE * dt);
	} else if (mode == RG_SCI_ANIM_WORK) {
		p->draw.yaw = turn_towards(
			p->draw.yaw,
			yaw_towards(position, config->stations[p->station].position, p->draw.yaw),
			TURN_RATE * dt);
	} else {
		rg_vec3 glance = on_route ? config->route[p->waypoint] : target;

		if (threatened) {
			/* they keep their eyes on the thing that frightened them */
			glance = input->threat_position;
		}
		p->draw.yaw = turn_towards(p->draw.yaw, yaw_towards(position, glance, p->draw.yaw),
					   TURN_RATE * dt);
	}

	position = rg_v3_add(position, push);
	position.y = ground_height(world, position.x, position.z);
	p->draw.position = position;
	p->draw.mode = mode;

	/* Head aim: the threat, the station in their hands, or the robot when it is
	 * close enough to be talking to them. */
	p->anim_in.tracking = false;
	p->anim_in.look_at = position;
	if (threatened) {
		p->anim_in.look_at = input->threat_position;
		p->anim_in.tracking = true;
	} else if (mode == RG_SCI_ANIM_WORK) {
		p->anim_in.look_at = config->stations[p->station].position;
		p->anim_in.tracking = true;
	} else if (flat_distance(position, input->robot_position) <= config->interaction_radius) {
		p->anim_in.look_at = input->robot_position;
		p->anim_in.tracking = true;
	}

	p->anim_in.position = position;
	p->anim_in.yaw = p->draw.yaw;
	p->anim_in.velocity = moved / dt;
	p->anim_in.grounded = true;
	p->anim_in.wanted = mode;
	rg_sci_anim_update(&p->anim, &p->anim_in, dt);
}

/* --- lifetime -------------------------------------------------------------- */

bool rg_sci_world_create(rg_sci_world **out_world, const rg_sci_world_config *config,
			 rg_arena *arena)
{
	rg_sci_world *world;
	size_t budget;
	uint32_t slot;

	if (!out_world) {
		return false;
	}
	*out_world = NULL;
	if (!config || !arena) {
		return false;
	}
	if (config->person_count == 0 || config->person_count > RG_SCI_MAX_ROSTER) {
		return false;
	}
	if (config->route_count == 0 || config->route_count > RG_SCI_MAX_WAYPOINTS) {
		return false;
	}

	/* Refuse up front instead of half way: the humanoid generator draws from the
	 * same arena, so a squad that does not fit would leave a partially built
	 * world behind with no way to hand the memory back. */
	budget = sizeof(rg_sci_world) +
		 (size_t)config->person_count * (sizeof(person) + rg_sci_humanoid_arena_bytes()) +
		 4u * RG_ARENA_DEFAULT_ALIGN;
	if (rg_arena_remaining(arena) < budget) {
		return false;
	}

	world = rg_arena_alloc_zero(arena, sizeof(*world), RG_ARENA_DEFAULT_ALIGN);
	if (!world) {
		return false;
	}
	world->people = rg_arena_alloc_zero(arena, (size_t)config->person_count * sizeof(person),
					    RG_ARENA_DEFAULT_ALIGN);
	if (!world->people) {
		return false;
	}
	world->config = *config;
	world->reserved_bytes = budget;
	world->ground.height = config->height;
	world->ground.user = config->height_user;
	world->count = config->person_count;

	if (!rg_sci_roster_build(&world->roster, config->mission_seed, config->person_count)) {
		return false;
	}

	for (slot = 0; slot < world->count; slot++) {
		person *p = &world->people[slot];
		const rg_sci_genome *genome = &world->roster.people[slot];
		rg_vec3 anchor = config->route[slot % config->route_count];
		rg_vec3 position = spawn_point(world, slot, anchor, 0);
		uint32_t attempt;

		if (!rg_sci_humanoid_generate(&p->body, genome, arena)) {
			return false;
		}
		for (attempt = 1; attempt < SPAWN_ATTEMPTS; attempt++) {
			if (spawn_is_clear(world, slot, position)) {
				break;
			}
			position = spawn_point(world, slot, anchor, attempt);
		}
		position.y = ground_height(world, position.x, position.z);

		rg_sci_anim_reset(&p->anim, genome);
		/* The station loop set belongs to the animation module; the role is the
		   finest thing it can key a loop on, and passing the index keeps this
		   module from owning a second copy of that mapping. */
		p->anim_in.work_style = genome->role;
		p->anim_in.death_roll = rg_sci_genome_hash01(genome, SALT_DEATH_ROLL, 0) * 2.0f -
					1.0f;
		p->anim_in.position = position;
		p->anim_in.grounded = true;

		p->draw.visible = true;
		p->draw.alive = true;
		p->draw.health = MAX_HEALTH;
		p->draw.mode = RG_SCI_ANIM_IDLE;
		p->draw.position = position;
		/* They start facing the way they are about to walk, which is also what the
		   first pose solve uses for the root, so nobody spins on the first tick. */
		p->waypoint = (slot % config->route_count + 1u) % config->route_count;
		p->draw.yaw = yaw_towards(position, config->route[p->waypoint], 0.0f);
		p->anim_in.yaw = p->draw.yaw;
		p->draw.name = world->roster.full[slot];
		p->draw.role_name = rg_sci_role_name((rg_sci_role)genome->role);
		p->draw.speciality = world->roster.speciality_name[slot];
		p->draw.body = &p->body;
		p->draw.skin = p->skin;
		p->station = RG_SCI_STATION_NONE;

		build_capsules(p);
		/* A pose has to exist before the first draw: the render path may evaluate
		   in either order and never sees an uninitialised record. */
		rg_sci_anim_pose(&p->body.skeleton, &p->body.look, &p->anim, &p->anim_in,
				 &world->ground, &p->draw.pose);
		rg_skeleton_evaluate(&p->body.skeleton, &p->draw.pose, p->bones);
		rg_skeleton_skinning_matrices(&p->body.skeleton, p->bones, p->body.inverse_bind,
					      p->skin);
	}

	world->alive = world->count;
	*out_world = world;
	return true;
}

void rg_sci_world_update(rg_sci_world *world, const rg_sci_world_input *input, float dt)
{
	rg_vec3 push[RG_SCI_MAX_ROSTER];
	uint32_t i;
	uint32_t j;

	if (!world || !input || !(dt > 0.0f)) {
		return;
	}

	memset(push, 0, sizeof(push));
	/* Push apart every pair closer than a shoulder's width, from this tick's
	 * starting positions so both halves of a pair move by the same amount and the
	 * correction cannot feed back inside one tick. A body on the ground does not
	 * give ground: the living member takes the whole push. */
	for (i = 0; i < world->count; i++) {
		for (j = i + 1u; j < world->count; j++) {
			rg_vec3 delta = flat_vec(rg_v3_sub(world->people[i].draw.position,
							  world->people[j].draw.position));
			float distance = rg_v3_length(delta);
			float overlap;
			float share;
			rg_vec3 normal;

			if (distance >= PERSON_SEPARATION) {
				continue;
			}
			if (distance > 1e-4f) {
				normal = rg_v3_scale(delta, 1.0f / distance);
			} else {
				/* Exactly stacked, which only happens if a caller teleports a
				   person: split them along a fixed angle instead of dividing by
				   zero. */
				float angle = RG_TAU * (float)i / (float)world->count;

				normal = rg_v3(cosf(angle), 0.0f, sinf(angle));
			}
			overlap = PERSON_SEPARATION - distance;
			if (!world->people[i].draw.alive) {
				share = 0.0f;
			} else if (!world->people[j].draw.alive) {
				share = 1.0f;
			} else {
				share = 0.5f;
			}
			push[i] = rg_v3_add(push[i], rg_v3_scale(normal, overlap * share));
			push[j] = rg_v3_sub(push[j], rg_v3_scale(normal, overlap * (1.0f - share)));
		}
	}

	for (i = 0; i < world->count; i++) {
		step_person(world, &world->people[i], input, dt, push[i]);
	}
}

uint32_t rg_sci_world_count(const rg_sci_world *world)
{
	return world ? world->count : 0u;
}

uint32_t rg_sci_world_alive_count(const rg_sci_world *world)
{
	return world ? world->alive : 0u;
}

const rg_sci_draw_state *rg_sci_world_draw(const rg_sci_world *world, uint32_t index)
{
	if (!world || index >= world->count) {
		return NULL;
	}
	return &world->people[index].draw;
}

const rg_sci_roster *rg_sci_world_roster(const rg_sci_world *world)
{
	return world ? &world->roster : NULL;
}

float rg_sci_world_damage(rg_sci_world *world, uint32_t index, float amount, rg_vec3 from)
{
	person *p;
	rg_vec3 direction;
	float severity;

	if (!world || index >= world->count) {
		return 0.0f;
	}
	p = &world->people[index];
	if (!p->draw.alive || !(amount > 0.0f)) {
		return p->draw.health;
	}

	p->draw.health = rg_max_f(p->draw.health - amount, 0.0f);
	direction = flat_vec(rg_v3_sub(p->draw.position, from));
	if (rg_v3_length_sq(direction) < 1e-8f) {
		/* A blow centred on the body still has to push somewhere: forwards. */
		direction = rg_v3(-sinf(p->draw.yaw), 0.0f, -cosf(p->draw.yaw));
	} else {
		direction = rg_v3_scale(direction, 1.0f / rg_v3_length(direction));
	}

	if (p->draw.health <= 0.0f) {
		/* One death per person: the body stays in the pool so the mission can
		   count it and the renderer can draw it, and a second hit on it is
		   ignored by the check above. */
		p->draw.alive = false;
		p->draw.health = 0.0f;
		p->draw.mode = RG_SCI_ANIM_DEATH;
		p->anim_in.wanted = RG_SCI_ANIM_DEATH;
		world->alive--;
		world->deaths++;
		world->last_death_index = index;
		world->last_death_position = p->draw.position;
		world->has_death = true;
		/* The collapse starts from the blow that killed, not from a flinch. */
		severity = 1.0f;
	} else {
		severity = rg_clamp01(amount / HEAVY_BLOW);
	}

	rg_sci_anim_hit(&p->anim, direction, severity);
	return p->draw.health;
}

int32_t rg_sci_world_nearest(const rg_sci_world *world, rg_vec3 point, float max_distance)
{
	int32_t best = -1;
	float best_distance = max_distance;
	uint32_t i;

	if (!world) {
		return -1;
	}
	for (i = 0; i < world->count; i++) {
		float distance;

		if (!world->people[i].draw.alive) {
			continue;
		}
		distance = rg_v3_distance(world->people[i].draw.position, point);
		if (distance <= best_distance) {
			best_distance = distance;
			best = (int32_t)i;
		}
	}
	return best;
}

bool rg_sci_world_raycast(const rg_sci_world *world, rg_ray ray, float max_distance,
			  uint32_t *out_index, float *out_t)
{
	float best = max_distance;
	uint32_t hit_index = 0;
	bool hit = false;
	uint32_t i;

	if (out_t) {
		*out_t = 0.0f;
	}
	if (!world) {
		return false;
	}

	for (i = 0; i < world->count; i++) {
		const person *p = &world->people[i];
		uint32_t c;

		/* A body on the ground is not a target: the robot's HUD would paint a
		   corpse over the alien standing behind it. */
		if (!p->draw.alive) {
			continue;
		}
		for (c = 0; c < p->capsule_count; c++) {
			float t;

			if (capsule_ray(person_capsule(&p->draw, p->capsule[c]), ray, best, &t)) {
				best = t;
				hit_index = i;
				hit = true;
			}
		}
	}

	if (!hit) {
		return false;
	}
	if (out_index) {
		*out_index = hit_index;
	}
	if (out_t) {
		*out_t = best;
	}
	return true;
}

uint32_t rg_sci_world_in_radius(const rg_sci_world *world, rg_vec3 center, float radius,
				int32_t *out_nearest)
{
	float best = radius;
	uint32_t count = 0;
	int32_t nearest = -1;
	uint32_t i;

	if (out_nearest) {
		*out_nearest = -1;
	}
	if (!world) {
		return 0u;
	}

	for (i = 0; i < world->count; i++) {
		float distance;

		if (!world->people[i].draw.alive) {
			continue;
		}
		distance = rg_v3_distance(world->people[i].draw.position, center);
		if (distance <= radius) {
			count++;
			if (distance <= best) {
				best = distance;
				nearest = (int32_t)i;
			}
		}
	}

	if (out_nearest) {
		*out_nearest = nearest;
	}
	return count;
}

void rg_sci_world_evaluate_pose(rg_sci_world *world, uint32_t index)
{
	person *p;

	if (!world || index >= world->count) {
		return;
	}
	p = &world->people[index];

	/* Everything here is caller storage: the pose solve, the forward kinematics
	   and the skinning matrices all write into buffers reserved at create. */
	rg_sci_anim_pose(&p->body.skeleton, &p->body.look, &p->anim, &p->anim_in, &world->ground,
			 &p->draw.pose);
	rg_skeleton_evaluate(&p->body.skeleton, &p->draw.pose, p->bones);
	rg_skeleton_skinning_matrices(&p->body.skeleton, p->bones, p->body.inverse_bind, p->skin);
}

uint32_t rg_sci_world_deaths(const rg_sci_world *world)
{
	return world ? world->deaths : 0u;
}

bool rg_sci_world_last_death(const rg_sci_world *world, uint32_t *out_index, rg_vec3 *out_position)
{
	if (!world || !world->has_death) {
		return false;
	}
	if (out_index) {
		*out_index = world->last_death_index;
	}
	if (out_position) {
		*out_position = world->last_death_position;
	}
	return true;
}
