/* Behaviour: perception, the state machine, steering and gait bookkeeping.
 *
 * One creature is ticked by `alien_behaviour_tick`, which runs inside a job batch
 * and therefore obeys three rules: it writes only its own slot, it reads only the
 * start-of-tick snapshot of everybody else, and it never allocates. That is what
 * makes a run with 1 worker and a run with 12 workers produce identical output,
 * which the stress test checks.
 *
 * Choices are hashed from (creature seed, tick) rather than drawn from a mutable
 * random state, so they are reproducible regardless of which worker ran the batch
 * or in what order.
 */

#include <math.h>
#include <string.h>

#include "rg_alien_internal.h"

#define ALIEN_PERCEPTION_NEAR 7.0f      /* senses everything inside this, no cone */
#define ALIEN_PERCEPTION_COS 0.42f      /* ±65° forward cone at range */
#define ALIEN_SEPARATION_RADIUS 4.0f
#define ALIEN_MEMORY_SECONDS 6.0f
#define ALIEN_PANIC_SECONDS 3.2f
#define ALIEN_PANIC_PROPAGATION 11.0f
#define ALIEN_SPAWN_SECONDS 0.9f
#define ALIEN_WANDER_MIN 2.2f
#define ALIEN_WANDER_MAX 6.5f

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

static float unit_from(uint32_t a, uint32_t b)
{
	uint32_t h = rg_hash_u32(a ^ rg_hash_u32(b * 0x9E3779B9u));
	return (float)(h >> 8) * (1.0f / 16777216.0f);
}

static float signed_from(uint32_t a, uint32_t b)
{
	return unit_from(a, b) * 2.0f - 1.0f;
}

static float wander_angle(const alien_slot *slot, uint32_t tick)
{
	return signed_from(slot->seed, tick) * RG_PI;
}

static float ground_at(const rg_alien_population *population, rg_vec3 point)
{
	if (!population->desc.ground.height) {
		return 0.0f;
	}
	return population->desc.ground.height(population->desc.ground.user, point.x, point.z);
}

static rg_vec3 normal_at(const rg_alien_population *population, rg_vec3 point)
{
	if (!population->desc.ground.normal) {
		return rg_v3(0.0f, 1.0f, 0.0f);
	}
	return rg_v3_normalize(population->desc.ground.normal(population->desc.ground.user,
							     point.x, point.z));
}

float alien_slot_yaw_towards(rg_vec3 from, rg_vec3 to)
{
	rg_vec3 delta = rg_v3_sub(to, from);
	float length = rg_v3_length(delta);

	if (length < 1e-4f) {
		return 0.0f;
	}
	/* -Z is forward, so yaw is the angle from -Z towards +X. */
	return atan2f(delta.x, -delta.z);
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

static rg_vec3 heading_from_yaw(float yaw)
{
	return rg_v3(sinf(yaw), 0.0f, -cosf(yaw));
}

/* -------------------------------------------------------------- perception -- */

typedef struct {
	const rg_alien_stimulus *threat;
	float threat_distance;
	const rg_alien_stimulus *prey;
	float prey_distance;
} senses;

static void sense(alien_batch *batch, const alien_slot *slot, const rg_alien_genome *genome,
		  senses *out)
{
	rg_vec3 forward = heading_from_yaw(slot->yaw);
	float radius = rg_alien_genome_sense_radius(genome);

	out->threat = NULL;
	out->prey = NULL;
	out->threat_distance = 1e30f;
	out->prey_distance = 1e30f;

	for (uint32_t i = 0; i < batch->stimulus_count; i++) {
		const rg_alien_stimulus *stimulus = &batch->stimuli[i];
		rg_vec3 to_stimulus = rg_v3_sub(stimulus->position, slot->position);
		float distance = rg_v3_length(to_stimulus);

		if (distance > radius + stimulus->radius) {
			continue;
		}
		if (distance > ALIEN_PERCEPTION_NEAR) {
			float facing = rg_v3_dot(rg_v3_normalize(to_stimulus), forward);
			if (facing < ALIEN_PERCEPTION_COS) {
				continue;
			}
		}
		if (stimulus->hostility > 0.0f && distance < out->threat_distance) {
			out->threat = stimulus;
			out->threat_distance = distance;
		} else if (stimulus->hostility < 0.0f && distance < out->prey_distance) {
			out->prey = stimulus;
			out->prey_distance = distance;
		}
	}
}

/* ------------------------------------------------------------------ voice -- */

static void emit_vocal(alien_batch *batch, alien_slot *slot, uint32_t index, uint8_t kind)
{
	rg_alien_vocal_event *event;
	const rg_alien_genome *genome = &batch->population->genomes[index];

	if (!batch->vocals || !batch->vocal_valid || slot->vocal_cooldown > 0.0f) {
		return;
	}
	slot->vocal_cooldown = 2.5f + unit_from(slot->seed, batch->tick + 11u) * 5.5f;
	event = &batch->vocals[index];
	event->creature = index;
	event->position = slot->position;
	event->kind = kind;
	event->species = slot->species;
	event->seed = slot->seed ^ (batch->tick << 8);
	event->pitch = genome->pitch * (0.92f + unit_from(slot->seed, batch->tick + 5u) * 0.16f);
	event->volume = clampf(0.35f + genome->aggression * 0.5f, 0.15f, 1.0f);
	batch->vocal_valid[index] = 1;
	slot->anim.jaw_open = 1.0f;
	slot->anim.vocal = 1.0f;
}

/* ------------------------------------------------------------------ state -- */

static void enter_state(alien_batch *batch, alien_slot *slot, const rg_alien_genome *genome,
			const rg_alien_species_def *def, uint8_t state)
{
	(void)genome;
	if (slot->state == state) {
		return;
	}
	slot->previous_state = slot->state;
	slot->state = state;
	slot->state_time = 0.0f;

	switch (state) {
	case RG_ALIEN_STATE_ATTACK:
		slot->phase_timer = def->windup_seconds;
		slot->flags &= (uint8_t)~ALIEN_FLAG_STRIKE_DONE;
		break;
	case RG_ALIEN_STATE_FLEE:
		slot->panic = slot->panic > 0.0f ? slot->panic : ALIEN_PANIC_SECONDS;
		slot->phase_timer = 0.0f;
		break;
	case RG_ALIEN_STATE_SPAWN:
		slot->phase_timer = ALIEN_SPAWN_SECONDS;
		break;
	default:
		slot->phase_timer = 0.0f;
		break;
	}
	switch (state) {
	case RG_ALIEN_STATE_HUNT:
	case RG_ALIEN_STATE_APPROACH:
		emit_vocal(batch, slot, (uint32_t)(slot - batch->population->slots),
			   RG_ALIEN_VOCAL_ALERT);
		break;
	case RG_ALIEN_STATE_ATTACK:
		emit_vocal(batch, slot, (uint32_t)(slot - batch->population->slots),
			   RG_ALIEN_VOCAL_ATTACK);
		break;
	case RG_ALIEN_STATE_FLEE:
		emit_vocal(batch, slot, (uint32_t)(slot - batch->population->slots),
			   RG_ALIEN_VOCAL_ALERT);
		break;
	default:
		break;
	}
}

/* Is anybody of my kind, close by, running away right now? */
static bool neighbour_panic(alien_batch *batch, const alien_slot *slot, uint32_t index)
{
	uint32_t near[12];
	uint32_t found = alien_grid_query(&batch->population->grid, slot->position.x,
					  slot->position.z, 12, near);

	for (uint32_t i = 0; i < found; i++) {
		uint32_t other = near[i];
		const alien_slot *neighbour;

		if (other == index || other >= batch->population->capacity) {
			continue;
		}
		neighbour = &batch->population->slots[other];
		if (!(neighbour->flags & ALIEN_FLAG_ALIVE)) {
			continue;
		}
		if (neighbour->species != slot->species) {
			continue;
		}
		if (batch->population->previous_state[other] != RG_ALIEN_STATE_FLEE) {
			continue;
		}
		/* Snapshot, not the live slot: another batch may already have written it. */
		if (rg_v3_distance(slot->position, batch->population->grid.positions[other]) <
		    ALIEN_PANIC_PROPAGATION) {
			return true;
		}
	}
	return false;
}

/* ---------------------------------------------------------------- steering -- */

typedef struct {
	rg_vec3 direction;  /* desired planar heading, unit or zero */
	float speed;        /* desired planar speed */
	float face_yaw;     /* where to look, if the state has a facing */
	bool has_facing;
} intent;

static rg_vec3 herd_centre(alien_batch *batch, const alien_slot *slot, uint32_t index,
			   uint32_t *out_count)
{
	uint32_t near[16];
	uint32_t found = alien_grid_query(&batch->population->grid, slot->position.x,
					  slot->position.z, 16, near);
	rg_vec3 sum = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t count = 0;

	for (uint32_t i = 0; i < found && count < 6u; i++) {
		uint32_t other = near[i];
		const alien_slot *neighbour;

		if (other == index || other >= batch->population->capacity) {
			continue;
		}
		neighbour = &batch->population->slots[other];
		if (!(neighbour->flags & ALIEN_FLAG_ALIVE) || neighbour->species != slot->species) {
			continue;
		}
		if (rg_v3_distance(slot->position, batch->population->grid.positions[other]) >
		    16.0f) {
			continue;
		}
		sum = rg_v3_add(sum, batch->population->grid.positions[other]);
		count++;
	}
	if (out_count) {
		*out_count = count;
	}
	return count > 0 ? rg_v3_scale(sum, 1.0f / (float)count) : slot->position;
}

static rg_vec3 separation(alien_batch *batch, const alien_slot *slot, uint32_t index,
			  const rg_alien_genome *genome)
{
	uint32_t near[12];
	uint32_t found = alien_grid_query(&batch->population->grid, slot->position.x,
					  slot->position.z, 12, near);
	rg_vec3 push = rg_v3(0.0f, 0.0f, 0.0f);
	float radius = genome->body_radius * genome->scale * 2.6f + 0.6f;

	for (uint32_t i = 0; i < found; i++) {
		uint32_t other = near[i];
		const alien_slot *neighbour;
		rg_vec3 delta;
		float distance;

		if (other == index || other >= batch->population->capacity) {
			continue;
		}
		neighbour = &batch->population->slots[other];
		if (!(neighbour->flags & ALIEN_FLAG_ALIVE)) {
			continue;
		}
		delta = rg_v3_sub(slot->position, batch->population->grid.positions[other]);
		delta.y = 0.0f;
		distance = rg_v3_length(delta);
		if (distance < 1e-3f) {
			delta = rg_v3(signed_from(index, other), 0.0f, 0.0f);
			distance = 0.5f;
		}
		if (distance < radius) {
			float weight = 1.0f - distance / radius;
			push = rg_v3_add(push, rg_v3_scale(rg_v3_normalize(delta), weight * weight));
		}
	}
	return push;
}

/* Steep ground turns a walker aside instead of letting it climb a cliff. */
static rg_vec3 avoid_steep(alien_batch *batch, rg_vec3 direction, rg_vec3 position,
			   const rg_alien_genome *genome)
{
	rg_vec3 ahead;
	rg_vec3 normal;
	float slope;
	rg_vec3 side;

	if (!batch->population->desc.ground.normal || rg_v3_length_sq(direction) < 1e-6f) {
		return direction;
	}
	ahead = rg_v3_add(position, rg_v3_scale(rg_v3_normalize(direction), 2.4f));
	normal = normal_at(batch->population, ahead);
	slope = 1.0f - clampf(normal.y, 0.0f, 1.0f);
	if (slope < (genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL ? 0.42f : 0.30f)) {
		return direction;
	}
	side = rg_v3_normalize(rg_v3_cross(normal, direction));
	if (rg_v3_length_sq(side) < 1e-6f) {
		side = rg_v3(1.0f, 0.0f, 0.0f);
	}
	/* Turn along the contour; the sign comes from the creature, so half a pack
	 * goes each way and they do not pile up at the bottom of the same cliff. */
	{
		/* A stable per-individual turn direction: hashing the position made the
		 * choice flip every few centimetres, which cancelled the contour steer. */
		float sign = signed_from(genome->seed, 0u) >= 0.0f ? 1.0f : -1.0f;

		return rg_v3_normalize(rg_v3_add(rg_v3_scale(direction, 0.35f),
						 rg_v3_scale(side, sign)));
	}
}

/* ------------------------------------------------------------------- tick -- */

void alien_behaviour_tick(alien_batch *batch, uint32_t index)
{
	rg_alien_population *population = batch->population;
	alien_slot *slot = &population->slots[index];
	const rg_alien_genome *genome = &population->genomes[index];
	const rg_alien_species_def *def = population->species[genome->species];
	senses view;
	intent goal;
	rg_vec3 desired_velocity;
	rg_vec3 acceleration;
	float max_accel;
	float distance_to_target = 1e30f;
	bool can_fly = genome->locomotion == RG_ALIEN_LOCOMOTION_FLY;
	float terrain;

	if (!(slot->flags & ALIEN_FLAG_ALIVE)) {
		return;
	}

	slot->state_time += batch->dt;
	slot->target = NULL;
	slot->attack_timer = rg_max_f(0.0f, slot->attack_timer - batch->dt);
	slot->memory = rg_max_f(0.0f, slot->memory - batch->dt);
	slot->panic = rg_max_f(0.0f, slot->panic - batch->dt);
	slot->vocal_cooldown = rg_max_f(0.0f, slot->vocal_cooldown - batch->dt);
	slot->wander_timer -= batch->dt;

	sense(batch, slot, genome, &view);

	/* Panic spreads by watching your neighbours run, not by writing to them. */
	if (slot->panic <= 0.0f && slot->state != RG_ALIEN_STATE_FLEE &&
	    slot->state != RG_ALIEN_STATE_DEAD && slot->state != RG_ALIEN_STATE_STUNNED) {
		if (neighbour_panic(batch, slot, index)) {
			slot->panic = ALIEN_PANIC_SECONDS * 0.6f;
			slot->threat_position = slot->position;
		}
	}

	/* Remember what the threat last did, so a creature that lost sight still
	 * walks to where you were. */
	if (view.threat) {
		slot->target = view.threat;
		slot->target_id = view.threat->id;
		slot->target_position = view.threat->position;
		slot->threat_position = view.threat->position;
		slot->memory = ALIEN_MEMORY_SECONDS;
	} else if (view.prey) {
		slot->target = view.prey;
		slot->target_id = view.prey->id;
		slot->target_position = view.prey->position;
		slot->memory = ALIEN_MEMORY_SECONDS;
	}

	/* --- state machine --- */
	switch (slot->state) {
	case RG_ALIEN_STATE_SPAWN:
		if (slot->state_time >= ALIEN_SPAWN_SECONDS) {
			enter_state(batch, slot, genome, def,
				    unit_from(slot->seed, batch->tick) < def->migration_weight
					    ? RG_ALIEN_STATE_MIGRATE
					    : RG_ALIEN_STATE_PATROL);
		}
		break;
	case RG_ALIEN_STATE_PATROL: {
		bool hurt = slot->health < slot->max_health * def->flee_health;
		bool timid = genome->aggression < 0.35f;

		if ((hurt || slot->panic > 0.0f || (view.threat && timid)) &&
		    !can_fly) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_FLEE);
		} else if (hurt || slot->panic > 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_FLEE);
		} else if (view.threat || view.prey) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_HUNT);
		} else if (slot->state_time > 18.0f &&
			   unit_from(slot->seed, batch->tick / 64u) < def->migration_weight) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_MIGRATE);
		}
		break;
	}
	case RG_ALIEN_STATE_MIGRATE:
		if (slot->health < slot->max_health * def->flee_health || slot->panic > 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_FLEE);
		} else if (view.threat || view.prey) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_HUNT);
		} else if (slot->state_time > 26.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_PATROL);
		}
		break;
	case RG_ALIEN_STATE_HUNT:
		if (slot->health < slot->max_health * def->flee_health || slot->panic > 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_FLEE);
		} else if (!view.threat && !view.prey && slot->memory <= 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_PATROL);
		} else {
			rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
			to_target.y = 0.0f;
			distance_to_target = rg_v3_length(to_target);
			if (distance_to_target < def->approach_radius * 1.5f) {
				enter_state(batch, slot, genome, def, RG_ALIEN_STATE_APPROACH);
			}
		}
		break;
	case RG_ALIEN_STATE_APPROACH: {
		rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
		to_target.y = 0.0f;
		distance_to_target = rg_v3_length(to_target);
		if (slot->health < slot->max_health * def->flee_health || slot->panic > 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_FLEE);
		} else if (slot->memory <= 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_PATROL);
		} else if (genome->damage > 0.0f && distance_to_target < genome->reach + 0.6f &&
			   slot->attack_timer <= 0.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_ATTACK);
		} else if (distance_to_target > def->approach_radius * 3.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_HUNT);
		}
		break;
	}
	case RG_ALIEN_STATE_ATTACK: {
		rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
		to_target.y = 0.0f;
		distance_to_target = rg_v3_length(to_target);
		slot->phase_timer -= batch->dt;

		if ((slot->flags & ALIEN_FLAG_STRIKE_DONE) == 0 && slot->phase_timer <= 0.0f) {
			rg_vec3 direction = distance_to_target > 1e-3f
						    ? rg_v3_scale(to_target, 1.0f / distance_to_target)
						    : heading_from_yaw(slot->yaw);

			slot->flags |= ALIEN_FLAG_STRIKE_DONE;
			slot->phase_timer = def->recovery_seconds;
			slot->attack_timer = def->attack_cooldown;
			if (distance_to_target <= genome->reach + 1.0f && genome->damage > 0.0f &&
			    batch->attacks && batch->attack_valid) {
				rg_alien_attack *event = &batch->attacks[index];

				event->index = index;
				event->position = rg_v3_add(
					slot->position,
					rg_v3_scale(direction, distance_to_target * 0.9f));
				event->direction = direction;
				event->damage = genome->damage;
				event->target_id = slot->target_id;
				batch->attack_valid[index] = 1;
			}
			slot->anim.jaw_open = 1.0f;
			slot->anim.vocal = 1.0f;
		} else if (slot->phase_timer <= 0.0f) {
			enter_state(batch, slot, genome, def,
				    slot->memory > 0.0f ? RG_ALIEN_STATE_APPROACH
							: RG_ALIEN_STATE_PATROL);
		}
		break;
	}
	case RG_ALIEN_STATE_FLEE:
		/* Health never comes back, so flight ends on a bounded panic and a clear
		 * horizon; otherwise one wound is a life sentence of running. */
		if (slot->panic <= 0.0f && !view.threat && slot->state_time > 6.0f) {
			enter_state(batch, slot, genome, def, RG_ALIEN_STATE_PATROL);
		} else if (slot->panic <= 0.0f && view.threat && genome->aggression > 0.75f &&
			   slot->health > slot->max_health * 0.5f) {
			/* A cornered killer stops running. */
			if (slot->state_time > 3.0f) {
				enter_state(batch, slot, genome, def, RG_ALIEN_STATE_HUNT);
			}
		}
		break;
	case RG_ALIEN_STATE_STUNNED:
		slot->phase_timer -= batch->dt;
		if (slot->phase_timer <= 0.0f) {
			enter_state(batch, slot, genome, def,
				    slot->panic > 0.0f ? RG_ALIEN_STATE_FLEE : RG_ALIEN_STATE_HUNT);
		}
		break;
	case RG_ALIEN_STATE_DEAD:
		break;
	default:
		enter_state(batch, slot, genome, def, RG_ALIEN_STATE_PATROL);
		break;
	}

	/* --- intent --- */
	memset(&goal, 0, sizeof(goal));
	switch (slot->state) {
	case RG_ALIEN_STATE_SPAWN:
		break;
	case RG_ALIEN_STATE_PATROL: {
		rg_vec3 home = rg_v3(slot->home_x, slot->position.y, slot->home_z);
		rg_vec3 to_home = rg_v3_sub(home, slot->position);
		float radius = 14.0f + genome->scale * 8.0f;

		if (slot->wander_timer <= 0.0f) {
			slot->wander_yaw = wander_angle(slot, batch->tick);
			slot->wander_timer = rg_lerp_f(ALIEN_WANDER_MIN, ALIEN_WANDER_MAX,
						       unit_from(slot->seed, batch->tick + 3u));
		}
		goal.direction = heading_from_yaw(slot->wander_yaw);
		goal.speed = genome->speed * 0.22f;
		if (unit_from(slot->seed, batch->tick) < 0.0025f) {
			emit_vocal(batch, slot, index, RG_ALIEN_VOCAL_IDLE);
		}
		if (rg_v3_length_sq(to_home) > radius * radius) {
			goal.direction = rg_v3_normalize(to_home);
			goal.speed = genome->speed * 0.42f;
		}
		break;
	}
	case RG_ALIEN_STATE_MIGRATE: {
		uint32_t mates = 0;
		rg_vec3 centre = herd_centre(batch, slot, index, &mates);
		rg_vec3 drift = population->migration_target;

		goal.direction = rg_v3_normalize(rg_v3_add(
			drift, rg_v3_scale(rg_v3_sub(centre, slot->position), mates > 0 ? 0.25f : 0.0f)));
		goal.speed = genome->speed * 0.42f;
		if (slot->wander_timer <= 0.0f) {
			slot->wander_timer = 4.0f;
			slot->wander_yaw = wander_angle(slot, batch->tick);
		}
		break;
	}
	case RG_ALIEN_STATE_HUNT: {
		rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
		to_target.y = 0.0f;
		if (rg_v3_length_sq(to_target) > 1e-4f) {
			goal.direction = rg_v3_normalize(to_target);
		}
		goal.speed = genome->speed * 0.82f;
		goal.face_yaw = alien_slot_yaw_towards(slot->position, slot->target_position);
		goal.has_facing = true;
		break;
	}
	case RG_ALIEN_STATE_APPROACH: {
		rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
		float distance = rg_v3_length(to_target);
		/* Circle at the species' approach radius, but once the attack is off
		 * cooldown the creature commits and closes to striking distance. */
		bool committed = slot->attack_timer <= 0.05f;
		float wanted = committed ? genome->reach * 0.55f : def->approach_radius;
		rg_vec3 radial = distance > 1e-3f ? rg_v3_scale(to_target, 1.0f / distance)
						  : heading_from_yaw(slot->yaw);
		rg_vec3 tangent = rg_v3_cross(rg_v3(0.0f, 1.0f, 0.0f), radial);
		float sign = signed_from(slot->seed, batch->tick / 30u) >= 0.0f ? 1.0f : -1.0f;
		float closing = clampf((distance - wanted) * (committed ? 1.4f : 0.35f), -1.0f, 1.0f);
		float orbit_weight = committed ? 0.25f : 0.85f;

		goal.direction = rg_v3_normalize(rg_v3_add(rg_v3_scale(radial, closing),
							   rg_v3_scale(tangent, orbit_weight * sign)));
		goal.speed = genome->speed * (committed ? 0.85f : 0.32f + 0.25f * fabsf(closing));
		goal.face_yaw = alien_slot_yaw_towards(slot->position, slot->target_position);
		goal.has_facing = true;
		break;
	}
	case RG_ALIEN_STATE_ATTACK: {
		rg_vec3 to_target = rg_v3_sub(slot->target_position, slot->position);
		to_target.y = 0.0f;
		if (slot->phase_timer > 0.0f && (slot->flags & ALIEN_FLAG_STRIKE_DONE)) {
			/* Recovery: back off a step. */
			goal.direction = rg_v3_length_sq(to_target) > 1e-4f
						 ? rg_v3_scale(rg_v3_normalize(to_target), -0.5f)
						 : rg_v3(0.0f, 0.0f, 0.0f);
			goal.speed = genome->speed * 0.18f;
		} else {
			goal.direction = rg_v3_length_sq(to_target) > 1e-4f
						 ? rg_v3_normalize(to_target)
						 : heading_from_yaw(slot->yaw);
			goal.speed = genome->speed * (slot->phase_timer > 0.0f ? 0.55f : 1.0f);
		}
		goal.face_yaw = alien_slot_yaw_towards(slot->position, slot->target_position);
		goal.has_facing = true;
		break;
	}
	case RG_ALIEN_STATE_FLEE: {
		rg_vec3 away = rg_v3_sub(slot->position, slot->threat_position);
		away.y = 0.0f;
		if (rg_v3_length_sq(away) < 1e-4f) {
			away = rg_v3_scale(heading_from_yaw(slot->yaw), -1.0f);
		}
		goal.direction = rg_v3_normalize(away);
		goal.speed = genome->speed;
		break;
	}
	case RG_ALIEN_STATE_STUNNED:
		break;
	case RG_ALIEN_STATE_DEAD:
		break;
	default:
		break;
	}

	/* Always want a bit of elbow room. */
	{
		rg_vec3 push = separation(batch, slot, index, genome);
		if (rg_v3_length_sq(push) > 1e-6f) {
			goal.direction = rg_v3_normalize(rg_v3_add(goal.direction, rg_v3_scale(push, 1.6f)));
		}
	}
	if (slot->state != RG_ALIEN_STATE_SPAWN && slot->state != RG_ALIEN_STATE_DEAD &&
	    slot->state != RG_ALIEN_STATE_STUNNED) {
		goal.direction = avoid_steep(batch, goal.direction, slot->position, genome);
	}

	/* Keep them on the map. */
	{
		float extent = population->desc.world_extent > 1.0f ? population->desc.world_extent
								    : 400.0f;
		rg_vec3 inward = rg_v3(-slot->position.x, 0.0f, -slot->position.z);
		float distance = rg_v3_length(rg_v3(slot->position.x, 0.0f, slot->position.z));

		if (distance > extent * 0.92f) {
			goal.direction = rg_v3_normalize(rg_v3_add(goal.direction, rg_v3_scale(inward, 1.5f)));
		}
	}

	desired_velocity = rg_v3_scale(goal.direction, goal.speed);
	if (can_fly) {
		float ground = ground_at(population, slot->position);
		float altitude = ground + genome->hip_height * 2.2f + 2.6f;
		float target_y = altitude;

		if (slot->state == RG_ALIEN_STATE_ATTACK ||
		    slot->state == RG_ALIEN_STATE_APPROACH) {
			target_y = ground + genome->hip_height * 1.4f + 1.2f;
		} else if (slot->state == RG_ALIEN_STATE_FLEE) {
			target_y = ground + genome->hip_height * 3.0f + 5.0f;
		}
		slot->vertical_speed = rg_move_toward(
			slot->vertical_speed, clampf((target_y - slot->position.y) * 1.6f, -6.0f, 6.0f),
			14.0f * batch->dt);
		desired_velocity.y = slot->vertical_speed;
	}

	max_accel = can_fly ? 26.0f : (genome->mass > 500.0f ? 7.0f : 20.0f);
	acceleration = rg_v3_sub(desired_velocity, slot->velocity);
	{
		float accel_length = rg_v3_length(acceleration);
		float limit = max_accel * batch->dt;

		if (accel_length > limit) {
			acceleration = rg_v3_scale(acceleration, limit / accel_length);
		}
	}
	slot->velocity = rg_v3_add(slot->velocity, acceleration);

	{
		rg_vec3 planar = rg_v3(slot->velocity.x, 0.0f, slot->velocity.z);
		float planar_speed = rg_v3_length(planar);
		float speed_cap = genome->speed;

		if (planar_speed > speed_cap) {
			planar = rg_v3_scale(planar, speed_cap / planar_speed);
			slot->velocity.x = planar.x;
			slot->velocity.z = planar.z;
		}
	}

	slot->position = rg_v3_add(slot->position, rg_v3_scale(slot->velocity, batch->dt));
	terrain = ground_at(population, slot->position);

	if (can_fly) {
		float minimum = terrain + genome->hip_height * 0.9f;
		if (slot->position.y < minimum) {
			slot->position.y = minimum;
			slot->vertical_speed = rg_max_f(slot->vertical_speed, 0.0f);
		}
	} else {
		/* Walkers ride the surface; a big drop is slowed into a stumble, not a
		 * teleport, so a creature crossing a ridge does not snap. */
		float delta = terrain - slot->position.y;
		slot->position.y += clampf(delta, -1.2f, 1.2f) * clampf(batch->dt * 18.0f, 0.0f, 1.0f);
		if (fabsf(delta) < 0.02f) {
			slot->position.y = terrain;
		}
	}

	/* Facing: turn at a limited rate, and turn the whole body when there is
	 * something to face. */
	{
		float desired_yaw = slot->yaw;
		float previous_yaw = slot->yaw;
		float turn_limit;

		if (goal.has_facing) {
			desired_yaw = goal.face_yaw;
		} else if (rg_v3_length_sq(rg_v3(slot->velocity.x, 0.0f, slot->velocity.z)) > 0.04f) {
			desired_yaw = atan2f(slot->velocity.x, -slot->velocity.z);
		}
		turn_limit = (can_fly ? 3.4f : 4.6f) * batch->dt;
		slot->yaw = wrap_angle(slot->yaw + clampf(wrap_angle(desired_yaw - slot->yaw),
							  -turn_limit, turn_limit));
		slot->turn_rate = wrap_angle(slot->yaw - previous_yaw) / batch->dt;
	}

	/* Animation: gait from the distance actually covered, head towards the thing
	 * the creature cares about. */
	{
		rg_vec3 planar = rg_v3(slot->velocity.x, 0.0f, slot->velocity.z);
		float planar_speed = rg_v3_length(planar);
		rg_alien_anim_tick(genome, &slot->anim, batch->dt, planar_speed, slot->turn_rate);
		if (slot->target && slot->state != RG_ALIEN_STATE_DEAD) {
			rg_alien_anim_look(genome, &slot->anim, slot->target->position);
		} else {
			slot->anim.look_active = false;
		}
		slot->anim.jaw_open = rg_max_f(slot->anim.jaw_open,
					       slot->state == RG_ALIEN_STATE_ATTACK ? 0.5f : 0.0f);
	}

}

void alien_behaviour_batch(void *data, uint32_t begin, uint32_t end)
{
	alien_batch *batch = data;
	uint32_t limit = batch->population->capacity;

	if (end > limit) {
		end = limit;
	}
	for (uint32_t index = begin; index < end; index++) {
		alien_behaviour_tick(batch, index);
	}
}
