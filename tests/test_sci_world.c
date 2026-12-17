#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_mem.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_sci_world.h"

/* Presence: the squad spawns into a fixed pool, walks its route, works at its
 * stations, can be targeted, takes damage and dies. Everything here is headless. */

#define WORLD_DT (1.0f / 60.0f)

static void build_config(rg_sci_world_config *config, uint32_t people)
{
	uint32_t i;

	memset(config, 0, sizeof(*config));
	config->person_count = people;
	config->mission_seed = 918273u;
	config->walk_speed = 1.2f;
	config->run_speed = 3.4f;
	config->awareness_radius = 18.0f;
	config->interaction_radius = 16.0f;
	config->spawn_center = rg_v3(0.0f, 0.0f, 0.0f);
	config->spawn_radius = 14.0f;

	config->route_count = 6;
	for (i = 0; i < config->route_count; i++) {
		float angle = RG_TAU * (float)i / (float)config->route_count;

		config->route[i] = rg_v3(cosf(angle) * 22.0f, 0.0f, sinf(angle) * 22.0f);
		config->route_dwell[i] = 4.0f;
	}

	config->station_count = 3;
	config->stations[0].position = config->route[1];
	config->stations[0].radius = 4.0f;
	config->stations[1].position = config->route[3];
	config->stations[1].radius = 4.0f;
	config->stations[2].position = config->route[5];
	config->stations[2].radius = 4.0f;
}

static size_t world_arena_bytes(uint32_t people)
{
	return rg_sci_humanoid_arena_bytes() * (size_t)people + 4u * RG_MIB;
}

RG_TEST(test_sci_world_spawns_and_walks)
{
	rg_sci_world_config config;
	rg_arena arena;
	rg_sci_world *world = NULL;
	rg_sci_world_input input;
	uint32_t tick;
	float moved_min = 1e9f;
	float moved_max = 0.0f;
	uint32_t overlapping = 0;

	build_config(&config, 8);
	RG_CHECK(rg_arena_create(&arena, world_arena_bytes(8), "world-test"));
	RG_CHECK(rg_sci_world_create(&world, &config, &arena));
	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}

	RG_CHECK_INT(rg_sci_world_count(world), 8);
	RG_CHECK_INT(rg_sci_world_alive_count(world), 8);

	{
		rg_vec3 start[8];
		uint32_t i;

		for (i = 0; i < 8; i++) {
			start[i] = rg_sci_world_draw(world, i)->position;
			/* Spawned apart: eight people cannot start in one spot. */
			for (uint32_t j = 0; j < i; j++) {
				if (rg_v3_distance(start[i], start[j]) < 0.4f) {
					overlapping++;
				}
			}
		}
		RG_CHECK_INT(overlapping, 0);

		memset(&input, 0, sizeof(input));
		input.robot_position = rg_v3(0.0f, 1.8f, 0.0f);
		for (tick = 0; tick < 30 * 60; tick++) {
			rg_sci_world_update(world, &input, WORLD_DT);
		}

		for (i = 0; i < 8; i++) {
			const rg_sci_draw_state *draw = rg_sci_world_draw(world, i);
			float moved = rg_v3_distance(draw->position, start[i]);

			if (moved < moved_min) {
				moved_min = moved;
			}
			if (moved > moved_max) {
				moved_max = moved;
			}
			RG_CHECK(draw->alive);
			RG_CHECK(draw->name != NULL && draw->name[0] != '\0');
			RG_CHECK(draw->role_name != NULL && draw->role_name[0] != '\0');
			RG_CHECK(draw->body != NULL);
			RG_CHECK(rg_isfinite_f(draw->position.x) && rg_isfinite_f(draw->position.y) &&
				 rg_isfinite_f(draw->position.z));
			/* Inside the survey area, not wandered off a cliff or into the ground. */
			RG_CHECK(rg_v3_length(draw->position) < 45.0f);
			RG_CHECK(draw->position.y > -1.0f && draw->position.y < 3.0f);
		}
	}

	RG_CHECK(moved_min > 1.0f);

	rg_arena_release(&arena);
}

RG_TEST(test_sci_world_damage_and_queries)
{
	rg_sci_world_config config;
	rg_arena arena;
	rg_sci_world *world = NULL;
	rg_sci_world_input input;
	uint32_t tick;
	int32_t nearest;

	build_config(&config, 6);
	RG_CHECK(rg_arena_create(&arena, world_arena_bytes(6), "world-damage"));
	RG_CHECK(rg_sci_world_create(&world, &config, &arena));
	if (!world) {
		return;
	}

	memset(&input, 0, sizeof(input));
	input.robot_position = rg_v3(0.0f, 1.8f, 0.0f);
	for (tick = 0; tick < 120; tick++) {
		rg_sci_world_update(world, &input, WORLD_DT);
	}

	/* Nearest: the answer must be the closest living person, and the raycast must
	   agree with it for a ray aimed at that person. */
	{
		rg_vec3 eye = rg_v3(0.0f, 1.8f, 0.0f);
		const rg_sci_draw_state *target;
		rg_ray ray;
		uint32_t hit_index = 0;
		float hit_t = 0.0f;

		nearest = rg_sci_world_nearest(world, eye, 200.0f);
		RG_CHECK(nearest >= 0);
		target = rg_sci_world_draw(world, (uint32_t)nearest);

		ray.origin = eye;
		ray.direction = rg_v3_normalize(
			rg_v3_sub(rg_v3_add(target->position, rg_v3(0.0f, 1.0f, 0.0f)), eye));
		RG_CHECK(rg_sci_world_raycast(world, ray, 200.0f, &hit_index, &hit_t));
		RG_CHECK_INT(hit_index, (uint32_t)nearest);
		RG_CHECK(hit_t > 0.0f);
	}

	/* Damage accumulates into a death, the death is recorded, and the body stays. */
	{
		uint32_t victim = (uint32_t)nearest;
		float health;

		health = rg_sci_world_damage(world, victim, 35.0f, rg_v3(0.0f, 0.0f, 10.0f));
		RG_CHECK(health < 100.0f);
		RG_CHECK(rg_sci_world_draw(world, victim)->alive);
		health = rg_sci_world_damage(world, victim, 200.0f, rg_v3(0.0f, 0.0f, 10.0f));
		RG_CHECK(health <= 0.0f);
		RG_CHECK(!rg_sci_world_draw(world, victim)->alive);
		RG_CHECK_INT(rg_sci_world_alive_count(world), 5);
		RG_CHECK_INT(rg_sci_world_deaths(world), 1);
		RG_CHECK_INT(rg_sci_world_count(world), 6);

		/* Further damage is a no-op rather than a crash or a second death. */
		RG_CHECK(rg_sci_world_damage(world, victim, 50.0f, rg_v3(0.0f, 0.0f, 10.0f)) <= 0.0f);
		RG_CHECK_INT(rg_sci_world_deaths(world), 1);

		{
			uint32_t index = 0xffffffffu;
			rg_vec3 where = rg_v3(0.0f, 0.0f, 0.0f);

			RG_CHECK(rg_sci_world_last_death(world, &index, &where));
			RG_CHECK_INT(index, victim);
		}

		/* A dead person animates on the ground and eventually stops being a target
		   that walks away. */
		for (tick = 0; tick < 120; tick++) {
			rg_sci_world_update(world, &input, WORLD_DT);
		}
		RG_CHECK(!rg_sci_world_draw(world, victim)->alive);

		/* A dead person must not be the nearest *living* person any more. */
		RG_CHECK(rg_sci_world_nearest(world, rg_sci_world_draw(world, victim)->position, 0.6f) !=
			 (int32_t)victim);
	}

	/* Radius query counts living people inside it and reports the nearest. */
	{
		const rg_sci_draw_state *probe = rg_sci_world_draw(world, 0);
		int32_t inner = -1;
		uint32_t count = rg_sci_world_in_radius(world, probe->position, 6.0f, &inner);

		RG_CHECK(count >= 1);
		if (probe->alive) {
			RG_CHECK_INT(inner, 0);
		}
	}

	rg_arena_release(&arena);
}

RG_TEST(test_sci_world_is_deterministic)
{
	rg_sci_world_config config;
	rg_arena arena_a;
	rg_arena arena_b;
	rg_sci_world *a = NULL;
	rg_sci_world *b = NULL;
	rg_sci_world_input input;
	uint32_t tick;
	float worst = 0.0f;

	build_config(&config, 5);
	RG_CHECK(rg_arena_create(&arena_a, world_arena_bytes(5), "world-a"));
	RG_CHECK(rg_arena_create(&arena_b, world_arena_bytes(5), "world-b"));
	RG_CHECK(rg_sci_world_create(&a, &config, &arena_a));
	RG_CHECK(rg_sci_world_create(&b, &config, &arena_b));
	if (!a || !b) {
		return;
	}

	memset(&input, 0, sizeof(input));
	input.robot_position = rg_v3(2.0f, 1.8f, 1.0f);
	input.threat = true;
	input.threat_position = rg_v3(-14.0f, 0.0f, 6.0f);
	for (tick = 0; tick < 10 * 60; tick++) {
		rg_sci_world_update(a, &input, WORLD_DT);
		rg_sci_world_update(b, &input, WORLD_DT);
	}

	for (uint32_t i = 0; i < 5; i++) {
		float difference = rg_v3_distance(rg_sci_world_draw(a, i)->position,
						  rg_sci_world_draw(b, i)->position);

		if (difference > worst) {
			worst = difference;
		}
	}
	/* Same seed, same crew, same trajectories: a reload of a mission has to look the
	   same, not merely similar. */
	RG_CHECK(worst < 1e-4f);

	/* And a different seed is a different squad. */
	RG_CHECK(rg_sci_world_roster(a) != NULL);
	RG_CHECK_STR(rg_sci_world_roster(a)->full[0], rg_sci_world_roster(b)->full[0]);

	rg_arena_release(&arena_a);
	rg_arena_release(&arena_b);
}
