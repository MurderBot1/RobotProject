#include <math.h>
#include <string.h>

#include "harness.h"
#include "rg_alien.h"

static float test_height(void *user, float x, float z)
{
	(void)user;
	return 0.35f * sinf(x * 0.08f) + 0.22f * cosf(z * 0.06f);
}

static rg_vec3 test_normal(void *user, float x, float z)
{
	float dx = 0.35f * 0.08f * cosf(x * 0.08f);
	float dz = -0.22f * 0.06f * sinf(z * 0.06f);

	(void)user;
	return rg_v3_normalize(rg_v3(-dx, 1.0f, -dz));
}

static rg_alien_population_desc test_desc(void)
{
	rg_alien_population_desc desc = rg_alien_population_default_desc();

	desc.capacity = 96u;
	desc.target = 0u;
	desc.max_spawns_per_tick = 0u;
	desc.pose_budget = 8u;
	desc.seed = 424242u;
	desc.world_extent = 220.0f;
	desc.ground.height = test_height;
	desc.ground.normal = test_normal;
	return desc;
}

static rg_alien_population *make_population(rg_arena *arena)
{
	rg_alien_population_desc desc = test_desc();

	return rg_alien_population_create(arena, &desc);
}

static void tick_n(rg_alien_population *population, const rg_alien_stimulus *stimuli,
		   uint32_t count, uint32_t ticks)
{
	for (uint32_t i = 0; i < ticks; i++) {
		rg_alien_population_tick(population, stimuli, count, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
	}
}

static void tick_until_state(rg_alien_population *population, uint32_t index,
			     const rg_alien_stimulus *stimuli, uint32_t count,
			     rg_alien_state wanted, uint32_t max_ticks, bool *reached)
{
	*reached = false;
	for (uint32_t i = 0; i < max_ticks; i++) {
		rg_alien_population_tick(population, stimuli, count, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		if (rg_alien_population_state_at(population, index) == wanted) {
			*reached = true;
			return;
		}
	}
}

RG_TEST(test_alien_patrols_when_alone)
{
	rg_arena arena;
	rg_alien_population *population;
	uint32_t index;
	rg_vec3 start;
	rg_vec3 end;
	bool saw_patrol = false;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien behaviour"));
	population = make_population(&arena);
	RG_CHECK(population != NULL);
	index = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_STALKER,
					  rg_v3(4.0f, 0.0f, 4.0f));
	RG_CHECK(index != RG_ALIEN_NO_INDEX);
	start = rg_alien_population_position_at(population, index);

	for (uint32_t i = 0; i < 600; i++) {
		rg_alien_population_tick(population, NULL, 0, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		if (rg_alien_population_state_at(population, index) == RG_ALIEN_STATE_PATROL) {
			saw_patrol = true;
		}
	}
	end = rg_alien_population_position_at(population, index);
	RG_CHECK(saw_patrol);
	RG_CHECK(rg_alien_population_alive_at(population, index));
	/* It wandered, but did not run off across the planet. */
	RG_CHECK(rg_v3_distance(start, end) > 0.2f);
	RG_CHECK(rg_v3_distance(start, end) < 80.0f);
	RG_CHECK(rg_alien_population_state_at(population, index) != RG_ALIEN_STATE_DEAD);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_hunts_approaches_and_strikes)
{
	rg_arena arena;
	rg_alien_population *population;
	rg_alien_stimulus robot;
	uint32_t index;
	bool hunted = false;
	bool approached = false;
	bool attacked = false;
	uint32_t strikes = 0;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien hunt"));
	population = make_population(&arena);
	index = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_STALKER,
					  rg_v3(0.0f, 0.0f, 0.0f));
	memset(&robot, 0, sizeof(robot));
	robot.position = rg_v3(0.0f, 0.0f, 4.0f);
	robot.radius = 0.5f;
	robot.hostility = 1.0f;
	robot.id = 7u;

	for (uint32_t i = 0; i < 1800; i++) {
		rg_alien_population_tick(population, &robot, 1, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		switch (rg_alien_population_state_at(population, index)) {
		case RG_ALIEN_STATE_HUNT:
			hunted = true;
			break;
		case RG_ALIEN_STATE_APPROACH:
			approached = true;
			break;
		case RG_ALIEN_STATE_ATTACK:
			attacked = true;
			break;
		default:
			break;
		}
		if (rg_alien_population_stats(population)->attacks > 0) {
			const rg_alien_attack *events = NULL;
			uint32_t count = rg_alien_population_attacks(population, &events);

			if (count > 0) {
				RG_CHECK(events[0].index == index);
				RG_CHECK(events[0].damage > 0.0f);
				RG_CHECK(events[0].target_id == 7u);
				RG_CHECK(fabsf(rg_v3_length(events[0].direction) - 1.0f) < 0.01f);
				strikes += count;
			}
		}
	}
	RG_CHECK(hunted);
	RG_CHECK(approached);
	RG_CHECK(attacked);
	RG_CHECK(strikes > 0u);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_flees_when_hurt)
{
	rg_arena arena;
	rg_alien_population *population;
	rg_alien_stimulus robot;
	uint32_t index;
	bool fled = false;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien flee"));
	population = make_population(&arena);
	index = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_STALKER,
					  rg_v3(0.0f, 0.0f, 0.0f));
	memset(&robot, 0, sizeof(robot));
	robot.position = rg_v3(0.0f, 0.0f, 6.0f);
	robot.radius = 0.5f;
	robot.hostility = 1.0f;
	robot.id = 3u;
	tick_n(population, &robot, 1, 30);

	{
		float health = rg_alien_population_health_at(population, index);

		rg_alien_population_damage(population, index, health * 0.9f,
					   rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 1.0f));
	}
	tick_until_state(population, index, &robot, 1, RG_ALIEN_STATE_FLEE, 60, &fled);
	RG_CHECK(fled);
	RG_CHECK(rg_alien_population_alive_at(population, index));
	rg_arena_release(&arena);
}

RG_TEST(test_alien_panic_spreads_to_the_herd)
{
	rg_arena arena;
	rg_alien_population *population;
	uint32_t first;
	uint32_t second;
	uint32_t calm;
	bool second_fled = false;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien panic"));
	population = make_population(&arena);
	first = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_GRAZER,
					  rg_v3(0.0f, 0.0f, 0.0f));
	second = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_GRAZER,
					   rg_v3(5.0f, 0.0f, 0.0f));
	calm = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_GRAZER,
					 rg_v3(90.0f, 0.0f, 90.0f));
	RG_CHECK(first != RG_ALIEN_NO_INDEX);
	RG_CHECK(second != RG_ALIEN_NO_INDEX);
	RG_CHECK(calm != RG_ALIEN_NO_INDEX);

	tick_n(population, NULL, 0, 90);
	rg_alien_population_damage(population, first, 10.0f, rg_v3(0.0f, 0.0f, 0.0f),
				   rg_v3(0.0f, 0.0f, 1.0f));
	{
		bool fled_first = false;

		tick_until_state(population, first, NULL, 0, RG_ALIEN_STATE_FLEE, 120,
				 &fled_first);
		RG_CHECK(fled_first);
	}

	second_fled = false;
	for (uint32_t i = 0; i < 60 && !second_fled; i++) {
		tick_n(population, NULL, 0, 1);
		if (rg_alien_population_state_at(population, second) == RG_ALIEN_STATE_FLEE) {
			second_fled = true;
		}
	}
	RG_CHECK(second_fled);
	/* The distant one is not telepathic. */
	RG_CHECK(rg_alien_population_state_at(population, calm) != RG_ALIEN_STATE_FLEE);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_grazers_migrate)
{
	rg_arena arena;
	rg_alien_population *population;
	rg_vec3 start;
	bool migrated = false;
	uint32_t index;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien migrate"));
	population = make_population(&arena);
	index = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_GRAZER,
					  rg_v3(0.0f, 0.0f, 0.0f));
	start = rg_alien_population_position_at(population, index);

	for (uint32_t i = 0; i < 2400; i++) {
		rg_alien_population_tick(population, NULL, 0, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		if (rg_alien_population_state_at(population, index) == RG_ALIEN_STATE_MIGRATE) {
			migrated = true;
		}
	}
	RG_CHECK(migrated);
	RG_CHECK(rg_v3_distance(start, rg_alien_population_position_at(population, index)) > 5.0f);
	rg_arena_release(&arena);
}

/* Two runs, one inline and one on the worker pool, must agree exactly. */
RG_TEST(test_alien_tick_is_deterministic_across_workers)
{
	rg_arena arena_a;
	rg_arena arena_b;
	rg_alien_population *inline_population;
	rg_alien_population *parallel_population;
	rg_job_system *jobs;
	rg_alien_population_desc desc;
	rg_alien_stimulus stimuli[4];
	uint32_t mismatches = 0;
	uint32_t alive = 0;

	RG_CHECK(rg_arena_create(&arena_a, 64u * RG_MIB, "alien deterministic a"));
	RG_CHECK(rg_arena_create(&arena_b, 64u * RG_MIB, "alien deterministic b"));
	jobs = rg_job_system_create(4);
	RG_CHECK(jobs != NULL);

	desc = test_desc();
	/* Must exceed ALIEN_BATCH (128) or the parallel run is a single chunk and the
	 * test cannot see a cross-batch race. */
	desc.capacity = 640u;
	desc.jobs = NULL;
	inline_population = rg_alien_population_create(&arena_a, &desc);
	desc.jobs = jobs;
	parallel_population = rg_alien_population_create(&arena_b, &desc);

	for (uint32_t i = 0; i < 200; i++) {
		uint32_t species = i % RG_ALIEN_SPECIES_COUNT;
		rg_vec3 point = rg_v3((float)(i % 20) * 1.4f - 14.0f, 0.0f,
				      (float)(i / 20) * 1.6f - 8.0f);

		RG_CHECK(rg_alien_population_spawn(inline_population, (uint8_t)species, point) !=
			 RG_ALIEN_NO_INDEX);
		RG_CHECK(rg_alien_population_spawn(parallel_population, (uint8_t)species, point) !=
			 RG_ALIEN_NO_INDEX);
	}
	memset(stimuli, 0, sizeof(stimuli));
	for (uint32_t i = 0; i < 4; i++) {
		stimuli[i].position = rg_v3((float)i * 1.5f - 2.0f, 0.0f, 1.0f);
		stimuli[i].radius = 0.6f;
		stimuli[i].hostility = i == 1 ? -1.0f : 1.0f;
		stimuli[i].id = 100u + i;
	}

	for (uint32_t tick = 0; tick < 420; tick++) {
		rg_alien_population_tick(inline_population, stimuli, 4, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		rg_alien_population_tick(parallel_population, stimuli, 4, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
	}

	for (uint32_t i = 0; i < desc.capacity; i++) {
		rg_vec3 a = rg_alien_population_position_at(inline_population, i);
		rg_vec3 b = rg_alien_population_position_at(parallel_population, i);

		if (rg_alien_population_alive_at(inline_population, i)) {
			alive++;
		}
		if (memcmp(&a, &b, sizeof(a)) != 0 ||
		    rg_alien_population_state_at(inline_population, i) !=
			    rg_alien_population_state_at(parallel_population, i)) {
			mismatches++;
		}
	}
	RG_CHECK_INT(mismatches, 0);
	RG_CHECK(alive >= 150u);
	RG_CHECK_INT(rg_alien_population_stats(inline_population)->ticks, 420);

	rg_job_system_destroy(jobs);
	rg_arena_release(&arena_a);
	rg_arena_release(&arena_b);
}

RG_TEST(test_alien_tick_does_not_allocate)
{
	rg_arena arena;
	rg_alien_population *population;
	rg_alien_stimulus stimuli[2];
	size_t before;
	size_t after;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien allocation"));
	population = make_population(&arena);
	for (uint32_t i = 0; i < 40; i++) {
		rg_alien_population_spawn(population, (uint8_t)(i % RG_ALIEN_SPECIES_COUNT),
					  rg_v3((float)(i % 8), 0.0f, (float)(i / 8)));
	}
	memset(stimuli, 0, sizeof(stimuli));
	stimuli[0].hostility = 1.0f;
	stimuli[0].position = rg_v3(3.0f, 0.0f, 3.0f);
	stimuli[0].id = 1u;

	before = rg_heap_bytes_live();
	for (uint32_t i = 0; i < 400; i++) {
		rg_alien_population_tick(population, stimuli, 1, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		if ((i % 3u) == 0) {
			rg_alien_population_pose(population, rg_v3(0.0f, 0.0f, 0.0f), NULL);
		}
		if ((i % 7u) == 0) {
			rg_alien_population_clear_footsteps(population);
		}
	}
	after = rg_heap_bytes_live();
	RG_CHECK_INT(after, before);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_corpses_retire)
{
	rg_arena arena;
	rg_alien_population *population;
	uint32_t index;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien corpses"));
	population = make_population(&arena);
	index = rg_alien_population_spawn(population, RG_ALIEN_SPECIES_SWARMER,
					  rg_v3(0.0f, 0.0f, 0.0f));
	RG_CHECK_INT(rg_alien_population_alive(population), 1);

	rg_alien_population_damage(population, index, 100000.0f, rg_v3(0.0f, 0.0f, 0.0f),
				   rg_v3(0.0f, 0.0f, 1.0f));
	RG_CHECK_INT(rg_alien_population_alive(population), 0);
	RG_CHECK(rg_alien_population_state_at(population, index) == RG_ALIEN_STATE_DEAD);
	RG_CHECK_INT(rg_alien_population_stats(population)->died, 1);

	tick_n(population, NULL, 0, 60);
	/* Still there while the death animation plays. */
	RG_CHECK(rg_alien_population_result(population, index, &(rg_alien_result){ 0 }));
	tick_n(population, NULL, 0, 620);
	RG_CHECK(!rg_alien_population_result(population, index, &(rg_alien_result){ 0 }));
	RG_CHECK_INT(rg_alien_population_count(population), 0);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_population_respects_capacity)
{
	rg_arena arena;
	rg_alien_population_desc desc = test_desc();
	rg_alien_population *population;

	desc.capacity = 8u;
	desc.pose_budget = 4u;
	RG_CHECK(rg_arena_create(&arena, 16u * RG_MIB, "alien capacity"));
	population = rg_alien_population_create(&arena, &desc);
	for (uint32_t i = 0; i < desc.capacity; i++) {
		RG_CHECK(rg_alien_population_spawn(population, RG_ALIEN_SPECIES_SWARMER,
						   rg_v3((float)i, 0.0f, 0.0f)) !=
			 RG_ALIEN_NO_INDEX);
	}
	RG_CHECK(rg_alien_population_spawn(population, RG_ALIEN_SPECIES_SWARMER,
					   rg_v3(0.0f, 0.0f, 0.0f)) == RG_ALIEN_NO_INDEX);
	RG_CHECK_INT(rg_alien_population_alive(population), 8);
	rg_alien_population_despawn(population, 3u);
	RG_CHECK_INT(rg_alien_population_alive(population), 7);
	RG_CHECK(rg_alien_population_spawn(population, RG_ALIEN_SPECIES_SWARMER,
					   rg_v3(1.0f, 0.0f, 1.0f)) != RG_ALIEN_NO_INDEX);
	rg_arena_release(&arena);
}
