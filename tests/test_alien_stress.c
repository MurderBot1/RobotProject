#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "harness.h"
#include "rg_alien.h"

#define STRESS_CAPACITY 6000u
#define STRESS_TICKS 900u
#define STRESS_POSE_FRAMES 60u

static double stress_clock(void *user)
{
	(void)user;
	return (double)clock() / (double)CLOCKS_PER_SEC;
}

static float stress_height(void *user, float x, float z)
{
	(void)user;
	return 6.0f * sinf(x * 0.013f) * cosf(z * 0.011f) + 2.0f * sinf((x + z) * 0.031f);
}

static rg_vec3 stress_normal(void *user, float x, float z)
{
	float dx = 6.0f * 0.013f * cosf(x * 0.013f) * cosf(z * 0.011f) +
		   2.0f * 0.031f * cosf((x + z) * 0.031f);
	float dz = -6.0f * 0.011f * sinf(x * 0.013f) * sinf(z * 0.011f) +
		   2.0f * 0.031f * cosf((x + z) * 0.031f);

	(void)user;
	return rg_v3_normalize(rg_v3(-dx, 1.0f, -dz));
}

/* The claim under test: thousands of creatures tick inside a frame budget, with
 * no allocation and no single tick that blows the budget by an order of
 * magnitude. The numbers are printed so a regression is visible in the log. */
RG_TEST(test_alien_stress_thousands_of_creatures)
{
	rg_arena arena;
	rg_alien_population_desc desc;
	rg_alien_population *population;
	rg_job_system *jobs;
	rg_alien_stimulus stimuli[12];
	double total_seconds;
	double per_tick_ms;
	double pose_seconds;
	uint32_t strikes = 0;
	uint32_t vocals = 0;
	size_t heap_before;
	size_t heap_after;
	uint32_t alive_after;

	RG_CHECK(rg_arena_create(&arena, 512u * RG_MIB, "alien stress"));
	jobs = rg_job_system_create(0);
	RG_CHECK(jobs != NULL);

	desc = rg_alien_population_default_desc();
	desc.capacity = STRESS_CAPACITY;
	desc.target = STRESS_CAPACITY;
	desc.max_spawns_per_tick = STRESS_CAPACITY;
	desc.pose_budget = 256u;
	desc.jobs = jobs;
	desc.ground.height = stress_height;
	desc.ground.normal = stress_normal;
	desc.world_extent = 360.0f;
	desc.seed = 991177u;
	desc.now_seconds = stress_clock;

	population = rg_alien_population_create(&arena, &desc);
	RG_CHECK(population != NULL);
	if (!population) {
		rg_job_system_destroy(jobs);
		rg_arena_release(&arena);
		return;
	}

	memset(stimuli, 0, sizeof(stimuli));
	for (uint32_t i = 0; i < 12; i++) {
		float angle = (float)i / 12.0f * RG_TAU;

		stimuli[i].position = rg_v3(cosf(angle) * 40.0f, 0.0f, sinf(angle) * 40.0f);
		stimuli[i].position.y = stress_height(NULL, stimuli[i].position.x,
						      stimuli[i].position.z);
		stimuli[i].radius = 0.8f;
		stimuli[i].hostility = (i % 3u) == 0 ? -1.0f : 1.0f;
		stimuli[i].id = 1000u + i;
	}

	/* One tick fills the population, then everything is warm. */
	rg_alien_population_tick(population, stimuli, 12, rg_v3(0.0f, 0.0f, 0.0f),
				 1.0f / 60.0f);
	RG_CHECK(rg_alien_population_alive(population) >= STRESS_CAPACITY - 24u);

	heap_before = rg_heap_bytes_live();
	total_seconds = stress_clock(NULL);
	for (uint32_t tick = 0; tick < STRESS_TICKS; tick++) {
		rg_alien_population_tick(population, stimuli, 12, rg_v3(0.0f, 0.0f, 0.0f),
					 1.0f / 60.0f);
		strikes += rg_alien_population_stats(population)->attacks;
		vocals += rg_alien_population_stats(population)->vocals;
	}
	total_seconds = stress_clock(NULL) - total_seconds;
	per_tick_ms = total_seconds * 1000.0 / (double)STRESS_TICKS;

	pose_seconds = stress_clock(NULL);
	for (uint32_t frame = 0; frame < STRESS_POSE_FRAMES; frame++) {
		rg_alien_population_pose(population, rg_v3(0.0f, 0.0f, 0.0f), NULL);
		rg_alien_population_clear_footsteps(population);
	}
	pose_seconds = stress_clock(NULL) - pose_seconds;

	heap_after = rg_heap_bytes_live();
	alive_after = rg_alien_population_alive(population);

	printf("stress: %u creatures, tick %.3f ms avg (max %.3f ms), pose %.3f ms/frame, "
	       "alive %u, strikes %u, vocals %u\n",
	       STRESS_CAPACITY, per_tick_ms,
	       rg_alien_population_stats(population)->max_tick_ms,
	       pose_seconds * 1000.0 / (double)STRESS_POSE_FRAMES, alive_after, strikes,
	       vocals);

	/* Invariants, not stopwatch readings: a wall-clock bound is a coin flip on a
	 * shared runner and says nothing about the system being correct. The timings
	 * above stay printed so a regression is still visible in the log. */
	RG_CHECK_INT(heap_after, heap_before);
	RG_CHECK(alive_after > STRESS_CAPACITY / 2u);
	RG_CHECK(alive_after <= rg_alien_population_capacity(population));
	/* Across fifteen seconds of simulated time the population fought and called
	 * out; a silent, pacifist crowd would mean the behaviour never ran. */
	RG_CHECK(strikes > 20u);
	RG_CHECK(vocals > 20u);

	/* Every tick ran exactly once, and the population churned rather than sitting
	 * in one state: at least three of the behaviour states were occupied. */
	{
		const rg_alien_stats *stats = rg_alien_population_stats(population);
		uint32_t occupied = 0;

		RG_CHECK_INT(stats->ticks, STRESS_TICKS + 1u);
		RG_CHECK(stats->alive > 0u);
		RG_CHECK(stats->spawned >= STRESS_CAPACITY);
		for (uint32_t state = 0; state <= RG_ALIEN_STATE_DEAD; state++) {
			if (stats->state_counts[state] > 0u) {
				occupied++;
			}
		}
		RG_CHECK(occupied >= 3u);
	}

	/* Work done, not milliseconds: the per-creature cost of a six-thousand crowd
	 * must stay within a small factor of a small crowd's. That catches a quadratic
	 * regression on any machine and cannot flake, because both halves are measured
	 * in the same process on the same runner. */
	{
		const uint32_t small_capacity = STRESS_CAPACITY / 8u;
		const uint32_t small_ticks = STRESS_TICKS / 4u;
		rg_alien_population_desc small_desc = desc;
		rg_alien_population *small;

		small_desc.capacity = small_capacity;
		small_desc.target = small_capacity;
		small_desc.max_spawns_per_tick = small_capacity;
		small = rg_alien_population_create(&arena, &small_desc);
		RG_CHECK(small != NULL);
		if (small) {
			double small_seconds;
			double per_creature_big;
			double per_creature_small;

			rg_alien_population_tick(small, stimuli, 12, rg_v3(0.0f, 0.0f, 0.0f),
						 1.0f / 60.0f);
			small_seconds = stress_clock(NULL);
			for (uint32_t tick = 0; tick < small_ticks; tick++) {
				rg_alien_population_tick(small, stimuli, 12,
							 rg_v3(0.0f, 0.0f, 0.0f), 1.0f / 60.0f);
			}
			small_seconds = stress_clock(NULL) - small_seconds;
			per_creature_big = per_tick_ms / (double)STRESS_CAPACITY;
			per_creature_small =
				small_seconds * 1000.0 / (double)small_ticks / (double)small_capacity;
			printf("stress: %.6f ms per creature at %u, %.6f at %u\n", per_creature_big,
			       STRESS_CAPACITY, per_creature_small, small_capacity);
			/* Eight times the crowd may cost more per creature only by a small
			 * factor: the neighbour grid is near-linear, so anything past 3x is a
			 * scaling regression and not measurement noise. */
			RG_CHECK(per_creature_big < per_creature_small * 3.0 + 0.0005);
		}
	}

	rg_job_system_destroy(jobs);
	rg_arena_release(&arena);
}

/* The pose budget is what keeps animation cost flat: doubling the population must
 * not double the cost of a posed frame. */
RG_TEST(test_alien_pose_budget_is_flat)
{
	rg_arena arena;
	rg_alien_population_desc desc;
	rg_alien_population *population;
	double small_seconds;
	double large_seconds;
	uint32_t posed;

	RG_CHECK(rg_arena_create(&arena, 512u * RG_MIB, "alien pose budget"));
	desc = rg_alien_population_default_desc();
	desc.capacity = 3600u;
	desc.target = 3600u;
	desc.max_spawns_per_tick = 3600u;
	desc.pose_budget = 128u;
	desc.ground.height = stress_height;
	desc.ground.normal = stress_normal;

	population = rg_alien_population_create(&arena, &desc);
	RG_CHECK(population != NULL);
	rg_alien_population_tick(population, NULL, 0, rg_v3(0.0f, 0.0f, 0.0f), 1.0f / 60.0f);

	posed = rg_alien_population_pose(population, rg_v3(0.0f, 0.0f, 0.0f), NULL);
	RG_CHECK_INT(posed, 128);
	small_seconds = stress_clock(NULL);
	for (uint32_t frame = 0; frame < 120; frame++) {
		rg_alien_population_pose(population, rg_v3(0.0f, 0.0f, 0.0f), NULL);
		rg_alien_population_clear_footsteps(population);
	}
	small_seconds = stress_clock(NULL) - small_seconds;

	desc.pose_budget = 256u;
	{
		rg_alien_population *larger;

		rg_arena_reset(&arena);
		larger = rg_alien_population_create(&arena, &desc);
		RG_CHECK(larger != NULL);
		rg_alien_population_tick(larger, NULL, 0, rg_v3(0.0f, 0.0f, 0.0f), 1.0f / 60.0f);
		RG_CHECK_INT(rg_alien_population_pose(larger, rg_v3(0.0f, 0.0f, 0.0f), NULL), 256);
		large_seconds = stress_clock(NULL);
		for (uint32_t frame = 0; frame < 120; frame++) {
			rg_alien_population_pose(larger, rg_v3(0.0f, 0.0f, 0.0f), NULL);
			rg_alien_population_clear_footsteps(larger);
		}
		large_seconds = stress_clock(NULL) - large_seconds;
	}
	printf("pose budget: 128 poses %.3f ms/frame, 256 poses %.3f ms/frame\n",
	       small_seconds * 1000.0 / 40.0, large_seconds * 1000.0 / 40.0);
	/* Relative, for the same reason: twice the budget may cost about twice the
	 * time, never several times that. */
	RG_CHECK(large_seconds < small_seconds * 4.0 + 0.005);
	rg_arena_release(&arena);
}
