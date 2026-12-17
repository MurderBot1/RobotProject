#include "harness.h"

#include <windows.h>

#include "rg_job.h"
#include "rg_mem.h"
#include "tests.h"

#define RG_TEST_ITEMS 200000u

typedef struct {
	LONG total;
	unsigned char *visited;
} range_state;

static void visit_range(void *data, uint32_t begin, uint32_t end)
{
	range_state *state = (range_state *)data;
	uint32_t index;

	for (index = begin; index < end; index++) {
		state->visited[index] = 1;
	}
	InterlockedAdd(&state->total, (LONG)(end - begin));
}

static void count_one(void *data)
{
	InterlockedIncrement((LONG *)data);
}

typedef struct {
	rg_job_system *system;
	LONG *leaves;
	int depth;
} nest_node;

static void nest_leaf(void *data)
{
	nest_node *node = (nest_node *)data;

	InterlockedIncrement(node->leaves);
}

static void nest_branch(void *data);

static void nest_branch(void *data)
{
	nest_node *node = (nest_node *)data;
	rg_job_counter *counter;
	rg_job_desc desc;
	nest_node child;

	if (node->depth == 0) {
		InterlockedIncrement(node->leaves);
		return;
	}

	/* Two leaves and one child per level, so a deep chain has real fan-out at
	   every step and the wait below always has a job to help with. */
	counter = rg_job_counter_create(node->system, 3);
	RG_CHECK(counter != NULL);
	if (!counter) {
		return;
	}

	desc.function = nest_leaf;
	desc.data = node;
	desc.group = RG_JOB_GROUP_GAMEPLAY;
	desc.counter = counter;
	rg_job_run(node->system, desc);
	rg_job_run(node->system, desc);

	/* The child node lives in this frame, which stays valid because the wait
	   below does not return until the child's whole subtree is finished. */
	child = *node;
	child.depth = node->depth - 1;
	desc.function = nest_branch;
	desc.data = &child;
	desc.group = RG_JOB_GROUP_ANY;
	desc.counter = counter;
	rg_job_run(node->system, desc);

	rg_job_counter_wait(node->system, counter);
	rg_job_counter_release(node->system, counter);
}

typedef struct {
	rg_job_system *system;
	LONG sum;
	LONG failures;
} other_thread_state;

static DWORD WINAPI submit_from_other_thread(LPVOID parameter)
{
	other_thread_state *state = (other_thread_state *)parameter;
	rg_job_counter *counter;
	rg_job_desc desc;
	int index;

	/* This thread is neither the creator nor a worker of the pool, so its jobs
	   travel through the shared queue and its wait must block, not spin. */
	counter = rg_job_counter_create(state->system, 100);
	if (!counter) {
		state->failures++;
		return 0;
	}

	desc.function = count_one;
	desc.data = &state->sum;
	desc.group = RG_JOB_GROUP_ANY;
	desc.counter = counter;
	for (index = 0; index < 100; index++) {
		rg_job_run(state->system, desc);
	}
	rg_job_counter_wait(state->system, counter);
	rg_job_counter_release(state->system, counter);
	return 0;
}

RG_TEST(test_job_parallel_for)
{
	rg_job_system *system = rg_job_system_create(4);
	range_state state;
	uint32_t index;
	uint32_t missed = 0;
	LONG plain = 0;
	rg_job_stats stats;

	RG_CHECK(system != NULL);
	if (!system) {
		return;
	}
	RG_CHECK_INT(rg_job_worker_count(system), 4);

	state.total = 0;
	state.visited = rg_malloc(RG_TEST_ITEMS);
	RG_CHECK(state.visited != NULL);
	if (!state.visited) {
		rg_job_system_destroy(system);
		return;
	}

	memset(state.visited, 0, RG_TEST_ITEMS);
	rg_job_parallel_for(system, RG_TEST_ITEMS, 1000, visit_range, &state);
	RG_CHECK_INT(state.total, RG_TEST_ITEMS);
	for (index = 0; index < RG_TEST_ITEMS; index++) {
		if (!state.visited[index]) {
			missed++;
		}
	}
	RG_CHECK_INT(missed, 0);

	/* Batch size 1 covers the range exactly once too. */
	memset(state.visited, 0, RG_TEST_ITEMS);
	state.total = 0;
	rg_job_parallel_for(system, RG_TEST_ITEMS, 1, visit_range, &state);
	RG_CHECK_INT(state.total, RG_TEST_ITEMS);
	missed = 0;
	for (index = 0; index < RG_TEST_ITEMS; index++) {
		if (!state.visited[index]) {
			missed++;
		}
	}
	RG_CHECK_INT(missed, 0);

	/* Batch size larger than the range still runs everything once. */
	state.total = 0;
	rg_job_parallel_for(system, 7, 100, visit_range, &state);
	RG_CHECK_INT(state.total, 7);

	/* Empty and single-element ranges run inline. */
	state.total = 0;
	rg_job_parallel_for(system, 0, 8, visit_range, &state);
	RG_CHECK_INT(state.total, 0);
	rg_job_parallel_for(system, 1, 8, visit_range, &state);
	RG_CHECK_INT(state.total, 1);

	/* Plain jobs run and wait_all drains them. */
	{
		rg_job_desc desc;

		desc.function = count_one;
		desc.data = &plain;
		desc.group = RG_JOB_GROUP_ANY;
		desc.counter = NULL;
		for (index = 0; index < 1000; index++) {
			rg_job_run(system, desc);
		}
		rg_job_wait_all(system);
		RG_CHECK_INT(plain, 1000);
	}

	/* A pool on another thread runs its own jobs and shuts down cleanly. */
	{
		other_thread_state other;
		HANDLE thread;
		DWORD wait_result;

		other.system = system;
		other.sum = 0;
		other.failures = 0;
		thread = CreateThread(NULL, 0, submit_from_other_thread, &other, 0, NULL);
		RG_CHECK(thread != NULL);
		if (thread) {
			wait_result = WaitForSingleObject(thread, 30000);
			CloseHandle(thread);
			RG_CHECK_INT(wait_result, WAIT_OBJECT_0);
			RG_CHECK_INT(other.failures, 0);
			RG_CHECK_INT(other.sum, 100);
		}
	}

	/* The calling thread is never a worker of the pool. */
	RG_CHECK(!rg_job_is_worker(system));

	stats = rg_job_get_stats(system);
	RG_CHECK(stats.submitted > 0);
	RG_CHECK(stats.completed > 0);
	RG_CHECK(stats.stolen > 0);

	rg_free(state.visited);
	rg_job_system_destroy(system);
}

typedef struct {
	LONG done;
	int *results;
} counter_state;

static void record_job(void *data)
{
	counter_state *state = (counter_state *)data;
	LONG slot = InterlockedIncrement(&state->done) - 1;

	state->results[slot] = (int)(slot * slot);
}

RG_TEST(test_job_counters)
{
	rg_job_system *system = rg_job_system_create(4);
	counter_state state;
	rg_job_counter *counter;
	rg_job_desc desc;
	int index;
	int clean = 1;

	RG_CHECK(system != NULL);
	if (!system) {
		return;
	}

	state.done = 0;
	state.results = rg_malloc(sizeof(int) * 64);
	RG_CHECK(state.results != NULL);
	if (!state.results) {
		rg_job_system_destroy(system);
		return;
	}

	/* The counter is the ordering contract: when it drains, every side effect of
	   every job it counted is already visible to the waiter. */
	counter = rg_job_counter_create(system, 32);
	RG_CHECK(counter != NULL);
	if (!counter) {
		rg_free(state.results);
		rg_job_system_destroy(system);
		return;
	}

	RG_CHECK_INT(rg_job_counter_value(counter), 32);
	RG_CHECK(!rg_job_counter_done(counter));

	desc.function = record_job;
	desc.data = &state;
	desc.group = RG_JOB_GROUP_ASSET;
	desc.counter = counter;
	for (index = 0; index < 32; index++) {
		rg_job_run(system, desc);
	}

	rg_job_counter_wait(system, counter);
	RG_CHECK(rg_job_counter_done(counter));
	RG_CHECK_INT(rg_job_counter_value(counter), 0);
	RG_CHECK_INT(state.done, 32);

	for (index = 0; index < 32; index++) {
		if (state.results[index] != index * index) {
			clean = 0;
		}
	}
	RG_CHECK(clean);

	/* A drained counter can be raised again, which is how streaming tracks the
	   next batch without allocating. The recorded slots keep counting up. */
	rg_job_counter_add(system, counter, 8);
	RG_CHECK(!rg_job_counter_done(counter));
	RG_CHECK_INT(rg_job_counter_value(counter), 8);
	for (index = 0; index < 8; index++) {
		rg_job_run(system, desc);
	}
	rg_job_counter_wait(system, counter);
	RG_CHECK(rg_job_counter_done(counter));
	RG_CHECK_INT(state.done, 40);
	rg_job_counter_release(system, counter);

	/* A counter that starts at zero is already complete. */
	{
		rg_job_counter *instant = rg_job_counter_create(system, 0);

		RG_CHECK(instant != NULL);
		RG_CHECK(rg_job_counter_done(instant));
		rg_job_counter_wait(system, instant);
		rg_job_counter_release(system, instant);
	}

	/* Released counters are recycled, so batches over a long session cannot
	   exhaust the pool. */
	{
		int round;
		int recycled = 1;

		for (round = 0; round < 10000; round++) {
			rg_job_counter *temporary = rg_job_counter_create(system, 0);

			if (!temporary) {
				recycled = 0;
				break;
			}
			rg_job_counter_release(system, temporary);
		}
		RG_CHECK(recycled);
	}

	rg_free(state.results);
	rg_job_system_destroy(system);
}

typedef struct {
	rg_job_system *system;
	LONG sum;
} fan_state;

static void fan_leaf(void *data, uint32_t begin, uint32_t end)
{
	fan_state *state = (fan_state *)data;

	InterlockedAdd(&state->sum, (LONG)(end - begin));
}

static void fan_job(void *data)
{
	fan_state *state = (fan_state *)data;

	rg_job_parallel_for(state->system, 512, 4, fan_leaf, state);
}

static void run_chain(rg_job_system *system, nest_node *node)
{
	rg_job_counter *counter = rg_job_counter_create(system, 1);
	rg_job_desc desc;

	RG_CHECK(counter != NULL);
	if (!counter) {
		return;
	}

	desc.function = nest_branch;
	desc.data = node;
	desc.group = RG_JOB_GROUP_ANY;
	desc.counter = counter;
	rg_job_run(system, desc);

	rg_job_counter_wait(system, counter);
	rg_job_counter_release(system, counter);
}

RG_TEST(test_job_nested)
{
	rg_job_system *system = rg_job_system_create(4);
	LONG leaves = 0;

	RG_CHECK(system != NULL);
	if (!system) {
		return;
	}

	/* A job that fans out into parallel_for and waits for it. */
	{
		fan_state fan;
		rg_job_counter *counter = rg_job_counter_create(system, 1);
		rg_job_desc desc;

		RG_CHECK(counter != NULL);
		if (counter) {
			fan.system = system;
			fan.sum = 0;
			desc.function = fan_job;
			desc.data = &fan;
			desc.group = RG_JOB_GROUP_ANY;
			desc.counter = counter;
			rg_job_run(system, desc);

			rg_job_counter_wait(system, counter);
			rg_job_counter_release(system, counter);
			RG_CHECK_INT(fan.sum, 512);
		}
	}

	/* A 32-level chain where every level waits on three children. */
	{
		nest_node node;

		node.system = system;
		node.leaves = &leaves;
		node.depth = 32;
		run_chain(system, &node);

		/* Each level contributes two leaves plus the chain's terminal leaf. */
		RG_CHECK_INT(leaves, 32 * 2 + 1);
	}

	/* Four chains at once, so nested waits happen on several workers. */
	{
		nest_node nodes[4];
		int index;

		leaves = 0;
		for (index = 0; index < 4; index++) {
			nodes[index].system = system;
			nodes[index].leaves = &leaves;
			nodes[index].depth = 16;
		}
		run_chain(system, &nodes[0]);
		run_chain(system, &nodes[1]);
		run_chain(system, &nodes[2]);
		run_chain(system, &nodes[3]);
		RG_CHECK_INT(leaves, 4 * (16 * 2 + 1));
	}

	/* A job with no function must not disturb the outstanding accounting: it never
	   entered it, so it must not leave it, or the next wait spins forever. */
	{
		rg_job_system *plain = rg_job_system_create(1);
		rg_job_desc empty;
		rg_job_stats before;
		rg_job_stats after;

		RG_CHECK(plain != NULL);
		memset(&empty, 0, sizeof empty);
		before = rg_job_get_stats(plain);
		rg_job_run(plain, empty);
		rg_job_wait_all(plain);
		after = rg_job_get_stats(plain);
		RG_CHECK_INT(after.outstanding, before.outstanding);
		RG_CHECK_INT(after.completed, before.completed);
		rg_job_system_destroy(plain);
	}

	rg_job_system_wait_idle(system);
	rg_job_system_destroy(system);
}
