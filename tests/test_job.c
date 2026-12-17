#include "harness.h"

#include <windows.h>

#include "rg_job.h"
#include "rg_mem.h"
#include "tests.h"

#define RG_TEST_ITEMS 200000u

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

/* --- what parallel_for must always do ---
 *
 * The old shape of this case asserted `stats.stolen > 0`, which is not an
 * invariant: it says the scheduler happened to move a job between workers on
 * this run of this binary on this machine. It failed once and passed on a
 * rerun, so it was measuring luck. These states check the things that are true
 * every time: every item runs exactly once, its result lands in its own slot,
 * and an item count that does not divide by the worker count still finishes.
 */

typedef struct {
	LONG *visits;  /* per item: how many times it ran, must end at 1 */
	LONG *results; /* per item: what the item wrote, checked against its index */
	LONG total;
	uint32_t count;
} exact_state;

static LONG exact_value(uint32_t index)
{
	return (LONG)(index * 3u + 7u);
}

static void exact_item(void *data, uint32_t begin, uint32_t end)
{
	exact_state *state = (exact_state *)data;
	uint32_t index;

	for (index = begin; index < end && index < state->count; index++) {
		InterlockedIncrement(&state->visits[index]);
		state->results[index] = exact_value(index);
		InterlockedIncrement(&state->total);
	}
}

/* The first item that ran the wrong number of times or left the wrong value in
   its own slot, or count when the whole range is exactly right. */
static uint32_t exact_first_wrong(const exact_state *state)
{
	uint32_t index;

	for (index = 0; index < state->count; index++) {
		if (state->visits[index] != 1 || state->results[index] != exact_value(index)) {
			return index;
		}
	}
	return state->count;
}

/* The stealing case: one item parks until the last item has run, so the thread
   that drew the parked item cannot finish the range on its own. The range only
   completes if some other worker takes the remaining items -- which is the
   property the flaky assertion was trying to name, stated as behaviour instead
   of as a counter. The wait is bounded, so a scheduler that really does stall
   fails this case in ten seconds rather than hanging the suite. */

typedef struct {
	HANDLE gate;
	LONG parked;
	LONG released_by;
	uint32_t count;
} handoff_state;

static void handoff_item(void *data, uint32_t begin, uint32_t end)
{
	handoff_state *state = (handoff_state *)data;

	if (begin == 0 && end >= 1) {
		/* The first item waits for the last one. If the scheduler cannot move
		   work around a blocked unit, nothing ever runs the last item. */
		if (WaitForSingleObject(state->gate, 10000) == WAIT_OBJECT_0) {
			InterlockedIncrement(&state->parked);
		}
		return;
	}
	if (end >= state->count) {
		InterlockedExchange(&state->released_by, (LONG)begin);
		SetEvent(state->gate);
	}
}

RG_TEST(test_job_parallel_for)
{
	rg_job_system *system = rg_job_system_create(4);
	rg_job_stats stats;
	exact_state state;
	uint32_t bad;
	uint32_t index;
	LONG plain = 0;

	RG_CHECK(system != NULL);
	if (!system) {
		return;
	}
	RG_CHECK_INT(rg_job_worker_count(system), 4);

	state.count = 4096;
	state.total = 0;
	state.visits = rg_malloc(sizeof(LONG) * state.count);
	state.results = rg_malloc(sizeof(LONG) * state.count);
	RG_CHECK(state.visits != NULL);
	RG_CHECK(state.results != NULL);
	if (!state.visits || !state.results) {
		rg_free(state.visits);
		rg_free(state.results);
		rg_job_system_destroy(system);
		return;
	}

	/* Every item exactly once, whatever the batch size. */
	{
		const uint32_t batches[] = { 1u, 7u, 1000u, state.count + 64u };
		uint32_t pass;

		for (pass = 0; pass < sizeof batches / sizeof batches[0]; pass++) {
			memset(state.visits, 0, sizeof(LONG) * state.count);
			memset(state.results, 0, sizeof(LONG) * state.count);
			state.total = 0;

			rg_job_parallel_for(system, state.count, batches[pass], exact_item, &state);

			bad = exact_first_wrong(&state);
			RG_CHECK_INT(bad, state.count);
			RG_CHECK_INT(state.total, (LONG)state.count);
		}
	}

	/* An item count that is not a multiple of the worker count, which is where a
	   batch split or a steal can drop or double a boundary. */
	{
		const uint32_t workers = rg_job_worker_count(system);

		state.count = workers * 7u + 3u;
		memset(state.visits, 0, sizeof(LONG) * state.count);
		memset(state.results, 0, sizeof(LONG) * state.count);
		state.total = 0;
		rg_job_parallel_for(system, state.count, 1u, exact_item, &state);
		bad = exact_first_wrong(&state);
		RG_CHECK_INT(bad, state.count);
		RG_CHECK_INT(state.total, (LONG)state.count);

		state.count = workers + 1u;
		memset(state.visits, 0, sizeof(LONG) * state.count);
		memset(state.results, 0, sizeof(LONG) * state.count);
		state.total = 0;
		rg_job_parallel_for(system, state.count, 1u, exact_item, &state);
		bad = exact_first_wrong(&state);
		RG_CHECK_INT(bad, state.count);
		RG_CHECK_INT(state.total, (LONG)state.count);
	}

	/* Empty and single-element ranges run inline. */
	state.count = 1;
	state.visits[0] = 0;
	state.total = 0;
	rg_job_parallel_for(system, 0, 8, exact_item, &state);
	RG_CHECK_INT(state.total, 0);
	rg_job_parallel_for(system, 1, 8, exact_item, &state);
	RG_CHECK_INT(state.total, 1);
	RG_CHECK_INT(state.visits[0], 1);

	/* One parked item, and a range that can only finish if the work moves. */
	{
		handoff_state handoff;

		handoff.gate = CreateEventA(NULL, TRUE, FALSE, NULL);
		handoff.parked = 0;
		handoff.released_by = -1;
		handoff.count = rg_job_worker_count(system) + 1u;
		RG_CHECK(handoff.gate != NULL);
		if (handoff.gate) {
			rg_job_parallel_for(system, handoff.count, 1u, handoff_item, &handoff);
			RG_CHECK_INT(handoff.parked, 1);
			RG_CHECK(handoff.released_by == (LONG)(handoff.count - 1u));
			CloseHandle(handoff.gate);
		}
	}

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

	/* The counters that prove the pool did work at all. `stolen` is deliberately
	   not asserted: how many jobs the scheduler moved between workers is a
	   property of the run, not a promise the pool makes. */
	stats = rg_job_get_stats(system);
	RG_CHECK(stats.submitted > 0);
	RG_CHECK(stats.completed > 0);
	RG_CHECK_INT(stats.outstanding, 0);

	rg_free(state.visits);
	rg_free(state.results);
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
