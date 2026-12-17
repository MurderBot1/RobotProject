#include "rg_job.h"

#include <windows.h>

#include <stdatomic.h>

/* A work-stealing pool.
 *
 * Every participating thread owns a deque; it pushes and pops at its own end
 * while others steal from the other, which is the bounded Chase-Lev algorithm.
 * The bound matters: jobs are never allocated, so a full deque falls back to
 * running the work on the submitting thread instead of growing.
 *
 * Waiting threads help. A worker that waits on a counter immediately starts
 * looking for runnable work, including the jobs it is waiting for, so a job that
 * spawns children and waits for them cannot deadlock however deeply it nests.
 */

#define RG_JOB_DEQUE_CAPACITY 1024u
#define RG_JOB_DEQUE_MASK (RG_JOB_DEQUE_CAPACITY - 1u)
#define RG_JOB_INJECTOR_CAPACITY 1024u
#define RG_JOB_MAX_COUNTERS 4096u
#define RG_JOB_PARK_TIMEOUT_MS 2u

typedef struct {
	rg_job_fn function;
	void *data;
	rg_job_counter *counter;
	uint32_t group;
} rg_task;

/* Fields are accessed with relaxed atomic builtins: two stealers may read a slot
   that the owner is rewriting, and whichever one wins the CAS is guaranteed to
   have read a complete task, but a plain C load would still be a data race. */
static void rg_slot_store(rg_task *slot, rg_task task)
{
	__atomic_store_n(&slot->function, task.function, __ATOMIC_RELAXED);
	__atomic_store_n(&slot->data, task.data, __ATOMIC_RELAXED);
	__atomic_store_n(&slot->counter, task.counter, __ATOMIC_RELAXED);
	__atomic_store_n(&slot->group, task.group, __ATOMIC_RELAXED);
}

static void rg_slot_load(rg_task *slot, rg_task *out)
{
	out->function = __atomic_load_n(&slot->function, __ATOMIC_RELAXED);
	out->data = __atomic_load_n(&slot->data, __ATOMIC_RELAXED);
	out->counter = __atomic_load_n(&slot->counter, __ATOMIC_RELAXED);
	out->group = __atomic_load_n(&slot->group, __ATOMIC_RELAXED);
}

typedef struct {
	rg_task *slots;
	uint32_t capacity;
	uint32_t mask;
	_Atomic int64_t top;
	_Atomic int64_t bottom;
	_Atomic uint32_t last_group;
} rg_deque;

/* Sleep/wake pair used both by idle workers and by threads blocked on a counter.
   The condition variable check happens under the lock, so a wake cannot slip
   between "nothing to do" and "go to sleep". */
typedef struct {
	SRWLOCK lock;
	CONDITION_VARIABLE wake;
	bool sleeping;
} rg_park;

struct rg_job_counter {
	_Atomic uint32_t pending;
	uint32_t refs;
	uint32_t index;
	rg_job_counter *next_free;
	SRWLOCK lock;
	CONDITION_VARIABLE wake;
};

typedef struct {
	rg_job_system *system;
	uint32_t index;
	uint32_t current_group;
	rg_deque deque;
	HANDLE thread;
	DWORD thread_id;
	rg_park park;
} rg_worker;

struct rg_job_system {
	uint32_t worker_count;
	DWORD creator_thread_id;
	rg_deque main_deque;
	rg_worker workers[RG_JOB_MAX_WORKERS];
	_Atomic int32_t stop;
	_Atomic uint64_t outstanding;
	_Atomic uint64_t submitted;
	_Atomic uint64_t completed;
	_Atomic uint64_t stolen;
	_Atomic uint64_t waited;
	rg_job_counter counters[RG_JOB_MAX_COUNTERS];
	SRWLOCK counter_lock;
	rg_job_counter *counter_free;
	uint32_t counter_count;
	CRITICAL_SECTION injector_lock;
	rg_task injector_slots[RG_JOB_INJECTOR_CAPACITY];
	_Atomic int64_t injector_head;
	_Atomic int64_t injector_tail;
};

static __thread rg_job_system *rg_tls_worker_system;

/* --- deque: one owner pushes and pops, everybody else steals --- */

static bool rg_deque_init(rg_deque *deque)
{
	deque->slots = rg_malloc(sizeof(rg_task) * RG_JOB_DEQUE_CAPACITY);
	if (!deque->slots) {
		return false;
	}
	deque->capacity = RG_JOB_DEQUE_CAPACITY;
	deque->mask = RG_JOB_DEQUE_MASK;
	atomic_store_explicit(&deque->top, 0, memory_order_relaxed);
	atomic_store_explicit(&deque->bottom, 0, memory_order_relaxed);
	atomic_store_explicit(&deque->last_group, RG_JOB_GROUP_ANY, memory_order_relaxed);
	return true;
}

static void rg_deque_free(rg_deque *deque)
{
	rg_free(deque->slots);
	deque->slots = NULL;
	deque->capacity = 0;
}

static bool rg_deque_push(rg_deque *deque, rg_task task)
{
	int64_t bottom = atomic_load_explicit(&deque->bottom, memory_order_relaxed);
	int64_t top = atomic_load_explicit(&deque->top, memory_order_acquire);

	if (bottom - top >= (int64_t)deque->capacity) {
		return false;
	}

	rg_slot_store(&deque->slots[(uint32_t)bottom & deque->mask], task);
	atomic_store_explicit(&deque->last_group, task.group, memory_order_relaxed);
	atomic_thread_fence(memory_order_seq_cst);
	atomic_store_explicit(&deque->bottom, bottom + 1, memory_order_seq_cst);
	return true;
}

static bool rg_deque_pop(rg_deque *deque, rg_task *out)
{
	int64_t bottom = atomic_load_explicit(&deque->bottom, memory_order_relaxed) - 1;
	int64_t top;

	atomic_store_explicit(&deque->bottom, bottom, memory_order_seq_cst);
	atomic_thread_fence(memory_order_seq_cst);
	top = atomic_load_explicit(&deque->top, memory_order_relaxed);

	if (top > bottom) {
		atomic_store_explicit(&deque->bottom, bottom + 1, memory_order_relaxed);
		return false;
	}

	rg_slot_load(&deque->slots[(uint32_t)bottom & deque->mask], out);

	if (top == bottom) {
		/* One element left: the thieves and the owner race for it through top. */
		if (!atomic_compare_exchange_strong_explicit(&deque->top, &top, top + 1,
							     memory_order_seq_cst,
							     memory_order_relaxed)) {
			atomic_store_explicit(&deque->bottom, bottom + 1, memory_order_relaxed);
			return false;
		}
		atomic_store_explicit(&deque->bottom, bottom + 1, memory_order_relaxed);
	}

	return true;
}

static bool rg_deque_steal(rg_deque *deque, rg_task *out)
{
	int64_t top = atomic_load_explicit(&deque->top, memory_order_acquire);
	int64_t bottom;

	atomic_thread_fence(memory_order_seq_cst);
	bottom = atomic_load_explicit(&deque->bottom, memory_order_acquire);
	if (top >= bottom) {
		return false;
	}

	rg_slot_load(&deque->slots[(uint32_t)top & deque->mask], out);
	atomic_thread_fence(memory_order_seq_cst);
	return atomic_compare_exchange_strong_explicit(&deque->top, &top, top + 1,
						       memory_order_seq_cst, memory_order_relaxed);
}

/* --- counters --- */

static rg_job_counter *rg_counter_acquire(rg_job_system *system)
{
	rg_job_counter *counter;

	AcquireSRWLockExclusive(&system->counter_lock);
	counter = system->counter_free;
	if (counter) {
		system->counter_free = counter->next_free;
	}
	ReleaseSRWLockExclusive(&system->counter_lock);

	if (!counter) {
		return NULL;
	}

	counter->next_free = NULL;
	counter->refs = 1;
	atomic_store_explicit(&counter->pending, 0, memory_order_relaxed);
	return counter;
}

static void rg_counter_finish(rg_job_system *system, rg_job_counter *counter)
{
	if (counter->index >= system->counter_count) {
		return;
	}

	AcquireSRWLockExclusive(&system->counter_lock);
	counter->next_free = system->counter_free;
	system->counter_free = counter;
	ReleaseSRWLockExclusive(&system->counter_lock);
}

rg_job_counter *rg_job_counter_create(rg_job_system *system, uint32_t initial)
{
	rg_job_counter *counter;

	if (!system) {
		return NULL;
	}

	counter = rg_counter_acquire(system);
	if (!counter) {
		return NULL;
	}

	atomic_store_explicit(&counter->pending, initial, memory_order_release);
	return counter;
}

void rg_job_counter_add(rg_job_system *system, rg_job_counter *counter, uint32_t count)
{
	(void)system;
	if (!counter || count == 0) {
		return;
	}
	atomic_fetch_add_explicit(&counter->pending, count, memory_order_acq_rel);
}

bool rg_job_counter_done(const rg_job_counter *counter)
{
	return !counter || atomic_load_explicit(&counter->pending, memory_order_acquire) == 0;
}

uint32_t rg_job_counter_value(const rg_job_counter *counter)
{
	return counter ? atomic_load_explicit(&counter->pending, memory_order_acquire) : 0;
}

void rg_job_counter_release(rg_job_system *system, rg_job_counter *counter)
{
	if (!system || !counter) {
		return;
	}

	if (counter->refs > 0) {
		counter->refs--;
	}
	if (counter->refs == 0 && rg_job_counter_done(counter)) {
		rg_counter_finish(system, counter);
	}
}

/* --- execution --- */

/* One unit of counted work finished. A counter tracks work, not jobs: a thread
   that takes a share of parallel_for in person retires one unit too. */
static void rg_counter_decrement(rg_job_counter *counter)
{
	uint32_t remaining =
		atomic_fetch_sub_explicit(&counter->pending, 1, memory_order_acq_rel) - 1;

	if (remaining == 0) {
		AcquireSRWLockExclusive(&counter->lock);
		WakeAllConditionVariable(&counter->wake);
		ReleaseSRWLockExclusive(&counter->lock);
	}
}

static void rg_job_complete(rg_job_system *system, rg_task task)
{
	if (task.counter) {
		rg_counter_decrement(task.counter);
	}

	atomic_fetch_add_explicit(&system->completed, 1, memory_order_relaxed);
	atomic_fetch_sub_explicit(&system->outstanding, 1, memory_order_acq_rel);
}

static void rg_job_execute(rg_job_system *system, rg_task task)
{
	task.function(task.data);
	rg_job_complete(system, task);
}

static bool rg_injector_empty(const rg_job_system *system)
{
	return atomic_load_explicit(&system->injector_head, memory_order_acquire) ==
	       atomic_load_explicit(&system->injector_tail, memory_order_acquire);
}

static bool rg_injector_pop(rg_job_system *system, rg_task *out)
{
	bool found = false;
	int64_t head;
	int64_t tail;

	EnterCriticalSection(&system->injector_lock);
	head = atomic_load_explicit(&system->injector_head, memory_order_relaxed);
	tail = atomic_load_explicit(&system->injector_tail, memory_order_relaxed);
	if (head != tail) {
		*out = system->injector_slots[head & (RG_JOB_INJECTOR_CAPACITY - 1)];
		atomic_store_explicit(&system->injector_head, head + 1, memory_order_release);
		found = true;
	}
	LeaveCriticalSection(&system->injector_lock);
	return found;
}

static bool rg_injector_push(rg_job_system *system, rg_task task)
{
	bool pushed = false;
	int64_t head;
	int64_t tail;

	EnterCriticalSection(&system->injector_lock);
	head = atomic_load_explicit(&system->injector_head, memory_order_relaxed);
	tail = atomic_load_explicit(&system->injector_tail, memory_order_relaxed);
	if (tail - head < (int64_t)RG_JOB_INJECTOR_CAPACITY) {
		system->injector_slots[tail & (RG_JOB_INJECTOR_CAPACITY - 1)] = task;
		atomic_store_explicit(&system->injector_tail, tail + 1, memory_order_seq_cst);
		pushed = true;
	}
	LeaveCriticalSection(&system->injector_lock);
	return pushed;
}

static bool rg_job_is_creator(const rg_job_system *system)
{
	return GetCurrentThreadId() == system->creator_thread_id;
}

static bool rg_job_can_help(const rg_job_system *system)
{
	return rg_job_is_worker(system) || rg_job_is_creator(system);
}

/* Own work first (hot cache), then the injector, then a rotating scan of the
   other deques. Called by workers and by any thread that participates while it
   waits, which is why it takes no opinion about who the caller is. */
static bool rg_steal_pass(rg_job_system *system, uint32_t start_index, uint32_t only_group,
			  rg_task *out)
{
	uint32_t index;
	uint32_t count = system->worker_count;

	for (index = 0; index < count; index++) {
		rg_deque *deque = &system->workers[(start_index + index) % count].deque;

		if (only_group != RG_JOB_GROUP_ANY &&
		    atomic_load_explicit(&deque->last_group, memory_order_relaxed) != only_group) {
			continue;
		}
		if (rg_deque_steal(deque, out)) {
			atomic_fetch_add_explicit(&system->stolen, 1, memory_order_relaxed);
			return true;
		}
	}

	if (only_group != RG_JOB_GROUP_ANY &&
	    atomic_load_explicit(&system->main_deque.last_group, memory_order_relaxed) !=
		    only_group) {
		return false;
	}
	if (rg_deque_steal(&system->main_deque, out)) {
		atomic_fetch_add_explicit(&system->stolen, 1, memory_order_relaxed);
		return true;
	}

	return false;
}

static bool rg_job_try_run(rg_job_system *system, rg_deque *own, uint32_t start_index,
			   uint32_t preferred_group, rg_task *out)
{
	if (own && rg_deque_pop(own, out)) {
		return true;
	}

	if (rg_injector_pop(system, out)) {
		return true;
	}

	/* Groups are a preference, never a partition: a worker that has been running
	   gameplay work looks at the deques holding gameplay work first, and only
	   then at everything else, so two systems cannot starve each other but no
	   thread can be pinned into idling either. */
	if (preferred_group != RG_JOB_GROUP_ANY &&
	    rg_steal_pass(system, start_index, preferred_group, out)) {
		return true;
	}

	return rg_steal_pass(system, start_index, RG_JOB_GROUP_ANY, out);
}

/* --- parking --- */

static void rg_park_init(rg_park *park)
{
	InitializeSRWLock(&park->lock);
	InitializeConditionVariable(&park->wake);
	park->sleeping = false;
}

static void rg_park_wake(rg_park *park)
{
	AcquireSRWLockExclusive(&park->lock);
	if (park->sleeping) {
		park->sleeping = false;
		WakeConditionVariable(&park->wake);
	}
	ReleaseSRWLockExclusive(&park->lock);
}

/* Waits for a wake or the timeout. The caller always re-checks for work, so a
   spurious or missed wake only costs the timeout. */
static void rg_park_sleep(rg_park *park)
{
	AcquireSRWLockExclusive(&park->lock);
	park->sleeping = true;
	SleepConditionVariableSRW(&park->wake, &park->lock, RG_JOB_PARK_TIMEOUT_MS, 0);
	park->sleeping = false;
	ReleaseSRWLockExclusive(&park->lock);
}

static void rg_worker_wake(rg_worker *worker)
{
	rg_park_wake(&worker->park);
}

static void rg_job_wake_one(rg_job_system *system, rg_worker *preferred)
{
	uint32_t index;

	if (preferred) {
		rg_worker_wake(preferred);
		return;
	}

	for (index = 0; index < system->worker_count; index++) {
		rg_worker *worker = &system->workers[index];

		if (worker->park.sleeping) {
			rg_worker_wake(worker);
			return;
		}
	}
}

static bool rg_worker_has_work(rg_job_system *system, rg_worker *self)
{
	uint32_t index;

	if (atomic_load_explicit(&self->deque.top, memory_order_relaxed) <
	    atomic_load_explicit(&self->deque.bottom, memory_order_relaxed)) {
		return true;
	}
	if (!rg_injector_empty(system)) {
		return true;
	}
	for (index = 0; index < system->worker_count; index++) {
		rg_deque *deque = &system->workers[index].deque;

		if (deque != &self->deque &&
		    atomic_load_explicit(&deque->top, memory_order_relaxed) <
			    atomic_load_explicit(&deque->bottom, memory_order_relaxed)) {
			return true;
		}
	}
	return atomic_load_explicit(&system->main_deque.top, memory_order_relaxed) <
	       atomic_load_explicit(&system->main_deque.bottom, memory_order_relaxed);
}

static DWORD WINAPI rg_worker_main(LPVOID parameter)
{
	rg_worker *self = (rg_worker *)parameter;
	rg_job_system *system = self->system;
	rg_task task;

	rg_tls_worker_system = system;

	for (;;) {
		if (rg_job_try_run(system, &self->deque, self->index, self->current_group, &task)) {
			self->current_group = task.group;
			rg_job_execute(system, task);
			continue;
		}
		if (atomic_load_explicit(&system->stop, memory_order_acquire)) {
			break;
		}
		if (!rg_worker_has_work(system, self)) {
			rg_park_sleep(&self->park);
		}
	}

	rg_tls_worker_system = NULL;
	rg_scratch_shutdown_thread();
	return 0;
}

/* --- submission --- */

static rg_worker *rg_worker_for_submitter(rg_job_system *system)
{
	uint32_t index;

	if (rg_tls_worker_system == system) {
		DWORD id = GetCurrentThreadId();

		for (index = 0; index < system->worker_count; index++) {
			if (system->workers[index].thread_id == id) {
				return &system->workers[index];
			}
		}
	}
	return NULL;
}

static rg_deque *rg_job_own_deque(rg_job_system *system)
{
	rg_worker *self = rg_worker_for_submitter(system);

	if (self) {
		return &self->deque;
	}
	if (rg_job_is_creator(system)) {
		return &system->main_deque;
	}
	return NULL;
}

static void rg_job_submit(rg_job_system *system, rg_job_desc desc)
{
	rg_task task;
	rg_worker *self;

	task.function = desc.function;
	task.data = desc.data;
	task.counter = desc.counter;
	task.group = desc.group;

	if (!task.function) {
		/* Nothing to run. The counter still has to see a completion or a waiter
		   would hang forever, but this job never entered the outstanding count, so
		   the accounting must not be touched. */
		if (task.counter) {
			rg_counter_decrement(task.counter);
		}
		return;
	}

	atomic_fetch_add_explicit(&system->outstanding, 1, memory_order_acq_rel);
	atomic_fetch_add_explicit(&system->submitted, 1, memory_order_relaxed);

	self = rg_worker_for_submitter(system);
	if (self) {
		if (!rg_deque_push(&self->deque, task)) {
			rg_job_execute(system, task);
			return;
		}
		rg_job_wake_one(system, NULL);
		return;
	}

	if (rg_job_is_creator(system)) {
		if (!rg_deque_push(&system->main_deque, task)) {
			rg_job_execute(system, task);
			return;
		}
		rg_job_wake_one(system, NULL);
		return;
	}

	/* Any other thread: the injector, shared by everyone who is not a worker. */
	if (!rg_injector_push(system, task)) {
		rg_job_execute(system, task);
		return;
	}
	rg_job_wake_one(system, NULL);
}

void rg_job_run(rg_job_system *system, rg_job_desc desc)
{
	if (!system) {
		if (desc.function) {
			desc.function(desc.data);
		}
		return;
	}
	rg_job_submit(system, desc);
}

void rg_job_run_many(rg_job_system *system, const rg_job_desc *descs, uint32_t count)
{
	uint32_t index;

	for (index = 0; index < count; index++) {
		rg_job_run(system, descs[index]);
	}
}

/* --- waiting --- */

bool rg_job_is_worker(const rg_job_system *system)
{
	return system != NULL && rg_tls_worker_system == system;
}

void rg_job_counter_wait(rg_job_system *system, rg_job_counter *counter)
{
	bool can_help;
	bool may_block;

	if (!system || !counter) {
		return;
	}

	can_help = rg_job_can_help(system) || system->worker_count == 0;
	/* A worker must never block: it is part of the pool that would have to make
	   progress. The creator may park briefly because the final decrement wakes it
	   straight through the counter's own condition variable. */
	may_block = !rg_job_is_worker(system) && system->worker_count > 0;

	for (;;) {
		uint32_t pending = atomic_load_explicit(&counter->pending, memory_order_acquire);
		rg_task task;

		if (pending == 0) {
			return;
		}

		if (rg_job_try_run(system, rg_job_own_deque(system), 0, RG_JOB_GROUP_ANY, &task)) {
			rg_job_execute(system, task);
			continue;
		}

		if (!can_help) {
			atomic_fetch_add_explicit(&system->waited, 1, memory_order_relaxed);
			AcquireSRWLockExclusive(&counter->lock);
			if (atomic_load_explicit(&counter->pending, memory_order_acquire) != 0) {
				SleepConditionVariableSRW(&counter->wake, &counter->lock, 4, 0);
			}
			ReleaseSRWLockExclusive(&counter->lock);
			continue;
		}

		if (may_block) {
			atomic_fetch_add_explicit(&system->waited, 1, memory_order_relaxed);
			AcquireSRWLockExclusive(&counter->lock);
			if (atomic_load_explicit(&counter->pending, memory_order_acquire) != 0) {
				SleepConditionVariableSRW(&counter->wake, &counter->lock,
							  RG_JOB_PARK_TIMEOUT_MS, 0);
			}
			ReleaseSRWLockExclusive(&counter->lock);
			continue;
		}

		SwitchToThread();
	}
}

void rg_job_wait_all(rg_job_system *system)
{
	if (!system) {
		return;
	}

	while (atomic_load_explicit(&system->outstanding, memory_order_acquire) != 0) {
		rg_task task;

		if (rg_job_try_run(system, rg_job_own_deque(system), 0, RG_JOB_GROUP_ANY, &task)) {
			rg_job_execute(system, task);
			continue;
		}
		SwitchToThread();
	}
}

void rg_job_system_wait_idle(rg_job_system *system)
{
	rg_job_wait_all(system);
}

/* --- parallel for --- */

typedef struct {
	rg_job_range_fn function;
	void *data;
	uint32_t count;
	uint32_t batch_size;
	uint32_t batch_count;
	_Atomic uint32_t next_batch;
} rg_parallel_state;

static void rg_parallel_worker(void *data)
{
	rg_parallel_state *state = (rg_parallel_state *)data;

	for (;;) {
		uint32_t batch =
			atomic_fetch_add_explicit(&state->next_batch, 1, memory_order_relaxed);
		uint64_t begin;
		uint64_t end;

		if (batch >= state->batch_count) {
			return;
		}

		begin = (uint64_t)batch * state->batch_size;
		end = begin + state->batch_size;
		if (end > state->count) {
			end = state->count;
		}
		state->function(state->data, (uint32_t)begin, (uint32_t)end);
	}
}

void rg_job_parallel_for(rg_job_system *system, uint32_t count, uint32_t batch_size,
			 rg_job_range_fn function, void *data)
{
	rg_parallel_state state;
	rg_job_counter *counter;
	uint32_t chunks;
	uint32_t index;

	if (!function || count == 0) {
		return;
	}
	if (batch_size == 0) {
		batch_size = 1;
	}
	if (!system || system->worker_count == 0 || count == 1) {
		function(data, 0, count);
		return;
	}

	state.function = function;
	state.data = data;
	state.count = count;
	state.batch_size = batch_size;
	state.batch_count = (count + batch_size - 1) / batch_size;
	atomic_store_explicit(&state.next_batch, 0, memory_order_relaxed);

	chunks = state.batch_count;
	if (chunks > system->worker_count + 1) {
		chunks = system->worker_count + 1;
	}

	/* One counter for the helpers plus this thread's own share. The state lives
	   on this stack frame and the wait below keeps it alive. */
	counter = rg_job_counter_create(system, chunks);
	if (!counter) {
		function(data, 0, count);
		return;
	}

	for (index = 0; index + 1 < chunks; index++) {
		rg_job_desc desc;

		desc.function = rg_parallel_worker;
		desc.data = &state;
		desc.group = RG_JOB_GROUP_ANY;
		desc.counter = counter;
		rg_job_submit(system, desc);
	}

	/* The calling thread takes a share instead of only supervising. It retires a
	   counter unit but is not a submitted job, so it must not touch the pool's
	   outstanding count: doing that would let wait_all return with work queued. */
	rg_parallel_worker(&state);
	rg_counter_decrement(counter);

	rg_job_counter_wait(system, counter);
	rg_job_counter_release(system, counter);
}

/* --- lifecycle --- */

rg_job_system *rg_job_system_create(uint32_t worker_count)
{
	rg_job_system *system;
	SYSTEM_INFO info;
	uint32_t index;

	if (worker_count == 0) {
		GetSystemInfo(&info);
		worker_count = info.dwNumberOfProcessors > 1 ? info.dwNumberOfProcessors - 1 : 0;
	}
	if (worker_count > RG_JOB_MAX_WORKERS) {
		worker_count = RG_JOB_MAX_WORKERS;
	}

	system = rg_malloc(sizeof(*system));
	if (!system) {
		return NULL;
	}

	if (!rg_deque_init(&system->main_deque)) {
		rg_free(system);
		return NULL;
	}

	system->creator_thread_id = GetCurrentThreadId();
	atomic_store_explicit(&system->stop, 0, memory_order_relaxed);
	atomic_store_explicit(&system->outstanding, 0, memory_order_relaxed);
	InitializeCriticalSection(&system->injector_lock);
	InitializeSRWLock(&system->counter_lock);

	system->counter_count = RG_JOB_MAX_COUNTERS;
	system->counter_free = NULL;
	for (index = RG_JOB_MAX_COUNTERS; index > 0; index--) {
		rg_job_counter *counter = &system->counters[index - 1];

		counter->index = index - 1;
		counter->refs = 0;
		atomic_store_explicit(&counter->pending, 0, memory_order_relaxed);
		InitializeSRWLock(&counter->lock);
		InitializeConditionVariable(&counter->wake);
		counter->next_free = system->counter_free;
		system->counter_free = counter;
	}

	for (index = 0; index < worker_count; index++) {
		rg_worker *worker = &system->workers[index];

		worker->system = system;
		worker->index = index;
		worker->current_group = RG_JOB_GROUP_ANY;
		if (!rg_deque_init(&worker->deque)) {
			break;
		}
		rg_park_init(&worker->park);
		/* Published before the thread starts: a worker reads the count while it
		   looks for work, and uses its index as the steal rotation origin. */
		system->worker_count = index + 1;
		worker->thread = CreateThread(NULL, 0, rg_worker_main, worker, 0, &worker->thread_id);
		if (!worker->thread) {
			system->worker_count = index;
			rg_deque_free(&worker->deque);
			break;
		}
	}

	return system;
}

void rg_job_system_destroy(rg_job_system *system)
{
	uint32_t index;

	if (!system) {
		return;
	}

	rg_job_wait_all(system);

	atomic_store_explicit(&system->stop, 1, memory_order_seq_cst);
	for (index = 0; index < system->worker_count; index++) {
		rg_worker_wake(&system->workers[index]);
	}

	for (index = 0; index < system->worker_count; index++) {
		rg_worker *worker = &system->workers[index];

		if (worker->thread) {
			WaitForSingleObject(worker->thread, INFINITE);
			CloseHandle(worker->thread);
		}
		rg_deque_free(&worker->deque);
	}

	DeleteCriticalSection(&system->injector_lock);
	rg_deque_free(&system->main_deque);
	rg_free(system);
}

uint32_t rg_job_worker_count(const rg_job_system *system)
{
	return system ? system->worker_count : 0;
}

rg_job_stats rg_job_get_stats(const rg_job_system *system)
{
	rg_job_stats stats = { 0, 0, 0, 0, 0 };

	if (!system) {
		return stats;
	}

	stats.submitted = atomic_load_explicit(&system->submitted, memory_order_relaxed);
	stats.completed = atomic_load_explicit(&system->completed, memory_order_relaxed);
	stats.outstanding = atomic_load_explicit(&system->outstanding, memory_order_relaxed);
	stats.stolen = atomic_load_explicit(&system->stolen, memory_order_relaxed);
	stats.waited = atomic_load_explicit(&system->waited, memory_order_relaxed);
	return stats;
}
