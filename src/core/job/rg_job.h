#ifndef RG_CORE_JOB_H
#define RG_CORE_JOB_H

/* Job system.
 *
 * One pool of worker threads (hardware_concurrency - 1, plus whoever calls
 * rg_job_wait_* on the main thread, which does work instead of idling).
 * Work-stealing means a job is always safe to submit from inside a job.
 *
 * Threading rules the whole engine obeys:
 *  - The main thread owns everything device-facing: D3D11, DXGI, WASAPI, and the
 *    Win32 message queue. Jobs never touch a device.
 *  - Jobs may generate CPU-side data (math, meshes, textures, terrain, audio
 *    samples, path/behaviour ticks) and are the only correct place for work that
 *    would otherwise stall a frame.
 *  - Gameplay simulation runs on a fixed step on the main thread in this
 *    foundation; the job system is wired in so the five feature threads can move
 *    independent systems (drone flight, alien swarms, terrain LOD) onto it
 *    without changing this layer.
 *  - A job function must not allocate from the heap. Use the thread scratch.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_mem.h"

#define RG_JOB_MAX_WORKERS 31
#define RG_JOB_MAX_DEPS 4

typedef struct rg_job_system rg_job_system;
typedef struct rg_job_counter rg_job_counter;

/* A unit of work. The tuple (function, data, scratch) is the whole contract. */
typedef void (*rg_job_fn)(void *data);
typedef void (*rg_job_range_fn)(void *data, uint32_t begin, uint32_t end);

typedef struct {
	rg_job_fn function;
	void *data;
	/* Optional: pin the job to a group of workers so two systems never starve
	   each other. RG_JOB_GROUP_ANY means "wherever". */
	uint32_t group;
	/* Fires when the job finishes. May be NULL. */
	rg_job_counter *counter;
} rg_job_desc;

enum {
	RG_JOB_GROUP_ANY = 0,
	RG_JOB_GROUP_GAMEPLAY = 1,
	RG_JOB_GROUP_ASSET = 2,
	RG_JOB_GROUP_AUDIO = 3,
	RG_JOB_GROUP_COUNT
};

/* worker_count of 0 means hardware_concurrency - 1. */
rg_job_system *rg_job_system_create(uint32_t worker_count);
void rg_job_system_destroy(rg_job_system *system);
/* Must be called with no jobs outstanding. */
void rg_job_system_wait_idle(rg_job_system *system);
uint32_t rg_job_worker_count(const rg_job_system *system);

/* Counters count down to zero and wake their waiters. They are pooled, so every
   counter from rg_job_counter_create must be handed back with
   rg_job_counter_release, which is also what returns it to the pool; a counter
   that is never released leaks a pool slot (there are 4096) and parallel_for
   silently falls back to running inline once they run out. */
rg_job_counter *rg_job_counter_create(rg_job_system *system, uint32_t initial);
void rg_job_counter_add(rg_job_system *system, rg_job_counter *counter, uint32_t count);
/* Blocks the calling thread, which runs jobs while it waits. */
void rg_job_counter_wait(rg_job_system *system, rg_job_counter *counter);
bool rg_job_counter_done(const rg_job_counter *counter);
uint32_t rg_job_counter_value(const rg_job_counter *counter);
void rg_job_counter_release(rg_job_system *system, rg_job_counter *counter);

void rg_job_run(rg_job_system *system, rg_job_desc desc);
void rg_job_run_many(rg_job_system *system, const rg_job_desc *descs, uint32_t count);
/* Splits [0, count) into batches and runs them in parallel. count 0 does nothing;
   count 1 runs inline on the calling thread. Returns once every batch finished. */
void rg_job_parallel_for(rg_job_system *system, uint32_t count, uint32_t batch_size,
			 rg_job_range_fn function, void *data);
/* Waits for every job submitted so far, running work on this thread meanwhile. */
void rg_job_wait_all(rg_job_system *system);

typedef struct {
	uint64_t submitted;
	uint64_t completed;
	/* Jobs accepted but not finished yet; zero at rest. */
	uint64_t outstanding;
	uint64_t stolen;
	uint64_t waited;
} rg_job_stats;

rg_job_stats rg_job_get_stats(const rg_job_system *system);

/* True when the caller is a worker thread of this system (so it must not block). */
bool rg_job_is_worker(const rg_job_system *system);

#endif
