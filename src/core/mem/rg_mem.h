#ifndef RG_CORE_MEM_H
#define RG_CORE_MEM_H

/* Memory model.
 *
 * Three kinds of allocation exist, and nothing else is allowed:
 *
 *  - Arenas own memory for a subsystem's whole lifetime. Bump-allocated,
 *    aligned, never individually freed. Subsystems get one at start-up.
 *  - Scratch is a per-thread stack arena for temporaries inside a frame or a
 *    job. Save the mark, allocate, restore the mark. Never keep a scratch
 *    pointer past the restore.
 *  - The general heap (rg_malloc/rg_free) is for anything that genuinely has to
 *    be freed individually, and it counts what it hands out so leaks are
 *    visible in the log and in tests.
 *
 * Forbidden in hot paths (per frame, per entity, per pixel, per job):
 *  - malloc/free/calloc/realloc or any wrapper of them;
 *  - scratch allocations that are not restored;
 *  - string formatting into heap buffers (log at most, never per entity).
 * Anything that must grow per frame is preallocated at load and reused.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RG_ARENA_ALIGN 16u
#define RG_ARENA_DEFAULT_ALIGN ((size_t)RG_ARENA_ALIGN)
#define RG_KIB ((size_t)1024)
#define RG_MIB ((size_t)(1024 * 1024))
#define RG_GIB ((size_t)(1024 * 1024 * 1024))

typedef struct {
	unsigned char *base;
	size_t capacity;
	size_t used;
	size_t peak;
	const char *name;
} rg_arena;

typedef struct {
	size_t offset;
} rg_arena_mark;

/* Bytes, not objects. A size of 0 still reserves on word for a non-NULL result. */
void rg_arena_init(rg_arena *arena, void *memory, size_t capacity, const char *name);
/* Backs an arena from the heap. Owner must call rg_arena_release when done. */
bool rg_arena_create(rg_arena *arena, size_t capacity, const char *name);
void rg_arena_release(rg_arena *arena);
void *rg_arena_alloc(rg_arena *arena, size_t size, size_t align);
void *rg_arena_alloc_zero(rg_arena *arena, size_t size, size_t align);
/* Allocates without checking for overflow; for startup code only. */
void *rg_arena_alloc_or_abort(rg_arena *arena, size_t size, size_t align);
char *rg_arena_strdup(rg_arena *arena, const char *text);
size_t rg_arena_remaining(const rg_arena *arena);
rg_arena_mark rg_arena_mark_save(const rg_arena *arena);
void rg_arena_mark_restore(rg_arena *arena, rg_arena_mark mark);
void rg_arena_reset(rg_arena *arena);

/* A growable array living in an arena: pushing past the capacity copies into a
   fresh, doubled block and abandons the old one (the arena reclaims it on reset). */
typedef struct {
	unsigned char *data;
	size_t count;
	size_t capacity;
	size_t element_size;
	rg_arena *arena;
} rg_array;

void rg_array_init(rg_array *array, rg_arena *arena, size_t element_size, size_t capacity);
void *rg_array_push(rg_array *array);
void *rg_array_push_zero(rg_array *array);
void *rg_array_at(rg_array *array, size_t index);
void rg_array_clear(rg_array *array);

/* Per-thread scratch. Each thread owns one; rg_scratch_get lazily allocates it
   from the heap on first use in that thread. */
typedef struct rg_scratch rg_scratch;

rg_scratch *rg_scratch_thread(void);
void *rg_scratch_alloc(rg_scratch *scratch, size_t size, size_t align);
rg_arena_mark rg_scratch_mark_save(rg_scratch *scratch);
void rg_scratch_mark_restore(rg_scratch *scratch, rg_arena_mark mark);
void rg_scratch_shutdown_thread(void);

/* General heap, counted per process. Zero-initialised, 16-byte aligned. */
void *rg_malloc(size_t size);
void *rg_calloc(size_t count, size_t size);
void *rg_realloc(void *block, size_t size);
void rg_free(void *block);
/* Live bytes and live block count, for the frame log and leak tests. */
size_t rg_heap_bytes_live(void);
size_t rg_heap_blocks_live(void);

/* Generational handle: index names a slot, generation invalidates stale copies.
   A zeroed handle never refers to anything. */
typedef struct {
	uint32_t index;
	uint32_t generation;
} rg_handle;

#define RG_HANDLE_NONE ((rg_handle){ 0u, 0u })

bool rg_handle_valid(rg_handle handle);
bool rg_handle_equal(rg_handle a, rg_handle b);
uint64_t rg_handle_pack(rg_handle handle);
rg_handle rg_handle_unpack(uint64_t value);

/* Fixed-capacity slot table with generational validity. Element storage is
   supplied by the caller, so no allocation ever happens after init. */
typedef struct {
	rg_handle *handles;
	unsigned char *generations_valid;
	uint32_t capacity;
	uint32_t free_head;
	uint32_t free_count;
} rg_handle_pool;

bool rg_handle_pool_init(rg_handle_pool *pool, rg_arena *arena, uint32_t capacity);
rg_handle rg_handle_pool_acquire(rg_handle_pool *pool);
bool rg_handle_pool_release(rg_handle_pool *pool, rg_handle handle);
bool rg_handle_pool_alive(const rg_handle_pool *pool, rg_handle handle);
uint32_t rg_handle_pool_live(const rg_handle_pool *pool);

/* Host-endian byte helpers; the asset and network code both need them. */
static inline uint16_t rg_read_u16(const void *p)
{
	const unsigned char *b = (const unsigned char *)p;
	return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static inline uint32_t rg_read_u32(const void *p)
{
	const unsigned char *b = (const unsigned char *)p;
	return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) |
	       ((uint32_t)b[3] << 24);
}

#endif
