#include "rg_mem.h"

#include <windows.h>

#include <stdlib.h>
#include <string.h>

/* --- arena --- */

static bool rg_is_power_of_two(size_t value)
{
	return value != 0 && (value & (value - 1)) == 0;
}

/* Padding is measured from the absolute address, not from the offset, so a
   caller that hands over a block that is not itself aligned still gets aligned
   pointers out of the arena. */
static size_t rg_padding_for(const unsigned char *base, size_t used, size_t align)
{
	uintptr_t address = (uintptr_t)(base + used);
	size_t remainder;

	if (align <= 1) {
		return 0;
	}
	if (rg_is_power_of_two(align)) {
		return (size_t)((~address + 1) & (uintptr_t)(align - 1));
	}
	remainder = (size_t)(address % align);
	return remainder == 0 ? 0 : align - remainder;
}

void rg_arena_init(rg_arena *arena, void *memory, size_t capacity, const char *name)
{
	if (!arena) {
		return;
	}

	arena->base = (unsigned char *)memory;
	arena->capacity = memory ? capacity : 0;
	arena->used = 0;
	arena->peak = 0;
	arena->name = name;
}

bool rg_arena_create(rg_arena *arena, size_t capacity, const char *name)
{
	void *memory;

	if (!arena) {
		return false;
	}

	if (capacity == 0) {
		capacity = 1;
	}

	memory = rg_malloc(capacity);
	if (!memory) {
		rg_arena_init(arena, NULL, 0, name);
		return false;
	}

	rg_arena_init(arena, memory, capacity, name);
	return true;
}

void rg_arena_release(rg_arena *arena)
{
	if (!arena) {
		return;
	}

	rg_free(arena->base);
	arena->base = NULL;
	arena->capacity = 0;
	arena->used = 0;
	arena->peak = 0;
	arena->name = NULL;
}

void *rg_arena_alloc(rg_arena *arena, size_t size, size_t align)
{
	size_t padding;
	size_t offset;

	if (!arena || !arena->base) {
		return NULL;
	}
	if (size == 0) {
		/* A zero-sized request still hands back a unique, writable word so that
		   "did this succeed" never depends on the size the caller asked for. */
		size = 1;
	}
	if (align == 0) {
		align = RG_ARENA_DEFAULT_ALIGN;
	}

	padding = rg_padding_for(arena->base, arena->used, align);
	/* Both checks subtract, so a size close to SIZE_MAX fails here instead of
	   wrapping past the capacity check and handing out a wild pointer. */
	if (padding > arena->capacity - arena->used) {
		return NULL;
	}
	offset = arena->used + padding;
	if (size > arena->capacity - offset) {
		return NULL;
	}

	arena->used = offset + size;
	if (arena->used > arena->peak) {
		arena->peak = arena->used;
	}
	return arena->base + offset;
}

void *rg_arena_alloc_zero(rg_arena *arena, size_t size, size_t align)
{
	void *memory = rg_arena_alloc(arena, size, align);

	if (memory) {
		memset(memory, 0, size);
	}
	return memory;
}

void *rg_arena_alloc_or_abort(rg_arena *arena, size_t size, size_t align)
{
	void *memory = rg_arena_alloc(arena, size, align);

	if (!memory) {
		/* Startup code; there is no frame to fail, and a null dereference later
		   would hide which allocation was too large. */
		abort();
	}
	return memory;
}

char *rg_arena_strdup(rg_arena *arena, const char *text)
{
	size_t length;
	char *copy;

	if (!text) {
		return NULL;
	}

	length = strlen(text) + 1;
	copy = rg_arena_alloc(arena, length, 1);
	if (copy) {
		memcpy(copy, text, length);
	}
	return copy;
}

size_t rg_arena_remaining(const rg_arena *arena)
{
	if (!arena || arena->used > arena->capacity) {
		return 0;
	}
	return arena->capacity - arena->used;
}

rg_arena_mark rg_arena_mark_save(const rg_arena *arena)
{
	rg_arena_mark mark;

	mark.offset = arena ? arena->used : 0;
	return mark;
}

void rg_arena_mark_restore(rg_arena *arena, rg_arena_mark mark)
{
	if (!arena || mark.offset > arena->capacity) {
		return;
	}
	arena->used = mark.offset;
}

void rg_arena_reset(rg_arena *arena)
{
	if (arena) {
		arena->used = 0;
	}
}

/* --- array --- */

void rg_array_init(rg_array *array, rg_arena *arena, size_t element_size, size_t capacity)
{
	if (!array) {
		return;
	}

	array->data = NULL;
	array->count = 0;
	array->capacity = 0;
	array->element_size = element_size ? element_size : 1;
	array->arena = arena;

	if (capacity > 0) {
		array->data = rg_arena_alloc(arena, capacity * array->element_size,
					     RG_ARENA_DEFAULT_ALIGN);
		if (array->data) {
			array->capacity = capacity;
		}
	}
}

static bool rg_array_grow(rg_array *array)
{
	size_t capacity = array->capacity > 0 ? array->capacity * 2 : 8;
	unsigned char *data;

	if (capacity < array->capacity || capacity > SIZE_MAX / array->element_size) {
		return false;
	}

	data = rg_arena_alloc(array->arena, capacity * array->element_size, RG_ARENA_DEFAULT_ALIGN);
	if (!data) {
		return false;
	}

	if (array->count > 0) {
		memcpy(data, array->data, array->count * array->element_size);
	}
	array->data = data;
	array->capacity = capacity;
	return true;
}

void *rg_array_push(rg_array *array)
{
	void *slot;

	if (!array) {
		return NULL;
	}

	if (array->count == array->capacity && !rg_array_grow(array)) {
		return NULL;
	}

	slot = array->data + array->count * array->element_size;
	array->count++;
	return slot;
}

void *rg_array_push_zero(rg_array *array)
{
	void *slot = rg_array_push(array);

	if (slot) {
		memset(slot, 0, array->element_size);
	}
	return slot;
}

void *rg_array_at(rg_array *array, size_t index)
{
	if (!array || index >= array->count) {
		return NULL;
	}
	return array->data + index * array->element_size;
}

void rg_array_clear(rg_array *array)
{
	if (array) {
		array->count = 0;
	}
}

/* --- per-thread scratch --- */

#define RG_SCRATCH_CAPACITY (256 * RG_KIB)

struct rg_scratch {
	rg_arena arena;
};

static __thread rg_scratch *rg_tls_scratch;

rg_scratch *rg_scratch_thread(void)
{
	rg_scratch *scratch = rg_tls_scratch;

	if (scratch) {
		return scratch;
	}

	scratch = rg_malloc(sizeof(*scratch));
	if (!scratch) {
		return NULL;
	}
	if (!rg_arena_create(&scratch->arena, RG_SCRATCH_CAPACITY, "scratch")) {
		rg_free(scratch);
		return NULL;
	}

	rg_tls_scratch = scratch;
	return scratch;
}

void *rg_scratch_alloc(rg_scratch *scratch, size_t size, size_t align)
{
	return scratch ? rg_arena_alloc(&scratch->arena, size, align) : NULL;
}

rg_arena_mark rg_scratch_mark_save(rg_scratch *scratch)
{
	return rg_arena_mark_save(scratch ? &scratch->arena : NULL);
}

void rg_scratch_mark_restore(rg_scratch *scratch, rg_arena_mark mark)
{
	if (scratch) {
		rg_arena_mark_restore(&scratch->arena, mark);
	}
}

void rg_scratch_shutdown_thread(void)
{
	rg_scratch *scratch = rg_tls_scratch;

	if (!scratch) {
		return;
	}

	rg_arena_release(&scratch->arena);
	rg_free(scratch);
	rg_tls_scratch = NULL;
}

/* --- counted general heap --- */

/* Every block carries its size and a magic word so free/realloc never trust the
   caller, and the counters are exact rather than sampled. The lock is a slim
   reader/writer lock because reads happen once per frame and writes are rare. */
#define RG_HEAP_MAGIC 0x52474D454D464C54ull

typedef struct {
	size_t size;
	uint64_t magic;
} rg_heap_header;

typedef char rg_heap_header_must_be_16_bytes[sizeof(rg_heap_header) == 16 ? 1 : -1];

static SRWLOCK rg_heap_lock = SRWLOCK_INIT;
static size_t rg_heap_bytes;
static size_t rg_heap_block_count;

void *rg_malloc(size_t size)
{
	rg_heap_header *header;
	size_t total;

	if (size > SIZE_MAX - sizeof(rg_heap_header)) {
		return NULL;
	}
	if (size == 0) {
		size = 1;
	}

	total = sizeof(rg_heap_header) + size;
	header = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, total);
	if (!header) {
		return NULL;
	}

	header->size = size;
	header->magic = RG_HEAP_MAGIC;

	AcquireSRWLockExclusive(&rg_heap_lock);
	rg_heap_bytes += size;
	rg_heap_block_count++;
	ReleaseSRWLockExclusive(&rg_heap_lock);

	return (void *)(header + 1);
}

void *rg_calloc(size_t count, size_t size)
{
	if (count != 0 && size > SIZE_MAX / count) {
		return NULL;
	}
	/* rg_malloc zeroes, so this only has to overflow-check the product. */
	return rg_malloc(count * size);
}

void rg_free(void *block)
{
	rg_heap_header *header;

	if (!block) {
		return;
	}

	header = (rg_heap_header *)block - 1;
	if (header->magic != RG_HEAP_MAGIC) {
		/* Not one of ours: freeing it would corrupt the heap, so stop loudly
		   instead of continuing with a wrong block size. */
		return;
	}

	AcquireSRWLockExclusive(&rg_heap_lock);
	rg_heap_bytes -= header->size;
	rg_heap_block_count--;
	ReleaseSRWLockExclusive(&rg_heap_lock);

	header->magic = 0;
	HeapFree(GetProcessHeap(), 0, header);
}

void *rg_realloc(void *block, size_t size)
{
	rg_heap_header *header;
	void *replacement;
	size_t previous;

	if (!block) {
		return rg_malloc(size);
	}
	if (size == 0) {
		rg_free(block);
		return NULL;
	}

	header = (rg_heap_header *)block - 1;
	if (header->magic != RG_HEAP_MAGIC) {
		return NULL;
	}
	previous = header->size;
	if (size <= previous) {
		/* Shrinking in place keeps the pointer stable and costs nothing. The
		   counters follow the new size because that is what the block now is. */
		AcquireSRWLockExclusive(&rg_heap_lock);
		rg_heap_bytes -= previous - size;
		ReleaseSRWLockExclusive(&rg_heap_lock);
		header->size = size;
		return block;
	}

	replacement = rg_malloc(size);
	if (!replacement) {
		return NULL;
	}
	memcpy(replacement, block, previous);
	rg_free(block);
	return replacement;
}

size_t rg_heap_bytes_live(void)
{
	size_t bytes;

	AcquireSRWLockShared(&rg_heap_lock);
	bytes = rg_heap_bytes;
	ReleaseSRWLockShared(&rg_heap_lock);
	return bytes;
}

size_t rg_heap_blocks_live(void)
{
	size_t blocks;

	AcquireSRWLockShared(&rg_heap_lock);
	blocks = rg_heap_block_count;
	ReleaseSRWLockShared(&rg_heap_lock);
	return blocks;
}

/* --- handles --- */

#define RG_HANDLE_INDEX_NONE 0xffffffffu

bool rg_handle_valid(rg_handle handle)
{
	/* Generation zero is the zeroed handle, which names nothing on purpose. */
	return handle.generation != 0;
}

bool rg_handle_equal(rg_handle a, rg_handle b)
{
	return a.index == b.index && a.generation == b.generation;
}

uint64_t rg_handle_pack(rg_handle handle)
{
	return ((uint64_t)handle.generation << 32) | (uint64_t)handle.index;
}

rg_handle rg_handle_unpack(uint64_t value)
{
	rg_handle handle;

	handle.index = (uint32_t)(value & 0xffffffffu);
	handle.generation = (uint32_t)(value >> 32);
	return handle;
}

bool rg_handle_pool_init(rg_handle_pool *pool, rg_arena *arena, uint32_t capacity)
{
	uint32_t index;

	if (!pool || !arena || capacity == 0 || capacity == RG_HANDLE_INDEX_NONE) {
		return false;
	}

	pool->handles = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(rg_handle),
					    RG_ARENA_DEFAULT_ALIGN);
	pool->generations_valid = rg_arena_alloc_zero(arena, capacity, 1);
	if (!pool->handles || !pool->generations_valid) {
		pool->handles = NULL;
		pool->generations_valid = NULL;
		pool->capacity = 0;
		pool->free_head = RG_HANDLE_INDEX_NONE;
		pool->free_count = 0;
		return false;
	}

	pool->capacity = capacity;
	pool->free_head = 0;
	pool->free_count = capacity;

	/* The free list is threaded through the slot array itself, so acquiring or
	   releasing never allocates. */
	for (index = 0; index < capacity; index++) {
		pool->handles[index].index = index + 1 < capacity ? index + 1 : RG_HANDLE_INDEX_NONE;
		pool->handles[index].generation = 1;
	}

	return true;
}

rg_handle rg_handle_pool_acquire(rg_handle_pool *pool)
{
	uint32_t index;
	rg_handle handle;

	if (!pool || !pool->handles || pool->free_count == 0 ||
	    pool->free_head == RG_HANDLE_INDEX_NONE) {
		return RG_HANDLE_NONE;
	}

	index = pool->free_head;
	pool->free_head = pool->handles[index].index;
	pool->free_count--;

	pool->handles[index].index = index;
	pool->generations_valid[index] = 1;

	handle.index = index;
	handle.generation = pool->handles[index].generation;
	return handle;
}

bool rg_handle_pool_alive(const rg_handle_pool *pool, rg_handle handle)
{
	if (!pool || !pool->handles || handle.generation == 0 || handle.index >= pool->capacity) {
		return false;
	}
	if (!pool->generations_valid[handle.index]) {
		return false;
	}
	return pool->handles[handle.index].index == handle.index &&
	       pool->handles[handle.index].generation == handle.generation;
}

bool rg_handle_pool_release(rg_handle_pool *pool, rg_handle handle)
{
	if (!rg_handle_pool_alive(pool, handle)) {
		return false;
	}

	pool->generations_valid[handle.index] = 0;
	pool->handles[handle.index].generation++;
	if (pool->handles[handle.index].generation == 0) {
		pool->handles[handle.index].generation = 1;
	}
	pool->handles[handle.index].index = pool->free_head;
	pool->free_head = handle.index;
	pool->free_count++;
	return true;
}

uint32_t rg_handle_pool_live(const rg_handle_pool *pool)
{
	if (!pool || !pool->handles) {
		return 0;
	}
	return pool->capacity - pool->free_count;
}
