#include "harness.h"

#include <stdint.h>
#include <string.h>

#include <windows.h>

#include "rg_mem.h"
#include "tests.h"

static unsigned char g_arena_memory[8192];

static DWORD WINAPI scratch_probe(LPVOID parameter)
{
	rg_scratch **out = (rg_scratch **)parameter;
	rg_scratch *scratch = rg_scratch_thread();

	if (scratch) {
		rg_arena_mark mark = rg_scratch_mark_save(scratch);
		void *block = rg_scratch_alloc(scratch, 128, RG_ARENA_DEFAULT_ALIGN);

		*out = block ? scratch : NULL;
		rg_scratch_mark_restore(scratch, mark);
	}
	/* The documented way out of a thread: without it the arena outlives the
	   thread and shows up as a leak. */
	rg_scratch_shutdown_thread();
	return 0;
}

RG_TEST(test_mem_arena)
{
	rg_arena arena;
	size_t used_before;
	size_t live_before;
	size_t blocks_before;
	void *first;
	void *second;
	char *copy;

	rg_arena_init(&arena, g_arena_memory, sizeof(g_arena_memory), "test");
	RG_CHECK(arena.base == g_arena_memory);
	RG_CHECK_INT(arena.capacity, sizeof(g_arena_memory));
	RG_CHECK_INT(rg_arena_remaining(&arena), sizeof(g_arena_memory));

	first = rg_arena_alloc(&arena, 16, 16);
	second = rg_arena_alloc(&arena, 8, 16);
	RG_CHECK(first == (void *)g_arena_memory);
	RG_CHECK(second != NULL);
	RG_CHECK((unsigned char *)second >= (unsigned char *)first + 16);
	RG_CHECK_INT(arena.peak, arena.used);

	/* Zeroed allocation really is zeroed. */
	{
		unsigned char *zeroed =
			rg_arena_alloc_zero(&arena, 64, RG_ARENA_DEFAULT_ALIGN);
		int index;
		int clean = 1;

		RG_CHECK(zeroed != NULL);
		for (index = 0; index < 64; index++) {
			if (zeroed[index] != 0) {
				clean = 0;
			}
		}
		RG_CHECK(clean);
	}

	copy = rg_arena_strdup(&arena, "robot");
	RG_CHECK(copy != NULL);
	RG_CHECK_STR(copy, "robot");
	RG_CHECK(rg_arena_strdup(&arena, NULL) == NULL);

	/* A zero-sized request still hands back a usable pointer. */
	used_before = arena.used;
	RG_CHECK(rg_arena_alloc(&arena, 0, 1) != NULL);
	RG_CHECK(arena.used > used_before);

	/* Overflow must fail and leave the arena exactly as it was. */
	used_before = arena.used;
	RG_CHECK(rg_arena_alloc(&arena, (size_t)-1, RG_ARENA_DEFAULT_ALIGN) == NULL);
	RG_CHECK_INT(arena.used, used_before);
	RG_CHECK(rg_arena_alloc(&arena, sizeof(g_arena_memory), RG_ARENA_DEFAULT_ALIGN) == NULL);
	RG_CHECK_INT(arena.used, used_before);

	/* Marks unwind allocations. */
	{
		rg_arena_mark mark = rg_arena_mark_save(&arena);

		RG_CHECK(rg_arena_alloc(&arena, 256, RG_ARENA_DEFAULT_ALIGN) != NULL);
		RG_CHECK(arena.used > mark.offset);
		rg_arena_mark_restore(&arena, mark);
		RG_CHECK_INT(arena.used, mark.offset);
	}

	rg_arena_reset(&arena);
	RG_CHECK_INT(arena.used, 0);
	RG_CHECK(arena.peak >= 16);
	RG_CHECK(rg_arena_remaining(&arena) == sizeof(g_arena_memory));

	/* Heap-backed arenas are visible in the counted heap and released again. */
	live_before = rg_heap_bytes_live();
	blocks_before = rg_heap_blocks_live();
	{
		rg_arena created;

		RG_CHECK(rg_arena_create(&created, 4096, "created"));
		RG_CHECK(rg_heap_bytes_live() >= live_before + 4096);
		RG_CHECK_INT(rg_heap_blocks_live(), blocks_before + 1);
		RG_CHECK(rg_arena_alloc(&created, 32, 8) != NULL);
		rg_arena_release(&created);
		RG_CHECK_INT(rg_heap_bytes_live(), live_before);
		RG_CHECK_INT(rg_heap_blocks_live(), blocks_before);
	}

	/* The general heap zeroes, grows, and accounts exactly. */
	{
		size_t bytes = rg_heap_bytes_live();
		size_t blocks = rg_heap_blocks_live();
		unsigned char *block = rg_malloc(48);
		unsigned char *grown;
		int index;
		int clean = 1;

		RG_CHECK(block != NULL);
		RG_CHECK_INT(rg_heap_bytes_live(), bytes + 48);
		RG_CHECK_INT(rg_heap_blocks_live(), blocks + 1);

		for (index = 0; index < 48; index++) {
			if (block[index] != 0) {
				clean = 0;
			}
		}
		RG_CHECK(clean);

		block[0] = 0xAB;
		block[47] = 0xCD;
		grown = rg_realloc(block, 96);
		RG_CHECK(grown != NULL);
		RG_CHECK_INT(grown[0], 0xAB);
		RG_CHECK_INT(grown[47], 0xCD);
		RG_CHECK_INT(grown[60], 0);
		RG_CHECK_INT(rg_heap_bytes_live(), bytes + 96);

		rg_free(grown);
		RG_CHECK_INT(rg_heap_bytes_live(), bytes);
		RG_CHECK_INT(rg_heap_blocks_live(), blocks);

		RG_CHECK(rg_malloc((size_t)-1) == NULL);
		RG_CHECK(rg_calloc(SIZE_MAX / 2, 8) == NULL);
		rg_free(NULL);
	}
}

RG_TEST(test_mem_arena_alignment)
{
	rg_arena arena;
	static const size_t alignments[] = { 1, 2, 4, 8, 16, 32, 64, 128, 256 };
	size_t index;

	rg_arena_init(&arena, g_arena_memory, sizeof(g_arena_memory), "align");

	for (index = 0; index < sizeof(alignments) / sizeof(alignments[0]); index++) {
		/* An odd-sized block first so the next allocation starts misaligned. */
		RG_CHECK(rg_arena_alloc(&arena, 3, 1) != NULL);
		{
			void *block = rg_arena_alloc(&arena, 24, alignments[index]);

			RG_CHECK(block != NULL);
			RG_CHECK(((uintptr_t)block % alignments[index]) == 0);
		}
	}

	/* Zero means the default 16-byte alignment. */
	RG_CHECK(rg_arena_alloc(&arena, 1, 1) != NULL);
	{
		void *block = rg_arena_alloc(&arena, 8, 0);

		RG_CHECK(block != NULL);
		RG_CHECK(((uintptr_t)block % RG_ARENA_ALIGN) == 0);
		RG_CHECK(((uintptr_t)block % 16) == 0);
	}

	/* Alignment beyond the remaining space fails rather than truncating. */
	{
		rg_arena small;

		rg_arena_init(&small, g_arena_memory, 32, "small");
		RG_CHECK(rg_arena_alloc(&small, 1, 1) != NULL);
		RG_CHECK(rg_arena_alloc(&small, 32, 32) == NULL);
		RG_CHECK_INT(small.used, 1);
	}
}

RG_TEST(test_mem_scratch)
{
	rg_scratch *scratch = rg_scratch_thread();
	rg_scratch *again = rg_scratch_thread();
	rg_arena_mark outer;
	rg_arena_mark inner;
	rg_scratch *other_thread_scratch = NULL;
	HANDLE thread;
	DWORD wait_result;

	RG_CHECK(scratch != NULL);
	RG_CHECK(scratch == again);

	outer = rg_scratch_mark_save(scratch);
	RG_CHECK(rg_scratch_alloc(scratch, 100, RG_ARENA_DEFAULT_ALIGN) != NULL);
	inner = rg_scratch_mark_save(scratch);
	RG_CHECK(rg_scratch_alloc(scratch, 4000, RG_ARENA_DEFAULT_ALIGN) != NULL);
	RG_CHECK(inner.offset > outer.offset);

	rg_scratch_mark_restore(scratch, inner);
	RG_CHECK_INT(rg_scratch_mark_save(scratch).offset, inner.offset);
	rg_scratch_mark_restore(scratch, outer);
	RG_CHECK_INT(rg_scratch_mark_save(scratch).offset, outer.offset);

	/* A second thread gets its own arena, not this one. */
	thread = CreateThread(NULL, 0, scratch_probe, &other_thread_scratch, 0, NULL);
	RG_CHECK(thread != NULL);
	wait_result = WaitForSingleObject(thread, 10000);
	CloseHandle(thread);
	RG_CHECK_INT(wait_result, WAIT_OBJECT_0);
	RG_CHECK(other_thread_scratch != NULL);
	RG_CHECK(other_thread_scratch != scratch);

	/* Shutting the thread's arena down and asking again rebuilds it. */
	rg_scratch_shutdown_thread();
	RG_CHECK(rg_scratch_thread() != NULL);
	rg_scratch_shutdown_thread();

	/* Shutting down twice is harmless, and a null scratch allocates nothing. */
	rg_scratch_shutdown_thread();
	RG_CHECK(rg_scratch_alloc(NULL, 16, 16) == NULL);
}

RG_TEST(test_mem_handles)
{
	rg_arena arena;
	rg_handle_pool pool;
	rg_handle handles[4];
	rg_handle reused;
	rg_handle stale;
	int index;

	rg_arena_init(&arena, g_arena_memory, sizeof(g_arena_memory), "handles");
	RG_CHECK(rg_handle_pool_init(&pool, &arena, 4));
	RG_CHECK_INT(rg_handle_pool_live(&pool), 0);

	for (index = 0; index < 4; index++) {
		handles[index] = rg_handle_pool_acquire(&pool);
		RG_CHECK(rg_handle_valid(handles[index]));
		RG_CHECK(rg_handle_pool_alive(&pool, handles[index]));
	}
	RG_CHECK_INT(rg_handle_pool_live(&pool), 4);
	RG_CHECK(!rg_handle_valid(rg_handle_pool_acquire(&pool)));

	RG_CHECK(handles[0].index != handles[1].index);
	RG_CHECK(rg_handle_equal(handles[2], handles[2]));
	RG_CHECK(!rg_handle_equal(handles[2], handles[3]));

	/* The zeroed handle never refers to anything. */
	RG_CHECK(!rg_handle_valid(RG_HANDLE_NONE));
	RG_CHECK(!rg_handle_pool_alive(&pool, RG_HANDLE_NONE));
	RG_CHECK(!rg_handle_pool_release(&pool, RG_HANDLE_NONE));

	/* Releasing invalidates the old value and reuses the slot with a new
	   generation, so a stale copy cannot resurrect the freed slot. */
	stale = handles[1];
	RG_CHECK(rg_handle_pool_release(&pool, handles[1]));
	RG_CHECK(!rg_handle_pool_alive(&pool, stale));
	RG_CHECK_INT(rg_handle_pool_live(&pool), 3);

	reused = rg_handle_pool_acquire(&pool);
	RG_CHECK(rg_handle_valid(reused));
	RG_CHECK_INT(reused.index, stale.index);
	RG_CHECK(reused.generation != stale.generation);
	RG_CHECK(rg_handle_pool_alive(&pool, reused));
	RG_CHECK(!rg_handle_pool_alive(&pool, stale));

	/* Releasing twice must not corrupt the free list. */
	RG_CHECK(rg_handle_pool_release(&pool, reused));
	RG_CHECK(!rg_handle_pool_release(&pool, reused));
	RG_CHECK_INT(rg_handle_pool_live(&pool), 3);

	/* Pack and unpack round-trip the full 64 bits. */
	{
		rg_handle packed = { 0xDEADBEEFu, 0xFEEDFACEu };
		rg_handle round_trip = rg_handle_unpack(rg_handle_pack(packed));

		RG_CHECK_INT(round_trip.index, 0xDEADBEEFu);
		RG_CHECK_INT(round_trip.generation, 0xFEEDFACEu);

		round_trip = rg_handle_unpack(rg_handle_pack(RG_HANDLE_NONE));
		RG_CHECK_INT(rg_handle_pack(RG_HANDLE_NONE), 0);
		RG_CHECK(!rg_handle_valid(round_trip));
	}

	/* Initialisation of a zero-capacity pool is refused, not silently broken. */
	RG_CHECK(!rg_handle_pool_init(&pool, &arena, 0));
}

RG_TEST(test_mem_array)
{
	rg_arena arena;
	rg_array array;
	rg_array lazy;
	size_t index;
	int *values;

	rg_arena_init(&arena, g_arena_memory, sizeof(g_arena_memory), "array");
	rg_array_init(&array, &arena, sizeof(int), 4);
	RG_CHECK_INT(array.count, 0);
	RG_CHECK_INT(array.capacity, 4);

	for (index = 0; index < 100; index++) {
		int *slot = rg_array_push(&array);

		RG_CHECK(slot != NULL);
		*slot = (int)index * 3;
	}
	RG_CHECK_INT(array.count, 100);
	/* Doubling, so the capacity is the smallest power of two above 100. */
	RG_CHECK_INT(array.capacity, 128);

	for (index = 0; index < 100; index++) {
		values = rg_array_at(&array, index);
		RG_CHECK(values != NULL);
		RG_CHECK_INT(*values, index * 3);
	}
	RG_CHECK(rg_array_at(&array, 100) == NULL);

	rg_array_clear(&array);
	RG_CHECK_INT(array.count, 0);
	RG_CHECK(rg_array_push(&array) != NULL);
	RG_CHECK_INT(array.count, 1);

	/* push_zero clears the new element even when the block was just grown. */
	rg_array_init(&lazy, &arena, sizeof(int), 0);
	RG_CHECK_INT(lazy.capacity, 0);
	for (index = 0; index < 40; index++) {
		int *slot = rg_array_push_zero(&lazy);

		RG_CHECK(slot != NULL);
		RG_CHECK_INT(*slot, 0);
	}
	values = rg_array_at(&lazy, 39);
	RG_CHECK(values != NULL);
	*values = 7;
	RG_CHECK_INT(*(int *)rg_array_at(&lazy, 39), 7);
	RG_CHECK_INT(lazy.count, 40);
}
