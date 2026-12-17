#include "harness.h"

#include <math.h>
#include <string.h>
#include <windows.h>

#include "rg_planet.h"

/* Streaming tests.
 *
 * All but one drive the scheduler with `jobs == NULL`, so builds run inline on
 * this thread and every run is bit-for-bit repeatable; the last one runs the
 * same scheduler over a real job system. The fake sink stores nothing: it counts
 * live handles and charges each one `rg_planet_node_bytes` for its level, which
 * is the same estimate the stream's budget is expressed in, and encodes that
 * level in the low bits of the handle so release can give the bytes back without
 * a per-handle table. */

#define STREAM_ARENA_BYTES ((size_t)64 * 1024 * 1024)
#define STREAM_TEST_SEED 20260217u
/* Real chunk builds cost ~20 ms here (one surface sample per vertex), so the
   long traverses stream a small view and the geometry tests settle a wider one
   once. Total suite time is reported in the run log. */
#define STREAM_TEST_VIEW 450.0f
#define STREAM_TRAVERSE_VIEW 100.0f
#define STREAM_TEST_BUDGET ((size_t)256 * 1024 * 1024)
#define STREAM_TEST_NODES 4096u
#define STREAM_TEST_BUILDS 4u
#define STREAM_TEST_UPLOADS 4u
#define STREAM_HANDLE_LEVEL_MASK 0xffu
#define STREAM_HANDLE_LEVEL_SHIFT 8

static double stream_now_ms(void)
{
	LARGE_INTEGER frequency;
	LARGE_INTEGER counter;

	QueryPerformanceFrequency(&frequency);
	QueryPerformanceCounter(&counter);
	return (double)counter.QuadPart * 1000.0 / (double)frequency.QuadPart;
}

typedef struct {
	uint64_t live_handles;
	uint64_t live_bytes;
	uint64_t peak_handles;
	uint64_t peak_bytes;
	uint64_t uploads;
	uint64_t releases;
	uint64_t next_handle;
	uint64_t bad_handles;
} fake_sink;

typedef struct {
	rg_arena arena;
	void *arena_memory;
	rg_planet_def planet;
	fake_sink sink;
	rg_planet_stream *stream;
	uint32_t max_builds;
	uint32_t max_uploads;
	size_t budget;
	float view_distance;
	size_t arena_used_after_create;
} stream_fixture;

typedef struct {
	uint32_t max_builds;
	uint32_t max_uploads;
	uint64_t max_handles;
	uint64_t max_resident;
	uint64_t max_nodes;
	uint64_t uploads;
	uint64_t evictions;
	uint32_t frames;
} drive_report;

static uint64_t fake_upload(void *user, const rg_planet_node_mesh *mesh)
{
	fake_sink *sink = (fake_sink *)user;
	size_t bytes;

	if (!mesh || mesh->id.level > RG_PLANET_MAX_LOD) {
		sink->bad_handles++;
		return 0;
	}
	bytes = rg_planet_node_bytes(mesh->id.level);
	sink->next_handle++;
	sink->uploads++;
	sink->live_handles++;
	sink->live_bytes += (uint64_t)bytes;
	if (sink->live_handles > sink->peak_handles) {
		sink->peak_handles = sink->live_handles;
	}
	if (sink->live_bytes > sink->peak_bytes) {
		sink->peak_bytes = sink->live_bytes;
	}
	return (sink->next_handle << STREAM_HANDLE_LEVEL_SHIFT) | (uint64_t)mesh->id.level;
}

static void fake_release(void *user, uint64_t handle)
{
	fake_sink *sink = (fake_sink *)user;
	uint32_t level = (uint32_t)(handle & STREAM_HANDLE_LEVEL_MASK);
	size_t bytes;

	if (handle == 0 || sink->live_handles == 0 || level > RG_PLANET_MAX_LOD) {
		sink->bad_handles++;
		return;
	}
	bytes = rg_planet_node_bytes(level);
	sink->releases++;
	sink->live_handles--;
	sink->live_bytes = sink->live_bytes >= (uint64_t)bytes ? sink->live_bytes - (uint64_t)bytes
							     : 0;
}

static bool fixture_create(stream_fixture *fixture, uint32_t seed, float view_distance,
			   size_t budget, uint32_t max_builds, uint32_t max_uploads,
			   uint32_t player_level, rg_job_system *jobs)
{
	rg_planet_stream_desc desc;

	memset(fixture, 0, sizeof *fixture);
	fixture->arena_memory = rg_malloc(STREAM_ARENA_BYTES);
	if (!fixture->arena_memory) {
		return false;
	}
	rg_arena_init(&fixture->arena, fixture->arena_memory, STREAM_ARENA_BYTES, "planet-stream");
	if (!rg_planet_def_from_seed(&fixture->planet, seed, RG_PLANET_ARCH_ROCKY)) {
		return false;
	}
	memset(&desc, 0, sizeof desc);
	desc.planet = &fixture->planet;
	desc.jobs = jobs;
	desc.sink.user = &fixture->sink;
	desc.sink.upload = fake_upload;
	desc.sink.release = fake_release;
	desc.geometry_budget_bytes = budget;
	desc.view_distance = view_distance;
	desc.split_factor = RG_PLANET_DEFAULT_SPLIT_FACTOR;
	desc.max_nodes = STREAM_TEST_NODES;
	desc.max_builds_in_flight = max_builds;
	desc.max_uploads_per_frame = max_uploads;
	desc.player_level = player_level;
	desc.arena = &fixture->arena;

	fixture->stream = rg_planet_stream_create(&desc);
	fixture->max_builds = max_builds;
	fixture->max_uploads = max_uploads;
	fixture->budget = budget;
	fixture->view_distance = view_distance;
	fixture->arena_used_after_create = fixture->arena.used;
	return fixture->stream != NULL;
}

static void fixture_destroy(stream_fixture *fixture)
{
	if (fixture->stream) {
		rg_planet_stream_destroy(fixture->stream);
		fixture->stream = NULL;
	}
	if (fixture->arena_memory) {
		rg_free(fixture->arena_memory);
		fixture->arena_memory = NULL;
	}
}

static drive_report drive(stream_fixture *fixture, rg_vec3 start, rg_vec3 step, uint32_t frames)
{
	drive_report report;
	rg_vec3 viewer = start;
	uint32_t frame;

	memset(&report, 0, sizeof report);
	for (frame = 0; frame < frames; frame++) {
		uint32_t builds = rg_planet_stream_update(fixture->stream, viewer);
		uint32_t uploaded = rg_planet_stream_pump(fixture->stream);
		rg_planet_stream_stats stats = rg_planet_stream_get_stats(fixture->stream);

		if (builds > report.max_builds) {
			report.max_builds = builds;
		}
		if (uploaded > report.max_uploads) {
			report.max_uploads = uploaded;
		}
		if (fixture->sink.live_handles > report.max_handles) {
			report.max_handles = fixture->sink.live_handles;
		}
		if (stats.resident_bytes > report.max_resident) {
			report.max_resident = stats.resident_bytes;
		}
		if (stats.nodes > report.max_nodes) {
			report.max_nodes = stats.nodes;
		}
		/* Test 4's contract, checked on every frame of every traverse. */
		RG_CHECK(builds <= fixture->max_builds);
		RG_CHECK(uploaded <= fixture->max_uploads);
		RG_CHECK_INT(stats.uploads_this_frame, uploaded);
		RG_CHECK(stats.pending <= fixture->max_builds);
		/* The stream's budget accounting must be the sink's accounting. */
		RG_CHECK(stats.resident_bytes == fixture->sink.live_bytes);
		RG_CHECK(stats.resident_bytes <= fixture->budget);
		RG_CHECK(stats.peak_resident_bytes <= fixture->budget);
		RG_CHECK(stats.nodes <= STREAM_TEST_NODES);
		RG_CHECK(fixture->sink.bad_handles == 0);
		viewer.x += step.x;
		viewer.z += step.z;
	}
	report.uploads = fixture->sink.uploads;
	report.evictions = rg_planet_stream_get_stats(fixture->stream).evictions;
	report.frames = frames;
	return report;
}

static uint32_t fill_draw_list(stream_fixture *fixture, rg_planet_draw_item *items,
			       uint32_t capacity)
{
	return rg_planet_stream_draw_list(fixture->stream, items, capacity);
}

static bool draw_lists_equal(const rg_planet_draw_item *a, uint32_t count_a,
			     const rg_planet_draw_item *b, uint32_t count_b)
{
	uint32_t i;

	if (count_a != count_b) {
		return false;
	}
	for (i = 0; i < count_a; i++) {
		if (a[i].mesh_handle != b[i].mesh_handle || a[i].id.x != b[i].id.x ||
		    a[i].id.z != b[i].id.z || a[i].id.level != b[i].id.level ||
		    memcmp(&a[i].bounds, &b[i].bounds, sizeof a[i].bounds) != 0) {
			return false;
		}
	}
	return true;
}

/* update+finish from a fixed viewer until the tree stops changing. */
static uint32_t settle_fixed(stream_fixture *fixture, rg_vec3 viewer,
			     rg_planet_draw_item *items, uint32_t capacity)
{
	rg_planet_draw_item *previous = rg_malloc(sizeof(rg_planet_draw_item) * capacity);
	uint32_t count = 0;
	uint32_t previous_count;
	uint32_t round;

	if (!previous) {
		return 0;
	}
	previous_count = 0;
	for (round = 0; round < 24; round++) {
		rg_planet_stream_update(fixture->stream, viewer);
		rg_planet_stream_finish(fixture->stream);
		count = rg_planet_stream_draw_list(fixture->stream, items, capacity);
		if (round > 0 && draw_lists_equal(items, count, previous, previous_count)) {
			break;
		}
		memcpy(previous, items, sizeof(rg_planet_draw_item) * count);
		previous_count = count;
	}
	rg_free(previous);
	return count;
}

static bool point_inside_xz(rg_aabb box, float x, float z)
{
	return x >= box.min.x && x <= box.max.x && z >= box.min.z && z <= box.max.z;
}

RG_TEST(test_planet_stream_releases_every_handle)
{
	stream_fixture fixture;
	drive_report report;
	size_t arena_before;
	double started = stream_now_ms();

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW,
				STREAM_TEST_BUDGET, STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	arena_before = fixture.arena_used_after_create;
	report = drive(&fixture, rg_v3(-700.0f, 0.0f, -700.0f), rg_v3(0.55f, 0.0f, 0.2f), 2000);

	/* Builds run inline here, so nothing may be left in flight. */
	RG_CHECK_INT(rg_planet_stream_get_stats(fixture.stream).pending, 0);
	RG_CHECK(report.uploads > 100);
	RG_CHECK(report.max_nodes > 8);
	RG_CHECK(fixture.sink.live_handles > 0);

	rg_planet_stream_destroy(fixture.stream);
	fixture.stream = NULL;
	RG_CHECK_INT(fixture.sink.live_handles, 0);
	RG_CHECK_INT(fixture.sink.live_bytes, 0);
	RG_CHECK_INT(fixture.sink.live_handles, fixture.sink.releases - fixture.sink.uploads);
	RG_CHECK_INT(fixture.arena.used, 0);
	RG_CHECK(arena_before > 0);
	printf("  releases: %.2f s\n", (stream_now_ms() - started) / 1000.0);
	RG_CHECK(fixture.sink.bad_handles == 0);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_stays_bounded)
{
	stream_fixture fixture;
	drive_report report;
	double started = stream_now_ms();

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW,
				STREAM_TEST_BUDGET, STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	report = drive(&fixture, rg_v3(800.0f, 0.0f, -400.0f), rg_v3(-0.6f, 0.0f, 0.22f), 2000);
	printf("stream traverse: %u frames, %llu uploads, %llu evictions, peak %llu handles, "
	       "%llu nodes, peak %llu resident bytes\n",
	       report.frames, (unsigned long long)report.uploads,
	       (unsigned long long)report.evictions, (unsigned long long)report.max_handles,
	       (unsigned long long)report.max_nodes, (unsigned long long)report.max_resident);

	/* Live geometry is bounded by the tree the view can hold, not by the distance
	   travelled: 2000 frames of movement must not grow either counter. */
	RG_CHECK(report.max_handles < STREAM_TEST_NODES);
	RG_CHECK(report.max_resident <= STREAM_TEST_BUDGET);
	RG_CHECK(report.max_nodes < STREAM_TEST_NODES);
	printf("  bounded: %.2f s\n", (stream_now_ms() - started) / 1000.0);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_does_not_allocate_per_frame)
{
	stream_fixture fixture;
	rg_planet_draw_item *items;
	size_t heap_bytes_before;
	size_t heap_blocks_before;
	size_t heap_bytes_after;
	size_t heap_blocks_after;
	rg_vec3 viewer = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t frame;

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW,
				STREAM_TEST_BUDGET, STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	items = rg_malloc(sizeof(rg_planet_draw_item) * 4096u);
	RG_CHECK(items != NULL);
	if (!items) {
		fixture_destroy(&fixture);
		return;
	}
	settle_fixed(&fixture, viewer, items, 4096u);

	heap_bytes_before = rg_heap_bytes_live();
	heap_blocks_before = rg_heap_blocks_live();
	for (frame = 0; frame < 200; frame++) {
		rg_planet_stream_update(fixture.stream, viewer);
		rg_planet_stream_pump(fixture.stream);
		rg_planet_stream_draw_list(fixture.stream, items, 4096u);
		viewer.x += 0.75f;
	}
	heap_bytes_after = rg_heap_bytes_live();
	heap_blocks_after = rg_heap_blocks_live();

	RG_CHECK_INT(heap_bytes_after, heap_bytes_before);
	RG_CHECK_INT(heap_blocks_after, heap_blocks_before);
	rg_free(items);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_has_no_hitch)
{
	stream_fixture fixture;
	drive_report report;

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW, STREAM_TEST_BUDGET,
				1, 1, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	/* A single build and upload per frame: the tightest allowance the scheduler
	   has to respect, and every per-frame check in drive() is now a real one. */
	RG_CHECK(rg_planet_node_bytes(0) > 0);
	RG_CHECK(rg_planet_node_bytes(RG_PLANET_MAX_LOD) > 0);
	RG_CHECK(rg_planet_node_bytes(RG_PLANET_MAX_LOD) == rg_planet_node_bytes(0));
	report = drive(&fixture, rg_v3(0.0f, 0.0f, 0.0f), rg_v3(4.0f, 0.0f, 1.4f), 150);
	RG_CHECK(report.max_builds <= 1);
	RG_CHECK(report.max_uploads <= 1);
	RG_CHECK(report.uploads > 20);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_covers_the_view)
{
	stream_fixture fixture;
	rg_planet_draw_item *items;
	rg_planet_draw_item *first;
	uint32_t count;
	uint32_t first_count;
	uint32_t available;
	rg_vec3 viewer = rg_v3(120.0f, 0.0f, -60.0f);
	uint32_t ix;
	uint32_t iz;
	uint32_t holes = 0;
	uint32_t double_covered = 0;
	uint32_t samples = 0;
	float reach;
	float step;
	double started = stream_now_ms();

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TEST_VIEW, STREAM_TEST_BUDGET,
				STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	items = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	first = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	RG_CHECK(items != NULL && first != NULL);
	if (!items || !first) {
		rg_free(items);
		rg_free(first);
		fixture_destroy(&fixture);
		return;
	}

	count = settle_fixed(&fixture, viewer, items, STREAM_TEST_NODES);
	available = rg_planet_stream_get_stats(fixture.stream).ready;
	printf("stream settled: %u drawn items, %u ready nodes\n", count, available);
	RG_CHECK(count > 8);
	RG_CHECK(available >= count);

	reach = fixture.view_distance * 0.6f;
	step = (2.0f * reach) / 60.0f;
	for (iz = 0; iz <= 60; iz++) {
		for (ix = 0; ix <= 60; ix++) {
			float x = viewer.x - reach + step * (float)ix + 0.37f;
			float z = viewer.z - reach + step * (float)iz + 0.61f;
			float ground = rg_planet_height(&fixture.planet, x, z);
			uint32_t inside = 0;
			uint32_t nearby = 0;
			uint32_t i;

			samples++;
			for (i = 0; i < count; i++) {
				if (point_inside_xz(items[i].bounds, x, z)) {
					if (ground >= items[i].bounds.min.y - 1.0f &&
					    ground <= items[i].bounds.max.y + 1.0f) {
						inside++;
					}
				}
				if (x >= items[i].bounds.min.x - 1.0f &&
				    x <= items[i].bounds.max.x + 1.0f &&
				    z >= items[i].bounds.min.z - 1.0f &&
				    z <= items[i].bounds.max.z + 1.0f) {
					nearby++;
				}
			}
			if (nearby == 0) {
				holes++;
			}
			if (inside > 1) {
				double_covered++;
			}
		}
	}
	RG_CHECK_INT(holes, 0);
	RG_CHECK_INT(double_covered, 0);
	RG_CHECK(rg_planet_stream_viewer(fixture.stream).x == viewer.x);
	RG_CHECK(rg_planet_stream_viewer(fixture.stream).z == viewer.z);
	RG_CHECK(samples == 61u * 61u);

	/* A second identical pass must not churn: same items, same handles. */
	first_count = settle_fixed(&fixture, viewer, first, STREAM_TEST_NODES);
	RG_CHECK_INT(first_count, count);
	RG_CHECK(draw_lists_equal(items, count, first, first_count));
	printf("  coverage: %.2f s\n", (stream_now_ms() - started) / 1000.0);

	rg_free(items);
	rg_free(first);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_lod_discipline)
{
	stream_fixture fixture;
	rg_planet_draw_item *items;
	uint32_t count;
	rg_vec3 viewer = rg_v3(-240.0f, 0.0f, 310.0f);
	uint32_t i;
	uint32_t j;
	uint32_t player_items = 0;
	uint32_t seam_pairs = 0;
	uint32_t level_jumps = 0;
	uint32_t levels[RG_PLANET_MAX_LOD + 1];

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TEST_VIEW, STREAM_TEST_BUDGET,
				STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	items = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	RG_CHECK(items != NULL);
	if (!items) {
		fixture_destroy(&fixture);
		return;
	}
	memset(levels, 0, sizeof levels);
	count = settle_fixed(&fixture, viewer, items, STREAM_TEST_NODES);
	RG_CHECK(count > 8);

	for (i = 0; i < count; i++) {
		levels[items[i].id.level]++;
		if (point_inside_xz(items[i].bounds, viewer.x, viewer.z)) {
			player_items++;
			RG_CHECK_INT(items[i].id.level, 0);
		}
	}
	RG_CHECK_INT(player_items, 1);
	printf("stream LOD levels:");
	for (i = 0; i <= RG_PLANET_MAX_LOD; i++) {
		if (levels[i]) {
			printf(" %u:%u", i, levels[i]);
		}
	}
	printf("\n");

	for (i = 0; i < count; i++) {
		for (j = i + 1; j < count; j++) {
			float overlap_x;
			float overlap_z;
			bool shares_edge;

			overlap_x = rg_min_f(items[i].bounds.max.x, items[j].bounds.max.x) -
				    rg_max_f(items[i].bounds.min.x, items[j].bounds.min.x);
			overlap_z = rg_min_f(items[i].bounds.max.z, items[j].bounds.max.z) -
				    rg_max_f(items[i].bounds.min.z, items[j].bounds.min.z);
			shares_edge = (fabsf(overlap_x) < 0.01f && overlap_z > 0.01f) ||
				      (fabsf(overlap_z) < 0.01f && overlap_x > 0.01f);
			if (!shares_edge) {
				continue;
			}
			seam_pairs++;
			if (items[i].id.level > items[j].id.level + 1 ||
			    items[j].id.level > items[i].id.level + 1) {
				level_jumps++;
			}
		}
	}
	RG_CHECK(seam_pairs > 8);
	RG_CHECK_INT(level_jumps, 0);

	rg_free(items);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_is_deterministic)
{
	stream_fixture a;
	stream_fixture b;
	rg_planet_draw_item *items_a;
	rg_planet_draw_item *items_b;
	rg_vec3 viewer = rg_v3(-300.0f, 0.0f, 200.0f);
	uint32_t frame;
	double started = stream_now_ms();

	RG_CHECK(fixture_create(&a, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW, STREAM_TEST_BUDGET,
				STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	RG_CHECK(fixture_create(&b, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW, STREAM_TEST_BUDGET,
				STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!a.stream || !b.stream) {
		fixture_destroy(&a);
		fixture_destroy(&b);
		return;
	}
	items_a = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	items_b = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	RG_CHECK(items_a != NULL && items_b != NULL);
	if (!items_a || !items_b) {
		rg_free(items_a);
		rg_free(items_b);
		fixture_destroy(&a);
		fixture_destroy(&b);
		return;
	}

	for (frame = 0; frame < 200; frame++) {
		uint32_t count_a;
		uint32_t count_b;
		rg_planet_stream_stats stats_a;
		rg_planet_stream_stats stats_b;

		rg_planet_stream_update(a.stream, viewer);
		rg_planet_stream_pump(a.stream);
		rg_planet_stream_update(b.stream, viewer);
		rg_planet_stream_pump(b.stream);
		count_a = fill_draw_list(&a, items_a, STREAM_TEST_NODES);
		count_b = fill_draw_list(&b, items_b, STREAM_TEST_NODES);
		stats_a = rg_planet_stream_get_stats(a.stream);
		stats_b = rg_planet_stream_get_stats(b.stream);

		if (!draw_lists_equal(items_a, count_a, items_b, count_b)) {
			RG_CHECK(false);
			break;
		}
		if (stats_a.nodes != stats_b.nodes || stats_a.ready != stats_b.ready ||
		    stats_a.pending != stats_b.pending ||
		    stats_a.resident_bytes != stats_b.resident_bytes ||
		    stats_a.uploads != stats_b.uploads ||
		    stats_a.evictions != stats_b.evictions ||
		    stats_a.peak_resident_bytes != stats_b.peak_resident_bytes) {
			RG_CHECK(false);
			break;
		}
		if (frame == 199) {
			RG_CHECK(count_a > 8);
			RG_CHECK(stats_a.uploads > 8);
		}
		viewer.x += 1.2f;
		viewer.z += 0.7f;
	}
	RG_CHECK(a.sink.uploads == b.sink.uploads);
	printf("  determinism: %.2f s\n", (stream_now_ms() - started) / 1000.0);

	rg_free(items_a);
	rg_free(items_b);
	fixture_destroy(&a);
	fixture_destroy(&b);
}

RG_TEST(test_planet_stream_update_cost)
{
	stream_fixture fixture;
	rg_planet_draw_item *items;
	rg_planet_stream_stats stats;
	rg_vec3 viewer = rg_v3(0.0f, 0.0f, 0.0f);
	LARGE_INTEGER frequency;
	LARGE_INTEGER start;
	LARGE_INTEGER end;
	double best = 0.0;
	double total = 0.0;
	uint32_t count;
	uint32_t pass;

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TEST_VIEW, STREAM_TEST_BUDGET,
				STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	items = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	RG_CHECK(items != NULL);
	if (!items) {
		fixture_destroy(&fixture);
		return;
	}
	count = settle_fixed(&fixture, viewer, items, STREAM_TEST_NODES);
	stats = rg_planet_stream_get_stats(fixture.stream);
	QueryPerformanceFrequency(&frequency);

	for (pass = 0; pass < 50; pass++) {
		double seconds;

		QueryPerformanceCounter(&start);
		rg_planet_stream_update(fixture.stream, viewer);
		rg_planet_stream_pump(fixture.stream);
		QueryPerformanceCounter(&end);
		seconds = (double)(end.QuadPart - start.QuadPart) * 1000.0 /
			  (double)frequency.QuadPart;
		total += seconds;
		if (pass == 0 || seconds < best) {
			best = seconds;
		}
	}
	printf("stream cost: %u items, %llu nodes, best %.3f ms, mean %.3f ms per update+pump\n",
	       count, (unsigned long long)stats.nodes, best, total / 50.0);
	RG_CHECK(best < 2.0);
	RG_CHECK(total / 50.0 < 2.0);

	rg_free(items);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_evicts_under_a_tight_budget)
{
	stream_fixture fixture;
	rg_planet_draw_item *items;
	rg_vec3 viewer = rg_v3(0.0f, 0.0f, 0.0f);
	size_t budget = (size_t)20 * 1024 * 1024;
	uint32_t frame;
	uint32_t count = 0;
	uint32_t ix;
	uint32_t iz;
	uint32_t holes = 0;
	float reach;
	float step;
	double started = stream_now_ms();

	RG_CHECK(fixture_create(&fixture, STREAM_TEST_SEED, 300.0f, budget, STREAM_TEST_BUILDS,
				STREAM_TEST_UPLOADS, 0, NULL));
	if (!fixture.stream) {
		fixture_destroy(&fixture);
		return;
	}
	items = rg_malloc(sizeof(rg_planet_draw_item) * STREAM_TEST_NODES);
	RG_CHECK(items != NULL);
	if (!items) {
		fixture_destroy(&fixture);
		return;
	}
	for (frame = 0; frame < 90; frame++) {
		rg_planet_stream_stats stats;

		rg_planet_stream_update(fixture.stream, viewer);
		rg_planet_stream_pump(fixture.stream);
		stats = rg_planet_stream_get_stats(fixture.stream);
		RG_CHECK(stats.resident_bytes <= budget);
		RG_CHECK(stats.resident_bytes == fixture.sink.live_bytes);
	}
	count = rg_planet_stream_draw_list(fixture.stream, items, STREAM_TEST_NODES);
	{
		rg_planet_stream_stats squeezed = rg_planet_stream_get_stats(fixture.stream);

		printf("stream squeezed: %u items, %llu evictions, resident %llu of %llu bytes\n",
		       count, (unsigned long long)squeezed.evictions,
		       (unsigned long long)squeezed.resident_bytes, (unsigned long long)budget);
	}
	RG_CHECK(rg_planet_stream_get_stats(fixture.stream).evictions > 0);
	RG_CHECK(count > 0);
	RG_CHECK(count < STREAM_TEST_NODES);

	/* Under pressure the near ground still has to be there: eviction is furthest
	   first, so what the player is standing on survives. */
	reach = fixture.view_distance * 0.25f;
	step = (2.0f * reach) / 24.0f;
	for (iz = 0; iz <= 24; iz++) {
		for (ix = 0; ix <= 24; ix++) {
			float x = viewer.x - reach + step * (float)ix + 0.23f;
			float z = viewer.z - reach + step * (float)iz + 0.41f;
			uint32_t i;
			bool covered = false;

			for (i = 0; i < count; i++) {
				if (point_inside_xz(items[i].bounds, x, z)) {
					covered = true;
					break;
				}
			}
			if (!covered) {
				holes++;
			}
		}
	}
	RG_CHECK_INT(holes, 0);
	printf("  eviction: %.2f s\n", (stream_now_ms() - started) / 1000.0);

	rg_free(items);
	rg_planet_stream_destroy(fixture.stream);
	fixture.stream = NULL;
	RG_CHECK_INT(fixture.sink.live_handles, 0);
	fixture_destroy(&fixture);
}

RG_TEST(test_planet_stream_runs_on_the_job_system)
{
	rg_job_system *jobs = rg_job_system_create(3);
	stream_fixture fixture;
	drive_report report;

	RG_CHECK(jobs != NULL);
	if (!jobs) {
		return;
	}
	if (fixture_create(&fixture, STREAM_TEST_SEED, STREAM_TRAVERSE_VIEW, STREAM_TEST_BUDGET,
			   STREAM_TEST_BUILDS, STREAM_TEST_UPLOADS, 0, jobs)) {
		uint64_t uploads_before;

		report = drive(&fixture, rg_v3(0.0f, 0.0f, 0.0f), rg_v3(1.2f, 0.0f, 0.8f), 300);
		RG_CHECK(report.max_builds <= fixture.max_builds);
		RG_CHECK(report.max_uploads <= fixture.max_uploads);
		RG_CHECK(report.max_nodes > 8);
		/* Builds are asynchronous, so the frame loop ends long before they do:
		   update never blocked and never exceeded its allowance. finish() then
		   has to settle the whole cut and leave nothing in flight. */
		uploads_before = rg_planet_stream_get_stats(fixture.stream).uploads;
		rg_planet_stream_update(fixture.stream, rg_v3(400.0f, 0.0f, 360.0f));
		rg_planet_stream_finish(fixture.stream);
		RG_CHECK_INT(rg_planet_stream_get_stats(fixture.stream).pending, 0);
		RG_CHECK(rg_planet_stream_get_stats(fixture.stream).uploads > uploads_before);
		RG_CHECK(rg_planet_stream_get_stats(fixture.stream).ready > 8);
		rg_job_system_wait_idle(jobs);
		RG_CHECK_INT(rg_job_get_stats(jobs).outstanding, 0);
	}
	fixture_destroy(&fixture);
	rg_job_system_destroy(jobs);
}
