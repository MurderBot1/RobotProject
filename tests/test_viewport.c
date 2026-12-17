#include "harness.h"

#include <math.h>
#include <string.h>

#include "tests.h"

#include "rg_math.h"
#include "rg_squad.h"
#include "rg_viewport.h"

#define VIEWPORT_TEST_TICK (1.0f / 60.0f)

static rg_squad_unit make_unit(rg_squad_kind kind, float x, float y, float z, uint32_t view_index)
{
	rg_squad_unit unit;

	memset(&unit, 0, sizeof(unit));
	unit.kind = kind;
	unit.position = rg_v3(x, y, z);
	unit.heading = 0.25f;
	unit.battery = 0.75f;
	unit.flags = RG_SQUAD_FLAG_SCANNER;
	unit.label = "U";
	unit.view = view_index == 0u ? RG_HANDLE_NONE : (rg_handle){ view_index, 1u };
	unit.camera_position = rg_v3(x, y + 1.0f, z);
	unit.camera_rotation = rg_quat_identity();
	unit.camera_fov = 1.2f;
	unit.revision = 1u;
	return unit;
}

static rg_viewport_robot make_robot(rg_vec3 eye, rg_vec3 forward, float ground_y)
{
	rg_viewport_robot robot;

	robot.eye = eye;
	robot.forward = rg_v3_normalize(forward);
	robot.up = rg_v3(0.0f, 1.0f, 0.0f);
	robot.fov_y = 1.4f;
	robot.ground_y = ground_y;
	return robot;
}

static float pixels_between(rg_vec2 a, rg_vec2 b)
{
	rg_vec2 d = rg_v2_sub(a, b);

	return rg_v2_length(d);
}

/* Runs the viewport forward until any blend has finished, with the same request
   then update then read order the game uses. */
static void settle_viewport(rg_viewport *viewport, const rg_viewport_robot *robot,
			    const rg_squad *squad, int max_ticks)
{
	int tick;

	for (tick = 0; tick < max_ticks; tick++) {
		rg_viewport_update(viewport, VIEWPORT_TEST_TICK, robot, squad);
	}
}

RG_TEST(test_squad_capacity_and_slots)
{
	rg_squad squad;
	rg_squad_unit unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 0.0f, 1u);
	uint32_t index;
	uint32_t generation_before;
	int i;

	rg_squad_init(&squad);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_DRONE), 0);
	RG_CHECK_INT(squad.count, 0);
	RG_CHECK_INT(squad.total_added, 0);
	RG_CHECK(rg_squad_get(&squad, 0u) == NULL);
	RG_CHECK(rg_squad_get(&squad, RG_SQUAD_INDEX_NONE) == NULL);
	RG_CHECK_INT(rg_squad_generation(&squad, RG_SQUAD_CAPACITY), 0);

	for (i = 0; i < RG_SQUAD_CAPACITY; i++) {
		unit.position = rg_v3((float)i, 0.0f, 0.0f);
		index = rg_squad_add(&squad, &unit);
		RG_CHECK_INT(index, (uint32_t)i);
	}
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_DRONE), RG_SQUAD_CAPACITY);

	/* Capacity is a hard wall: the thirty-third add is refused and changes
	   nothing. */
	RG_CHECK_INT(rg_squad_add(&squad, &unit), RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY);
	RG_CHECK_INT(squad.total_added, RG_SQUAD_CAPACITY);

	/* A removed slot reads as NULL and its generation advances. */
	generation_before = rg_squad_generation(&squad, 5u);
	RG_CHECK(rg_squad_remove(&squad, 5u));
	RG_CHECK(rg_squad_get(&squad, 5u) == NULL);
	RG_CHECK(rg_squad_generation(&squad, 5u) > generation_before);
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY - 1);
	RG_CHECK(!rg_squad_remove(&squad, 5u));
	RG_CHECK(!rg_squad_remove(&squad, RG_SQUAD_CAPACITY));

	/* Re-adding reuses the slot with the newer generation, so a stale index that
	   quoted the old one no longer matches. */
	unit.position = rg_v3(100.0f, 0.0f, 0.0f);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 5u);
	RG_CHECK_INT(rg_squad_generation(&squad, 5u), (int)(generation_before + 1u));
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY);
	RG_CHECK(rg_squad_get(&squad, 5u) != NULL);
	RG_CHECK(fabsf(rg_squad_get(&squad, 5u)->position.x - 100.0f) < 1e-6f);

	/* set writes a live slot and refuses a stale one. */
	unit.position = rg_v3(-7.0f, 0.0f, 0.0f);
	RG_CHECK(rg_squad_set(&squad, 5u, &unit));
	RG_CHECK(fabsf(rg_squad_get(&squad, 5u)->position.x + 7.0f) < 1e-6f);
	RG_CHECK(rg_squad_remove(&squad, 5u));
	RG_CHECK(!rg_squad_set(&squad, 5u, &unit));
	RG_CHECK(!rg_squad_set(&squad, RG_SQUAD_CAPACITY, &unit));
	RG_CHECK_INT(squad.total_added, RG_SQUAD_CAPACITY + 1);

	/* upsert replaces where the slot is live and adds where it is stale. */
	unit.position = rg_v3(11.0f, 0.0f, 0.0f);
	RG_CHECK_INT(rg_squad_upsert(&squad, 5u, &unit), 5u);
	RG_CHECK(fabsf(rg_squad_get(&squad, 5u)->position.x - 11.0f) < 1e-6f);
	RG_CHECK(rg_squad_remove(&squad, 5u));
	unit.position = rg_v3(12.0f, 0.0f, 0.0f);
	RG_CHECK_INT(rg_squad_upsert(&squad, 5u, &unit), 5u);
	RG_CHECK(fabsf(rg_squad_get(&squad, 5u)->position.x - 12.0f) < 1e-6f);
	/* Full: upsert into a stale slot has nowhere to put the unit. */
	RG_CHECK(rg_squad_remove(&squad, 5u));
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY - 1);
	RG_CHECK(rg_squad_upsert(&squad, RG_SQUAD_CAPACITY + 9u, &unit) != RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(squad.count, RG_SQUAD_CAPACITY);
	RG_CHECK_INT(rg_squad_upsert(&squad, RG_SQUAD_CAPACITY + 9u, &unit),
		     RG_SQUAD_INDEX_NONE);

	/* NULL-safe: a zeroed registry and null inputs never read or write. */
	RG_CHECK_INT(rg_squad_add(NULL, &unit), RG_SQUAD_INDEX_NONE);
	RG_CHECK(rg_squad_get(NULL, 0u) == NULL);
	RG_CHECK(!rg_squad_remove(NULL, 0u));
	RG_CHECK_INT(rg_squad_count(NULL, RG_SQUAD_DRONE), 0);
}

RG_TEST(test_squad_count_by_kind)
{
	rg_squad squad;
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 0.0f, 1u);
	rg_squad_unit rover = make_unit(RG_SQUAD_ROVER, 0.0f, 0.0f, 0.0f, 1u);
	rg_squad_unit scientist = make_unit(RG_SQUAD_SCIENTIST, 0.0f, 0.0f, 0.0f, 1u);
	int i;

	rg_squad_init(&squad);
	for (i = 0; i < 5; i++) {
		rg_squad_add(&squad, &drone);
	}
	for (i = 0; i < 3; i++) {
		rg_squad_add(&squad, &rover);
	}
	for (i = 0; i < 2; i++) {
		rg_squad_add(&squad, &scientist);
	}

	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_DRONE), 5);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_ROVER), 3);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_SCIENTIST), 2);
	/* An out-of-range kind is not silently folded into a valid one. */
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_KIND_COUNT), 0);

	RG_CHECK(rg_squad_remove(&squad, 0u));
	RG_CHECK(rg_squad_remove(&squad, 5u));
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_DRONE), 4);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_ROVER), 2);
	RG_CHECK_INT(rg_squad_count(&squad, RG_SQUAD_SCIENTIST), 2);
	RG_CHECK_INT(squad.count, 8);
}

RG_TEST(test_squad_nearest_honours_mask_and_range)
{
	rg_squad squad;
	rg_squad_unit unit;
	rg_vec3 origin = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t drones = 1u << (uint32_t)RG_SQUAD_DRONE;
	uint32_t rovers = 1u << (uint32_t)RG_SQUAD_ROVER;
	int i;

	rg_squad_init(&squad);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, 0xFFu, 100.0f), RG_SQUAD_INDEX_NONE);

	/* Slot 0: drone at 10 m. Slot 1: rover at 3 m. Slot 2: drone at 20 m. */
	unit = make_unit(RG_SQUAD_DRONE, 10.0f, 0.0f, 0.0f, 1u);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 0u);
	unit = make_unit(RG_SQUAD_ROVER, 3.0f, 0.0f, 0.0f, 1u);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 1u);
	unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 20.0f, 1u);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 2u);

	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones, 100.0f), 0u);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, rovers, 100.0f), 1u);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones | rovers, 100.0f), 1u);

	/* The range is inclusive at exactly max_distance and rejects just past it. */
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones, 10.0f), 0u);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones, 9.99f), RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones | rovers, 2.9f),
		     RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, drones | rovers, -1.0f),
		     RG_SQUAD_INDEX_NONE);

	/* A mask with bits outside the kind range still matches every real kind and
	   never dereferences a bogus one. */
	RG_CHECK_INT(rg_squad_nearest(&squad, origin, 0xFFFFFFFFu, 100.0f), 1u);

	/* Nearest measures from the query point, not from the world origin. */
	RG_CHECK_INT(rg_squad_nearest(&squad, rg_v3(1.0f, 0.0f, 19.0f), drones, 100.0f), 2u);

	/* Exact ties resolve to the lower index, every time. */
	unit = make_unit(RG_SQUAD_DRONE, -5.0f, 0.0f, 0.0f, 1u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, -5.0f, 1u);
	rg_squad_add(&squad, &unit);
	for (i = 0; i < 8; i++) {
		RG_CHECK_INT(rg_squad_nearest(&squad, rg_v3(-2.5f, 0.0f, -2.5f), drones, 8.0f),
			     3u);
	}

	/* Removed units stop answering. */
	RG_CHECK(rg_squad_remove(&squad, 3u));
	RG_CHECK_INT(rg_squad_nearest(&squad, rg_v3(-2.5f, 0.0f, -2.5f), drones, 8.0f), 4u);
}

RG_TEST(test_squad_project_and_pick)
{
	rg_squad squad;
	rg_squad_unit unit;
	rg_vec2 pixels = { 800.0f, 600.0f };
	rg_vec2 centre = { 400.0f, 300.0f };
	rg_vec2 out = { 0.0f, 0.0f };
	rg_handle drone_view = { 2u, 7u };
	rg_mat4 view_projection;
	rg_mat4 view = rg_mat4_look_at(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, -1.0f),
				       rg_v3(0.0f, 1.0f, 0.0f));
	rg_mat4 projection = rg_mat4_perspective(RG_HALF_PI, 800.0f / 600.0f, 0.05f, 500.0f);

	view_projection = rg_mat4_mul(projection, view);

	/* 90 degree vertical fov on a 4:3 viewport: a point one metre ahead on the
	   axis is the centre pixel, and the edges are one (tan 45 = 1) metre. */
	RG_CHECK(rg_squad_project(view_projection, pixels, rg_v3(0.0f, 0.0f, -1.0f), &out));
	RG_CHECK(fabsf(out.x - centre.x) < 0.01f);
	RG_CHECK(fabsf(out.y - centre.y) < 0.01f);

	RG_CHECK(rg_squad_project(view_projection, pixels, rg_v3(1.0f, 0.0f, -1.0f), &out));
	RG_CHECK(fabsf(out.x - 700.0f) < 0.01f);
	RG_CHECK(fabsf(out.y - centre.y) < 0.01f);
	/* One metre ahead the half-width is 4/3 m, so that is the right edge. */
	RG_CHECK(rg_squad_project(view_projection, pixels, rg_v3(4.0f / 3.0f, 0.0f, -1.0f), &out));
	RG_CHECK(fabsf(out.x - 800.0f) < 0.01f);

	/* Clip space is Y up and pixels are Y down. */
	RG_CHECK(rg_squad_project(view_projection, pixels, rg_v3(0.0f, 1.0f, -1.0f), &out));
	RG_CHECK(fabsf(out.x - centre.x) < 0.01f);
	RG_CHECK(fabsf(out.y - 0.0f) < 0.01f);

	/* A quarter of the way right, at the same depth, is a quarter of the way
	   across the half-width. */
	RG_CHECK(rg_squad_project(view_projection, pixels, rg_v3(1.0f / 3.0f, 0.0f, -1.0f), &out));
	RG_CHECK(fabsf(out.x - 500.0f) < 0.01f);

	/* Orthographic view-projection maps world offsets linearly: half of the
	   ortho height is the top edge whatever the distance. */
	{
		rg_mat4 ortho_view_projection = rg_mat4_mul(
			rg_mat4_orthographic_offcenter(-2.0f, 2.0f, -3.0f, 3.0f, 0.1f, 100.0f), view);

		RG_CHECK(rg_squad_project(ortho_view_projection, pixels, rg_v3(0.0f, 3.0f, -50.0f),
					  &out));
		RG_CHECK(fabsf(out.y - 0.0f) < 0.01f);
		RG_CHECK(rg_squad_project(ortho_view_projection, pixels, rg_v3(2.0f, 0.0f, -5.0f),
					  &out));
		RG_CHECK(fabsf(out.x - 800.0f) < 0.01f);
	}

	/* Never a pixel for something behind the camera. */
	RG_CHECK(!rg_squad_project(view_projection, pixels, rg_v3(0.0f, 0.0f, 1.0f), &out));
	RG_CHECK(!rg_squad_project(view_projection, pixels, rg_v3(0.0f, 0.0f, 0.0f), &out));
	RG_CHECK(!rg_squad_project(view_projection, pixels, rg_v3(1.0f, 1.0f, 1.0f), &out));

	/* Picking is by pixels, not by world distance. Slot 0 is 0.5 m from the
	   camera but lands 100 px right of the cursor; slot 1 is 100 m away and
	   lands 60 px right of it, so the cursor chooses the far one. */
	rg_squad_init(&squad);
	unit = make_unit(RG_SQUAD_DRONE, 0.5f, 0.0f, -1.0f, 1u);
	unit.view = drone_view;
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 0u);
	unit = make_unit(RG_SQUAD_DRONE, 10.0f, 0.0f, -100.0f, 2u);
	unit.view = drone_view;
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 1u);

	{
		rg_vec2 near_marker;
		rg_vec2 far_marker;
		rg_vec2 cursor = { 460.0f, 300.0f };

		RG_CHECK(rg_squad_project(view_projection, pixels,
					  rg_squad_get(&squad, 0u)->position, &near_marker));
		RG_CHECK(rg_squad_project(view_projection, pixels,
					  rg_squad_get(&squad, 1u)->position, &far_marker));
		RG_CHECK(pixels_between(near_marker, cursor) > pixels_between(far_marker, cursor));
		RG_CHECK(rg_v3_distance(rg_v3(0.0f, 0.0f, 0.0f),
					rg_squad_get(&squad, 0u)->position) <
			 rg_v3_distance(rg_v3(0.0f, 0.0f, 0.0f),
					rg_squad_get(&squad, 1u)->position));

		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, cursor, 200.0f,
					   0xFFFFFFFFu),
			     1u);
		/* Nothing within the radius means nothing picked. */
		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, cursor, 5.0f,
					   0xFFFFFFFFu),
			     RG_SQUAD_INDEX_NONE);
		/* Kind mask is honoured on pick too. */
		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, cursor, 200.0f,
					   1u << (uint32_t)RG_SQUAD_ROVER),
			     RG_SQUAD_INDEX_NONE);
	}

	/* A unit with no registered camera is drawn but never picked, even sitting
	   exactly under the cursor. */
	unit = make_unit(RG_SQUAD_ROVER, 0.0f, 0.0f, -2.0f, 0u);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 2u);
	{
		rg_vec2 marker;

		RG_CHECK(rg_squad_project(view_projection, pixels, unit.position, &marker));
		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, marker, 20.0f,
					   0xFFFFFFFFu),
			     RG_SQUAD_INDEX_NONE);
		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, marker, 20.0f,
					   1u << (uint32_t)RG_SQUAD_SCIENTIST),
			     RG_SQUAD_INDEX_NONE);
		/* ...while the pickable units are still reachable at that radius. */
		RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels,
					   rg_v2(430.0f, 300.0f), 20.0f, 0xFFFFFFFFu),
			     1u);
	}

	/* A unit behind the camera cannot be picked through it. */
	unit = make_unit(RG_SQUAD_SCIENTIST, 0.0f, 0.0f, 4.0f, 3u);
	RG_CHECK_INT(rg_squad_add(&squad, &unit), 3u);
	RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, centre, 40.0f,
				   1u << (uint32_t)RG_SQUAD_SCIENTIST),
		     RG_SQUAD_INDEX_NONE);

	/* Ties at equal pixel distance take the lower index. */
	rg_squad_init(&squad);
	unit = make_unit(RG_SQUAD_DRONE, -0.5f, 0.0f, -2.0f, 1u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_DRONE, 0.5f, 0.0f, -2.0f, 1u);
	rg_squad_add(&squad, &unit);
	RG_CHECK_INT(rg_squad_pick(&squad, view_projection, pixels, centre, 200.0f,
				   0xFFFFFFFFu),
		     0u);
}

RG_TEST(test_squad_cycle_wraps_and_skips)
{
	rg_squad squad;
	rg_squad_unit unit;
	uint32_t drones = 1u << (uint32_t)RG_SQUAD_DRONE;
	uint32_t all = 0xFFFFFFFFu;

	rg_squad_init(&squad);
	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, 1, all), RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, -1, all), RG_SQUAD_INDEX_NONE);

	/* Slots: 0 drone with camera, 1 drone without, 2 rover with, 3 drone with. */
	unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 0.0f, 1u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 0.0f, 0u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_ROVER, 0.0f, 0.0f, 0.0f, 2u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_DRONE, 0.0f, 0.0f, 0.0f, 3u);
	rg_squad_add(&squad, &unit);

	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, 1, all), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, 1, all), 2u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 2u, 1, all), 3u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 3u, 1, all), 0u);

	/* Backwards from nothing starts at the highest usable slot and wraps down. */
	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, -1, all), 3u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 3u, -1, all), 2u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 2u, -1, all), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, -1, all), 3u);

	/* The mask filters by kind before the camera filter does. */
	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, 1, drones), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, 1, drones), 3u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 3u, 1, drones), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, RG_SQUAD_INDEX_NONE, 1,
				    1u << (uint32_t)RG_SQUAD_SCIENTIST),
		     RG_SQUAD_INDEX_NONE);

	/* A stale starting index still lands on the next live candidate. */
	RG_CHECK_INT(rg_squad_cycle(&squad, 1u, 1, all), 2u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 99u, 1, all), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 99u, -1, all), 3u);

	/* Removing the two cameras in the middle leaves 0 and 3 wrapping directly. */
	RG_CHECK(rg_squad_remove(&squad, 2u));
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, 1, all), 3u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 3u, 1, all), 0u);

	/* Only one candidate left: cycling from it returns it rather than nothing. */
	RG_CHECK(rg_squad_remove(&squad, 3u));
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, 1, all), 0u);
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, -1, all), 0u);
	RG_CHECK(rg_squad_remove(&squad, 0u));
	RG_CHECK_INT(rg_squad_cycle(&squad, 0u, 1, all), RG_SQUAD_INDEX_NONE);
}

RG_TEST(test_viewport_init_is_first_person)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(4.0f, 1.8f, -9.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_viewport_camera camera;
	rg_vec2 pixels = { 1280.0f, 720.0f };

	rg_viewport_init(&viewport, pixels);
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK_INT(viewport.stack_depth, 1);
	RG_CHECK_INT(viewport.stack[0], RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK(!rg_viewport_transitioning(&viewport));
	RG_CHECK(!rg_viewport_owns_input(&viewport));
	RG_CHECK_INT(rg_viewport_selected(&viewport), RG_SQUAD_INDEX_NONE);
	RG_CHECK(viewport.map_height >= RG_VIEWPORT_MAP_HEIGHT_MIN);
	RG_CHECK(viewport.map_height <= RG_VIEWPORT_MAP_HEIGHT_MAX);
	RG_CHECK(fabsf(viewport.pixels.x - 1280.0f) < 1e-3f);
	RG_CHECK(fabsf(viewport.pixels.y - 720.0f) < 1e-3f);

	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
	rg_viewport_camera_at(&viewport, &robot, NULL, &camera);

	/* First person is exactly the robot's own camera. */
	RG_CHECK(rg_v3_distance(camera.position, robot.eye) < 1e-5f);
	RG_CHECK(fabsf(rg_quat_dot(camera.rotation,
				   rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f),
						   robot.forward))) > 0.9999f);
	RG_CHECK(fabsf(camera.ortho_mix) < 1e-6f);
	RG_CHECK(fabsf(camera.fov_y - robot.fov_y) < 1e-6f);

	/* Degenerate viewport sizes are clamped rather than divided by. */
	rg_viewport_set_pixels(&viewport, rg_v2(0.0f, -5.0f));
	RG_CHECK(viewport.pixels.x >= 1.0f);
	RG_CHECK(viewport.pixels.y >= 1.0f);
	rg_viewport_set_pixels(&viewport, pixels);
}

RG_TEST(test_viewport_enter_map_blends_ortho_mix)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(4.0f, 1.8f, -9.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_viewport_camera camera;
	rg_vec2 pixels = { 1280.0f, 720.0f };
	float previous_mix;
	int tick;
	int ticks_to_finish = 0;

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);

	RG_CHECK(rg_viewport_enter_map(&viewport, NULL));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);
	RG_CHECK(rg_viewport_transitioning(&viewport));
	RG_CHECK(rg_viewport_owns_input(&viewport));
	RG_CHECK_INT(viewport.stack_depth, 2);
	RG_CHECK_INT(viewport.stack[1], RG_VIEWPORT_MAP);
	RG_CHECK_INT(viewport.switches, 1);
	RG_CHECK(fabsf(viewport.blend) < 1e-6f);

	/* The blend starts on the camera the player was already looking through. */
	rg_viewport_camera_at(&viewport, &robot, NULL, &camera);
	RG_CHECK(rg_v3_distance(camera.position, robot.eye) < 1e-4f);
	RG_CHECK(fabsf(camera.ortho_mix) < 1e-5f);

	previous_mix = camera.ortho_mix;
	for (tick = 0; tick < 40; tick++) {
		rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
		rg_viewport_camera_at(&viewport, &robot, NULL, &camera);
		RG_CHECK(camera.ortho_mix >= previous_mix - 1e-6f);
		RG_CHECK(camera.ortho_mix <= 1.0f + 1e-6f);
		previous_mix = camera.ortho_mix;
		if (!rg_viewport_transitioning(&viewport) && ticks_to_finish == 0) {
			ticks_to_finish = tick + 1;
		}
	}

	/* 0.18 s at a 1/60 s step is the eleventh tick, not the tenth. */
	RG_CHECK_INT(ticks_to_finish, 11);
	RG_CHECK(!rg_viewport_transitioning(&viewport));
	RG_CHECK(fabsf(viewport.blend - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(camera.ortho_mix - 1.0f) < 1e-6f);
	RG_CHECK(camera.position.y > robot.eye.y + RG_VIEWPORT_MAP_HEIGHT_MIN - 1.0f);

	/* Back down: the same blend runs with ortho_mix falling to zero. */
	RG_CHECK(rg_viewport_back(&viewport));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK(rg_viewport_transitioning(&viewport));
	previous_mix = 1.0f;
	for (tick = 0; tick < 12; tick++) {
		rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
		rg_viewport_camera_at(&viewport, &robot, NULL, &camera);
		RG_CHECK(camera.ortho_mix <= previous_mix + 1e-6f);
		previous_mix = camera.ortho_mix;
	}
	RG_CHECK(!rg_viewport_transitioning(&viewport));
	RG_CHECK(fabsf(camera.ortho_mix) < 1e-6f);
	RG_CHECK(rg_v3_distance(camera.position, robot.eye) < 1e-4f);
	RG_CHECK_INT(rg_viewport_selected(&viewport), RG_SQUAD_INDEX_NONE);

	/* Back at first person there is nothing left to unwind. */
	RG_CHECK(!rg_viewport_back(&viewport));
	RG_CHECK_INT(viewport.stack_depth, 1);
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
}

RG_TEST(test_viewport_transition_path_is_seamless)
{
	rg_viewport viewport;
	rg_vec3 eye = rg_v3(4.0f, 1.8f, -9.0f);
	rg_vec3 forward = rg_v3_normalize(rg_v3(0.4f, -0.1f, -1.0f));
	rg_viewport_robot robot = make_robot(eye, forward, 0.0f);
	rg_vec2 pixels = { 1280.0f, 720.0f };
	rg_viewport_camera samples[18];
	rg_viewport_camera previous;
	rg_vec3 segment;
	float segment_length;
	float total_path;
	float walked;
	float step_bound;
	int count;
	int direction;

	for (direction = 0; direction < 2; direction++) {
		int tick;

		rg_viewport_init(&viewport, pixels);
		rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);

		if (direction == 0) {
			RG_CHECK(rg_viewport_enter_map(&viewport, NULL));
		} else {
			/* Run the entry out, then record the return leg to first person. */
			RG_CHECK(rg_viewport_enter_map(&viewport, NULL));
			settle_viewport(&viewport, &robot, NULL, 16);
			RG_CHECK(rg_viewport_back(&viewport));
		}

		count = 0;
		rg_viewport_camera_at(&viewport, &robot, NULL, &samples[count]);
		count++;
		for (tick = 0; tick < 16; tick++) {
			rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
			rg_viewport_camera_at(&viewport, &robot, NULL, &samples[count]);
			count++;
		}
		RG_CHECK(!rg_viewport_transitioning(&viewport));

		/* The path starts on the camera the player was already looking through
		   and ends exactly on the destination camera. */
		if (direction == 0) {
			RG_CHECK(rg_v3_distance(samples[0].position, eye) < 1e-4f);
			RG_CHECK(fabsf(samples[count - 1].ortho_mix - 1.0f) < 1e-5f);
			RG_CHECK(rg_v3_distance(samples[count - 1].position,
						rg_v3(eye.x, robot.ground_y + viewport.map_height,
						      eye.z)) < 1e-3f);
		} else {
			RG_CHECK(fabsf(samples[0].ortho_mix - 1.0f) < 1e-5f);
			RG_CHECK(rg_v3_distance(samples[count - 1].position, eye) < 1e-3f);
			RG_CHECK(fabsf(samples[count - 1].ortho_mix) < 1e-5f);
		}

		segment = rg_v3_sub(samples[count - 1].position, samples[0].position);
		segment_length = rg_v3_length(segment);
		RG_CHECK(segment_length > 100.0f);

		/* The largest step the smoothstep profile can take on this path: it peaks
		   at 1.5x the average rate of travel. Anything above it is a jump. */
		step_bound = 1.5f * (VIEWPORT_TEST_TICK / RG_VIEWPORT_BLEND_SECONDS) *
				     segment_length * 1.02f + 1e-4f;
		total_path = 0.0f;
		walked = 0.0f;
		previous = samples[0];
		for (tick = 1; tick < count; tick++) {
			rg_vec3 probe = rg_v3_sub(samples[tick].position, samples[0].position);
			float travelled =
				rg_v3_dot(probe, rg_v3_scale(segment, 1.0f / segment_length));
			float step = rg_v3_distance(samples[tick].position, previous.position);

			RG_CHECK(step <= step_bound);
			/* Collinear with the endpoint segment and always moving forward: the
			   blend must not wander off the straight line between the cameras. */
			RG_CHECK(travelled >= walked - 1e-3f);
			RG_CHECK(travelled <= segment_length + 1e-3f);
			RG_CHECK(rg_v3_length(rg_v3_sub(probe,
							rg_v3_scale(segment,
								    travelled / segment_length))) <
				 1e-2f);
			/* The projection morphs with the path rather than snapping at a cut. */
			if (direction == 0) {
				RG_CHECK(samples[tick].ortho_mix >= samples[tick - 1].ortho_mix - 1e-6f);
			} else {
				RG_CHECK(samples[tick].ortho_mix <= samples[tick - 1].ortho_mix + 1e-6f);
			}
			/* Orientation stays a unit quaternion the whole way. */
			RG_CHECK(fabsf(rg_quat_dot(samples[tick].rotation,
						   samples[tick].rotation) - 1.0f) < 1e-5f);

			walked = travelled;
			total_path += step;
			previous = samples[tick];
		}
		/* Monotone along one line, so the steps add up to the endpoint distance. */
		RG_CHECK(fabsf(total_path - segment_length) < 0.02f * segment_length);
	}
}

RG_TEST(test_viewport_select_unit_camera)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(4.0f, 1.8f, -9.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_squad squad;
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 30.0f, 20.0f, -40.0f, 9u);
	rg_viewport_camera camera;
	rg_vec2 pixels = { 1280.0f, 720.0f };
	uint32_t slot;

	drone.camera_position = rg_v3(30.0f, 21.0f, -40.0f);
	drone.camera_rotation = rg_quat_yaw_pitch_roll(0.7f, -0.35f, 0.1f);
	drone.camera_fov = 1.1f;

	rg_squad_init(&squad);
	slot = rg_squad_add(&squad, &drone);
	RG_CHECK_INT(slot, 0u);

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);
	RG_CHECK(rg_viewport_enter_map(&viewport, &squad));
	settle_viewport(&viewport, &robot, &squad, 16);
	RG_CHECK(!rg_viewport_transitioning(&viewport));

	RG_CHECK(rg_viewport_select(&viewport, &squad, slot));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_UNIT);
	RG_CHECK_INT(rg_viewport_selected(&viewport), slot);
	RG_CHECK_INT(viewport.stack_depth, 3);
	RG_CHECK_INT(viewport.stack[2], RG_VIEWPORT_UNIT);
	RG_CHECK(rg_viewport_transitioning(&viewport));
	RG_CHECK(rg_viewport_owns_input(&viewport));

	settle_viewport(&viewport, &robot, &squad, 16);
	RG_CHECK(!rg_viewport_transitioning(&viewport));
	rg_viewport_camera_at(&viewport, &robot, &squad, &camera);

	/* In the drone's view the camera is the drone's camera, to the millimetre
	   and to a fifth of a degree. */
	RG_CHECK(rg_v3_distance(camera.position, drone.camera_position) < 1e-3f);
	RG_CHECK(fabsf(rg_quat_dot(camera.rotation, drone.camera_rotation)) > 0.99999f);
	RG_CHECK(fabsf(camera.fov_y - drone.camera_fov) < 1e-5f);
	RG_CHECK(fabsf(camera.ortho_mix) < 1e-6f);

	/* A different drone replaces the top of the stack instead of growing it. */
	{
		rg_squad_unit other = make_unit(RG_SQUAD_DRONE, -12.0f, 8.0f, 14.0f, 10u);

		other.camera_position = rg_v3(-12.0f, 9.0f, 14.0f);
		other.camera_rotation = rg_quat_yaw_pitch_roll(-2.0f, 0.2f, 0.0f);
		RG_CHECK_INT(rg_squad_add(&squad, &other), 1u);
		RG_CHECK(rg_viewport_select(&viewport, &squad, 1u));
		RG_CHECK_INT(viewport.stack_depth, 3);
		RG_CHECK_INT(rg_viewport_selected(&viewport), 1u);
		settle_viewport(&viewport, &robot, &squad, 16);
		rg_viewport_camera_at(&viewport, &robot, &squad, &camera);
		RG_CHECK(rg_v3_distance(camera.position, other.camera_position) < 1e-3f);
	}

	/* Leaving the drone returns to the map, because the map is in the stack. */
	RG_CHECK(rg_viewport_back(&viewport));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);
	RG_CHECK_INT(viewport.stack_depth, 2);
	settle_viewport(&viewport, &robot, &squad, 16);
	rg_viewport_camera_at(&viewport, &robot, &squad, &camera);
	RG_CHECK(fabsf(camera.ortho_mix - 1.0f) < 1e-5f);
	RG_CHECK(camera.position.y > robot.ground_y + RG_VIEWPORT_MAP_HEIGHT_MIN);

	RG_CHECK(rg_viewport_back(&viewport));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK_INT(viewport.stack_depth, 1);
}

RG_TEST(test_viewport_select_refusals)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(4.0f, 1.8f, -9.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_squad squad;
	rg_squad_unit blind = make_unit(RG_SQUAD_ROVER, 5.0f, 0.0f, -5.0f, 0u);
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 5.0f, 3.0f, -5.0f, 4u);
	rg_vec2 pixels = { 1280.0f, 720.0f };
	uint32_t switches;

	rg_squad_init(&squad);
	RG_CHECK_INT(rg_squad_add(&squad, &blind), 0u);
	RG_CHECK_INT(rg_squad_add(&squad, &drone), 1u);

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);
	RG_CHECK(rg_viewport_enter_map(&viewport, &squad));
	settle_viewport(&viewport, &robot, &squad, 16);
	switches = viewport.switches;

	/* A unit that never registered a camera cannot be switched into. */
	RG_CHECK(!rg_viewport_select(&viewport, &squad, 0u));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);
	RG_CHECK_INT(viewport.stack_depth, 2);
	RG_CHECK_INT(viewport.selected, RG_SQUAD_INDEX_NONE);
	RG_CHECK(!rg_viewport_transitioning(&viewport));
	RG_CHECK(viewport.refused);
	RG_CHECK_INT(viewport.switches, switches);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);
	RG_CHECK(!viewport.refused);

	/* A stale slot is refused the same way, and so is an out-of-range one. */
	RG_CHECK(!rg_viewport_select(&viewport, &squad, 7u));
	RG_CHECK_INT(viewport.stack_depth, 2);
	RG_CHECK(!rg_viewport_select(&viewport, &squad, RG_SQUAD_INDEX_NONE));
	RG_CHECK_INT(viewport.stack_depth, 2);
	RG_CHECK(!rg_viewport_select(&viewport, NULL, 1u));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);

	/* Remove the drone and the stale index stays refused. */
	RG_CHECK(rg_squad_remove(&squad, 1u));
	RG_CHECK(!rg_viewport_select(&viewport, &squad, 1u));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);
	RG_CHECK_INT(viewport.stack_depth, 2);
}

RG_TEST(test_viewport_unit_without_map_returns_to_first_person)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(2.0f, 1.8f, 1.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_squad squad;
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 15.0f, 10.0f, -20.0f, 6u);
	rg_vec2 pixels = { 1280.0f, 720.0f };
	uint32_t slot;

	rg_squad_init(&squad);
	drone.camera_position = rg_v3(15.0f, 11.0f, -20.0f);
	drone.camera_rotation = rg_quat_yaw_pitch_roll(1.0f, -0.2f, 0.0f);
	slot = rg_squad_add(&squad, &drone);

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);

	/* A shortcut straight from first person into a unit: the map is not in the
	   stack, so leaving the unit goes home rather than opening the map. */
	RG_CHECK(rg_viewport_select(&viewport, &squad, slot));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_UNIT);
	RG_CHECK_INT(viewport.stack_depth, 2);
	RG_CHECK_INT(viewport.stack[0], RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK_INT(viewport.stack[1], RG_VIEWPORT_UNIT);

	RG_CHECK(rg_viewport_back(&viewport));
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK_INT(viewport.stack_depth, 1);
	settle_viewport(&viewport, &robot, &squad, 16);
	{
		rg_viewport_camera camera;

		rg_viewport_camera_at(&viewport, &robot, &squad, &camera);
		RG_CHECK(rg_v3_distance(camera.position, robot.eye) < 1e-3f);
	}
}

RG_TEST(test_viewport_stack_never_exceeds_limit)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(0.0f, 1.8f, 0.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_squad squad;
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 5.0f, 3.0f, -5.0f, 4u);
	rg_vec2 pixels = { 800.0f, 600.0f };
	int i;

	rg_squad_init(&squad);
	drone.camera_position = rg_v3(5.0f, 4.0f, -5.0f);
	rg_squad_add(&squad, &drone);

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);

	RG_CHECK(rg_viewport_enter_map(&viewport, &squad));
	RG_CHECK(rg_viewport_select(&viewport, &squad, 0u));
	/* Re-entering the map from a unit's view is a deeper level of the same
	   three modes. */
	RG_CHECK(rg_viewport_enter_map(&viewport, &squad));
	RG_CHECK_INT(viewport.stack_depth, RG_VIEWPORT_STACK_MAX);
	RG_CHECK_INT(viewport.stack[3], RG_VIEWPORT_MAP);

	/* At the limit, further enters are refused and never half-apply. */
	RG_CHECK(!rg_viewport_select(&viewport, &squad, 0u));
	RG_CHECK(viewport.refused);
	RG_CHECK_INT(viewport.stack_depth, RG_VIEWPORT_STACK_MAX);
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_MAP);

	/* Unwinding pops exactly one level per request and lands on first person. */
	for (i = 0; i < RG_VIEWPORT_STACK_MAX - 1; i++) {
		RG_CHECK(rg_viewport_back(&viewport));
		RG_CHECK_INT(viewport.stack_depth, RG_VIEWPORT_STACK_MAX - 1 - i);
	}
	RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
	RG_CHECK(!rg_viewport_back(&viewport));
}

static uint32_t next_random(uint32_t *state)
{
	*state = *state * 1664525u + 1013904223u;
	return *state >> 8;
}

RG_TEST(test_viewport_always_unwinds_to_first_person)
{
	rg_squad squad;
	rg_squad_unit unit;
	rg_vec2 pixels = { 1280.0f, 720.0f };
	int attempt;

	rg_squad_init(&squad);
	unit = make_unit(RG_SQUAD_DRONE, 12.0f, 6.0f, -9.0f, 3u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_DRONE, -20.0f, 3.0f, 8.0f, 4u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_ROVER, 2.0f, 0.0f, -3.0f, 0u);
	rg_squad_add(&squad, &unit);
	unit = make_unit(RG_SQUAD_SCIENTIST, -4.0f, 0.0f, 6.0f, 5u);
	rg_squad_add(&squad, &unit);

	for (attempt = 0; attempt < 64; attempt++) {
		rg_viewport viewport;
		rg_viewport_robot robot = make_robot(rg_v3((float)attempt, 1.8f, -2.0f),
						     rg_v3(0.2f, 0.0f, -1.0f), 0.0f);
		uint32_t state = 0x9E3779B9u + (uint32_t)attempt;
		int step;
		int unwinds = 0;

		rg_viewport_init(&viewport, pixels);
		rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);

		for (step = 0; step < 20; step++) {
			uint32_t request = next_random(&state);

			switch (request % 6u) {
			case 0:
				(void)rg_viewport_enter_map(&viewport, &squad);
				break;
			case 1:
				(void)rg_viewport_select(&viewport, &squad, request % 6u);
				break;
			case 2:
				(void)rg_viewport_back(&viewport);
				break;
			case 3:
				(void)rg_viewport_cycle(&viewport, &squad,
							(request & 1u) ? 1 : -1);
				break;
			case 4:
				(void)rg_viewport_pick(&viewport, &squad,
						       rg_v2((float)(request % 1280u),
							     (float)(request % 720u)));
				break;
			default:
				(void)rg_viewport_zoom(&viewport,
						       ((float)(request % 200u)) - 100.0f);
				break;
			}

			/* The stack invariant holds after every single request. */
			RG_CHECK(viewport.stack_depth >= 1);
			RG_CHECK(viewport.stack_depth <= RG_VIEWPORT_STACK_MAX);
			RG_CHECK_INT(viewport.stack[0], RG_VIEWPORT_FIRST_PERSON);
			RG_CHECK_INT(viewport.stack[viewport.stack_depth - 1],
				     rg_viewport_current_mode(&viewport));

			rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);
			RG_CHECK(viewport.map_height >= RG_VIEWPORT_MAP_HEIGHT_MIN);
			RG_CHECK(viewport.map_height <= RG_VIEWPORT_MAP_HEIGHT_MAX);
		}

		while (rg_viewport_back(&viewport)) {
			unwinds++;
			rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, &squad);
			RG_CHECK(unwinds <= RG_VIEWPORT_STACK_MAX);
		}
		RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
		RG_CHECK_INT(viewport.stack_depth, 1);
		settle_viewport(&viewport, &robot, &squad, 16);
		RG_CHECK_INT(rg_viewport_current_mode(&viewport), RG_VIEWPORT_FIRST_PERSON);
		RG_CHECK_INT(rg_viewport_selected(&viewport), RG_SQUAD_INDEX_NONE);
		RG_CHECK(!rg_viewport_transitioning(&viewport));
		RG_CHECK(!rg_viewport_owns_input(&viewport));
	}
}

RG_TEST(test_viewport_zoom_clamps)
{
	rg_viewport viewport;
	rg_vec2 pixels = { 1280.0f, 720.0f };

	rg_viewport_init(&viewport, pixels);
	RG_CHECK(fabsf(viewport.map_height - 120.0f) < 1e-4f);

	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, 30.0f) - 150.0f) < 1e-4f);
	RG_CHECK(fabsf(viewport.map_height - 150.0f) < 1e-4f);

	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, 1000.0f) - RG_VIEWPORT_MAP_HEIGHT_MAX) < 1e-4f);
	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, 5.0f) - RG_VIEWPORT_MAP_HEIGHT_MAX) < 1e-4f);

	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, -1000.0f) - RG_VIEWPORT_MAP_HEIGHT_MIN) < 1e-4f);
	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, -5.0f) - RG_VIEWPORT_MAP_HEIGHT_MIN) < 1e-4f);

	/* Exact limit values are reported unchanged. */
	rg_viewport_zoom(&viewport, 1e6f);
	RG_CHECK(fabsf(rg_viewport_zoom(&viewport, 0.0f) - RG_VIEWPORT_MAP_HEIGHT_MAX) < 1e-4f);

	/* Nonsense deltas leave the framing where it was. */
	{
		float before = viewport.map_height;

		RG_CHECK(fabsf(rg_viewport_zoom(&viewport, NAN) - before) < 1e-4f);
	}
}

RG_TEST(test_viewport_map_camera_frames_the_robot)
{
	rg_viewport viewport;
	rg_viewport_robot robot = make_robot(rg_v3(37.5f, 1.85f, -12.25f),
					     rg_v3(0.3f, -0.15f, -1.0f), -3.5f);
	rg_vec2 pixels = { 1600.0f, 900.0f };
	rg_viewport_camera camera;
	rg_vec2 centre = { 800.0f, 450.0f };
	rg_vec2 marker;
	rg_vec3 ground = rg_v3(37.5f, -3.5f, -12.25f);
	rg_vec3 down = rg_v3(0.0f, -1.0f, 0.0f);
	rg_vec3 facing;

	rg_viewport_init(&viewport, pixels);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
	RG_CHECK(rg_viewport_enter_map(&viewport, NULL));
	settle_viewport(&viewport, &robot, NULL, 16);
	rg_viewport_camera_at(&viewport, &robot, NULL, &camera);

	/* Straight down from map_height above the robot's ground. */
	facing = rg_quat_forward(camera.rotation);
	RG_CHECK(rg_v3_dot(facing, down) > 0.9999f);
	RG_CHECK(fabsf(camera.position.y - (robot.ground_y + viewport.map_height)) < 1e-3f);
	RG_CHECK(fabsf(camera.position.x - robot.eye.x) < 1e-3f);
	RG_CHECK(fabsf(camera.position.z - robot.eye.z) < 1e-3f);
	RG_CHECK(fabsf(camera.ortho_mix - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(camera.ortho_size - viewport.map_height) < 1e-4f);

	/* Near-orthographic framing: the robot's own position is the centre pixel. */
	{
		rg_mat4 view_projection = rg_viewport_view_projection(&camera, pixels);
		bool invertible = false;

		/* A real camera matrix, not a degenerate or identity stand-in. */
		(void)rg_mat4_inverse(view_projection, &invertible);
		RG_CHECK(invertible);
		/* Orthographic: the clip w of every point is one, no perspective divide. */
		RG_CHECK(fabsf(view_projection.m[3][3] - 1.0f) < 1e-4f);
	}
	RG_CHECK(rg_viewport_project(&camera, pixels, ground, &marker));
	RG_CHECK(fabsf(marker.x - centre.x) < 1.0f);
	RG_CHECK(fabsf(marker.y - centre.y) < 1.0f);
	/* The robot's own eye is inside the frame, not clipped by the near plane. */
	{
		rg_vec2 eye_pixels;

		RG_CHECK(rg_viewport_project(&camera, pixels, robot.eye, &eye_pixels));
		RG_CHECK(fabsf(eye_pixels.x - centre.x) < 1.0f);
		RG_CHECK(fabsf(eye_pixels.y - centre.y) < 1.0f);
	}

	/* A unit 10 m east of the robot lands left or right of centre by exactly the
	   ortho scale, and 10 m north lands above it. */
	{
		float pixels_per_metre = pixels.y / camera.ortho_size;
		rg_vec2 east;
		rg_vec2 north;

		RG_CHECK(rg_viewport_project(&camera, pixels,
					     rg_v3(ground.x + 10.0f, ground.y, ground.z), &east));
		RG_CHECK(rg_viewport_project(&camera, pixels,
					     rg_v3(ground.x, ground.y, ground.z - 10.0f), &north));
		RG_CHECK(fabsf(fabsf(east.x - centre.x) - 10.0f * pixels_per_metre) < 0.5f);
		RG_CHECK(fabsf(north.y - centre.y + 10.0f * pixels_per_metre) < 0.5f);
		RG_CHECK(fabsf(east.y - centre.y) < 0.5f);
		RG_CHECK(fabsf(north.x - centre.x) < 0.5f);
	}

	/* Points far outside the rectangle are reported off-screen, and nothing
	   behind the map camera is. */
	RG_CHECK(!rg_viewport_project(&camera, pixels,
				      rg_v3(ground.x + 500.0f, ground.y, ground.z), &marker));
	RG_CHECK(!rg_viewport_project(&camera, pixels,
				      rg_v3(ground.x, ground.y + 200.0f, ground.z), &marker));

	/* Zooming the map keeps the robot centred and the framing orthographic. */
	rg_viewport_zoom(&viewport, -60.0f);
	rg_viewport_update(&viewport, VIEWPORT_TEST_TICK, &robot, NULL);
	rg_viewport_camera_at(&viewport, &robot, NULL, &camera);
	RG_CHECK(fabsf(camera.ortho_size - viewport.map_height) < 1e-4f);
	RG_CHECK(rg_viewport_project(&camera, pixels, ground, &marker));
	RG_CHECK(fabsf(marker.x - centre.x) < 1.0f);
	RG_CHECK(fabsf(marker.y - centre.y) < 1.0f);
}

RG_TEST(test_viewport_is_deterministic)
{
	rg_viewport first;
	rg_viewport second;
	rg_viewport_robot robot = make_robot(rg_v3(1.0f, 1.8f, 2.0f), rg_v3(0.0f, 0.0f, -1.0f),
					     0.0f);
	rg_squad squad;
	rg_squad_unit drone = make_unit(RG_SQUAD_DRONE, 6.0f, 4.0f, -8.0f, 2u);
	rg_vec2 pixels = { 1024.0f, 768.0f };
	int run;

	rg_squad_init(&squad);
	rg_squad_add(&squad, &drone);

	for (run = 0; run < 2; run++) {
		rg_viewport *viewport = run == 0 ? &first : &second;
		int tick;

		rg_viewport_init(viewport, pixels);
		rg_viewport_update(viewport, VIEWPORT_TEST_TICK, &robot, &squad);
		rg_viewport_enter_map(viewport, &squad);
		for (tick = 0; tick < 3; tick++) {
			rg_viewport_update(viewport, VIEWPORT_TEST_TICK, &robot, &squad);
		}
		rg_viewport_select(viewport, &squad, 0u);
		for (tick = 0; tick < 20; tick++) {
			rg_viewport_update(viewport, VIEWPORT_TEST_TICK, &robot, &squad);
		}
	}

	RG_CHECK_INT(first.mode, second.mode);
	RG_CHECK_INT(first.stack_depth, second.stack_depth);
	RG_CHECK_INT(first.switches, second.switches);
	RG_CHECK_INT(first.selected, second.selected);
	RG_CHECK(memcmp(&first.from, &second.from, sizeof(first.from)) == 0);
	RG_CHECK(memcmp(&first.to, &second.to, sizeof(first.to)) == 0);
	RG_CHECK(first.blend == second.blend);
	RG_CHECK(first.time_in_mode == second.time_in_mode);
}
