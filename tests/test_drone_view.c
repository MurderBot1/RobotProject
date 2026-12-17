#include "harness.h"

#include <math.h>

#include "drone/rg_drone_view.h"

#define STEP (1.0f / 60.0f)

void test_drone_views_register_four_feeds(void)
{
	rg_views *views = rg_views_create();
	rg_drone_view_set set;
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	int distinct = 0;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	RG_CHECK(rg_drone_view_register(&set, views, &drone));

	for (int i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_view_state state;

		RG_CHECK(set.ids[i] != RG_VIEW_ID_NONE);
		RG_CHECK(rg_views_get(views, set.ids[i], &state));
		RG_CHECK_INT(state.kind, RG_VIEW_DRONE);
		/* Exactly one feed is enabled at a time, so a drone switch is a view
		   switch and not four half-drawn viewports. */
		if (state.enabled) {
			distinct++;
		}
	}
	RG_CHECK_INT(distinct, 1);

	rg_drone_view_release(&set, views);
	{
		rg_view_state state;

		RG_CHECK(!rg_views_get(views, set.ids[0], &state));
	}
	rg_views_destroy(views);
}

void test_drone_views_switch_is_a_view_switch(void)
{
	rg_views *views = rg_views_create();
	rg_drone_view_set set;
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();

	rg_drone_init(&drone, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	RG_CHECK(rg_drone_view_register(&set, views, &drone));
	rg_drone_view_sync(views, &set, &drone);

	for (int i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_view_state state;
		rg_camera listener;
		rg_vec3 feed_forward;

		RG_CHECK(rg_drone_view_switch(views, &set, &drone, (rg_drone_camera_id)i));
		RG_CHECK_INT(rg_views_active(views), set.ids[i]);
		RG_CHECK_INT(rg_drone_active_camera(&drone), i);
		RG_CHECK_INT(rg_drone_view_active(&set, &drone), set.ids[i]);
		RG_CHECK(rg_views_get(views, set.ids[i], &state));
		RG_CHECK_INT(state.control, RG_CONTROL_REMOTE);

		/* The view the renderer would use points where the feed says it does, which
		   is what keeps the audio listener and the HUD on the same camera. */
		feed_forward = rg_drone_camera_forward(&drone, (rg_drone_camera_id)i);
		listener = state.camera;
		RG_CHECK(rg_v3_dot(rg_camera_forward(&listener), feed_forward) > 0.999f);
		RG_CHECK(rg_v3_distance(state.camera.position, drone.cameras[i].position) < 1e-4f);
	}

	/* An out-of-range camera is refused rather than clamping onto a feed the player
	   did not ask for. */
	RG_CHECK(!rg_drone_view_switch(views, &set, &drone, (rg_drone_camera_id)RG_DRONE_CAMERA_COUNT));
	RG_CHECK_INT(rg_drone_active_camera(&drone), RG_DRONE_CAMERA_RIGHT);

	rg_drone_view_release(&set, views);
	rg_views_destroy(views);
}

void test_drone_views_track_the_airframe(void)
{
	rg_views *views = rg_views_create();
	rg_drone_view_set set;
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	rg_vec3 spawn;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 60.0f, 0.0f), 0.0f);
	spawn = drone.state.position;
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_BOTH);
	RG_CHECK(rg_drone_view_register(&set, views, &drone));

	/* Fly it a while, then sync: every feed must have moved with it. */
	input = rg_drone_input_hover(&drone);
	input.pitch = 0.4f;
	for (int i = 0; i < 120; ++i) {
		rg_drone_step(&drone, &input, STEP);
	}
	RG_CHECK(rg_v3_distance(drone.state.position, spawn) > 1.0f);
	rg_drone_view_sync(views, &set, &drone);

	for (int i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_view_state state;

		RG_CHECK(rg_views_get(views, set.ids[i], &state));
		RG_CHECK(rg_v3_distance(state.camera.position, drone.cameras[i].position) < 1e-4f);
		RG_CHECK(rg_v3_distance(state.camera.position, spawn) > 1.0f);
	}

	rg_drone_view_release(&set, views);
	rg_views_destroy(views);
}
