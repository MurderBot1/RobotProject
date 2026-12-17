#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rover.h"
#include "rg_rover_view.h"
#include "rg_view.h"

#include "rover_fixture.h"

/* The rover's view, driven through the real view stack: this is the wiring the game
   will use, so it is tested against the engine's own view system rather than a stub. */

static rg_rover place_rover(test_world *world, rg_rover_world *adapter, rg_rover *rover)
{
	*adapter = make_world(world);
	rg_rover_place(rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	rg_rover_controls idle = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(rover, adapter, idle, 120);
	return *rover;
}

RG_TEST(test_rover_view_registers_as_a_rover_view)
{
	rg_views *views = rg_views_create();
	RG_CHECK(views != NULL);
	RG_CHECK_INT(rg_views_count(views), 0);

	/* The robot's first-person view exists first, as it does in the game: the view
	   system makes the first view added active, so the rover must not steal it. */
	rg_view_config first_person;
	memset(&first_person, 0, sizeof(first_person));
	first_person.kind = RG_VIEW_FIRST_PERSON;
	first_person.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	first_person.fov_y = 1.2f;
	first_person.z_near = 0.05f;
	first_person.z_far = 2000.0f;
	first_person.primary = true;
	first_person.enabled = true;
	const rg_view_id robot = rg_views_add(views, &first_person);
	RG_CHECK_INT(rg_views_count(views), 1);
	RG_CHECK_INT(rg_views_active(views), robot);

	rg_rover_view rig;
	RG_CHECK(rg_rover_view_create(&rig, views));
	RG_CHECK_INT(rg_views_count(views), 2);

	rg_view_state state;
	RG_CHECK(rg_views_get(views, rig.id, &state));
	RG_CHECK_INT(state.kind, RG_VIEW_ROVER);
	RG_CHECK(fabsf(state.default_fov_y - RG_ROVER_VIEW_FOV_DRIVER) < 1e-4f);
	RG_CHECK(!rg_views_enabled(views, rig.id));
	RG_CHECK(!rg_rover_view_is_active(&rig, views));

	RG_CHECK_INT(rg_views_active(views), robot);

	rg_rover_view_destroy(&rig, views);
	RG_CHECK_INT(rg_views_count(views), 1);
	rg_views_destroy(views);
}

RG_TEST(test_rover_view_driver_camera_sits_in_the_drivers_head)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter;
	rg_rover rover;
	place_rover(&world, &adapter, &rover);

	rg_views *views = rg_views_create();
	rg_rover_view rig;
	RG_CHECK(rg_rover_view_create(&rig, views));
	rg_rover_view_set_mode(&rig, RG_ROVER_CAMERA_DRIVER);
	rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);

	rg_view_state state;
	RG_CHECK(rg_views_get(views, rig.id, &state));

	const rg_vec3 expected =
		rg_v3_add(rover.position, rg_quat_rotate_vec3(rover.orientation, rg_v3(0.62f, 0.91f, -1.05f)));
	RG_CHECK(rg_v3_distance(state.camera.position, expected) < 1e-3f);
	RG_CHECK(fabsf(state.camera.fov_y - RG_ROVER_VIEW_FOV_DRIVER) < 1e-4f);

	/* Looking where the chassis looks: down -Z on flat ground. */
	const rg_vec3 forward = rg_camera_forward(&state.camera);
	RG_CHECK(forward.z < -0.99f);
	RG_CHECK(fabsf(forward.y) < 0.02f);

	rg_views_destroy(views);
}

RG_TEST(test_rover_view_chase_sits_behind_and_above)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter;
	rg_rover rover;
	place_rover(&world, &adapter, &rover);

	rg_views *views = rg_views_create();
	rg_rover_view rig;
	RG_CHECK(rg_rover_view_create(&rig, views));
	rg_rover_view_set_mode(&rig, RG_ROVER_CAMERA_CHASE);
	for (int i = 0; i < 30; ++i) {
		rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);
	}

	rg_view_state state;
	RG_CHECK(rg_views_get(views, rig.id, &state));
	RG_CHECK(fabsf(state.camera.fov_y - RG_ROVER_VIEW_FOV_CHASE) < 1e-4f);

	const rg_vec3 to_camera = rg_v3_sub(state.camera.position, rover.position);
	const rg_vec3 body_forward = rg_quat_forward(rover.orientation);
	RG_CHECK(rg_v3_dot(to_camera, body_forward) < -3.0f);
	RG_CHECK(state.camera.position.y > rover.position.y + 1.5f);

	/* And it looks back at the rover, so its forward points down the chase offset. */
	const rg_vec3 forward = rg_camera_forward(&state.camera);
	RG_CHECK(rg_v3_dot(forward, to_camera) < -3.0f);

	rg_views_destroy(views);
}

RG_TEST(test_rover_view_activation_switches_control_and_the_listener)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter;
	rg_rover rover;
	place_rover(&world, &adapter, &rover);

	rg_views *views = rg_views_create();
	rg_rover_view rig;
	RG_CHECK(rg_rover_view_create(&rig, views));
	rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);

	RG_CHECK(rg_rover_view_activate(&rig, views));
	RG_CHECK(rg_rover_view_is_active(&rig, views));
	RG_CHECK(rg_views_enabled(views, rig.id));
	RG_CHECK_INT(rg_views_control(views, rig.id), RG_CONTROL_REMOTE);
	RG_CHECK_INT(rg_views_active(views), rig.id);

	/* The ears follow the eyes: the listener is the view's own camera. */
	rg_view_state state;
	RG_CHECK(rg_views_get(views, rig.id, &state));
	rg_audio_listener listener;
	rg_rover_view_listener(&rig, views, NULL, &listener);
	RG_CHECK(fabsf(listener.position[0] - state.camera.position.x) < 1e-3f);
	RG_CHECK(fabsf(listener.position[1] - state.camera.position.y) < 1e-3f);
	RG_CHECK(fabsf(listener.position[2] - state.camera.position.z) < 1e-3f);
	/* The listener's forward is the camera's, so the ears cannot disagree. */
	RG_CHECK(listener.forward[2] < -0.99f);

	rg_views_destroy(views);
}

RG_TEST(test_rover_view_switching_modes_does_not_fly_the_camera)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter;
	rg_rover rover;
	place_rover(&world, &adapter, &rover);

	rg_views *views = rg_views_create();
	rg_rover_view rig;
	RG_CHECK(rg_rover_view_create(&rig, views));

	rg_rover_view_set_mode(&rig, RG_ROVER_CAMERA_CHASE);
	for (int i = 0; i < 30; ++i) {
		rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);
	}
	rg_view_state chase_state;
	RG_CHECK(rg_views_get(views, rig.id, &chase_state));

	/* Back to the driver, then out to the chase again: the first chase frame must be
	   at the rig's resting offset, not swept in from wherever it was. */
	rg_rover_view_set_mode(&rig, RG_ROVER_CAMERA_DRIVER);
	rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);
	rg_view_state driver_state;
	RG_CHECK(rg_views_get(views, rig.id, &driver_state));
	RG_CHECK(rg_v3_distance(driver_state.camera.position, chase_state.camera.position) > 2.0f);

	rg_rover_view_set_mode(&rig, RG_ROVER_CAMERA_CHASE);
	rg_rover_view_update(&rig, views, &rover, &adapter, 1.0f, TEST_TICK);
	rg_view_state reseated;
	RG_CHECK(rg_views_get(views, rig.id, &reseated));
	RG_CHECK(rg_v3_distance(reseated.camera.position, chase_state.camera.position) < 0.5f);

	rg_views_destroy(views);
}
