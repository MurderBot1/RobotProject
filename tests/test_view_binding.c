#include "harness.h"

#include <math.h>

#include "rg_squad.h"
#include "rg_view.h"
#include "rg_viewport.h"
#include "rg_viewport_view.h"

/* The adapter's claims: whichever mode the port is in, exactly that engine view
   is enabled and active, its control mode matches, its camera is the port's
   camera, and the audio listener that follows the active view is the port's. */

static rg_vec2 full_pixels(void)
{
	return rg_v2(2560.0f, 1440.0f);
}

static rg_viewport_robot robot_state(void)
{
	rg_viewport_robot robot;

	robot.eye = rg_v3(4.0f, 1.7f, -9.0f);
	robot.forward = rg_v3(0.0f, 0.0f, -1.0f);
	robot.up = rg_v3(0.0f, 1.0f, 0.0f);
	robot.fov_y = 70.0f * RG_DEG_TO_RAD;
	robot.ground_y = 0.0f;
	return robot;
}

static uint32_t add_rover(rg_squad *squad)
{
	rg_squad_unit unit;

	memset(&unit, 0, sizeof(unit));
	unit.kind = RG_SQUAD_ROVER;
	unit.position = rg_v3(12.0f, 0.0f, -20.0f);
	unit.heading = 0.3f;
	unit.battery = 0.62f;
	unit.label = "R1";
	unit.camera_position = rg_v3(12.0f, 2.1f, -20.0f);
	unit.camera_rotation = rg_quat_yaw_pitch_roll(0.3f, -0.1f, 0.0f);
	unit.camera_fov = 60.0f * RG_DEG_TO_RAD;
	unit.view = (rg_handle){ 1u, 1u };
	return rg_squad_add(squad, &unit);
}

RG_TEST(test_view_binding_first_person_is_robot)
{
	rg_views *views = rg_views_create();
	rg_viewport vp;
	rg_viewport_views binding;
	rg_viewport_robot robot = robot_state();
	rg_squad squad;
	rg_viewport_camera camera;
	rg_view_config config = { 0 };
	rg_view_id active;

	rg_squad_init(&squad);
	rg_viewport_views_init(&binding);
	rg_viewport_init(&vp, full_pixels());

	config.kind = RG_VIEW_FIRST_PERSON;
	config.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	config.primary = true;
	config.enabled = true;
	binding.robot = rg_views_add(views, &config);

	config.kind = RG_VIEW_MAP;
	config.primary = false;
	binding.map = rg_views_add(views, &config);

	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	active = rg_viewport_apply(views, &vp, &camera, &binding, &squad);

	RG_CHECK(active == binding.robot);
	RG_CHECK(rg_views_active(views) == binding.robot);
	RG_CHECK_INT(rg_views_control(views, binding.robot), RG_CONTROL_PLAYER);
	RG_CHECK(rg_views_enabled(views, binding.robot));
	RG_CHECK(!rg_views_enabled(views, binding.map));

	/* The engine's own listener must be the port's camera, because that is what
	   makes audio follow a switch. */
	{
		rg_view_state state;
		rg_audio_listener listener;

		RG_CHECK(rg_views_get(views, binding.robot, &state));
		rg_camera_to_listener(&state.camera, NULL, &listener);
		{
			rg_vec3 listener_position =
				rg_v3(listener.position[0], listener.position[1], listener.position[2]);

			RG_CHECK(rg_v3_distance(listener_position, camera.position) < 1e-4f);
		}
	}

	rg_views_destroy(views);
}

RG_TEST(test_view_binding_map_and_unit_switch)
{
	rg_views *views = rg_views_create();
	rg_viewport vp;
	rg_viewport_views binding;
	rg_viewport_robot robot = robot_state();
	rg_squad squad;
	rg_viewport_camera camera;
	rg_view_config config = { 0 };
	uint32_t rover;
	rg_view_id unit_view;
	rg_view_id active;

	rg_squad_init(&squad);
	rg_viewport_views_init(&binding);
	rg_viewport_init(&vp, full_pixels());

	config.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	config.enabled = true;
	config.kind = RG_VIEW_FIRST_PERSON;
	config.primary = true;
	binding.robot = rg_views_add(views, &config);
	config.kind = RG_VIEW_MAP;
	config.primary = false;
	binding.map = rg_views_add(views, &config);
	config.kind = RG_VIEW_ROVER;
	unit_view = rg_views_add(views, &config);

	rover = add_rover(&squad);
	RG_CHECK_INT(rover, 0);
	RG_CHECK(rg_viewport_views_register(&binding, rover, unit_view));

	/* Into the map: the map view owns the screen. */
	RG_CHECK(rg_viewport_enter_map(&vp, &squad));
	for (int i = 0; i < 20; ++i) {
		rg_viewport_update(&vp, 1.0f / 60.0f, &robot, &squad);
	}
	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	active = rg_viewport_apply(views, &vp, &camera, &binding, &squad);
	RG_CHECK(active == binding.map);
	RG_CHECK_INT(rg_views_control(views, binding.map), RG_CONTROL_MAP);
	RG_CHECK(rg_views_enabled(views, binding.map));
	RG_CHECK(!rg_views_enabled(views, binding.robot));

	/* Into the rover: its own view, remote control. */
	RG_CHECK(rg_viewport_select(&vp, &squad, rover));
	for (int i = 0; i < 20; ++i) {
		rg_viewport_update(&vp, 1.0f / 60.0f, &robot, &squad);
	}
	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	active = rg_viewport_apply(views, &vp, &camera, &binding, &squad);
	RG_CHECK(active == unit_view);
	RG_CHECK_INT(rg_views_control(views, unit_view), RG_CONTROL_REMOTE);
	RG_CHECK(!rg_views_enabled(views, binding.map));

	/* The rover's camera is where the rover said it is, to within the blend
	   having finished. */
	{
		rg_view_state state;

		RG_CHECK(rg_views_get(views, unit_view, &state));
		RG_CHECK(rg_v3_distance(state.camera.position, rg_v3(12.0f, 2.1f, -20.0f)) < 0.02f);
	}

	/* Back out returns the robot its eyes. */
	RG_CHECK(rg_viewport_back(&vp));
	for (int i = 0; i < 20; ++i) {
		rg_viewport_update(&vp, 1.0f / 60.0f, &robot, &squad);
	}
	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	active = rg_viewport_apply(views, &vp, &camera, &binding, &squad);
	RG_CHECK(active == binding.map);
	RG_CHECK(rg_viewport_back(&vp));
	for (int i = 0; i < 20; ++i) {
		rg_viewport_update(&vp, 1.0f / 60.0f, &robot, &squad);
	}
	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	active = rg_viewport_apply(views, &vp, &camera, &binding, &squad);
	RG_CHECK(active == binding.robot);
	RG_CHECK(rg_v3_distance(camera.position, robot.eye) < 0.01f);

	rg_views_destroy(views);
}

RG_TEST(test_view_binding_unregistered_view_is_refused)
{
	rg_views *views = rg_views_create();
	rg_viewport vp;
	rg_viewport_views binding;
	rg_viewport_robot robot = robot_state();
	rg_squad squad;
	rg_viewport_camera camera;

	rg_squad_init(&squad);
	rg_viewport_views_init(&binding);
	rg_viewport_init(&vp, full_pixels());

	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	RG_CHECK(rg_viewport_apply(views, &vp, &camera, &binding, &squad) == RG_VIEW_ID_NONE);

	rg_views_destroy(views);
}

RG_TEST(test_view_binding_render_matrix_matches_the_view)
{
	rg_viewport vp;
	rg_viewport_robot robot = robot_state();
	rg_squad squad;
	rg_viewport_camera camera;
	rg_mat4 matrix;

	rg_squad_init(&squad);
	rg_viewport_init(&vp, full_pixels());

	rg_viewport_camera_at(&vp, &robot, &squad, &camera);
	matrix = rg_viewport_render_matrix(&vp, &camera);

	/* A point straight ahead of the first-person camera lands in the centre of the
	   frame with a sane depth, which is what the renderer needs from this matrix. */
	{
		rg_vec3 ahead = rg_v3(robot.eye.x, robot.eye.y, robot.eye.z - 25.0f);
		rg_vec4 point = rg_mat4_transform_vec4(matrix, rg_v4(ahead.x, ahead.y, ahead.z, 1.0f));

		RG_CHECK(fabsf(point.x / point.w) < 1e-3f);
		RG_CHECK(fabsf(point.y / point.w) < 1e-3f);
		RG_CHECK(point.w > 0.0f);
		RG_CHECK(point.z / point.w > 0.0f);
		RG_CHECK(point.z / point.w < 1.0f);
	}
}
