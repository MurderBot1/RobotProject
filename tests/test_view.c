#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_view.h"
#include "tests.h"

static bool near_f(float actual, float expected)
{
	return fabsf(actual - expected) < 1e-4f;
}

static rg_views *make_views(void)
{
	rg_views *views = rg_views_create();

	RG_CHECK(views != NULL);
	return views;
}

static rg_view_config make_config(rg_view_kind kind)
{
	rg_view_config config;

	memset(&config, 0, sizeof config);
	config.kind = kind;
	config.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	config.fov_y = RG_HALF_PI;
	config.z_near = 1.0f;
	config.z_far = 101.0f;
	config.enabled = true;

	return config;
}

RG_TEST(test_view_projection)
{
	rg_camera camera = rg_camera_default(RG_VIEW_FIRST_PERSON);
	rg_mat4 view;
	rg_mat4 projection;
	rg_mat4 view_projection;
	rg_vec4 clip;
	float z_ndc;

	RG_CHECK_INT(camera.kind, RG_VIEW_FIRST_PERSON);

	/* Camera five metres up the +Z axis looking down -Z at the origin: the point
	   is dead centre at w = 5, and the reversed perspective depth lands at
	   far * (5 - near) / (5 * (far - near)) = 101 * 4 / 500. */
	camera.position = rg_v3(0.0f, 0.0f, 5.0f);
	camera.z_near = 1.0f;
	camera.z_far = 101.0f;
	view = rg_camera_view_matrix(&camera);
	projection = rg_camera_projection_matrix(&camera, 1.0f);
	view_projection = rg_mat4_mul(projection, view);

	clip = rg_mat4_transform_vec4(view_projection, rg_v4(0.0f, 0.0f, 0.0f, 1.0f));
	RG_CHECK(near_f(clip.x, 0.0f));
	RG_CHECK(near_f(clip.y, 0.0f));
	RG_CHECK(near_f(clip.w, 5.0f));
	z_ndc = clip.z / clip.w;
	RG_CHECK(near_f(z_ndc, 0.808f));

	clip = rg_mat4_transform_vec4(view_projection, rg_v4(0.0f, 0.0f, -5.0f, 1.0f));
	RG_CHECK(near_f(clip.w, 10.0f));
	RG_CHECK(near_f(clip.z / clip.w, 101.0f * 9.0f / (10.0f * 100.0f)));

	/* A 90 degree vertical fov and a square aspect put x = 1 at one unit to the
	   right, five metres away: ndc 1/5. */
	{
		rg_camera centred = rg_camera_default(RG_VIEW_FIRST_PERSON);
		rg_mat4 square;
		rg_vec4 point;

		centred.fov_y = RG_HALF_PI;
		square = rg_camera_projection_matrix(&centred, 1.0f);
		point = rg_mat4_transform_vec4(
			rg_mat4_mul(square, rg_camera_view_matrix(&centred)),
			rg_v4(1.0f, 0.0f, -5.0f, 1.0f));
		RG_CHECK(near_f(point.x / point.w, 0.2f));
		RG_CHECK(near_f(point.y / point.w, 0.0f));

		point = rg_mat4_transform_vec4(
			rg_mat4_mul(square, rg_camera_view_matrix(&centred)),
			rg_v4(0.0f, 1.0f, -5.0f, 1.0f));
		RG_CHECK(near_f(point.y / point.w, 0.2f));
	}

	/* The aspect stretches x only. */
	{
		rg_camera centred = rg_camera_default(RG_VIEW_FIRST_PERSON);
		rg_mat4 wide;

		centred.fov_y = RG_HALF_PI;
		wide = rg_camera_projection_matrix(&centred, 2.0f);
		rg_vec4 point = rg_mat4_transform_vec4(
			rg_mat4_mul(wide, rg_camera_view_matrix(&centred)),
			rg_v4(1.0f, 0.0f, -5.0f, 1.0f));

		RG_CHECK(near_f(point.x / point.w, 0.1f));
	}

	/* A map camera is orthographic: the height it covers is the full ndc range,
	   and the width follows the aspect. */
	{
		rg_camera map = rg_camera_default(RG_VIEW_MAP);
		rg_mat4 ortho;
		rg_vec4 point;

		map.position = rg_v3(0.0f, 100.0f, 0.0f);
		map.rotation = rg_quat_yaw_pitch_roll(0.0f, -RG_HALF_PI, 0.0f);
		map.fov_y = 100.0f;
		ortho = rg_mat4_mul(rg_camera_projection_matrix(&map, 2.0f),
				    rg_camera_view_matrix(&map));

		point = rg_mat4_transform_vec4(ortho, rg_v4(100.0f, 0.0f, 0.0f, 1.0f));
		RG_CHECK(near_f(point.x / point.w, 1.0f));
		RG_CHECK(near_f(point.y / point.w, 0.0f));

		point = rg_mat4_transform_vec4(ortho, rg_v4(0.0f, 0.0f, -25.0f, 1.0f));
		RG_CHECK(near_f(point.x / point.w, 0.0f));
		RG_CHECK(near_f(point.y / point.w, 0.5f));

		/* Looking straight down: forward is -Y with no depth attenuation. */
		RG_CHECK(near_f(rg_camera_forward(&map).y, -1.0f));
		point = rg_mat4_transform_vec4(ortho, rg_v4(0.0f, -20.0f, 0.0f, 1.0f));
		RG_CHECK(point.w == 1.0f);
	}
}

RG_TEST(test_view_orbit_map)
{
	rg_views *views = make_views();
	rg_view_config config = make_config(RG_VIEW_MAP);
	rg_view_state state;
	rg_view_id id;
	rg_gfx_view gfx;
	rg_vec2 screen;

	config.near_height_map = 100.0f;
	id = rg_views_add(views, &config);
	RG_CHECK(id != RG_VIEW_ID_NONE);

	rg_views_update_map(views, id, rg_v3(10.0f, 0.0f, 20.0f), 0.0f, 100.0f);
	RG_CHECK(rg_views_get(views, id, &state));

	/* Straight down from above the focus: high enough that everything standing on
	   the map still sits in front of the near plane (1.5x the covered height plus
	   the clearance), horizon level. */
	RG_CHECK(near_f(state.camera.position.x, 10.0f));
	RG_CHECK(near_f(state.camera.position.y, 100.0f * 1.5f + RG_VIEW_MAP_CLEARANCE));
	RG_CHECK(near_f(state.camera.position.z, 20.0f));
	RG_CHECK(near_f(rg_camera_forward(&state.camera).y, -1.0f));
	RG_CHECK(near_f(state.camera.fov_y, 100.0f));

	RG_CHECK(rg_views_to_gfx(views, id, 200, 100, &gfx));
	RG_CHECK(near_f(gfx.width, 200.0f));
	RG_CHECK(near_f(gfx.height, 100.0f));
	/* Orthographic: the projection's near/far do not shrink the world. */
	{
		rg_vec4 point = rg_mat4_transform_vec4(gfx.view_projection, rg_v4(10.0f, 0.0f, 20.0f, 1.0f));

		RG_CHECK(near_f(point.x / point.w, 0.0f));
		RG_CHECK(near_f(point.y / point.w, 0.0f));

		/* A 30 m tower on the focus point must still project in front of the eye:
		   its top has to land inside the clip range, not behind the near plane. */
		point = rg_mat4_transform_vec4(gfx.view_projection, rg_v4(10.0f, 30.0f, 20.0f, 1.0f));
		RG_CHECK(point.z / point.w > 0.0f);
		RG_CHECK(point.z / point.w < 1.0f);
	}

	RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 200, 100, &state.rect,
					rg_v3(10.0f, 0.0f, 20.0f), &screen));
	RG_CHECK(near_f(screen.x, 100.0f));
	RG_CHECK(near_f(screen.y, 50.0f));

	/* North is up: fifty metres away on a hundred metre tall view is the top edge. */
	RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 200, 100, &state.rect,
					rg_v3(10.0f, 0.0f, -30.0f), &screen));
	RG_CHECK(near_f(screen.x, 100.0f));
	RG_CHECK(near_f(screen.y, 0.0f));

	/* Zooming out halves where that point lands. */
	rg_views_update_map(views, id, rg_v3(10.0f, 0.0f, 20.0f), 0.0f, 200.0f);
	RG_CHECK(rg_views_get(views, id, &state));
	RG_CHECK(rg_views_to_gfx(views, id, 200, 100, &gfx));
	RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 200, 100, &state.rect,
					rg_v3(10.0f, 0.0f, -30.0f), &screen));
	RG_CHECK(near_f(screen.y, 25.0f));

	/* A quarter turn of yaw swings the compass a quarter turn: a point west of the
	   focus is now the one at the top of the inset. */
	rg_views_update_map(views, id, rg_v3(10.0f, 0.0f, 20.0f), RG_HALF_PI, 100.0f);
	RG_CHECK(rg_views_get(views, id, &state));
	RG_CHECK(rg_views_to_gfx(views, id, 200, 100, &gfx));
	RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 200, 100, &state.rect,
					rg_v3(-40.0f, 0.0f, 20.0f), &screen));
	RG_CHECK(near_f(screen.x, 100.0f));
	RG_CHECK(near_f(screen.y, 0.0f));

	rg_views_destroy(views);
}

RG_TEST(test_view_switch)
{
	rg_views *views = make_views();
	rg_view_config first_person = make_config(RG_VIEW_FIRST_PERSON);
	rg_view_config map = make_config(RG_VIEW_MAP);
	rg_view_config extra;
	rg_view_state state;
	rg_view_id fp;
	rg_view_id inset;
	rg_view_id filler;
	rg_gfx_view gfx;
	rg_camera remote;
	uint32_t i;

	first_person.primary = true;
	first_person.show_sky = true;
	first_person.overlay_flags = RG_VIEW_NO_POST;
	map.rect = rg_v4(0.72f, 0.04f, 0.24f, 0.43f);
	map.near_height_map = 420.0f;
	map.enabled = false;
	map.show_sky = false;
	map.overlay_flags = RG_VIEW_NO_POST;

	fp = rg_views_add(views, &first_person);
	inset = rg_views_add(views, &map);
	RG_CHECK(fp != RG_VIEW_ID_NONE);
	RG_CHECK(inset != RG_VIEW_ID_NONE);
	RG_CHECK(fp != inset);
	RG_CHECK_INT(rg_views_count(views), 2);

	/* The first view added becomes active; each view keeps its own controller. */
	RG_CHECK_INT(rg_views_active(views), fp);
	RG_CHECK_INT(rg_views_control(views, fp), RG_CONTROL_PLAYER);
	RG_CHECK_INT(rg_views_control(views, inset), RG_CONTROL_MAP);

	/* Switching control to the inset switches the controller with it. */
	RG_CHECK(rg_views_set_active(views, inset));
	RG_CHECK_INT(rg_views_active(views), inset);
	RG_CHECK_INT(rg_views_control(views, rg_views_active(views)), RG_CONTROL_MAP);
	RG_CHECK(rg_views_set_active(views, fp));
	RG_CHECK_INT(rg_views_control(views, rg_views_active(views)), RG_CONTROL_PLAYER);
	RG_CHECK(!rg_views_set_active(views, RG_VIEW_MAX));

	RG_CHECK(rg_views_set_control(views, inset, RG_CONTROL_SCRIPTED));
	RG_CHECK_INT(rg_views_control(views, inset), RG_CONTROL_SCRIPTED);

	RG_CHECK(!rg_views_enabled(views, inset));
	RG_CHECK(rg_views_set_enabled(views, inset, true));
	RG_CHECK(rg_views_enabled(views, inset));

	RG_CHECK(rg_views_get(views, inset, &state));
	RG_CHECK_INT(state.kind, RG_VIEW_MAP);
	RG_CHECK(near_f(state.rect.x, 0.72f));
	RG_CHECK(near_f(state.rect.z, 0.24f));
	RG_CHECK(near_f(state.default_fov_y, 420.0f));
	RG_CHECK_INT(state.control, RG_CONTROL_SCRIPTED);
	RG_CHECK(!rg_views_get(views, RG_VIEW_MAX, &state));

	/* The renderer view carries the pixel rect and the flags. */
	RG_CHECK(rg_views_to_gfx(views, inset, 1000, 500, &gfx));
	RG_CHECK(near_f(gfx.x, 720.0f));
	RG_CHECK(near_f(gfx.y, 20.0f));
	RG_CHECK(near_f(gfx.width, 240.0f));
	RG_CHECK(near_f(gfx.height, 215.0f));
	RG_CHECK_INT(gfx.flags, RG_VIEW_NO_POST);
	RG_CHECK(near_f(gfx.fov_y, 420.0f));
	RG_CHECK_INT(gfx.z_near != 0.0f, 1);

	RG_CHECK(rg_views_to_gfx(views, fp, 1000, 500, &gfx));
	RG_CHECK_INT(gfx.flags, RG_VIEW_PRIMARY | RG_VIEW_SKY | RG_VIEW_NO_POST);
	RG_CHECK(near_f(gfx.height, 500.0f));

	/* Remotes set orientation verbatim, and the view keeps its projection kind. */
	remote = rg_camera_default(RG_VIEW_DRONE);
	RG_CHECK(rg_views_set_camera(views, fp, &remote));
	RG_CHECK(rg_views_get(views, fp, &state));
	RG_CHECK_INT(state.camera.kind, RG_VIEW_FIRST_PERSON);
	rg_views_update_remote(views, fp, rg_v3(1.0f, 2.0f, 3.0f),
			       rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), RG_HALF_PI));
	RG_CHECK(rg_views_get(views, fp, &state));
	RG_CHECK(near_f(state.camera.position.x, 1.0f));
	RG_CHECK(near_f(state.camera.position.y, 2.0f));
	RG_CHECK(near_f(state.camera.position.z, 3.0f));
	/* A quarter turn about +X tips the view straight up. */
	RG_CHECK(near_f(rg_quat_forward(state.camera.rotation).y, 1.0f));

	/* The "use the default" sentinel resolves against the view, not zero. */
	remote.fov_y = -1.0f;
	remote.z_near = 0.0f;
	remote.z_far = 0.0f;
	RG_CHECK(rg_views_set_camera(views, inset, &remote));
	RG_CHECK(rg_views_get(views, inset, &state));
	RG_CHECK(near_f(state.camera.fov_y, 420.0f));
	RG_CHECK(near_f(state.camera.z_near, 1.0f));

	/* Removing the active view hands the active slot to a surviving one. */
	RG_CHECK(rg_views_set_active(views, inset));
	rg_views_remove(views, inset);
	RG_CHECK_INT(rg_views_count(views), 1);
	RG_CHECK_INT(rg_views_active(views), fp);
	rg_views_remove(views, inset);
	RG_CHECK_INT(rg_views_count(views), 1);

	/* The fixed table refuses to grow past RG_VIEW_MAX. */
	extra = make_config(RG_VIEW_FREE);
	for (i = 1; i < RG_VIEW_MAX; i++) {
		filler = rg_views_add(views, &extra);
		RG_CHECK(filler != RG_VIEW_ID_NONE);
	}
	RG_CHECK_INT(rg_views_count(views), RG_VIEW_MAX);
	RG_CHECK(rg_views_add(views, &extra) == RG_VIEW_ID_NONE);

	rg_views_reset(views);
	RG_CHECK_INT(rg_views_count(views), 0);
	RG_CHECK_INT(rg_views_active(views), RG_VIEW_ID_NONE);

	rg_views_destroy(views);
}

RG_TEST(test_view_screen_ray)
{
	rg_views *views = make_views();
	rg_view_config config = make_config(RG_VIEW_FIRST_PERSON);
	rg_view_id id;
	rg_view_state state;
	rg_gfx_view gfx;
	rg_ray ray;
	rg_vec2 screen;
	rg_vec3 forward;

	id = rg_views_add(views, &config);
	RG_CHECK(id != RG_VIEW_ID_NONE);
	rg_views_update_first_person(views, id, rg_v3(0.0f, 2.0f, 0.0f), 0.0f, 0.0f, 0.0f);
	RG_CHECK(rg_views_get(views, id, &state));

	forward = rg_camera_forward(&state.camera);
	RG_CHECK(near_f(forward.x, 0.0f));
	RG_CHECK(near_f(forward.y, 0.0f));
	RG_CHECK(near_f(forward.z, -1.0f));

	/* Screen centre unprojects to the camera's own forward ray. */
	RG_CHECK(rg_view_screen_to_ray(&state.camera, 1.0f, rg_v2(0.0f, 0.0f), &ray));
	RG_CHECK(near_f(ray.direction.x, forward.x));
	RG_CHECK(near_f(ray.direction.y, forward.y));
	RG_CHECK(near_f(ray.direction.z, forward.z));
	{
		rg_vec3 offset = rg_v3_sub(ray.origin, state.camera.position);

		RG_CHECK(near_f(rg_v3_length(rg_v3_cross(offset, forward)), 0.0f));
		RG_CHECK(near_f(offset.z, -state.camera.z_near));
	}

	/* Right of centre points right, below centre points down. */
	RG_CHECK(rg_view_screen_to_ray(&state.camera, 1.0f, rg_v2(0.5f, 0.0f), &ray));
	RG_CHECK(ray.direction.x > 0.1f);
	RG_CHECK(near_f(ray.direction.y, 0.0f));
	RG_CHECK(rg_view_screen_to_ray(&state.camera, 1.0f, rg_v2(0.0f, -0.5f), &ray));
	RG_CHECK(ray.direction.y < -0.1f);

	/* A yawed camera looks down its rotated forward axis, not down -Z. */
	rg_views_update_first_person(views, id, rg_v3(0.0f, 2.0f, 0.0f), RG_HALF_PI, 0.0f, 0.0f);
	RG_CHECK(rg_views_get(views, id, &state));
	RG_CHECK(rg_view_screen_to_ray(&state.camera, 16.0f / 9.0f, rg_v2(0.0f, 0.0f), &ray));
	RG_CHECK(near_f(ray.direction.x, -1.0f));
	RG_CHECK(near_f(ray.direction.z, 0.0f));

	/* Pixels round-trip: the centre of a 1600x900 target is the camera's target. */
	rg_views_update_first_person(views, id, rg_v3(0.0f, 2.0f, 0.0f), 0.0f, 0.0f, 0.0f);
	RG_CHECK(rg_views_get(views, id, &state));
	RG_CHECK(rg_views_to_gfx(views, id, 1600, 900, &gfx));
	RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 1600, 900, &state.rect,
					rg_v3(0.0f, 2.0f, -10.0f), &screen));
	RG_CHECK(near_f(screen.x, 800.0f));
	RG_CHECK(near_f(screen.y, 450.0f));

	/* Ten metres up the ray is ten metres up, and behind the camera is a miss. */
	RG_CHECK(rg_view_screen_to_ray(&state.camera, 1600.0f / 900.0f, rg_v2(0.5f, 0.0f), &ray));
	{
		rg_vec3 point = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, 10.0f));
		rg_vec2 back;

		RG_CHECK(rg_view_world_to_screen(&state.camera, gfx.view_projection, 1600, 900,
						 &state.rect, point, &back));
		RG_CHECK(back.x > 800.0f);
		RG_CHECK(near_f(back.y, 450.0f));
		RG_CHECK(!rg_view_world_to_screen(&state.camera, gfx.view_projection, 1600, 900,
						  &state.rect, rg_v3(0.0f, 2.0f, 5.0f), &back));
	}

	rg_views_destroy(views);
}
