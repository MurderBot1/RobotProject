#include "rg_rover_view.h"

#include <string.h>

static float fov_for(rg_rover_camera mode)
{
	return mode == RG_ROVER_CAMERA_DRIVER ? RG_ROVER_VIEW_FOV_DRIVER : RG_ROVER_VIEW_FOV_CHASE;
}

bool rg_rover_view_create(rg_rover_view *rig, rg_views *views)
{
	if (!rig || !views) {
		return false;
	}
	memset(rig, 0, sizeof(*rig));

	rg_view_config config;
	memset(&config, 0, sizeof(config));
	config.kind = RG_VIEW_ROVER;
	config.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	config.fov_y = RG_ROVER_VIEW_FOV_DRIVER;
	config.z_near = RG_ROVER_VIEW_NEAR;
	config.z_far = RG_ROVER_VIEW_FAR;
	config.primary = false;
	config.enabled = false;
	config.show_sky = true;

	rig->id = rg_views_add(views, &config);
	if (rig->id == RG_VIEW_ID_NONE) {
		return false;
	}
	rig->mode = RG_ROVER_CAMERA_DRIVER;
	rig->live = true;
	return true;
}

void rg_rover_view_destroy(rg_rover_view *rig, rg_views *views)
{
	if (!rig || !views || !rig->live) {
		return;
	}
	rg_views_remove(views, rig->id);
	rig->id = RG_VIEW_ID_NONE;
	rig->live = false;
}

void rg_rover_view_set_mode(rg_rover_view *rig, rg_rover_camera mode)
{
	if (!rig || !rig->live) {
		return;
	}
	if (rig->mode == mode) {
		return;
	}
	rig->mode = mode;
	/* The chase rig re-seats from the rover on its next update, so switching from the
	   driver's head to the chase camera does not sweep the camera across the map. */
	rig->chase.initialised = 0.0f;
}

void rg_rover_view_update(rg_rover_view *rig, rg_views *views, const rg_rover *rover,
			  const rg_rover_world *world, float alpha, float dt)
{
	if (!rig || !views || !rover || !rig->live) {
		return;
	}

	rg_vec3 position;
	rg_quat orientation;
	rg_camera camera;

	if (rig->mode == RG_ROVER_CAMERA_DRIVER) {
		rg_rover_state_lerp(rover, alpha, &position, &orientation);
		camera = rg_camera_default(RG_VIEW_ROVER);
		camera.position =
			rg_v3_add(position, rg_quat_rotate_vec3(orientation, rg_v3(0.62f, 0.91f, -1.05f)));
		camera.rotation = orientation;
		camera.fov_y = fov_for(rig->mode);
		camera.z_near = RG_ROVER_VIEW_NEAR;
		camera.z_far = RG_ROVER_VIEW_FAR;
		camera.kind = RG_VIEW_ROVER;
		rg_views_set_camera(views, rig->id, &camera);
		return;
	}

	rg_rover_chase_update(&rig->chase, rover, world, dt);
	rg_rover_chase_pose(&rig->chase, &position, &orientation);
	camera = rg_camera_default(RG_VIEW_ROVER);
	camera.position = position;
	camera.rotation = orientation;
	camera.fov_y = fov_for(rig->mode);
	camera.z_near = RG_ROVER_VIEW_NEAR;
	camera.z_far = RG_ROVER_VIEW_FAR;
	camera.kind = RG_VIEW_ROVER;
	rg_views_set_camera(views, rig->id, &camera);
}

bool rg_rover_view_activate(rg_rover_view *rig, rg_views *views)
{
	if (!rig || !views || !rig->live) {
		return false;
	}
	if (!rg_views_set_enabled(views, rig->id, true)) {
		return false;
	}
	if (!rg_views_set_control(views, rig->id, RG_CONTROL_REMOTE)) {
		return false;
	}
	return rg_views_set_active(views, rig->id);
}

bool rg_rover_view_is_active(const rg_rover_view *rig, const rg_views *views)
{
	if (!rig || !views || !rig->live) {
		return false;
	}
	return rg_views_active(views) == rig->id;
}

void rg_rover_view_listener(const rg_rover_view *rig, const rg_views *views,
			    const rg_vec3 *velocity, rg_audio_listener *out_listener)
{
	if (!rig || !views || !out_listener || !rig->live) {
		return;
	}
	rg_view_state state;
	if (!rg_views_get(views, rig->id, &state)) {
		return;
	}
	rg_camera_to_listener(&state.camera, velocity, out_listener);
}
