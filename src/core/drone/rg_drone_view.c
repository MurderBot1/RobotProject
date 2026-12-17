#include "drone/rg_drone_view.h"

/* The four feeds share one render rectangle: only the active one is enabled, so a
   drone switch is a view switch rather than four half-drawn viewports. A game that
   wants a picture-in-picture feed can enable a second view and set its rect. */
static const rg_vec4 full_rect = {0.0f, 0.0f, 1.0f, 1.0f};

static bool camera_valid(rg_drone_camera_id camera)
{
	return (int)camera >= 0 && (int)camera < RG_DRONE_CAMERA_INDEX_COUNT;
}

bool rg_drone_view_register(rg_drone_view_set *set, rg_views *views, const rg_drone *drone)
{
	int i;

	if (!set || !views || !drone) {
		return false;
	}

	set->registered = false;

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_view_config config;
		rg_view_id id;

		config.kind = RG_VIEW_DRONE;
		config.rect = full_rect;
		config.fov_y = drone->config.camera_fov_y;
		config.z_near = drone->config.camera_near;
		config.z_far = drone->config.camera_far;
		config.near_height_map = 0.0f;
		config.primary = (rg_drone_camera_id)i == drone->active_camera;
		config.enabled = config.primary;
		config.show_sky = true;
		config.overlay_flags = 0;

		id = rg_views_add(views, &config);
		if (id == RG_VIEW_ID_NONE) {
			/* Roll back a partial registration: half a drone in the view stack is
			   worse than none, because a later switch would silently do nothing. */
			for (int j = 0; j < i; ++j) {
				rg_views_remove(views, set->ids[j]);
				set->ids[j] = RG_VIEW_ID_NONE;
			}
			return false;
		}
		set->ids[i] = id;
	}

	set->registered = true;
	return true;
}

void rg_drone_view_sync(rg_views *views, const rg_drone_view_set *set, const rg_drone *drone)
{
	int i;

	if (!views || !set || !drone || !set->registered) {
		return;
	}

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_views_update_remote(views, set->ids[i], drone->cameras[i].position,
				       drone->cameras[i].orientation);
	}
}

bool rg_drone_view_switch(rg_views *views, rg_drone_view_set *set, rg_drone *drone,
			  rg_drone_camera_id camera)
{
	int i;

	if (!views || !set || !drone || !set->registered || !camera_valid(camera)) {
		return false;
	}

	if (!rg_views_set_active(views, set->ids[camera])) {
		return false;
	}

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_views_set_enabled(views, set->ids[i], (rg_drone_camera_id)i == camera);
	}
	rg_views_set_control(views, set->ids[camera], RG_CONTROL_REMOTE);
	rg_drone_camera_activate(drone, camera);
	return true;
}

rg_view_id rg_drone_view_active(const rg_drone_view_set *set, const rg_drone *drone)
{
	if (!set || !drone || !set->registered) {
		return RG_VIEW_ID_NONE;
	}
	return set->ids[(int)rg_drone_active_camera(drone)];
}

void rg_drone_view_release(rg_drone_view_set *set, rg_views *views)
{
	if (!set || !views || !set->registered) {
		return;
	}

	for (int i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_views_remove(views, set->ids[i]);
		set->ids[i] = RG_VIEW_ID_NONE;
	}
	set->registered = false;
}
