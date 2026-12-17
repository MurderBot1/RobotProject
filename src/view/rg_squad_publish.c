#include "rg_squad_publish.h"

#include <math.h>
#include <string.h>

/* The map marker's facing is yaw about +Y with 0 pointing down -Z, which is the
   squad's convention; a quaternion from either unit is reduced to that one number. */
static float yaw_from_orientation(rg_quat orientation)
{
	rg_vec3 forward = rg_quat_rotate_vec3(orientation, rg_v3(0.0f, 0.0f, -1.0f));

	return atan2f(-forward.x, -forward.z);
}

/* A view id is registered as a generational handle with a live generation, so
   `rg_squad`'s readers can tell "never registered" from "registered as view 3". */
static rg_handle handle_for_view(rg_view_id view)
{
	rg_handle handle;

	if (view == RG_VIEW_ID_NONE) {
		return RG_HANDLE_NONE;
	}
	handle.index = view;
	handle.generation = 1u;
	return handle;
}

rg_squad_unit rg_squad_unit_from_drone(const rg_drone *drone, rg_drone_camera_id camera,
				       rg_view_id view, const char *label, uint32_t revision)
{
	rg_squad_unit unit;
	rg_mat4 view_matrix;
	rg_mat4 camera_world;
	bool invertible = false;

	memset(&unit, 0, sizeof(unit));
	if (drone == NULL) {
		return unit;
	}
	unit.kind = RG_SQUAD_DRONE;
	unit.position = drone->state.position;
	unit.heading = drone->state.heading;
	unit.battery = rg_clamp01(drone->state.charge);
	unit.label = label;
	unit.view = handle_for_view(view);
	unit.revision = revision;

	if (rg_drone_has_module(drone, RG_DRONE_MODULE_SCANNER)) {
		unit.flags |= RG_SQUAD_FLAG_SCANNER;
	}
	if (rg_drone_has_module(drone, RG_DRONE_MODULE_TURRET)) {
		unit.flags |= RG_SQUAD_FLAG_TURRET;
	}
	/* A drone flying itself is busy from the player's point of view: it is not
	   waiting for a stick, and the marker says so. */
	if (rg_drone_autopilot_mode_of(drone) != RG_DRONE_AUTOPILOT_OFF) {
		unit.flags |= RG_SQUAD_FLAG_BUSY;
	}
	if (drone->state.charge < 0.25f) {
		unit.flags |= RG_SQUAD_FLAG_DAMAGED;
	}

	/* The feed's own pose, inverted out of the view matrix the drone renders with,
	   so switching into the unit frames exactly what the unit was showing. */
	view_matrix = rg_drone_camera_view(drone, camera);
	camera_world = rg_mat4_inverse(view_matrix, &invertible);
	if (invertible) {
		unit.camera_position = rg_v3(camera_world.m[0][3], camera_world.m[1][3], camera_world.m[2][3]);
		unit.camera_rotation = rg_quat_normalize(rg_quat_from_mat4(camera_world));
	} else {
		unit.camera_position = drone->state.position;
		unit.camera_rotation = drone->state.orientation;
	}
	unit.camera_fov = drone->config.camera_fov_y;
	return unit;
}

rg_squad_unit rg_squad_unit_from_rover(const rg_rover *rover, rg_rover_camera camera,
				       rg_view_id view, const char *label, uint32_t revision)
{
	rg_squad_unit unit;

	memset(&unit, 0, sizeof(unit));
	if (rover == NULL) {
		return unit;
	}
	unit.kind = RG_SQUAD_ROVER;
	unit.position = rover->position;
	unit.heading = yaw_from_orientation(rover->orientation);
	/* Nothing in the rover models charge, so a full bar is the honest reading. */
	unit.battery = 1.0f;
	unit.label = label;
	unit.view = handle_for_view(view);
	unit.revision = revision;

	if (rover->throttle > 0.05f || rover->brake > 0.05f) {
		unit.flags |= RG_SQUAD_FLAG_BUSY;
	}
	/* Airborne wheels are the moment a rover is worth watching: it is cresting
	   something or it has been hit. */
	if (rover->grounded_wheels < RG_ROVER_WHEEL_COUNT) {
		unit.flags |= RG_SQUAD_FLAG_ALERT;
	}

	rg_rover_camera_pose(rover, camera, &unit.camera_position, &unit.camera_rotation);
	unit.camera_fov = RG_SQUAD_ROVER_FALLBACK_FOV;
	return unit;
}

uint32_t rg_squad_publish(rg_squad *squad, rg_viewport_views *views, uint32_t slot,
			  const rg_squad_unit *unit)
{
	uint32_t published;

	if (squad == NULL || unit == NULL) {
		return RG_SQUAD_INDEX_NONE;
	}
	if (slot < RG_SQUAD_CAPACITY && rg_squad_get(squad, slot) != NULL) {
		if (!rg_squad_set(squad, slot, unit)) {
			return RG_SQUAD_INDEX_NONE;
		}
		published = slot;
	} else {
		published = rg_squad_upsert(squad, slot, unit);
	}
	if (published == RG_SQUAD_INDEX_NONE) {
		return RG_SQUAD_INDEX_NONE;
	}
	/* The viewport asks the binding first and the unit's handle second; registering
	   here makes the first path work, which is the one that survives the unit being
	   removed and re-added. */
	if (views != NULL && rg_handle_valid(unit->view)) {
		(void)rg_viewport_views_register(views, published, unit->view.index);
	}
	return published;
}
