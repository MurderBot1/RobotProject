#include "harness.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "drone/rg_drone.h"
#include "rg_rover.h"
#include "rg_squad_publish.h"
#include "rg_view.h"
#include "rg_viewport.h"
#include "rg_viewport_view.h"
#include "tests.h"

/* The adapter that puts the drone and rover threads' units on the robot's map.
 * Pure snapshots and one registry write, so all of it is headless. */

static rg_drone *drone_new(rg_vec3 position, float heading, float charge)
{
	rg_drone_config config = rg_drone_config_default();
	rg_drone *drone;

	drone = malloc(sizeof(*drone));
	if (drone == NULL) {
		return NULL;
	}
	rg_drone_init(drone, &config, position, heading);
	drone->state.charge = charge;
	return drone;
}

RG_TEST(test_squad_publish_drone_snapshot)
{
	rg_drone *drone = drone_new(rg_v3(12.0f, 30.0f, -8.0f), 0.6f, 0.2f);
	rg_squad_unit unit;

	RG_CHECK(drone != NULL);
	if (drone == NULL) {
		return;
	}
	rg_drone_set_modules(drone, RG_DRONE_MODULE_BOTH);
	unit = rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD, 17u, "D2", 5u);

	RG_CHECK_INT(unit.kind, RG_SQUAD_DRONE);
	RG_CHECK(fabsf(unit.position.x - 12.0f) < 1e-4f);
	RG_CHECK(fabsf(unit.position.y - 30.0f) < 1e-4f);
	RG_CHECK(fabsf(unit.position.z + 8.0f) < 1e-4f);
	RG_CHECK(fabsf(unit.heading - 0.6f) < 1e-4f);
	RG_CHECK(fabsf(unit.battery - 0.2f) < 1e-4f);
	RG_CHECK(unit.label != NULL && strcmp(unit.label, "D2") == 0);
	RG_CHECK_INT(unit.revision, 5u);
	/* Fitted modules and low charge are what the marker shows. */
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_SCANNER) != 0u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_TURRET) != 0u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_DAMAGED) != 0u);
	/* Hand-flown, so not busy. */
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_BUSY) == 0u);
	/* The camera view id becomes a live handle, and no view id means none. */
	RG_CHECK(rg_handle_valid(unit.view));
	RG_CHECK_INT(unit.view.index, 17u);
	RG_CHECK(!rg_handle_valid(rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD,
							  RG_VIEW_ID_NONE, "D2", 6u)
				  .view));
	/* The published pose is a real pose: a unit quaternion, and a camera on the
	   airframe rather than at the world origin. */
	RG_CHECK(rg_v3_length(rg_v3_sub(unit.camera_position, unit.position)) < 1.5f);
	{
		float norm = sqrtf(unit.camera_rotation.x * unit.camera_rotation.x +
				   unit.camera_rotation.y * unit.camera_rotation.y +
				   unit.camera_rotation.z * unit.camera_rotation.z +
				   unit.camera_rotation.w * unit.camera_rotation.w);

		RG_CHECK(fabsf(norm - 1.0f) < 1e-3f);
	}
	RG_CHECK(unit.camera_fov > 0.3f && unit.camera_fov < 2.0f);

	/* Autonomy marks the unit busy: a drone flying itself is not waiting on a stick. */
	rg_drone_autopilot_orbit(drone, rg_v3(0.0f, 0.0f, 0.0f), 20.0f, 30.0f, 1.0f);
	unit = rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD, 17u, "D2", 7u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_BUSY) != 0u);
	free(drone);
}

RG_TEST(test_squad_publish_rover_snapshot)
{
	rg_rover rover;
	rg_squad_unit unit;
	rg_quat facing = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), 1.2f);

	memset(&rover, 0, sizeof(rover));
	rg_rover_place(&rover, rg_v3(-40.0f, 1.2f, 6.0f), facing);
	/* Settled on all four wheels: a freshly placed rover reports no contact yet. */
	rover.grounded_wheels = RG_ROVER_WHEEL_COUNT;
	unit = rg_squad_unit_from_rover(&rover, RG_ROVER_CAMERA_CHASE, 21u, "R1", 3u);

	RG_CHECK_INT(unit.kind, RG_SQUAD_ROVER);
	RG_CHECK(fabsf(unit.position.x + 40.0f) < 1e-3f);
	RG_CHECK(fabsf(unit.position.y - 1.2f) < 0.2f);
	/* Heading is the yaw the squad's convention uses, 0 = -Z. */
	RG_CHECK(fabsf(unit.heading - 1.2f) < 1e-2f);
	RG_CHECK(fabsf(unit.battery - 1.0f) < 1e-6f);
	RG_CHECK_INT(unit.view.index, 21u);
	/* Parked on all four wheels: nothing to warn about. */
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_ALERT) == 0u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_BUSY) == 0u);
	RG_CHECK(fabsf(unit.camera_fov - RG_SQUAD_ROVER_FALLBACK_FOV) < 1e-6f);

	/* Throttle reads busy, and a wheel in the air reads as alert. */
	rover.throttle = 0.6f;
	rover.grounded_wheels = RG_ROVER_WHEEL_COUNT - 1;
	unit = rg_squad_unit_from_rover(&rover, RG_ROVER_CAMERA_DRIVER, 21u, "R1", 4u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_BUSY) != 0u);
	RG_CHECK((unit.flags & RG_SQUAD_FLAG_ALERT) != 0u);
}

RG_TEST(test_squad_publish_writes_and_registers)
{
	rg_squad squad_storage;
	rg_squad *squad = &squad_storage;
	rg_viewport_views views;
	rg_drone *drone = drone_new(rg_v3(0.0f, 25.0f, 0.0f), 0.0f, 0.9f);
	rg_squad_unit unit;
	uint32_t slot;
	uint32_t again;
	const rg_squad_unit *read_back;

	RG_CHECK(drone != NULL);
	if (drone == NULL) {
		return;
	}
	rg_squad_init(squad);
	rg_viewport_views_init(&views);
	unit = rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD, 31u, "D1", 1u);
	slot = rg_squad_publish(squad, &views, RG_SQUAD_INDEX_NONE, &unit);
	RG_CHECK(slot != RG_SQUAD_INDEX_NONE);
	RG_CHECK_INT(rg_squad_count(squad, RG_SQUAD_DRONE), 1u);

	read_back = rg_squad_get(squad, slot);
	RG_CHECK(read_back != NULL);
	if (read_back != NULL) {
		RG_CHECK_INT(read_back->revision, 1u);
	}
	/* The binding now knows the unit's own view, which is the path the viewport
	   takes first. */
	RG_CHECK_INT(views.unit[slot], 31u);

	/* Publishing again into the same slot updates in place: no second unit. */
	unit = rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD, 32u, "D1", 2u);
	again = rg_squad_publish(squad, &views, slot, &unit);
	RG_CHECK_INT(again, slot);
	RG_CHECK_INT(rg_squad_count(squad, RG_SQUAD_DRONE), 1u);
	RG_CHECK_INT(views.unit[slot], 32u);
	read_back = rg_squad_get(squad, slot);
	RG_CHECK(read_back != NULL);
	if (read_back != NULL) {
		RG_CHECK_INT(read_back->revision, 2u);
	}

	free(drone);
}

RG_TEST(test_squad_publish_unit_is_switchable)
{
	rg_squad squad_storage;
	rg_squad *squad = &squad_storage;
	rg_viewport_views views;
	rg_viewport viewport;
	rg_views *engine_views = rg_views_create();
	rg_drone *drone = drone_new(rg_v3(8.0f, 22.0f, 8.0f), 0.3f, 0.7f);
	rg_squad_unit unit;
	rg_viewport_camera camera;
	rg_view_config config;
	uint32_t slot;
	rg_view_id unit_view;
	rg_view_id active;

	RG_CHECK(engine_views != NULL);
	RG_CHECK(drone != NULL);
	if (engine_views == NULL || drone == NULL) {
		return;
	}
	rg_squad_init(squad);
	memset(&config, 0, sizeof(config));
	config.kind = RG_VIEW_DRONE;
	config.fov_y = 1.0f;
	unit_view = rg_views_add(engine_views, &config);
	RG_CHECK(unit_view != RG_VIEW_ID_NONE);

	rg_viewport_views_init(&views);
	unit = rg_squad_unit_from_drone(drone, RG_DRONE_CAMERA_FORWARD, unit_view, "D1", 1u);
	slot = rg_squad_publish(squad, &views, RG_SQUAD_INDEX_NONE, &unit);
	RG_CHECK(slot != RG_SQUAD_INDEX_NONE);

	/* Map, select the drone, confirm: the viewport now says this unit owns the
	   screen and the engine's view for it is the one that renders. */
	rg_viewport_init(&viewport, rg_v2(2560.0f, 1440.0f));
	RG_CHECK(rg_viewport_enter_map(&viewport, squad));
	RG_CHECK(rg_viewport_select(&viewport, squad, slot));
	RG_CHECK_INT(rg_viewport_selected(&viewport), slot);
	rg_viewport_update(&viewport, 0.5f, NULL, squad);
	rg_viewport_camera_at(&viewport, NULL, squad, &camera);
	active = rg_viewport_apply(engine_views, &viewport, &camera, &views, squad);
	RG_CHECK_INT(active, unit_view);

	rg_views_destroy(engine_views);
	free(drone);
}
