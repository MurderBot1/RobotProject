#ifndef RG_VIEW_SQUAD_PUBLISH_H
#define RG_VIEW_SQUAD_PUBLISH_H

/* Fills the squad registry from the drone and rover threads' own state.
 *
 * `rg_squad` is the only contract between the robot's map view and the units on
 * it, and it deliberately does not know what a drone is. Something has to read a
 * drone and write the three dozen numbers the map needs; this is that adapter, and
 * keeping it here means neither the map nor the drone owns the other's structs.
 *
 * Contract
 *  - Pure functions over the unit tables: no allocation, no device, no threads.
 *  - Called once per tick per unit, after the unit's own update and before the
 *    viewport update, so the map, the marker and the switch all see one tick's
 *    state.
 *  - The published camera pose is the unit's own camera, so switching into a drone
 *    shows exactly the feed the drone was rendering; when the unit has registered a
 *    real view with the views object, the engine reads that instead and this pose
 *    is only the fallback.
 */

#include <stdbool.h>
#include <stdint.h>

#include "drone/rg_drone.h"
#include "rover/rg_rover.h"
#include "rg_squad.h"
#include "rg_view.h"
#include "rg_viewport_view.h"

/* A rover carries no field of view: its camera rig is a fixed 60 degrees, which is
   what the rover's own view builds its projection from. */
#define RG_SQUAD_ROVER_FALLBACK_FOV 1.0471976f

/* Snapshots a drone. `camera` selects which feed the pose comes from, and is
   normally the drone's own active camera; `view` is that feed's registered view, or
   RG_VIEW_ID_NONE. Charge, module flags and autonomy come from the drone itself.
   `label` must outlive the unit (a string literal or a frame-owned buffer). */
rg_squad_unit rg_squad_unit_from_drone(const rg_drone *drone, rg_drone_camera_id camera,
				       rg_view_id view, const char *label, uint32_t revision);

/* Snapshots a rover. A rover has no battery model, so its charge reads full; its
   speed and grounded wheel count set the busy and damaged flags. */
rg_squad_unit rg_squad_unit_from_rover(const rg_rover *rover, rg_rover_camera camera,
				       rg_view_id view, const char *label, uint32_t revision);

/* Writes the unit into the registry at `slot`, adding a slot when `slot` is
   RG_SQUAD_INDEX_NONE or stale, and registers its camera view with the viewport
   binding so switching into it can make that view active. Returns the slot, or
   RG_SQUAD_INDEX_NONE when the squad is full or the arguments are unusable. */
uint32_t rg_squad_publish(rg_squad *squad, rg_viewport_views *views, uint32_t slot,
			  const rg_squad_unit *unit);

#endif
