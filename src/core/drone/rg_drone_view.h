#ifndef RG_DRONE_VIEW_H
#define RG_DRONE_VIEW_H

/* Binds a drone's four camera feeds to the engine's view stack, so that "switch to
 * the forward camera" is a view switch and not a special case in the renderer: the
 * audio listener, input routing and HUD follow the active view, as §10 of the
 * architecture doc requires.
 *
 * Contract
 * --------
 * rg_drone_view_register() adds one RG_VIEW_DRONE view per camera and only enables
 * the drone's current one. rg_drone_view_sync() copies each feed's stabilised pose
 * into its view, once per frame, after the tick. rg_drone_view_switch() makes one
 * feed the active view and tells the drone, so the two cannot disagree.
 *
 * Allocation: none; the caller owns the view set and the views object. Threading:
 * main thread, presentation side (after rg_drone_step, never inside it).
 */

#include <stdbool.h>

#include "drone/rg_drone.h"
#include "view/rg_view.h"

typedef struct {
	rg_view_id ids[RG_DRONE_CAMERA_COUNT];
	bool registered;
} rg_drone_view_set;

/* Adds the four views. False when the views object has no room, in which case
 * nothing is left half-registered: whatever was added is removed again. */
bool rg_drone_view_register(rg_drone_view_set *set, rg_views *views, const rg_drone *drone);

/* Copies the four feeds' poses into their views. Cheap; call once per frame. */
void rg_drone_view_sync(rg_views *views, const rg_drone_view_set *set, const rg_drone *drone);

/* Makes one feed the active view, enables it, disables the other three and records
 * the choice on the drone. False when the set is not registered or the camera id is
 * out of range. */
bool rg_drone_view_switch(rg_views *views, rg_drone_view_set *set, rg_drone *drone,
			  rg_drone_camera_id camera);

/* The view the active feed renders through, or RG_VIEW_ID_NONE. */
rg_view_id rg_drone_view_active(const rg_drone_view_set *set, const rg_drone *drone);

void rg_drone_view_release(rg_drone_view_set *set, rg_views *views);

#endif
