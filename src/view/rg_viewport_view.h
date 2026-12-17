#ifndef RG_VIEW_VIEWPORT_VIEW_H
#define RG_VIEW_VIEWPORT_VIEW_H

/* Binds the robot's viewport to the engine's view system.
 *
 * `rg_viewport` decides which of the robot, the map or a squad unit owns the
 * screen and what camera that viewport has this tick. This adapter is the only
 * place that pushes that decision into `rg_views`: it sets the camera on the
 * owning view, enables exactly that one, makes it active and sets its control
 * mode, so input routing and the audio listener follow the switch without any
 * other system knowing a switch happened.
 *
 * Contract
 *  - Called once per frame on the main thread, after rg_viewport_update.
 *  - No allocation, no device access: it only touches view state.
 *  - The three engine views are created by the game at start-up and handed in;
 *    an unregistered (RG_VIEW_ID_NONE) view is skipped rather than faulted.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_squad.h"
#include "rg_view.h"
#include "rg_viewport.h"

typedef struct {
	rg_view_id robot; /* the first-person view */
	rg_view_id map;  /* the top-down squad view */
	/* Views owned by the squad, indexed by squad slot; created by whichever
	   thread owns the unit. */
	rg_view_id unit[RG_SQUAD_CAPACITY];
	uint32_t unit_count;
} rg_viewport_views;

void rg_viewport_views_init(rg_viewport_views *views);

/* Registers a squad unit's own camera view, so switching into the unit can make
   it active. */
bool rg_viewport_views_register(rg_viewport_views *views, uint32_t squad_slot, rg_view_id view);

/* The camera the port produced, converted to the engine's camera type. A blend
   that has not settled is reported as a perspective camera at the interpolated
   field of view, because `rg_camera` carries one projection kind at a time; use
   `rg_viewport_render_matrix` when the exact blended projection matters. */
rg_camera rg_viewport_to_camera(const rg_viewport_camera *camera);

/* Applies the current mode to the engine views. Returns the view that is now
   active, or RG_VIEW_ID_NONE when the port's own view is not registered. */
rg_view_id rg_viewport_apply(rg_views *views, const rg_viewport *viewport,
			     const rg_viewport_camera *camera, const rg_viewport_views *binding,
			     const rg_squad *squad);

/* The view-projection matrix to render with: the blended one during a
   transition, the engine view's own otherwise. */
rg_mat4 rg_viewport_render_matrix(const rg_viewport *viewport, const rg_viewport_camera *camera);

#endif
