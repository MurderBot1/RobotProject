#ifndef RG_ROVER_VIEW_H
#define RG_ROVER_VIEW_H

/* The rover's view: one RG_VIEW_ROVER in the engine's view stack, driven either from
 * the driver's head or from a damped chase rig.
 *
 * §10 of the architecture makes views first-class and says switching control into a
 * rover is a view switch. This module owns that switch for the rover: it creates the
 * view, writes the camera every frame from the interpolated fixed-step state, and
 * hands the audio listener the same camera the renderer sees. Nothing here draws —
 * the renderer consumes `rg_views_to_gfx` as it does for every other view.
 *
 * THREADING: main thread only, once per frame, after the tick. `rg_rover` is read,
 * never written.
 *
 * ALLOCATION: the rig is a value the caller embeds. The view itself is allocated
 * once by `rg_views_add` inside the view system's arena, not per frame.
 */

#include <stdbool.h>

#include "rg_audio.h"
#include "rg_rover.h"
#include "rg_view.h"

#define RG_ROVER_VIEW_FOV_DRIVER 1.30900f /* 75 degrees vertical */
#define RG_ROVER_VIEW_FOV_CHASE 1.15192f  /* 66 degrees vertical */
#define RG_ROVER_VIEW_NEAR 0.05f
#define RG_ROVER_VIEW_FAR 3000.0f

typedef struct {
	rg_view_id id;
	rg_rover_camera mode;
	rg_rover_chase chase;
	bool live;
} rg_rover_view;

/* Adds the rover's view, disabled and not active: the rover thread enables it when
   the player takes control. Returns false when the view stack is full. Add it after
   the robot's first-person view, because the view system makes the first view added
   the active one. */
bool rg_rover_view_create(rg_rover_view *rig, rg_views *views);
void rg_rover_view_destroy(rg_rover_view *rig, rg_views *views);

/* Driver or chase. The chase rig re-seats itself from the rover when the mode
   changes, so the camera does not fly across the world. */
void rg_rover_view_set_mode(rg_rover_view *rig, rg_rover_camera mode);

/* Pushes the camera for this frame: `alpha` is `rg_clock_alpha` for interpolation,
   `dt` is the frame delta for the chase damping. Safe with a NULL world (no chase
   occlusion test). */
void rg_rover_view_update(rg_rover_view *rig, rg_views *views, const rg_rover *rover,
			  const rg_rover_world *world, float alpha, float dt);

/* Makes this the view the player is looking through: active, remote-controlled,
   enabled. This is the whole of "switch into the rover" from §10. */
bool rg_rover_view_activate(rg_rover_view *rig, rg_views *views);
bool rg_rover_view_is_active(const rg_rover_view *rig, const rg_views *views);

/* The audio listener for this frame, taken from the view's own camera so the ears
   and the eyes cannot disagree. `velocity` may be NULL. */
void rg_rover_view_listener(const rg_rover_view *rig, const rg_views *views,
			    const rg_vec3 *velocity, rg_audio_listener *out_listener);

#endif
