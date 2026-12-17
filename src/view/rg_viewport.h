#ifndef RG_VIEW_VIEWPORT_H
#define RG_VIEW_VIEWPORT_H

/* The robot's viewport: first person, the squad map, and switching into a drone
 * or rover, with a blended camera so none of it cuts.
 *
 * This sits on top of the foundation's view system rather than forking it: it
 * decides *which* view is active and *what camera* that view should have this
 * tick, then the game sets the corresponding `rg_view` from it. The audio listener
 * is fed from the same camera, so switching into a drone moves the ears with it.
 *
 * Contract
 *  - Fixed 1/60 s step. Transitions take a fixed, tested duration and every
 *    intermediate camera is a valid camera: the path is C1-continuous and monotone
 *    between the two endpoints, which is the strongest statement that survives the
 *    120 m the map camera rises in 0.18 s.
 *  - The map is a perspective camera framed near-orthographically, and the
 *    transition interpolates ortho_mix, position, orientation and field of view
 *    together, so there is no projection pop.
 *  - Modes form a stack of at most four entries; `rg_viewport_back` always
 *    unwinds one level and the stack always ends at first person.
 *  - Selection lives here, not in the map renderer: the map asks what is
 *    selected and draws a highlight around it.
 *  - Pure logic: no device, no allocation, no threads. Testable headless.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_squad.h"

#define RG_VIEWPORT_STACK_MAX 4
#define RG_VIEWPORT_BLEND_SECONDS 0.18f
#define RG_VIEWPORT_MAP_HEIGHT_MIN 24.0f
#define RG_VIEWPORT_MAP_HEIGHT_MAX 190.0f
#define RG_VIEWPORT_MAP_FOV 55.0f

typedef enum {
	RG_VIEWPORT_FIRST_PERSON = 0,
	RG_VIEWPORT_MAP = 1,
	RG_VIEWPORT_UNIT = 2,
} rg_viewport_mode;

/* What the robot's own camera is doing this tick, pushed in by the player
   controller before the viewport updates. */
typedef struct {
	/* Eye position, world space. */
	rg_vec3 eye;
	rg_vec3 forward;
	rg_vec3 up;
	/* Vertical field of view, radians. */
	float fov_y;
	/* Ground plane height under the robot, for the map to sit above. */
	float ground_y;
} rg_viewport_robot;

/* A blend state, not a camera: `rg_camera` carries one projection kind at a time,
   and a transition between the first-person view and the map needs the projection
   itself to morph. rg_viewport_to_camera in rg_viewport_view.h converts a settled
   one to the engine's type; during a transition the renderer uses
   rg_viewport_render_matrix, which interpolates the two projections. */
typedef struct {
	rg_vec3 position;
	rg_quat rotation;
	/* 0 = pure perspective at fov_y, 1 = pure orthographic at ortho_size. */
	float ortho_mix;
	float ortho_size;
	float fov_y;
	float near_z;
	float far_z;
} rg_viewport_camera;

typedef struct {
	rg_viewport_mode mode;
	rg_vec2 pixels;
	/* Mode stack including the current mode at the top. */
	rg_viewport_mode stack[RG_VIEWPORT_STACK_MAX];
	uint8_t stack_depth;
	/* Transition state: blend 0 -> 1 over RG_VIEWPORT_BLEND_SECONDS. */
	float blend;
	bool transitioning;
	rg_viewport_camera from;
	rg_viewport_camera to;
	/* Map framing. */
	float map_height;
	float map_yaw;
	/* Selection: a squad slot, valid in RG_VIEWPORT_MAP and RG_VIEWPORT_UNIT. */
	uint32_t selected;
	/* Set when a request was refused (no unit, no camera); cleared next update.
	   The controller uses it to flash the HUD rather than switch silently. */
	bool refused;
	/* Monotonic counters so the tests and the HUD can see what happened. */
	uint32_t switches;
	float time_in_mode;
} rg_viewport;

void rg_viewport_init(rg_viewport *viewport, rg_vec2 pixels);

void rg_viewport_set_pixels(rg_viewport *viewport, rg_vec2 pixels);

/* Requests. Each returns false when the request cannot be honoured, and a
   refused request never leaves the viewport in a half-switched state. */
bool rg_viewport_enter_map(rg_viewport *viewport, const rg_squad *squad);
bool rg_viewport_select(rg_viewport *viewport, const rg_squad *squad, uint32_t unit);
bool rg_viewport_cycle(rg_viewport *viewport, const rg_squad *squad, int direction);
bool rg_viewport_back(rg_viewport *viewport);

/* Picks the marker under the cursor while the map is open. */
bool rg_viewport_pick(rg_viewport *viewport, const rg_squad *squad, rg_vec2 cursor_pixels);

/* Zoom, metres of vertical world height visible; clamps to the documented range
   and returns the value actually used. */
float rg_viewport_zoom(rg_viewport *viewport, float delta);

/* Advances the transition clock. Call once per fixed tick, after requests. */
void rg_viewport_update(rg_viewport *viewport, float dt, const rg_viewport_robot *robot,
			const rg_squad *squad);

/* The camera for this tick. Always valid: during a transition it is the
   interpolated one. */
void rg_viewport_camera_at(const rg_viewport *viewport, const rg_viewport_robot *robot,
			   const rg_squad *squad, rg_viewport_camera *out_camera);

rg_viewport_mode rg_viewport_current_mode(const rg_viewport *viewport);
uint32_t rg_viewport_selected(const rg_viewport *viewport);
bool rg_viewport_transitioning(const rg_viewport *viewport);

/* True while the robot's own movement input must be ignored because another view
   owns the controls. */
bool rg_viewport_owns_input(const rg_viewport *viewport);

/* View-projection for the current viewport camera, used by the map to place
   markers and by picking. */
rg_mat4 rg_viewport_view_projection(const rg_viewport_camera *camera, rg_vec2 pixels);

/* World point -> pixels in the current map, or false when off-screen. */
bool rg_viewport_project(const rg_viewport_camera *camera, rg_vec2 pixels, rg_vec3 world,
			 rg_vec2 *out_pixels);

#endif
