#ifndef RG_VIEW_H
#define RG_VIEW_H

/* View and camera system.
 *
 * The game never owns a camera. It owns views, and each view is fed by a
 * controller:
 *
 *   RG_VIEW_FIRST_PERSON  robot head, driven by the player's look/aim
 *   RG_VIEW_MAP           orthographic top-down over the squad, an inset viewport
 *   RG_VIEW_DRONE         one of a drone's four cameras, feeds the same viewport
 *   RG_VIEW_ROVER         driver or mast camera
 *   RG_VIEW_FREE          debug fly camera
 *
 * Switching control into a drone or rover is therefore a view switch, not a
 * renderer change: the renderer renders every enabled view's rectangle, and the
 * active view decides which controller receives input and which camera the audio
 * listener follows. This is the interface the robot thread builds on.
 *
 * All of the matrix math here is pure and tested headless.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"
#include "../audio/rg_audio.h"
#include "../gfx/rg_gfx.h"

#define RG_VIEW_MAX 8
#define RG_VIEW_ID_NONE 0xffffffffu
/* Metres the top-down map camera keeps above everything it must show. */
#define RG_VIEW_MAP_CLEARANCE 120.0f

/* View ids are plain slot indices, so a removed view's id becomes valid again when
   a new view takes the slot. Views are expected to be created at start-up, not
   churned per frame; hold a view by kind or by a name you control if you need a
   durable reference. */
typedef uint32_t rg_view_id;

typedef enum {
	RG_VIEW_FIRST_PERSON = 0,
	RG_VIEW_MAP,
	RG_VIEW_DRONE,
	RG_VIEW_ROVER,
	RG_VIEW_FREE,
	RG_VIEW_COUNT
} rg_view_kind;

typedef enum {
	RG_CONTROL_PLAYER = 0, /* keyboard+mouse look */
	RG_CONTROL_MAP,	       /* pan/zoom over the squad */
	RG_CONTROL_REMOTE,     /* driving a drone or rover */
	RG_CONTROL_SCRIPTED    /* cutscene or replay */
} rg_control_mode;

typedef struct {
	rg_vec3 position;
	rg_quat rotation;
	/* Vertical field of view in radians; -1 means "use the view's default".
	   RG_VIEW_MAP cameras are orthographic and store the world height they cover
	   in this field instead of an angle. */
	float fov_y;
	float z_near;
	float z_far;
	/* Projection kind: RG_VIEW_MAP builds an orthographic matrix, everything else
	   a perspective one. Zero (RG_VIEW_FIRST_PERSON) is the perspective default. */
	rg_view_kind kind;
} rg_camera;

typedef struct {
	rg_view_kind kind;
	/* Viewport rectangle in *normalized* coordinates of the render target,
	   top-left origin: { x, y, width, height }. The primary view uses the full
	   target; the map inset uses something like { 0.72, 0.04, 0.24, 0.43 }. */
	rg_vec4 rect;
	float fov_y;
	float z_near;
	float z_far;
	float near_height_map; /* world-space height covered by the map view */
	bool primary;
	bool enabled;
	bool show_sky;
	uint32_t overlay_flags; /* forwarded to rg_gfx_view.flags extras */
} rg_view_config;

typedef struct {
	rg_camera camera;
	rg_vec4 rect;
	float default_fov_y;
	float z_near;
	float z_far;
	rg_view_kind kind;
	rg_control_mode control;
	bool primary;
	bool enabled;
	bool show_sky;
} rg_view_state;

typedef struct rg_views rg_views;

rg_views *rg_views_create(void);
void rg_views_destroy(rg_views *views);
void rg_views_reset(rg_views *views);

rg_view_id rg_views_add(rg_views *views, const rg_view_config *config);
void rg_views_remove(rg_views *views, rg_view_id id);
bool rg_views_get(const rg_views *views, rg_view_id id, rg_view_state *out_state);
uint32_t rg_views_count(const rg_views *views);

/* The active view receives input and drives the audio listener. Exactly one view
   is active once rg_views_set_active has been called. */
bool rg_views_set_active(rg_views *views, rg_view_id id);
rg_view_id rg_views_active(const rg_views *views);
bool rg_views_set_control(rg_views *views, rg_view_id id, rg_control_mode mode);
/* Enables or disables a view's rectangle without removing it: the map inset and
   remote cameras are switched on and off rather than created and destroyed. */
bool rg_views_set_enabled(rg_views *views, rg_view_id id, bool enabled);
bool rg_views_enabled(const rg_views *views, rg_view_id id);
rg_control_mode rg_views_control(const rg_views *views, rg_view_id id);

/* Sets the camera directly (scripted, remote cameras, tests). */
bool rg_views_set_camera(rg_views *views, rg_view_id id, const rg_camera *camera);
/* First-person: camera follows a head transform, plus a yaw/pitch offset for look. */
void rg_views_update_first_person(rg_views *views, rg_view_id id, rg_vec3 head_position,
				  float yaw, float pitch, float roll);
/* Free/debug camera from a transform. */
void rg_views_update_free(rg_views *views, rg_view_id id, rg_vec3 position, float yaw, float pitch);
/* Map view: orthographic, looking straight down, following a world point. */
void rg_views_update_map(rg_views *views, rg_view_id id, rg_vec3 focus, float yaw, float zoom);
/* Remote camera: position and full orientation (drone/rover cameras). */
void rg_views_update_remote(rg_views *views, rg_view_id id, rg_vec3 position, rg_quat rotation);

/* Fills a renderer view from a view state. size_x/size_y are the target size in
   pixels; the renderer view's viewport rect is derived from the normalized rect. */
bool rg_views_to_gfx(const rg_views *views, rg_view_id id, uint32_t size_x, uint32_t size_y,
		     rg_gfx_view *out_view);

rg_mat4 rg_camera_view_matrix(const rg_camera *camera);
rg_mat4 rg_camera_projection_matrix(const rg_camera *camera, float aspect);
rg_camera rg_camera_default(rg_view_kind kind);
rg_vec3 rg_camera_forward(const rg_camera *camera);
/* The audio listener for a camera: position and basis from the rotation, and the
   velocity it is given (zero when velocity is NULL). */
void rg_camera_to_listener(const rg_camera *camera, const rg_vec3 *velocity,
			   rg_audio_listener *out_listener);

/* Screen-space mapping helpers, used by the map view and by mouse picking. */
bool rg_view_screen_to_ray(const rg_camera *camera, float aspect, rg_vec2 screen_ndc, rg_ray *out_ray);
bool rg_view_world_to_screen(const rg_camera *camera, rg_mat4 view_projection, uint32_t width,
			     uint32_t height, const rg_vec4 *rect, rg_vec3 world, rg_vec2 *out_screen);

#endif
