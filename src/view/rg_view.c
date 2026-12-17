#include "rg_view.h"

#include <string.h>

#include "../core/mem/rg_mem.h"

/* Sane defaults for a view the game did not configure; the demo overrides all of
   them. The map defaults are world metres, not angles: its camera is
   orthographic and its fov_y field carries the height it covers. */
#define RG_VIEW_DEFAULT_FOV (70.0f * RG_DEG_TO_RAD)
#define RG_VIEW_DEFAULT_NEAR 0.1f
#define RG_VIEW_DEFAULT_FAR 4000.0f
#define RG_VIEW_MAP_DEFAULT_HEIGHT 500.0f
#define RG_VIEW_MAP_DEFAULT_FAR 2000.0f

struct rg_views {
	rg_view_state slots[RG_VIEW_MAX];
	/* Extras the renderer understands but gameplay does not: forwarded verbatim
	   into rg_gfx_view.flags. */
	uint32_t overlay_flags[RG_VIEW_MAX];
	bool used[RG_VIEW_MAX];
	rg_view_id active;
};

static rg_view_state *view_mut(rg_views *views, rg_view_id id)
{
	if (!views || id >= RG_VIEW_MAX || !views->used[id]) {
		return NULL;
	}
	return &views->slots[id];
}

static const rg_view_state *view_peek(const rg_views *views, rg_view_id id)
{
	if (!views || id >= RG_VIEW_MAX || !views->used[id]) {
		return NULL;
	}
	return &views->slots[id];
}

static rg_control_mode control_for_kind(rg_view_kind kind)
{
	switch (kind) {
	case RG_VIEW_MAP:
		return RG_CONTROL_MAP;
	case RG_VIEW_DRONE:
	case RG_VIEW_ROVER:
		return RG_CONTROL_REMOTE;
	case RG_VIEW_FIRST_PERSON:
	case RG_VIEW_FREE:
	case RG_VIEW_COUNT:
		break;
	}
	return RG_CONTROL_PLAYER;
}

static rg_vec4 rect_or_full(rg_vec4 rect)
{
	rg_vec4 out;

	if (!(rect.z > 0.0f) || !(rect.w > 0.0f)) {
		return rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	}

	out.x = rg_clamp01(rect.x);
	out.y = rg_clamp01(rect.y);
	out.z = rg_clamp_f(rect.z, 0.0f, 1.0f - out.x);
	out.w = rg_clamp_f(rect.w, 0.0f, 1.0f - out.y);

	if (out.z <= 0.0f || out.w <= 0.0f) {
		return rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	}

	return out;
}

/* A camera handed in from outside may carry the "use the default" sentinel or a
   rotated quaternion that drifted off the unit sphere; both are fixed here so the
   basis every listener and projection reads is orthonormal. */
static void camera_sanitize(rg_camera *camera, const rg_view_state *state)
{
	camera->kind = state->kind;
	camera->rotation = rg_quat_normalize(camera->rotation);

	if (!(camera->fov_y > 0.0f)) {
		camera->fov_y = state->default_fov_y > 0.0f
					? state->default_fov_y
					: (state->kind == RG_VIEW_MAP ? RG_VIEW_MAP_DEFAULT_HEIGHT
								      : RG_VIEW_DEFAULT_FOV);
	}
	if (!(camera->z_near > 0.0f)) {
		camera->z_near = state->z_near;
	}
	if (!(camera->z_far > camera->z_near)) {
		camera->z_far = state->z_far;
	}
}

rg_views *rg_views_create(void)
{
	rg_views *views = (rg_views *)rg_calloc(1, sizeof *views);

	if (!views) {
		return NULL;
	}

	views->active = RG_VIEW_ID_NONE;
	return views;
}

void rg_views_destroy(rg_views *views)
{
	rg_free(views);
}

void rg_views_reset(rg_views *views)
{
	if (!views) {
		return;
	}

	memset(views->slots, 0, sizeof views->slots);
	memset(views->overlay_flags, 0, sizeof views->overlay_flags);
	memset(views->used, 0, sizeof views->used);
	views->active = RG_VIEW_ID_NONE;
}

rg_view_id rg_views_add(rg_views *views, const rg_view_config *config)
{
	rg_view_state *state;
	rg_view_id id;
	uint32_t i;

	if (!views || !config || (uint32_t)config->kind >= (uint32_t)RG_VIEW_COUNT) {
		return RG_VIEW_ID_NONE;
	}

	for (i = 0; i < RG_VIEW_MAX; i++) {
		if (!views->used[i]) {
			break;
		}
	}
	if (i == RG_VIEW_MAX) {
		return RG_VIEW_ID_NONE;
	}

	id = i;
	state = &views->slots[id];
	memset(state, 0, sizeof *state);

	state->kind = config->kind;
	state->rect = rect_or_full(config->rect);
	state->camera = rg_camera_default(config->kind);

	if (config->kind == RG_VIEW_MAP) {
		float covered = config->near_height_map > 0.0f ? config->near_height_map
							      : RG_VIEW_MAP_DEFAULT_HEIGHT;

		state->camera.fov_y = covered;
		state->default_fov_y = covered;
	} else {
		state->camera.fov_y = config->fov_y > 0.0f ? config->fov_y : RG_VIEW_DEFAULT_FOV;
		state->default_fov_y = state->camera.fov_y;
	}

	state->z_near = config->z_near > 0.0f ? config->z_near : RG_VIEW_DEFAULT_NEAR;
	state->z_far = config->z_far > state->z_near ? config->z_far : RG_VIEW_DEFAULT_FAR;
	state->camera.z_near = state->z_near;
	state->camera.z_far = state->z_far;

	state->control = control_for_kind(config->kind);
	state->primary = config->primary;
	state->enabled = config->enabled;
	state->show_sky = config->show_sky;

	views->overlay_flags[id] = config->overlay_flags;
	views->used[id] = true;

	if (views->active == RG_VIEW_ID_NONE) {
		views->active = id;
	}

	return id;
}

void rg_views_remove(rg_views *views, rg_view_id id)
{
	uint32_t i;

	if (!view_mut(views, id)) {
		return;
	}

	views->used[id] = false;
	memset(&views->slots[id], 0, sizeof views->slots[id]);
	views->overlay_flags[id] = 0;

	if (views->active != id) {
		return;
	}

	views->active = RG_VIEW_ID_NONE;
	for (i = 0; i < RG_VIEW_MAX; i++) {
		if (views->used[i]) {
			views->active = i;
			break;
		}
	}
}

bool rg_views_get(const rg_views *views, rg_view_id id, rg_view_state *out_state)
{
	const rg_view_state *state = view_peek(views, id);

	if (!state || !out_state) {
		return false;
	}

	*out_state = *state;
	return true;
}

uint32_t rg_views_count(const rg_views *views)
{
	uint32_t i;
	uint32_t count = 0;

	if (!views) {
		return 0;
	}

	for (i = 0; i < RG_VIEW_MAX; i++) {
		if (views->used[i]) {
			count++;
		}
	}

	return count;
}

bool rg_views_set_active(rg_views *views, rg_view_id id)
{
	if (!view_mut(views, id)) {
		return false;
	}

	views->active = id;
	return true;
}

rg_view_id rg_views_active(const rg_views *views)
{
	return views ? views->active : RG_VIEW_ID_NONE;
}

bool rg_views_set_control(rg_views *views, rg_view_id id, rg_control_mode mode)
{
	rg_view_state *state = view_mut(views, id);

	if (!state) {
		return false;
	}

	state->control = mode;
	return true;
}

rg_control_mode rg_views_control(const rg_views *views, rg_view_id id)
{
	const rg_view_state *state = view_peek(views, id);

	return state ? state->control : RG_CONTROL_PLAYER;
}

bool rg_views_set_enabled(rg_views *views, rg_view_id id, bool enabled)
{
	rg_view_state *state = view_mut(views, id);

	if (!state) {
		return false;
	}

	state->enabled = enabled;
	return true;
}

bool rg_views_enabled(const rg_views *views, rg_view_id id)
{
	const rg_view_state *state = view_peek(views, id);

	return state ? state->enabled : false;
}

bool rg_views_set_camera(rg_views *views, rg_view_id id, const rg_camera *camera)
{
	rg_view_state *state = view_mut(views, id);

	if (!state || !camera) {
		return false;
	}

	state->camera = *camera;
	camera_sanitize(&state->camera, state);

	return true;
}

void rg_views_update_first_person(rg_views *views, rg_view_id id, rg_vec3 head_position,
				  float yaw, float pitch, float roll)
{
	rg_view_state *state = view_mut(views, id);

	if (!state) {
		return;
	}

	/* The head position is the pivot: the look offset rotates the camera about
	   it, which is what keeps the eye inside the robot's skull. */
	state->camera.position = head_position;
	state->camera.rotation = rg_quat_yaw_pitch_roll(yaw, pitch, roll);
}

void rg_views_update_free(rg_views *views, rg_view_id id, rg_vec3 position, float yaw, float pitch)
{
	rg_view_state *state = view_mut(views, id);

	if (!state) {
		return;
	}

	state->camera.position = position;
	state->camera.rotation = rg_quat_yaw_pitch_roll(yaw, pitch, 0.0f);
}

void rg_views_update_map(rg_views *views, rg_view_id id, rg_vec3 focus, float yaw, float zoom)
{
	rg_view_state *state = view_mut(views, id);
	float covered;

	if (!state) {
		return;
	}

	covered = zoom > 0.0f ? zoom : state->default_fov_y;
	if (state->kind == RG_VIEW_MAP) {
		state->camera.fov_y = covered;
	}

	/* Straight down from above the focus. The eye has to clear everything vertical
	   the view is meant to show (buildings, drones, a robot standing on a ridge),
	   not just the focus point, or they fall behind the near plane and their
	   interiors get drawn. The far plane clears the same height again; orthographic
	   depth is linear, so the wider slab costs no precision. */
	state->camera.position =
		rg_v3_add(focus, rg_v3(0.0f, covered * 1.5f + RG_VIEW_MAP_CLEARANCE, 0.0f));
	state->camera.rotation = rg_quat_yaw_pitch_roll(yaw, -RG_HALF_PI, 0.0f);
	if (state->kind == RG_VIEW_MAP) {
		state->camera.z_far =
			rg_max_f(state->z_far, covered * 2.5f + RG_VIEW_MAP_CLEARANCE * 2.0f);
	}
}

void rg_views_update_remote(rg_views *views, rg_view_id id, rg_vec3 position, rg_quat rotation)
{
	rg_view_state *state = view_mut(views, id);

	if (!state) {
		return;
	}

	state->camera.position = position;
	state->camera.rotation = rg_quat_normalize(rotation);
}

bool rg_views_to_gfx(const rg_views *views, rg_view_id id, uint32_t size_x, uint32_t size_y,
		     rg_gfx_view *out_view)
{
	const rg_view_state *state = view_peek(views, id);
	float width;
	float height;

	if (!state || !out_view) {
		return false;
	}

	width = state->rect.z * (float)size_x;
	height = state->rect.w * (float)size_y;
	if (!(width > 0.0f) || !(height > 0.0f)) {
		return false;
	}

	out_view->view = rg_camera_view_matrix(&state->camera);
	out_view->projection = rg_camera_projection_matrix(&state->camera, width / height);
	out_view->view_projection = rg_mat4_mul(out_view->projection, out_view->view);
	out_view->position = state->camera.position;
	out_view->rotation = state->camera.rotation;
	out_view->fov_y = state->camera.fov_y;
	out_view->z_near = state->camera.z_near;
	out_view->z_far = state->camera.z_far;
	out_view->x = state->rect.x * (float)size_x;
	out_view->y = state->rect.y * (float)size_y;
	out_view->width = width;
	out_view->height = height;

	out_view->backdrop = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	out_view->flags = views->overlay_flags[id];
	if (state->primary) {
		out_view->flags |= RG_VIEW_PRIMARY;
	}
	if (state->show_sky) {
		out_view->flags |= RG_VIEW_SKY;
	}

	return true;
}

rg_mat4 rg_camera_view_matrix(const rg_camera *camera)
{
	rg_vec3 eye;
	rg_vec3 forward;
	rg_vec3 up;

	if (!camera) {
		return rg_mat4_identity();
	}

	eye = camera->position;
	forward = rg_quat_forward(camera->rotation);
	up = rg_quat_up(camera->rotation);

	return rg_mat4_look_at(eye, rg_v3_add(eye, forward), up);
}

rg_mat4 rg_camera_projection_matrix(const rg_camera *camera, float aspect)
{
	float ratio = aspect > RG_EPSILON ? aspect : 1.0f;
	float near_clip;
	float far_clip;

	if (!camera) {
		return rg_mat4_identity();
	}

	near_clip = camera->z_near > 0.0f ? camera->z_near : RG_VIEW_DEFAULT_NEAR;
	far_clip = camera->z_far > near_clip ? camera->z_far : near_clip + 1.0f;

	if (camera->kind == RG_VIEW_MAP) {
		float height = camera->fov_y > RG_EPSILON ? camera->fov_y : RG_VIEW_MAP_DEFAULT_HEIGHT;

		return rg_mat4_orthographic(height * ratio, height, near_clip, far_clip);
	}

	return rg_mat4_perspective(camera->fov_y > 0.0f ? camera->fov_y : RG_VIEW_DEFAULT_FOV, ratio,
				   near_clip, far_clip);
}

rg_camera rg_camera_default(rg_view_kind kind)
{
	rg_camera camera;

	camera.position = rg_v3(0.0f, 0.0f, 0.0f);
	camera.rotation = rg_quat_identity();
	camera.z_near = RG_VIEW_DEFAULT_NEAR;
	camera.kind = kind;

	if (kind == RG_VIEW_MAP) {
		camera.fov_y = RG_VIEW_MAP_DEFAULT_HEIGHT;
		camera.z_far = RG_VIEW_MAP_DEFAULT_FAR;
	} else {
		camera.fov_y = RG_VIEW_DEFAULT_FOV;
		camera.z_far = RG_VIEW_DEFAULT_FAR;
	}

	return camera;
}

rg_vec3 rg_camera_forward(const rg_camera *camera)
{
	return camera ? rg_quat_forward(camera->rotation) : rg_v3(0.0f, 0.0f, -1.0f);
}

void rg_camera_to_listener(const rg_camera *camera, const rg_vec3 *velocity, rg_audio_listener *out_listener)
{
	rg_vec3 right;
	rg_vec3 forward;
	rg_vec3 speed;

	if (!camera || !out_listener) {
		return;
	}

	right = rg_quat_right(camera->rotation);
	forward = rg_quat_forward(camera->rotation);
	speed = velocity ? *velocity : rg_v3(0.0f, 0.0f, 0.0f);

	out_listener->position[0] = camera->position.x;
	out_listener->position[1] = camera->position.y;
	out_listener->position[2] = camera->position.z;

	out_listener->right[0] = right.x;
	out_listener->right[1] = right.y;
	out_listener->right[2] = right.z;

	out_listener->forward[0] = forward.x;
	out_listener->forward[1] = forward.y;
	out_listener->forward[2] = forward.z;

	out_listener->velocity[0] = speed.x;
	out_listener->velocity[1] = speed.y;
	out_listener->velocity[2] = speed.z;
}

/* Divides a clip-space point through by w; false when w has collapsed. */
static bool clip_to_world(rg_mat4 inverse, rg_vec4 clip, rg_vec3 *out_point)
{
	rg_vec4 world = rg_mat4_transform_vec4(inverse, clip);

	if (!(world.w > RG_EPSILON) && !(world.w < -RG_EPSILON)) {
		return false;
	}

	*out_point = rg_v3_scale(rg_v4_xyz(world), 1.0f / world.w);
	return true;
}

bool rg_view_screen_to_ray(const rg_camera *camera, float aspect, rg_vec2 screen_ndc, rg_ray *out_ray)
{
	rg_mat4 view_projection;
	rg_mat4 inverse;
	rg_vec3 near_point;
	rg_vec3 far_point;
	bool invertible = false;

	if (!camera || !out_ray) {
		return false;
	}

	view_projection =
		rg_mat4_mul(rg_camera_projection_matrix(camera, aspect), rg_camera_view_matrix(camera));
	inverse = rg_mat4_inverse(view_projection, &invertible);
	if (!invertible) {
		return false;
	}

	/* NDC depth 0 is the near plane and 1 the far plane in Direct3D's clip space,
	   so two points give the ray for both a perspective and an orthographic
	   camera: one shrinks to a point, the other stays parallel. */
	if (!clip_to_world(inverse, rg_v4(screen_ndc.x, screen_ndc.y, 0.0f, 1.0f), &near_point) ||
	    !clip_to_world(inverse, rg_v4(screen_ndc.x, screen_ndc.y, 1.0f, 1.0f), &far_point)) {
		return false;
	}

	out_ray->origin = near_point;
	out_ray->direction = rg_v3_normalize(rg_v3_sub(far_point, near_point));

	return true;
}

bool rg_view_world_to_screen(const rg_camera *camera, rg_mat4 view_projection, uint32_t width,
			     uint32_t height, const rg_vec4 *rect, rg_vec3 world, rg_vec2 *out_screen)
{
	rg_vec4 area = rect ? *rect : rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	rg_vec4 clip;
	rg_vec3 ndc;
	float depth;

	if (!camera || !out_screen) {
		return false;
	}

	/* Behind the camera plane: the projection has already folded it, so the test
	   is done on the view direction before dividing. */
	depth = rg_v3_dot(rg_v3_sub(world, camera->position), rg_camera_forward(camera));
	if (!(depth > 0.0f)) {
		return false;
	}

	clip = rg_mat4_transform_vec4(view_projection, rg_v4(world.x, world.y, world.z, 1.0f));
	if (!(clip.w > RG_EPSILON)) {
		return false;
	}

	ndc = rg_v3_scale(rg_v4_xyz(clip), 1.0f / clip.w);
	if (!(ndc.z >= 0.0f) || !(ndc.z <= 1.0f)) {
		return false;
	}

	/* NDC y points up and screen y points down, so the vertical term flips. */
	out_screen->x = (area.x + (ndc.x * 0.5f + 0.5f) * area.z) * (float)width;
	out_screen->y = (area.y + (0.5f - ndc.y * 0.5f) * area.w) * (float)height;

	return true;
}
