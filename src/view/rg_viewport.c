#include "rg_viewport.h"

#include <string.h>

/* The default the map opens at: the 120 m framing the design calls for. */
#define VIEWPORT_DEFAULT_MAP_HEIGHT 120.0f
#define VIEWPORT_PERSPECTIVE_NEAR 0.05f
#define VIEWPORT_PERSPECTIVE_FAR 500.0f
#define VIEWPORT_MAP_NEAR 0.1f
#define VIEWPORT_MAP_FAR 1000.0f
/* Fallbacks for a robot or unit that did not supply a usable field of view. */
#define VIEWPORT_DEFAULT_FOV (RG_PI / 3.0f)
#define VIEWPORT_MIN_PIXELS 1.0f
/* Marker radius the map lets a click snap to, in pixels. */
#define VIEWPORT_PICK_PIXELS 24.0f

/* Stands in for a robot the caller did not supply, so a read never goes through
   NULL and still yields a usable camera. */
static const rg_viewport_robot default_robot = {
	{ 0.0f, 1.7f, 0.0f },
	{ 0.0f, 0.0f, -1.0f },
	{ 0.0f, 1.0f, 0.0f },
	VIEWPORT_DEFAULT_FOV,
	0.0f,
};

static float sanitise_fov(float fov_y)
{
	if (!(fov_y > 0.01f) || fov_y > RG_PI - 0.01f) {
		return VIEWPORT_DEFAULT_FOV;
	}
	return fov_y;
}

static float map_size(const rg_viewport *viewport)
{
	return rg_clamp_f(viewport->map_height, RG_VIEWPORT_MAP_HEIGHT_MIN,
			  RG_VIEWPORT_MAP_HEIGHT_MAX);
}

/* A camera always carries a usable ortho framing, even in a perspective mode:
   the transition interpolates the projection between the two, and an ortho size
   that flipped between zero and the map height mid-blend would make the framing
   accelerate. Only `ortho_mix` selects which projection is in charge. */
static void camera_common(const rg_viewport *viewport, rg_viewport_camera *out)
{
	out->ortho_size = map_size(viewport);
	out->ortho_mix = 0.0f;
	out->fov_y = VIEWPORT_DEFAULT_FOV;
	out->near_z = VIEWPORT_PERSPECTIVE_NEAR;
	out->far_z = VIEWPORT_PERSPECTIVE_FAR;
}

static void camera_first_person(const rg_viewport *viewport, const rg_viewport_robot *robot,
				rg_viewport_camera *out)
{
	rg_vec3 forward = rg_v3_normalize(robot->forward);
	rg_vec3 right = rg_v3_cross(forward, robot->up);
	rg_vec3 up;
	rg_mat4 basis = rg_mat4_identity();

	if (rg_v3_length_sq(right) <= RG_EPSILON * RG_EPSILON) {
		/* Looking straight along `up`; any perpendicular keeps the basis valid. */
		right = rg_v3_orthogonal(forward);
	}
	right = rg_v3_normalize(right);
	up = rg_v3_cross(right, forward);

	camera_common(viewport, out);
	out->position = robot->eye;
	/* Columns are the camera's axes in world space: right, up, back (-forward). */
	basis.m[0][0] = right.x;
	basis.m[1][0] = right.y;
	basis.m[2][0] = right.z;
	basis.m[0][1] = up.x;
	basis.m[1][1] = up.y;
	basis.m[2][1] = up.z;
	basis.m[0][2] = -forward.x;
	basis.m[1][2] = -forward.y;
	basis.m[2][2] = -forward.z;
	out->rotation = rg_quat_normalize(rg_quat_from_mat4(basis));
	out->fov_y = sanitise_fov(robot->fov_y);
}

static void camera_map(const rg_viewport *viewport, const rg_viewport_robot *robot,
		       rg_viewport_camera *out)
{
	float height = map_size(viewport);

	camera_common(viewport, out);
	/* Straight down, with the robot's ground point under the camera so the
	   robot itself lands on the centre pixel. map_yaw turns the map under it. */
	out->position = rg_v3(robot->eye.x, robot->ground_y + height, robot->eye.z);
	out->rotation = rg_quat_yaw_pitch_roll(viewport->map_yaw, -RG_HALF_PI, 0.0f);
	out->ortho_mix = 1.0f;
	out->ortho_size = height;
	out->fov_y = RG_VIEWPORT_MAP_FOV * RG_DEG_TO_RAD;
	out->near_z = VIEWPORT_MAP_NEAR;
	out->far_z = VIEWPORT_MAP_FAR;
}

static void camera_unit(const rg_viewport *viewport, const rg_squad_unit *unit,
			rg_viewport_camera *out)
{
	camera_common(viewport, out);
	out->position = unit->camera_position;
	out->rotation = rg_quat_normalize(unit->camera_rotation);
	out->fov_y = sanitise_fov(unit->camera_fov);
}

/* Where the camera for `mode` would be if no blend were running. A unit whose
   slot went away (or never registered a camera) falls back to the map framing,
   which is always a valid, framed camera. */
static void camera_for_mode(const rg_viewport *viewport, rg_viewport_mode mode,
			    const rg_viewport_robot *robot, const rg_squad *squad,
			    rg_viewport_camera *out)
{
	const rg_squad_unit *unit;

	switch (mode) {
	case RG_VIEWPORT_MAP:
		camera_map(viewport, robot, out);
		return;
	case RG_VIEWPORT_UNIT:
		unit = rg_squad_get(squad, viewport->selected);
		if (unit && rg_handle_valid(unit->view)) {
			camera_unit(viewport, unit, out);
		} else {
			camera_map(viewport, robot, out);
		}
		return;
	case RG_VIEWPORT_FIRST_PERSON:
	default:
		camera_first_person(viewport, robot, out);
		return;
	}
}

static rg_viewport_camera blend_camera(const rg_viewport_camera *from,
				       const rg_viewport_camera *to, float t)
{
	rg_viewport_camera out;

	out.position = rg_v3_lerp(from->position, to->position, t);
	/* Shortest arc, so a blend never spins the long way round. */
	out.rotation = rg_quat_slerp(from->rotation, to->rotation, t);
	out.ortho_mix = rg_clamp01(rg_lerp_f(from->ortho_mix, to->ortho_mix, t));
	out.ortho_size = rg_lerp_f(from->ortho_size, to->ortho_size, t);
	out.fov_y = rg_lerp_f(from->fov_y, to->fov_y, t);
	out.near_z = rg_lerp_f(from->near_z, to->near_z, t);
	out.far_z = rg_lerp_f(from->far_z, to->far_z, t);
	return out;
}

/* Starts a blend from the camera the player is looking through right now into
   whatever the new mode resolves to. Starting mid-blend leaves from the current
   interpolated camera, so a redirected transition bends instead of jumping. */
static void begin_transition(rg_viewport *viewport)
{
	rg_viewport_camera seam;

	if (viewport->transitioning) {
		seam = blend_camera(&viewport->from, &viewport->to,
				    rg_smoothstep_f(0.0f, 1.0f, viewport->blend));
	} else {
		seam = viewport->to;
	}

	viewport->from = seam;
	viewport->blend = 0.0f;
	viewport->transitioning = true;
	viewport->time_in_mode = 0.0f;
	viewport->switches++;
}

static bool push_mode(rg_viewport *viewport, rg_viewport_mode mode)
{
	if (viewport->stack_depth >= RG_VIEWPORT_STACK_MAX) {
		return false;
	}
	viewport->stack[viewport->stack_depth] = mode;
	viewport->stack_depth++;
	viewport->mode = mode;
	return true;
}

void rg_viewport_init(rg_viewport *viewport, rg_vec2 pixels)
{
	rg_viewport_camera *to;

	if (!viewport) {
		return;
	}

	memset(viewport, 0, sizeof(*viewport));
	viewport->mode = RG_VIEWPORT_FIRST_PERSON;
	viewport->stack[0] = RG_VIEWPORT_FIRST_PERSON;
	viewport->stack_depth = 1;
	viewport->blend = 1.0f;
	viewport->transitioning = false;
	viewport->map_height = VIEWPORT_DEFAULT_MAP_HEIGHT;
	viewport->map_yaw = 0.0f;
	viewport->selected = RG_SQUAD_INDEX_NONE;
	viewport->refused = false;

	/* A valid stand-in until the first update pushes the real first-person
	   camera in, so a request on the very first tick still has a seam. */
	to = &viewport->to;
	to->position = rg_v3(0.0f, 1.7f, 0.0f);
	to->rotation = rg_quat_identity();
	to->ortho_mix = 0.0f;
	to->ortho_size = VIEWPORT_DEFAULT_MAP_HEIGHT;
	to->fov_y = VIEWPORT_DEFAULT_FOV;
	to->near_z = VIEWPORT_PERSPECTIVE_NEAR;
	to->far_z = VIEWPORT_PERSPECTIVE_FAR;
	viewport->from = *to;

	rg_viewport_set_pixels(viewport, pixels);
}

void rg_viewport_set_pixels(rg_viewport *viewport, rg_vec2 pixels)
{
	if (!viewport) {
		return;
	}
	viewport->pixels.x = rg_max_f(pixels.x, VIEWPORT_MIN_PIXELS);
	viewport->pixels.y = rg_max_f(pixels.y, VIEWPORT_MIN_PIXELS);
}

bool rg_viewport_enter_map(rg_viewport *viewport, const rg_squad *squad)
{
	(void)squad;

	if (!viewport) {
		return false;
	}
	if (viewport->mode == RG_VIEWPORT_MAP) {
		return true;
	}
	if (!push_mode(viewport, RG_VIEWPORT_MAP)) {
		viewport->refused = true;
		return false;
	}

	viewport->selected = RG_SQUAD_INDEX_NONE;
	begin_transition(viewport);
	return true;
}

bool rg_viewport_select(rg_viewport *viewport, const rg_squad *squad, uint32_t unit)
{
	const rg_squad_unit *entry = rg_squad_get(squad, unit);

	if (!viewport) {
		return false;
	}
	if (!entry || !rg_handle_valid(entry->view)) {
		viewport->refused = true;
		return false;
	}

	if (viewport->mode == RG_VIEWPORT_UNIT) {
		/* Already switching views: swap the selection in place rather than
		   growing the stack the player has to back out of. */
		if (viewport->selected != unit) {
			viewport->selected = unit;
			begin_transition(viewport);
		}
		return true;
	}

	if (!push_mode(viewport, RG_VIEWPORT_UNIT)) {
		viewport->refused = true;
		return false;
	}
	viewport->selected = unit;
	begin_transition(viewport);
	return true;
}

bool rg_viewport_cycle(rg_viewport *viewport, const rg_squad *squad, int direction)
{
	uint32_t mask;
	uint32_t next;

	if (!viewport || !squad) {
		return false;
	}
	/* Cycling is for choosing between models that the robot can fly or drive. */
	mask = (1u << (uint32_t)RG_SQUAD_DRONE) | (1u << (uint32_t)RG_SQUAD_ROVER);

	if (viewport->mode == RG_VIEWPORT_UNIT) {
		next = rg_squad_cycle(squad, viewport->selected, direction, mask);
		if (next == RG_SQUAD_INDEX_NONE) {
			viewport->refused = true;
			return false;
		}
		return rg_viewport_select(viewport, squad, next);
	}

	if (viewport->mode != RG_VIEWPORT_MAP) {
		next = rg_squad_cycle(squad, RG_SQUAD_INDEX_NONE, direction, mask);
		if (next == RG_SQUAD_INDEX_NONE) {
			viewport->refused = true;
			return false;
		}
		return rg_viewport_select(viewport, squad, next);
	}

	/* On the map, cycling only moves the highlight; confirming is a separate
	   request, so the highlight never steals control by accident. */
	next = rg_squad_cycle(squad, viewport->selected, direction, mask);
	if (next == RG_SQUAD_INDEX_NONE) {
		viewport->refused = true;
		return false;
	}
	viewport->selected = next;
	return true;
}

bool rg_viewport_back(rg_viewport *viewport)
{
	if (!viewport || viewport->stack_depth <= 1u) {
		return false;
	}

	viewport->stack_depth--;
	viewport->mode = viewport->stack[viewport->stack_depth - 1u];
	if (viewport->mode == RG_VIEWPORT_FIRST_PERSON) {
		viewport->selected = RG_SQUAD_INDEX_NONE;
	}
	begin_transition(viewport);
	return true;
}

bool rg_viewport_pick(rg_viewport *viewport, const rg_squad *squad, rg_vec2 cursor_pixels)
{
	rg_mat4 view_projection;
	uint32_t hit;
	uint32_t mask;

	if (!viewport || !squad) {
		return false;
	}
	if (viewport->mode != RG_VIEWPORT_MAP || viewport->transitioning) {
		return false;
	}

	mask = (1u << (uint32_t)RG_SQUAD_DRONE) | (1u << (uint32_t)RG_SQUAD_ROVER) |
	       (1u << (uint32_t)RG_SQUAD_SCIENTIST);
	view_projection = rg_viewport_view_projection(&viewport->to, viewport->pixels);
	hit = rg_squad_pick(squad, view_projection, viewport->pixels, cursor_pixels,
			    VIEWPORT_PICK_PIXELS, mask);

	viewport->selected = hit;
	return hit != RG_SQUAD_INDEX_NONE;
}

float rg_viewport_zoom(rg_viewport *viewport, float delta)
{
	if (!viewport) {
		return 0.0f;
	}
	if (!rg_isfinite_f(delta)) {
		return viewport->map_height;
	}

	viewport->map_height = rg_clamp_f(viewport->map_height + delta,
					  RG_VIEWPORT_MAP_HEIGHT_MIN,
					  RG_VIEWPORT_MAP_HEIGHT_MAX);
	return viewport->map_height;
}

void rg_viewport_update(rg_viewport *viewport, float dt, const rg_viewport_robot *robot,
			const rg_squad *squad)
{
	if (!viewport) {
		return;
	}

	viewport->refused = false;
	if (!(dt > 0.0f)) {
		dt = 0.0f;
	}
	if (!robot) {
		robot = &default_robot;
	}

	/* Keep the destination live: a walking robot or a flying drone must not pull
	   the end of the blend out from under it. */
	camera_for_mode(viewport, viewport->mode, robot, squad, &viewport->to);

	if (viewport->transitioning) {
		viewport->blend += dt / RG_VIEWPORT_BLEND_SECONDS;
		if (viewport->blend >= 1.0f) {
			viewport->blend = 1.0f;
			viewport->transitioning = false;
			viewport->time_in_mode = 0.0f;
		}
	} else {
		viewport->time_in_mode += dt;
	}
}

void rg_viewport_camera_at(const rg_viewport *viewport, const rg_viewport_robot *robot,
			   const rg_squad *squad, rg_viewport_camera *out_camera)
{
	rg_viewport_camera target;

	if (!viewport || !out_camera) {
		return;
	}
	if (!robot) {
		robot = &default_robot;
	}

	camera_for_mode(viewport, viewport->mode, robot, squad, &target);
	if (!viewport->transitioning) {
		*out_camera = target;
		return;
	}
	*out_camera = blend_camera(&viewport->from, &target,
				   rg_smoothstep_f(0.0f, 1.0f, viewport->blend));
}

rg_viewport_mode rg_viewport_current_mode(const rg_viewport *viewport)
{
	if (!viewport) {
		return RG_VIEWPORT_FIRST_PERSON;
	}
	return viewport->mode;
}

uint32_t rg_viewport_selected(const rg_viewport *viewport)
{
	if (!viewport) {
		return RG_SQUAD_INDEX_NONE;
	}
	return viewport->selected;
}

bool rg_viewport_transitioning(const rg_viewport *viewport)
{
	if (!viewport) {
		return false;
	}
	return viewport->transitioning;
}

bool rg_viewport_owns_input(const rg_viewport *viewport)
{
	if (!viewport) {
		return false;
	}
	return viewport->mode != RG_VIEWPORT_FIRST_PERSON || viewport->transitioning;
}

rg_mat4 rg_viewport_view_projection(const rg_viewport_camera *camera, rg_vec2 pixels)
{
	rg_mat4 view;
	rg_mat4 perspective;
	rg_mat4 ortho;
	rg_mat4 projection;
	rg_vec3 forward;
	rg_vec3 up;
	float aspect = 1.0f;
	float mix;
	float half_height;
	float half_width;
	int row;
	int col;

	if (!camera) {
		return rg_mat4_identity();
	}
	if (pixels.x > 0.0f && pixels.y > 0.0f) {
		aspect = pixels.x / pixels.y;
	}
	if (!(aspect > RG_EPSILON)) {
		aspect = 1.0f;
	}

	forward = rg_quat_forward(camera->rotation);
	up = rg_quat_up(camera->rotation);
	view = rg_mat4_look_at(camera->position, rg_v3_add(camera->position, forward), up);

	perspective = rg_mat4_perspective(camera->fov_y, aspect, camera->near_z, camera->far_z);
	half_height = rg_max_f(camera->ortho_size, 0.01f) * 0.5f;
	half_width = half_height * aspect;
	ortho = rg_mat4_orthographic_offcenter(-half_width, half_width, -half_height, half_height,
					      camera->near_z, camera->far_z);

	/* The projection itself interpolates, so the framing morphs with the blend
	   instead of popping between two cameras. */
	mix = rg_clamp01(camera->ortho_mix);
	for (row = 0; row < 4; row++) {
		for (col = 0; col < 4; col++) {
			projection.m[row][col] = rg_lerp_f(perspective.m[row][col],
							   ortho.m[row][col], mix);
		}
	}

	return rg_mat4_mul(projection, view);
}

bool rg_viewport_project(const rg_viewport_camera *camera, rg_vec2 pixels, rg_vec3 world,
			 rg_vec2 *out_pixels)
{
	rg_mat4 view_projection;
	rg_vec2 screen;

	if (!camera || !out_pixels) {
		return false;
	}

	view_projection = rg_viewport_view_projection(camera, pixels);
	if (!rg_squad_project(view_projection, pixels, world, &screen)) {
		return false;
	}
	*out_pixels = screen;
	return screen.x >= 0.0f && screen.x <= pixels.x && screen.y >= 0.0f &&
	       screen.y <= pixels.y;
}
