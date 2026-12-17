#include "drone/rg_drone.h"

#include <math.h>

#include "drone/rg_drone_internal.h"

/* Every feed is a horizon-locked gimbal, so the only reference the view maths has
   is straight up. */
static const rg_vec3 world_up = { 0.0f, 1.0f, 0.0f };

/* Largest angle the spring integrator takes in one slice of a frame, in radians of
   spring phase. Semi-implicit Euler stays accurate below a quarter radian and a
   whole frame at the default 2.2 Hz spring is 0.23, so the loop normally runs once;
   the slice only appears when a caller passes a long dt or fits a stiffer gimbal,
   which would otherwise ring or diverge instead of settling. */
#define RG_CAMERA_SPRING_SLICE 0.25f

/* Substeps are capped so a pathological dt costs a bounded amount of work rather
   than a frame-long loop. */
#define RG_CAMERA_SPRING_MAX_SLICES 8

static float clampf(float value, float lo, float hi)
{
	return value < lo ? lo : (value > hi ? hi : value);
}

/* An out-of-range id reads the forward feed rather than past the array. The cast
   keeps the comparison signed, so a negative id is caught too. */
static rg_drone_camera_id camera_id_clamped(rg_drone_camera_id camera)
{
	int index = (int)camera;

	if (index < 0 || index >= RG_DRONE_CAMERA_INDEX_COUNT) {
		return RG_DRONE_CAMERA_FORWARD;
	}
	return (rg_drone_camera_id)index;
}

/* The feed's own boresight carries its fixed yaw offset (forward 0, back pi, left
   +pi/2, right -pi/2 in the heading convention rg_drone_heading_of returns), so the
   four directions cannot drift away from the table the mounts live in. atan2f
   rather than acos keeps it exact on the axes. */
static float boresight_yaw(const rg_drone_camera *camera)
{
	return atan2f(-camera->boresight.x, -camera->boresight.z);
}

void rg_drone_cameras_update(rg_drone *drone, float dt)
{
	const rg_drone_config *c;
	rg_quat body;
	rg_vec3 position;
	float heading;
	float rate_disturbance;
	float omega;
	float damping;
	float slew;
	float step;
	int slices;
	int i;
	int s;

	if (!drone || !(dt > 0.0f)) {
		return;
	}

	c = &drone->config;
	body = drone->state.orientation;
	position = drone->state.position;
	heading = rg_drone_heading_of(body);

	/* A gimbal bolted to the airframe is carried by its rotation and only has to
	   cancel it, so the pitch axis of the airframe is the disturbance the spring
	   works against. Body +X and the horizon axis differ by the roll the gimbal
	   cancels outright, and that difference only shapes the transient. */
	rate_disturbance = drone->state.angular_velocity.x;

	omega = RG_TAU * c->camera_spring_hz;
	damping = 2.0f * c->camera_damping * omega;
	slew = c->camera_slew > 0.0f ? c->camera_slew : 0.0f;

	slices = 1;
	if (omega * dt > RG_CAMERA_SPRING_SLICE) {
		slices = (int)ceilf(omega * dt / RG_CAMERA_SPRING_SLICE);
		if (slices > RG_CAMERA_SPRING_MAX_SLICES) {
			slices = RG_CAMERA_SPRING_MAX_SLICES;
		}
	}
	step = dt / (float)slices;

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_drone_camera *cam = &drone->cameras[i];

		cam->position = rg_v3_add(position, rg_quat_rotate_vec3(body, cam->mount));

		if (cam->mode == RG_DRONE_CAMERA_LOCKED) {
			/* Rigid to the airframe. The gimbal state is kept in step with where the
			   rig is actually pointing, so switching back to stabilised slews home
			   from the pose the player was just looking at instead of snapping. */
			cam->orientation = body;
			cam->pitch = asinf(clampf(rg_quat_forward(body).y, -1.0f, 1.0f));
			cam->pitch_rate = rate_disturbance;
			continue;
		}

		for (s = 0; s < slices; ++s) {
			/* Critically damped spring to level: the gimbal is carried by the
			   airframe's pitch rate, and stiffness plus damping pull it back to
			   the horizon. A gust is therefore a slow nod that settles. */
			float push = -(omega * omega * (cam->pitch - cam->pitch_bias)) -
				     damping * (cam->pitch_rate - rate_disturbance);
			float rate = cam->pitch_rate + push * step;

			/* The slew limit is the servo's rate relative to the airframe, not an
			   absolute one: a mount cannot refuse to be carried. */
			cam->pitch_rate =
				rate_disturbance +
				clampf(rate - rate_disturbance, -slew, slew);
			cam->pitch += cam->pitch_rate * step;
		}

		/* A caller that hands this function a pathological dt must not be able to
		   poison the feed for the rest of the flight: a non-finite spring state is
		   reset to level rather than propagated into every view matrix. */
		if (!rg_isfinite_f(cam->pitch) || !rg_isfinite_f(cam->pitch_rate)) {
			cam->pitch = cam->pitch_bias;
			cam->pitch_rate = 0.0f;
		}

		cam->orientation =
			rg_quat_yaw_pitch_roll(heading + boresight_yaw(cam), cam->pitch, 0.0f);
	}
}

void rg_drone_camera_set_mode(rg_drone *drone, rg_drone_camera_id camera,
			      rg_drone_camera_mode mode)
{
	if (!drone) {
		return;
	}
	/* Anything that is not the raw mode is the stabilised default, so an
	   uninitialised value cannot leave a feed in a state no one asked for. */
	drone->cameras[camera_id_clamped(camera)].mode =
		mode == RG_DRONE_CAMERA_LOCKED ? RG_DRONE_CAMERA_LOCKED : RG_DRONE_CAMERA_STABILISED;
}

void rg_drone_camera_activate(rg_drone *drone, rg_drone_camera_id camera)
{
	if (!drone) {
		return;
	}
	drone->active_camera = camera_id_clamped(camera);
}

rg_drone_camera_id rg_drone_active_camera(const rg_drone *drone)
{
	if (!drone) {
		return RG_DRONE_CAMERA_FORWARD;
	}
	return camera_id_clamped(drone->active_camera);
}

rg_mat4 rg_drone_camera_view(const rg_drone *drone, rg_drone_camera_id camera)
{
	const rg_drone_camera *cam;
	rg_vec3 forward;
	rg_vec3 target;

	if (!drone) {
		return rg_mat4_identity();
	}

	cam = &drone->cameras[camera_id_clamped(camera)];
	forward = rg_quat_forward(cam->orientation);
	if (!rg_isfinite_f(forward.x) || !rg_isfinite_f(forward.y) ||
	    !rg_isfinite_f(forward.z) || rg_v3_length_sq(forward) <= RG_EPSILON * RG_EPSILON) {
		/* A corrupt orientation must not turn the whole frame into NaN, so the
		   view falls back to the local -Z every other camera in the game faces. */
		forward = rg_v3(0.0f, 0.0f, -1.0f);
	}
	target = rg_v3_add(cam->position, forward);

	/* look_at already resolves a target coincident with the eye; the guard above
	   is what keeps that from happening through a bad quaternion. */
	return rg_mat4_look_at(cam->position, target, world_up);
}

rg_mat4 rg_drone_camera_projection(const rg_drone *drone, rg_drone_camera_id camera, float aspect)
{
	/* One lens spec for the whole hull: the feed cannot change the projection, so
	   the id only exists to keep the camera API uniform. */
	(void)camera;

	if (!drone) {
		return rg_mat4_identity();
	}
	if (!(aspect > 0.0f) || !rg_isfinite_f(aspect)) {
		aspect = 1.0f;
	}
	return rg_mat4_perspective(drone->config.camera_fov_y, aspect, drone->config.camera_near,
				   drone->config.camera_far);
}

rg_vec3 rg_drone_camera_forward(const rg_drone *drone, rg_drone_camera_id camera)
{
	if (!drone) {
		return rg_v3(0.0f, 0.0f, -1.0f);
	}
	return rg_quat_forward(drone->cameras[camera_id_clamped(camera)].orientation);
}
