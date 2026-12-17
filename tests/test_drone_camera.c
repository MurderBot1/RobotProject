#include "harness.h"

#include <math.h>

#include "drone/rg_drone.h"
#include "tests.h"

/* The game's fixed step, so every case flies the model at the rate it ships at. */
#define DRONE_CAMERA_STEP (1.0f / 60.0f)

static rg_vec3 world_up(void)
{
	return rg_v3(0.0f, 1.0f, 0.0f);
}

static float angle_degrees(rg_vec3 a, rg_vec3 b)
{
	return acosf(rg_clamp_f(rg_v3_dot(a, b), -1.0f, 1.0f)) * RG_RAD_TO_DEG;
}

/* Elevation of a look direction, positive looking up. */
static float pitch_degrees(rg_vec3 forward)
{
	return asinf(rg_clamp_f(forward.y, -1.0f, 1.0f)) * RG_RAD_TO_DEG;
}

/* How far the airframe's own up axis has left vertical. */
static float airframe_tilt_degrees(const rg_drone *drone)
{
	return angle_degrees(rg_quat_up(drone->state.orientation), world_up());
}

static void step_frames(rg_drone *drone, const rg_drone_input *input, int frames)
{
	int i;

	for (i = 0; i < frames; ++i) {
		rg_drone_step(drone, input, DRONE_CAMERA_STEP);
	}
}

RG_TEST(test_drone_cameras_face_four_ways)
{
	rg_drone drone;
	rg_drone_input hover;
	int i;
	int j;

	rg_drone_init(&drone, NULL, rg_v3(0.0f, 12.0f, 0.0f), 0.6f);
	hover = rg_drone_input_hover(&drone);
	step_frames(&drone, &hover, 120);

	/* Four perpendicular boresights cannot all be further apart than 90 degrees, so
	   60 is the check on the offset convention, not on the spacing arithmetic. */
	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		for (j = i + 1; j < RG_DRONE_CAMERA_COUNT; ++j) {
			float angle = angle_degrees(
				rg_drone_camera_forward(&drone, (rg_drone_camera_id)i),
				rg_drone_camera_forward(&drone, (rg_drone_camera_id)j));

			RG_CHECK(angle >= 60.0f);
		}
	}

	/* The forward feed is the pilot's reference, so it has to point down the nose
	   (less its fixed depression) once the gimbal has settled. */
	RG_CHECK(angle_degrees(rg_drone_camera_forward(&drone, RG_DRONE_CAMERA_FORWARD),
			       rg_quat_forward(drone.state.orientation)) <=
		 10.0f + RG_RAD_TO_DEG * fabsf(drone.cameras[RG_DRONE_CAMERA_FORWARD].pitch_bias));

	/* Every feed settles on its own fixed depression and its own direction, whichever
	   way the hull points. */
	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		float expected = RG_RAD_TO_DEG * drone.cameras[i].pitch_bias;

		RG_CHECK(fabsf(pitch_degrees(rg_drone_camera_forward(
				      &drone, (rg_drone_camera_id)i)) -
			       expected) <= 10.0f);
	}
}

RG_TEST(test_drone_camera_follows_the_airframe)
{
	rg_drone drone;
	rg_drone_input hover;
	rg_vec3 delta = rg_v3(7.5f, -3.0f, -12.25f);
	int i;

	rg_drone_init(&drone, NULL, rg_v3(0.0f, 6.0f, 0.0f), 0.0f);
	hover = rg_drone_input_hover(&drone);
	step_frames(&drone, &hover, 30);

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_vec3 camera_before = drone.cameras[i].position;
		rg_vec3 body_before = drone.state.position;
		rg_vec3 body_moved;
		rg_vec3 camera_moved;
		rg_vec3 expected;

		drone.state.position = rg_v3_add(drone.state.position, delta);
		rg_drone_step(&drone, &hover, DRONE_CAMERA_STEP);

		/* The rig may only add the mount offset, so the feed moves by exactly what
		   the hull moved by. */
		body_moved = rg_v3_sub(drone.state.position, body_before);
		camera_moved = rg_v3_sub(drone.cameras[i].position, camera_before);
		RG_CHECK(rg_v3_distance(body_moved, camera_moved) <= 1e-4f);

		expected = rg_v3_add(drone.state.position,
				     rg_quat_rotate_vec3(drone.state.orientation,
							 rg_drone_camera_mount[i]));
		RG_CHECK(rg_v3_distance(drone.cameras[i].position, expected) <= 1e-4f);
	}

	/* The view is built from that same pose: the eye lands on the view-space origin
	   and a look point five metres ahead lands on the axis. */
	{
		rg_mat4 view = rg_drone_camera_view(&drone, RG_DRONE_CAMERA_FORWARD);
		rg_vec3 eye = drone.cameras[RG_DRONE_CAMERA_FORWARD].position;
		rg_vec3 aim = rg_v3_add(eye, rg_v3_scale(
						     rg_drone_camera_forward(&drone,
									     RG_DRONE_CAMERA_FORWARD),
						     5.0f));

		RG_CHECK(rg_v3_length(rg_mat4_transform_point(view, eye)) <= 1e-4f);
		RG_CHECK(rg_v3_distance(rg_mat4_transform_point(view, aim),
					rg_v3(0.0f, 0.0f, -5.0f)) <= 1e-3f);
	}

	/* A viewport that reports nonsense must still get a usable projection. */
	{
		rg_mat4 square = rg_drone_camera_projection(&drone, RG_DRONE_CAMERA_FORWARD, 1.0f);
		rg_mat4 flat = rg_drone_camera_projection(&drone, RG_DRONE_CAMERA_FORWARD, 0.0f);
		rg_mat4 broken = rg_drone_camera_projection(&drone, RG_DRONE_CAMERA_FORWARD, NAN);

		RG_CHECK(memcmp(&square, &flat, sizeof(rg_mat4)) == 0);
		RG_CHECK(memcmp(&square, &broken, sizeof(rg_mat4)) == 0);
		RG_CHECK(rg_isfinite_f(square.m[0][0]));
		RG_CHECK(rg_isfinite_f(rg_drone_camera_projection(
					       &drone, RG_DRONE_CAMERA_FORWARD, -3.0f)
					       .m[2][2]));
	}
}

RG_TEST(test_drone_camera_stays_level_in_a_gust)
{
	rg_drone drone;
	rg_drone_input hover;
	float worst_camera_pitch = 0.0f;
	float worst_airframe_tilt = 0.0f;
	float settled_pitch = 0.0f;
	int frame;

	rg_drone_init(&drone, NULL, rg_v3(0.0f, 8.0f, 0.0f), 0.0f);
	hover = rg_drone_input_hover(&drone);

	/* Ten seconds at 60 Hz. The wind gusts across the nose, which is where a quad
	   flying through moving air actually lives. */
	for (frame = 0; frame < 600; ++frame) {
		const float t = (float)frame * DRONE_CAMERA_STEP;
		rg_drone_input flown = hover;
		float gust = 12.0f + 6.0f * sinf(RG_TAU * 0.45f * t);
		int i;

		/* Wind enters the model as force, not torque, so it cannot roll or pitch a
		   levelled airframe on its own: the upset a gust would hand the pilot is
		   flown here as the correction he would make for it, held for two seconds
		   so the hull sits clearly tilted while the gimbal has to keep the horizon. */
		if (t >= 3.0f && t < 5.0f) {
			flown.pitch = 0.18f;
		}
		if (t >= 4.5f && t < 5.0f) {
			flown.roll = -0.20f;
		}

		rg_drone_set_wind(&drone, rg_v3(gust, 0.0f, 0.0f));
		rg_drone_step(&drone, &flown, DRONE_CAMERA_STEP);

		/* The first two seconds are the gimbals settling onto their own depression
		   from the pose they were initialised in, which is not what this measures. */
		for (i = 0; i < RG_DRONE_CAMERA_COUNT && t >= 2.0f; ++i) {
			/* Measured against the feed's own fixed depression: what must hold is
			   that the gust does not move it, not that every feed looks level. */
			float camera_pitch = fabsf(
				pitch_degrees(rg_drone_camera_forward(
					&drone, (rg_drone_camera_id)i)) -
				RG_RAD_TO_DEG * drone.cameras[i].pitch_bias);

			if (camera_pitch > worst_camera_pitch) {
				worst_camera_pitch = camera_pitch;
			}
		}
		{
			float tilt = airframe_tilt_degrees(&drone);

			if (tilt > worst_airframe_tilt) {
				worst_airframe_tilt = tilt;
			}
		}
		if (t >= 9.0f) {
			float camera_pitch = fabsf(
				pitch_degrees(rg_drone_camera_forward(&drone,
								      RG_DRONE_CAMERA_FORWARD)) -
				RG_RAD_TO_DEG * drone.cameras[RG_DRONE_CAMERA_FORWARD].pitch_bias);
			if (camera_pitch > settled_pitch) {
				settled_pitch = camera_pitch;
			}
		}
	}

	/* The acceptance bound from the design: a feed that nods more than this is not
	   flyable, however well it damps. */
	RG_CHECK(worst_camera_pitch <= 4.0f);
	/* Not vacuous: the airframe really was tilted while the gimbal held. */
	RG_CHECK(worst_airframe_tilt >= 2.0f);
	/* And the nod settles rather than persisting. */
	RG_CHECK(settled_pitch <= 1.0f);

	/* The right axis is horizontal, not the hull's: a banked airframe does not roll
	   the feed, which is what keeps the horizon in the picture. The feed is pitched
	   down by its own bias, so it is the right axis, not the up axis, that carries
	   the horizon lock. */
	RG_CHECK(fabsf(rg_quat_right(drone.cameras[RG_DRONE_CAMERA_FORWARD].orientation).y) <=
		 sinf(1.0f * RG_DEG_TO_RAD));
}

RG_TEST(test_drone_camera_locked_mode_is_rigid)
{
	rg_drone drone;
	rg_drone_input flown;
	int i;

	rg_drone_init(&drone, NULL, rg_v3(0.0f, 10.0f, 0.0f), 0.0f);
	flown = rg_drone_input_hover(&drone);

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		rg_drone_camera_set_mode(&drone, (rg_drone_camera_id)i, RG_DRONE_CAMERA_LOCKED);
		RG_CHECK_INT(drone.cameras[i].mode, RG_DRONE_CAMERA_LOCKED);
	}

	/* Bank, pitch and turn at once, so a locked feed has nothing easy to hide in. */
	flown.roll = 0.8f;
	flown.pitch = 0.5f;
	flown.yaw = 0.4f;
	step_frames(&drone, &flown, 60);

	RG_CHECK(airframe_tilt_degrees(&drone) >= 10.0f);
	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		/* Rigid means the same rotation, bit for bit, not merely the same angle. */
		RG_CHECK(memcmp(&drone.cameras[i].orientation, &drone.state.orientation,
				sizeof(rg_quat)) == 0);
		RG_CHECK(rg_v3_distance(rg_drone_camera_forward(&drone, (rg_drone_camera_id)i),
					rg_quat_forward(drone.state.orientation)) <= 1e-4f);
	}

	/* Turning one feed back to stabilised restores the horizon for that feed only. */
	rg_drone_camera_set_mode(&drone, RG_DRONE_CAMERA_BACK, RG_DRONE_CAMERA_STABILISED);
	step_frames(&drone, &flown, 30);
	RG_CHECK(fabsf(pitch_degrees(rg_drone_camera_forward(&drone, RG_DRONE_CAMERA_BACK)) -
		       RG_RAD_TO_DEG * drone.cameras[RG_DRONE_CAMERA_BACK].pitch_bias) <= 4.0f);
	RG_CHECK(memcmp(&drone.cameras[RG_DRONE_CAMERA_FORWARD].orientation,
			&drone.state.orientation, sizeof(rg_quat)) == 0);
}

RG_TEST(test_drone_camera_switching_is_a_view_switch)
{
	static const rg_drone_camera_id order[RG_DRONE_CAMERA_COUNT] = {
		RG_DRONE_CAMERA_BACK, RG_DRONE_CAMERA_RIGHT, RG_DRONE_CAMERA_FORWARD,
		RG_DRONE_CAMERA_LEFT
	};
	rg_drone flying;
	rg_drone watching;
	rg_drone_input hover;
	int i;
	int k;

	rg_drone_init(&flying, NULL, rg_v3(0.0f, 7.0f, 0.0f), 0.0f);
	watching = flying;
	hover = rg_drone_input_hover(&flying);

	RG_CHECK_INT(rg_drone_active_camera(&flying), RG_DRONE_CAMERA_FORWARD);

	for (k = 0; k < RG_DRONE_CAMERA_COUNT; ++k) {
		rg_drone_state before = flying.state;
		rg_drone_module_mask modules = flying.modules;
		float time = flying.time;

		rg_drone_camera_activate(&flying, order[k]);

		RG_CHECK_INT(rg_drone_active_camera(&flying), order[k]);
		/* A view switch is not a flight input: the airframe does not move. */
		RG_CHECK(memcmp(&flying.state.position, &before.position, sizeof(rg_vec3)) == 0);
		RG_CHECK(memcmp(&flying.state.velocity, &before.velocity, sizeof(rg_vec3)) == 0);
		RG_CHECK(memcmp(&flying.state.orientation, &before.orientation, sizeof(rg_quat)) ==
			 0);
		RG_CHECK_INT(flying.modules, modules);
		RG_CHECK(flying.time == time);
	}

	/* An id off the end of the enum is a forward view, not a walk off the array. */
	rg_drone_camera_activate(&flying, (rg_drone_camera_id)9);
	RG_CHECK_INT(rg_drone_active_camera(&flying), RG_DRONE_CAMERA_FORWARD);
	rg_drone_camera_set_mode(&flying, (rg_drone_camera_id)-1, RG_DRONE_CAMERA_LOCKED);
	RG_CHECK_INT(flying.cameras[RG_DRONE_CAMERA_FORWARD].mode, RG_DRONE_CAMERA_LOCKED);

	/* Two drones flown with different active feeds stay identical: the switch
	   follows the view, it never reaches the flight model. */
	watching.active_camera = RG_DRONE_CAMERA_LEFT;
	for (i = 0; i < 120; ++i) {
		rg_drone_step(&flying, &hover, DRONE_CAMERA_STEP);
		rg_drone_step(&watching, &hover, DRONE_CAMERA_STEP);
	}
	RG_CHECK(memcmp(&flying.state.position, &watching.state.position, sizeof(rg_vec3)) == 0);
	RG_CHECK(memcmp(&flying.state.velocity, &watching.state.velocity, sizeof(rg_vec3)) == 0);
	RG_CHECK(memcmp(&flying.state.orientation, &watching.state.orientation, sizeof(rg_quat)) ==
		 0);
}
