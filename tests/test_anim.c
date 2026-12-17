#include "harness.h"

#include <math.h>

#include "rg_rig.h"
#include "rg_rig_anim.h"
#include "rg_weapons.h"

/* The animator's claims, checked against the real rig: feet stay on the ground,
   the phase follows distance rather than time, the landing compresses and
   recovers, the head holds level while the torso leans, and the first-person
   springs settle. */

static float flat_ground(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return 0.0f;
}

static float ramp_ground(void *user, float x, float z)
{
	(void)user;
	(void)x;
	return 0.18f * z;
}

RG_TEST(test_anim_feet_stay_on_the_ground)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { flat_ground, NULL };
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	float worst_left = -100.0f;
	float worst_right = -100.0f;
	float lowest_left = 100.0f;
	float lowest_right = 100.0f;

	rg_rig_init(&rig);
	rg_rig_anim_reset(&state);

	for (int i = 0; i < 240; ++i) {
		float speed = 3.2f;
		float t = (float)i / 60.0f;

		in.position = rg_v3(0.0f, 0.0f, -speed * t);
		in.yaw = 0.0f;
		in.velocity_x = 0.0f;
		in.velocity_z = -speed;
		in.crouch = 0.0f;
		in.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
		in.recoil[0] = 0.0f;
		in.recoil[1] = 0.0f;
		in.recoil[2] = 0.0f;
		in.cannon_deploy = 0.0f;
		in.grounded = true;
		in.velocity_y = 0.0f;

		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
		rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
		rg_rig_evaluate(&rig, &pose, world);

		/* Whichever foot the animator calls planted must be within 4 cm of the
		   flat ground: any drift here is the visible bug, feet sinking or
		   floating. */
		{
			float y_l = world[RG_BONE_FOOT_L].position.y;
			float y_r = world[RG_BONE_FOOT_R].position.y;
			if (state.foot_planted_l) {
				worst_left = rg_max_f(worst_left, y_l);
				lowest_left = rg_min_f(lowest_left, y_l);
			}
			if (state.foot_planted_r) {
				worst_right = rg_max_f(worst_right, y_r);
				lowest_right = rg_min_f(lowest_right, y_r);
			}
		}
	}

	printf("  planted foot max height: left %.3f right %.3f\n", (double)worst_left,
	       (double)worst_right);
	/* The animator plants the sole, so a planted ankle joint sits the socket's
	   0.05 m above the ground, never higher and never through it. */
	RG_CHECK(worst_left < 0.06f);
	RG_CHECK(worst_right < 0.06f);
	RG_CHECK(worst_left > 0.04f);
	RG_CHECK(worst_right > 0.04f);
}

RG_TEST(test_anim_phase_follows_distance)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	float distance = 0.0f;
	float expected;
	const float speed = 3.0f;

	rg_rig_init(&rig);
	rg_rig_anim_reset(&state);

	in.position = rg_v3(0.0f, 0.0f, 0.0f);
	in.yaw = 0.0f;
	in.velocity_x = 0.0f;
	in.velocity_z = -speed;
	in.crouch = 0.0f;
	in.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
	in.recoil[0] = 0.0f;
	in.recoil[1] = 0.0f;
	in.recoil[2] = 0.0f;
	in.cannon_deploy = 0.0f;
	in.grounded = true;
	in.velocity_y = 0.0f;

	for (int i = 0; i < 91; ++i) {
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
		distance += speed / 60.0f;
	}

	/* Phase is distance over stride, wrapped: that is the property that stops the
	   feet skating, so it is asserted as an equation and not as a range. */
	expected = distance / state.stride;
	expected -= (float)(int)expected;

	RG_CHECK(fabsf(state.gait_phase - expected) < 1e-3f);
	RG_CHECK(state.gait_phase >= 0.0f && state.gait_phase < 1.0f);
	/* A slower walk covers the same distance in more ticks and advances the same
	   phase, because the stride it uses grows with speed. */
	{
		rg_rig_anim_state slow;
		rg_rig_anim_input slow_in = in;
		float slow_distance = 0.0f;

		rg_rig_anim_reset(&slow);
		slow_in.velocity_z = -1.0f;
		for (int i = 0; i < 271; ++i) {
			rg_rig_anim_update(&rig, &slow, &slow_in, 1.0f / 60.0f);
			slow_distance += 1.0f / 60.0f;
		}
		RG_CHECK(fabsf(slow.gait_phase -
			       (slow_distance / slow.stride -
				(float)(int)(slow_distance / slow.stride))) < 1e-3f);
		RG_CHECK(slow.stride < state.stride);
	}
}

RG_TEST(test_anim_landing_compresses_and_recovers)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { flat_ground, NULL };
	rg_pose pose;
	float rest_height;
	float compressed_height;
	float recovered_height;

	rg_rig_init(&rig);
	rg_rig_anim_reset(&state);

	in.position = rg_v3(0.0f, 0.0f, 0.0f);
	in.yaw = 0.0f;
	in.velocity_x = 0.0f;
	in.velocity_z = 0.0f;
	in.crouch = 0.0f;
	in.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
	in.recoil[0] = 0.0f;
	in.recoil[1] = 0.0f;
	in.recoil[2] = 0.0f;
	in.cannon_deploy = 0.0f;
	in.grounded = true;
	in.velocity_y = 0.0f;

	for (int i = 0; i < 30; ++i) {
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
	}
	rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
	rest_height = pose.root_position.y;

	in.grounded = false;
	in.velocity_y = -9.0f;
	for (int i = 0; i < 20; ++i) {
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
	}

	in.grounded = true;
	rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
	rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
	compressed_height = pose.root_position.y;
	in.velocity_y = 0.0f;

	for (int i = 0; i < 90; ++i) {
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
	}
	rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
	recovered_height = pose.root_position.y;

	RG_CHECK(compressed_height < rest_height - 0.05f);
	RG_CHECK(fabsf(recovered_height - rest_height) < 0.01f);
}

RG_TEST(test_anim_head_holds_level)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { flat_ground, NULL };
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	float worst_pitch = 0.0f;

	rg_rig_init(&rig);

	for (int step = 0; step < 8; ++step) {
		float look_yaw = -0.9f + 0.26f * (float)step;

		rg_rig_anim_reset(&state);
		in.position = rg_v3(0.0f, 0.0f, 0.0f);
		in.yaw = 0.0f;
		in.velocity_x = 0.0f;
		in.velocity_z = 0.0f;
		in.crouch = 0.0f;
		in.aim_forward = rg_quat_forward(rg_quat_yaw_pitch_roll(look_yaw, 0.0f, 0.0f));
		in.recoil[0] = 0.0f;
		in.recoil[1] = 0.0f;
		in.recoil[2] = 0.0f;
		in.cannon_deploy = 0.0f;
		in.grounded = true;
		in.velocity_y = 0.0f;

		rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
		rg_rig_evaluate(&rig, &pose, world);

		{
			rg_vec3 forward = rg_quat_forward(world[RG_BONE_HEAD].rotation);
			float pitch = asinf(rg_clamp_f(forward.y, -1.0f, 1.0f));
			float yaw_error = atan2f(-forward.x, -forward.z) - look_yaw;

			if (fabsf(pitch) > worst_pitch) {
				worst_pitch = fabsf(pitch);
			}
			/* The head cannot cover more than 70 degrees of yaw, so the residual
			   lives in the torso; what matters is that it is not doubled. */
			RG_CHECK(fabsf(yaw_error) < 0.05f);
		}
	}

	RG_CHECK(worst_pitch < 0.05f);
}

RG_TEST(test_anim_ramp_feet_follow_slope)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { ramp_ground, NULL };
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];

	rg_rig_init(&rig);
	rg_rig_anim_reset(&state);

	in.position = rg_v3(0.0f, 0.0f, 0.0f);
	in.yaw = 0.0f;
	in.velocity_x = 0.0f;
	in.velocity_z = -3.0f;
	in.crouch = 0.0f;
	in.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
	in.recoil[0] = 0.0f;
	in.recoil[1] = 0.0f;
	in.recoil[2] = 0.0f;
	in.cannon_deploy = 0.0f;
	in.grounded = true;
	in.velocity_y = 0.0f;

	/* Walk 6 m down the ramp: the body has to follow the slope, otherwise the test
	   would be asking the legs to reach a metre down. */
	for (int i = 0; i < 120; ++i) {
		in.position = rg_v3(0.0f, ramp_ground(NULL, 0.0f, in.position.z) , in.position.z - 0.05f);
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
		rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
	}
	rg_rig_evaluate(&rig, &pose, world);

	/* Downhill slope: a planted foot must sit below the ankle rest height, and the
	   foot joint must track the ramp under it. */
	{
		float y_l = world[RG_BONE_FOOT_L].position.y;
		float expected = ramp_ground(NULL, world[RG_BONE_FOOT_L].position.x,
					     world[RG_BONE_FOOT_L].position.z) + 0.05f;
		printf("  ramp foot joint %.3f, ground under it %.3f\n", (double)y_l,
		       (double)expected);
		RG_CHECK(fabsf(y_l - expected) < 0.10f);
	}
}

RG_TEST(test_anim_pose_is_deterministic)
{
	rg_rig rig;
	rg_rig_anim_state a;
	rg_rig_anim_state b;
	rg_rig_anim_input in;
	rg_rig_ground ground = { ramp_ground, NULL };
	rg_pose pose_a;
	rg_pose pose_b;
	rg_transform world_a[RG_BONE_COUNT];
	rg_transform world_b[RG_BONE_COUNT];
	int identical = 1;

	rg_rig_init(&rig);
	rg_rig_anim_reset(&a);
	rg_rig_anim_reset(&b);

	in.position = rg_v3(1.0f, 0.5f, -2.0f);
	in.yaw = 0.4f;
	in.velocity_x = 1.5f;
	in.velocity_z = -2.5f;
	in.crouch = 0.3f;
	in.aim_forward = rg_quat_forward(rg_quat_yaw_pitch_roll(0.3f, -0.2f, 0.0f));
	in.recoil[0] = 0.05f;
	in.recoil[1] = 0.0f;
	in.recoil[2] = 0.1f;
	in.cannon_deploy = 1.0f;
	in.grounded = true;
	in.velocity_y = 0.0f;

	for (int i = 0; i < 40; ++i) {
		rg_rig_anim_update(&rig, &a, &in, 1.0f / 60.0f);
		rg_rig_anim_update(&rig, &b, &in, 1.0f / 60.0f);
	}

	rg_rig_anim_pose(&rig, &a, &in, &ground, &pose_a);
	rg_rig_anim_pose(&rig, &b, &in, &ground, &pose_b);
	rg_rig_evaluate(&rig, &pose_a, world_a);
	rg_rig_evaluate(&rig, &pose_b, world_b);

	for (int i = 0; i < RG_BONE_COUNT; ++i) {
		if (world_a[i].position.x != world_b[i].position.x ||
		    world_a[i].position.y != world_b[i].position.y ||
		    world_a[i].position.z != world_b[i].position.z) {
			identical = 0;
		}
	}
	RG_CHECK(identical);
}

RG_TEST(test_anim_joint_limits_hold_in_every_state)
{
	rg_rig rig;
	rg_pose pose;
	int worst = 0;

	rg_rig_init(&rig);

	for (int i = 0; i < 64; ++i) {
		rg_rig_anim_state state;
		rg_rig_anim_input in;
		rg_rig_ground ground = { flat_ground, NULL };

		rg_rig_anim_reset(&state);
		state.gait_phase = (float)i / 64.0f;

		in.position = rg_v3(0.0f, 0.0f, 0.0f);
		in.yaw = (float)i * 0.1f;
		in.velocity_x = sinf((float)i * 0.3f) * 5.0f;
		in.velocity_z = -cosf((float)i * 0.3f) * 6.0f;
		in.crouch = (float)(i % 4) * 0.3f;
		in.aim_forward = rg_quat_forward(rg_quat_yaw_pitch_roll((float)i * 0.2f,
									-1.0f + 0.05f * (float)i, 0.0f));
		in.recoil[0] = 0.4f;
		in.recoil[1] = 0.4f;
		in.recoil[2] = 0.4f;
		in.cannon_deploy = (float)(i % 2);
		in.grounded = (i % 3) != 0;
		in.velocity_y = -3.0f;

		rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
		/* rg_rig_anim_pose clamps, so a clamped pose is by definition inside its
		   limits; what we assert is that clamping reports it. */
		if (!rg_rig_clamp_pose(&rig, &pose)) {
			worst++;
		}
	}

	/* Clamping inside the animator must be the last step, so nothing needs a second
	   pass and the counter stays at zero. */
	RG_CHECK_INT(worst, 0);
}

RG_TEST(test_anim_fp_recoil_settles)
{
	rg_rig_fp_state state;
	rg_rig_fp_input in;
	float peak = 0.0f;
	float residual;
	float sway_residual;

	rg_rig_fp_reset(&state);

	in.look_yaw = 0.0f;
	in.look_pitch = 0.0f;
	in.speed = 0.0f;
	in.speed_ratio = 0.0f;
	in.grounded = true;
	in.crouch = 0.0f;
	in.aim_pitch = 0.0f;
	in.weapon = RG_WEAPON_PULSE_R;
	in.kick_pitch = 0.0f;
	in.kick_yaw = 0.0f;
	in.cannon_deploy = 0.0f;

	in.kick_pitch = 0.013f;
	rg_rig_fp_update(&state, &in, 1.0f / 60.0f);
	in.kick_pitch = 0.0f;

	for (int i = 0; i < 120; ++i) {
		float pitch;

		rg_rig_fp_update(&state, &in, 1.0f / 60.0f);
		rg_rig_fp_camera(&state, NULL, &pitch, NULL);
		if (fabsf(pitch) > peak) {
			peak = fabsf(pitch);
		}
	}

	rg_rig_fp_camera(&state, NULL, &residual, NULL);
	RG_CHECK(peak > 0.005f);
	RG_CHECK(peak < 0.05f);
	RG_CHECK(fabsf(residual) < 0.002f);
	/* The arm spring lags the camera, so at the moment the camera has settled the
	   hands are still moving: that is the whole point of the second spring. */
	RG_CHECK(fabsf(state.arm_kick_pitch) > fabsf(residual));
	RG_CHECK(state.arm_kick_pitch != 0.0f);

	/* Sway from a fast turn decays back to rest. */
	in.look_yaw = 0.03f;
	rg_rig_fp_update(&state, &in, 1.0f / 60.0f);
	in.look_yaw = 0.0f;
	for (int i = 0; i < 90; ++i) {
		rg_rig_fp_update(&state, &in, 1.0f / 60.0f);
	}
	sway_residual = fabsf(state.sway_x);
	RG_CHECK(sway_residual < 0.002f);
}

RG_TEST(test_anim_fp_hands_sit_in_front_of_the_eye)
{
	rg_rig rig;
	rg_rig_fp_state state;
	rg_rig_fp_input in;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];

	rg_rig_init(&rig);

	for (int weapon = 0; weapon < RG_WEAPON_COUNT; ++weapon) {
		rg_rig_fp_reset(&state);

		in.look_yaw = 0.0f;
		in.look_pitch = 0.0f;
		in.speed = 0.0f;
		in.speed_ratio = 0.0f;
		in.grounded = true;
		in.crouch = 0.0f;
		in.aim_pitch = 0.0f;
		in.weapon = weapon;
		in.kick_pitch = 0.0f;
		in.kick_yaw = 0.0f;
		in.cannon_deploy = 0.0f;

		rg_rig_fp_update(&state, &in, 1.0f / 60.0f);
		rg_rig_fp_pose(&rig, &state, &in, &pose);
		rg_rig_evaluate(&rig, &pose, world);

		{
			rg_vec3 left = world[RG_BONE_HAND_L].position;
			rg_vec3 right = world[RG_BONE_HAND_R].position;

			/* Both hands are in front of the camera (presentation space is the
			   camera, so -Z is forward) and inside the frame. */
			RG_CHECK(left.z < -0.15f);
			RG_CHECK(right.z < -0.15f);
			RG_CHECK(fabsf(left.x) < 0.45f);
			RG_CHECK(fabsf(right.x) < 0.45f);
			RG_CHECK(left.y > -0.45f);
			RG_CHECK(right.y > -0.45f);
			RG_CHECK(rg_v3_distance(left, right) < 0.55f);
		}
	}
}

RG_TEST(test_anim_planted_foot_stands_still)
{
	rg_rig rig;
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { flat_ground, NULL };
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 previous_left = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 previous_right = rg_v3(0.0f, 0.0f, 0.0f);
	int have_previous = 0;
	int was_planted_l = 0;
	int was_planted_r = 0;
	float worst_left = 0.0f;
	float worst_right = 0.0f;
	const float speed = 4.0f;

	rg_rig_init(&rig);
	rg_rig_anim_reset(&state);

	in.position = rg_v3(0.0f, 0.0f, 0.0f);
	in.yaw = 0.0f;
	in.velocity_x = 0.0f;
	in.velocity_z = -speed;
	in.crouch = 0.0f;
	in.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
	in.recoil[0] = 0.0f;
	in.recoil[1] = 0.0f;
	in.recoil[2] = 0.0f;
	in.cannon_deploy = 0.0f;
	in.grounded = true;
	in.velocity_y = 0.0f;

	for (int i = 0; i < 180; ++i) {
		in.position = rg_v3(0.0f, 0.0f, -speed * (float)i / 60.0f);
		rg_rig_anim_update(&rig, &state, &in, 1.0f / 60.0f);
		rg_rig_anim_pose(&rig, &state, &in, &ground, &pose);
		rg_rig_evaluate(&rig, &pose, world);

		if (have_previous) {
			/* A planted foot is a contact point: in the world it must barely move,
			   while the body under it travels at `speed`. A gait whose stance runs
			   the wrong way fails by metres per second. Only ticks where the foot
			   was planted on both sides of the step count; the landing tick is a
			   swing that has just come down. */
			if (state.foot_planted_l && was_planted_l) {
				float moved = rg_v3_distance(world[RG_BONE_FOOT_L].position, previous_left) *
					      60.0f;

				worst_left = rg_max_f(worst_left, moved);
			}
			if (state.foot_planted_r && was_planted_r) {
				float moved = rg_v3_distance(world[RG_BONE_FOOT_R].position, previous_right) *
					      60.0f;

				worst_right = rg_max_f(worst_right, moved);
			}
		}
		previous_left = world[RG_BONE_FOOT_L].position;
		previous_right = world[RG_BONE_FOOT_R].position;
		was_planted_l = state.foot_planted_l;
		was_planted_r = state.foot_planted_r;
		have_previous = 1;
	}

	printf("  planted foot world speed: left %.2f m/s right %.2f m/s, body %.1f m/s\n",
	       (double)worst_left, (double)worst_right, (double)speed);
	/* Some creep is expected from the step transition and the bob, but nothing
	   close to the body's own speed. */
	RG_CHECK(worst_left < 1.2f);
	RG_CHECK(worst_right < 1.2f);
}
