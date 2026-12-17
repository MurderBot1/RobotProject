#include "rg_rig_anim.h"

#include <math.h>
#include <string.h>

/* Rest geometry the animator needs on top of the rig table. The pelvis height is
   the rest-pose root height; everything else is a gait tuning constant. */
#define PELVIS_REST_HEIGHT 1.02f
#define SPEED_LEAN 0.085f
#define CROUCH_DROP 0.34f
#define STEP_LIFT 0.115f
#define FOOT_SPREAD 0.115f
/* The pelvis never stands on straight legs: without a few centimetres of bend the
   foot IK has no slack and a step bob makes every target out of reach. */
#define STANCE_BEND 0.10f
/* The foot socket sits this far below the ankle joint, so the animator plants the
   sole on the ground by aiming the joint this much higher. */
#define FOOT_SOLE_OFFSET 0.05f
/* A critically damped spring started from rest with velocity v0 peaks at
   v0 / (omega * e), so scaling an impulse by e makes the peak equal the kick. */
#define KICK_PEAK_GAIN 2.71828182845904523536f

static float abs_f(float v)
{
	return v < 0.0f ? -v : v;
}

static float frac_f(float v)
{
	float f = v - floorf(v);
	return f < 0.0f ? f + 1.0f : f;
}

static float ground_at(const rg_rig_ground *ground, float x, float z)
{
	if (!ground || !ground->height) {
		return 0.0f;
	}
	return ground->height(ground->user, x, z);
}

/* Yaw-only rotation of a local offset into world space. */
static rg_vec3 yaw_offset(float yaw, rg_vec3 local)
{
	rg_quat q = rg_quat_yaw_pitch_roll(yaw, 0.0f, 0.0f);
	return rg_quat_rotate_vec3(q, local);
}

static rg_vec3 foot_target(const rg_rig_anim_state *state, const rg_rig_anim_input *in,
			   const rg_rig_ground *ground, float phase_offset, float side_sign)
{
	float stride = state->stride;
	float s = frac_f(state->gait_phase + phase_offset);
	rg_vec3 local;
	rg_vec3 world;
	float lift = 0.0f;

	if (!in->grounded) {
		/* Airborne: legs tuck forward and up relative to the body, no ground
		   contact. The offset is already relative, so position.y must not be added
		   again. */
		local = rg_v3(side_sign * FOOT_SPREAD, 0.26f + 0.08f * state->airtime, -0.06f);
		return rg_v3_add(in->position, yaw_offset(in->yaw, local));
	}

	/* The body advances one stride per cycle and each foot is planted for half of
	   it, so a planted foot travels half a stride backwards (-Z is forward) under
	   the body: that is what makes the contact point stand still in the world. */
	if (state->speed < 0.15f) {
		local = rg_v3(side_sign * FOOT_SPREAD, 0.0f, 0.0f);
	} else if (s < 0.5f) {
		float t = s / 0.5f;

		local = rg_v3(side_sign * FOOT_SPREAD, 0.0f,
			      rg_lerp_f(-0.25f * stride, 0.25f * stride, t));
	} else {
		float t = (s - 0.5f) / 0.5f;

		local = rg_v3(side_sign * FOOT_SPREAD, 0.0f,
			      rg_lerp_f(0.25f * stride, -0.25f * stride, t));
		lift = sinf((float)RG_PI * t) * STEP_LIFT *
		       (0.4f + 0.6f * rg_clamp01(state->speed / RG_RIG_RUN_SPEED));
	}

	world = rg_v3_add(in->position, yaw_offset(in->yaw, local));
	world.y = ground_at(ground, world.x, world.z) + FOOT_SOLE_OFFSET + lift;
	return world;
}

void rg_rig_anim_reset(rg_rig_anim_state *state)
{
	memset(state, 0, sizeof(*state));
	state->foot_planted_l = true;
	state->foot_planted_r = true;
}

void rg_rig_anim_update(rg_rig *rig, rg_rig_anim_state *state, const rg_rig_anim_input *in,
			float dt)
{
	float previous_speed = state->speed;

	(void)rig;

	if (dt <= 0.0f) {
		return;
	}

	state->time += dt;
	state->speed = sqrtf(in->velocity_x * in->velocity_x + in->velocity_z * in->velocity_z);

	/* Phase follows distance travelled, one stride per cycle, and the stride this
	   tick is the one the foot targets use. Using the same number in both places
	   is what keeps a planted foot still in the world instead of skating. */
	state->stride = RG_RIG_GAIT_STRIDE * (0.35f + 0.65f * rg_clamp01(state->speed / RG_RIG_RUN_SPEED));
	state->gait_phase = frac_f(state->gait_phase + (state->speed * dt) / state->stride);
	state->fp_phase = frac_f(state->fp_phase + (state->speed * dt) / (0.5f * state->stride));

	{
		float speed_ratio = rg_clamp01(state->speed / RG_RIG_RUN_SPEED);
		state->lean = rg_move_toward(state->lean, speed_ratio * SPEED_LEAN, 1.6f * dt);
		state->crouch_smoothed =
			rg_move_toward(state->crouch_smoothed, rg_clamp01(in->crouch), 4.0f * dt);
		state->bob = sinf(state->gait_phase * RG_TAU * 2.0f) * 0.022f * speed_ratio;
	}

	/* Landing compression: the first grounded step after a fall. */
	if (in->grounded && !state->grounded_previous) {
		/* Compression comes from how fast the robot was falling, remembered across
		   the descent so the caller does not have to keep feeding it after the
		   contact is resolved. */
		state->landing = rg_clamp01(state->fall_speed / 9.0f);
		state->airtime = 0.0f;
		state->fall_speed = 0.0f;
	} else if (!in->grounded) {
		state->airtime += dt;
		state->fall_speed = rg_max_f(state->fall_speed, -in->velocity_y);
	}
	state->grounded_previous = in->grounded;
	state->landing = rg_move_toward(state->landing, 0.0f, 3.2f * dt);

	state->foot_planted_l = in->grounded && frac_f(state->gait_phase) < 0.5f;
	state->foot_planted_r = in->grounded && frac_f(state->gait_phase + 0.5f) < 0.5f;

	/* Servo load rises with acceleration and with a foot taking weight. */
	{
		float accel = abs_f(state->speed - previous_speed) / dt;
		float load = rg_clamp01(accel / 8.0f) + (state->speed > 0.15f ? 0.35f : 0.1f);
		state->step_energy = rg_lerp_f(state->step_energy, rg_clamp01(load),
					      rg_clamp01(6.0f * dt));
	}

	/* The impulse is clamped as well as decayed: a held trigger at six shots a
	   second would otherwise stack the arm kick faster than it relaxes and pin the
	   arms against their limits for half a minute. */
	for (int i = 0; i < 3; ++i) {
		state->arm_recoil[i] =
			rg_clamp_f(state->arm_recoil[i] + in->recoil[i], -0.25f, 0.25f);
		state->arm_recoil[i] = rg_move_toward(state->arm_recoil[i], 0.0f, 0.85f * dt);
	}
}

void rg_rig_anim_pose(const rg_rig *rig, const rg_rig_anim_state *state,
		      const rg_rig_anim_input *in, const rg_rig_ground *ground, rg_pose *out_pose)
{
	float speed_ratio = rg_clamp01(state->speed / RG_RIG_RUN_SPEED);
	float pelvis_height = PELVIS_REST_HEIGHT - STANCE_BEND -
			      CROUCH_DROP * state->crouch_smoothed - 0.12f * state->landing +
			      state->bob;
	float phase = state->gait_phase;
	float hip_twist = sinf(phase * RG_TAU) * 0.09f * speed_ratio;
	float hip_roll = sinf(phase * RG_TAU) * 0.035f * speed_ratio;
	float arm_swing = sinf(phase * RG_TAU) * 0.55f * speed_ratio;
	float side[2] = { -1.0f, 1.0f };
	rg_bone_id upper[2] = { RG_BONE_THIGH_L, RG_BONE_THIGH_R };
	rg_bone_id lower[2] = { RG_BONE_SHIN_L, RG_BONE_SHIN_R };
	rg_bone_id end[2] = { RG_BONE_FOOT_L, RG_BONE_FOOT_R };
	rg_vec3 targets[2];

	rg_rig_pose_rest(out_pose);
	/* root_position is an offset from the table's rest stance, so the pelvis
	   height is expressed relative to where the table already puts it. */
	out_pose->root_position =
		rg_v3_add(in->position, rg_v3(0.0f, pelvis_height - PELVIS_REST_HEIGHT, 0.0f));

	/* Hips carry the gait's counter-rotation and the speed lean. */
	out_pose->local[RG_BONE_ROOT] = rg_quat_yaw_pitch_roll(hip_twist, state->lean, hip_roll);

	/* Legs: solve each to its foot target with the knee poled forward. */
	targets[0] = foot_target(state, in, ground, 0.0f, side[0]);
	targets[1] = foot_target(state, in, ground, 0.5f, side[1]);

	for (int i = 0; i < 2; ++i) {
		rg_vec3 pole = rg_v3_add(
			in->position, yaw_offset(in->yaw, rg_v3(side[i] * 0.18f, 0.75f, -0.55f)));
		rg_rig_solve_two_bone(rig, out_pose, upper[i], lower[i], end[i], targets[i], pole);
	}

	/* Feet follow the local slope, so a sole does not cut into a hill. The foot is
	   counter-rotated against the shin, otherwise it inherits the knee bend and the
	   toe digs into the ground every time the stance bends. */
	{
		rg_transform legs[RG_BONE_COUNT];

		rg_rig_evaluate(rig, out_pose, legs);
		for (int i = 0; i < 2; ++i) {
			float dir_x = -sinf(in->yaw);
			float dir_z = -cosf(in->yaw);
			float heel = ground_at(ground, targets[i].x - dir_x * 0.12f,
					       targets[i].z - dir_z * 0.12f);
			float toe = ground_at(ground, targets[i].x + dir_x * 0.12f,
					      targets[i].z + dir_z * 0.12f);
			float pitch = rg_clamp_f(atan2f(toe - heel, 0.24f), -0.6f, 0.6f);
			rg_quat sole = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), pitch);
			rg_quat parent = legs[lower[i]].rotation;

			out_pose->local[end[i]] =
				rg_quat_normalize(rg_quat_mul(rg_quat_conjugate(parent), sole));
		}
	}

	/* Spine and head take the aim; the legs are already solved so this cannot
	   move the feet. */
	rg_rig_aim(rig, out_pose, in->aim_forward);

	/* Arms counter-swing the legs and the weapon recoil kicks the shoulder. */
	{
		float left_pitch = -arm_swing - state->arm_recoil[RG_WEAPON_ARC_L] * 1.4f;
		float right_pitch = arm_swing - state->arm_recoil[RG_WEAPON_PULSE_R] * 1.4f;

		out_pose->local[RG_BONE_UPPERARM_L] =
			rg_quat_yaw_pitch_roll(0.0f, left_pitch, 0.16f - 0.05f * speed_ratio);
		out_pose->local[RG_BONE_UPPERARM_R] =
			rg_quat_yaw_pitch_roll(0.0f, right_pitch, -0.16f + 0.05f * speed_ratio);

		out_pose->local[RG_BONE_FOREARM_L] = rg_quat_axis_angle(
			rg_v3(1.0f, 0.0f, 0.0f),
			-0.62f - 0.30f * speed_ratio - state->arm_recoil[RG_WEAPON_ARC_L]);
		out_pose->local[RG_BONE_FOREARM_R] = rg_quat_axis_angle(
			rg_v3(1.0f, 0.0f, 0.0f),
			-0.72f - 0.30f * speed_ratio - state->arm_recoil[RG_WEAPON_PULSE_R]);
	}

	/* Back cannon: stowed points up and back, deployed swings over the shoulder.
	   The yoke yaws outboard so the barrel clears the head. */
	{
		float deploy = rg_clamp01(in->cannon_deploy);
		/* Stowed, the barrel points up and back so it clears the head and reads as
		   a silhouette; deployed, it swings down to fire over the right shoulder.
		   -2.10 rad about X takes the bone's -Y from down to (0, 0.50, 0.86). */
		float pitch = rg_lerp_f(-2.45f, 0.05f, deploy);
		float kick = state->arm_recoil[RG_WEAPON_CANNON_BACK] * 2.0f;

		out_pose->local[RG_BONE_BACKPOD] =
			rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), -0.10f);
		out_pose->local[RG_BONE_CANNON_YAW] =
			rg_quat_yaw_pitch_roll(rg_lerp_f(0.42f, -0.12f, deploy), 0.0f, 0.0f);
		out_pose->local[RG_BONE_CANNON_PITCH] =
			rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), pitch - kick);
	}

	rg_rig_clamp_pose(rig, out_pose);
}

void rg_rig_fp_reset(rg_rig_fp_state *state)
{
	memset(state, 0, sizeof(*state));
	state->settle = 1.0f;
}

void rg_rig_fp_update(rg_rig_fp_state *state, const rg_rig_fp_input *in, float dt)
{
	const float camera_stiffness = 210.0f;
	const float camera_damping = 26.0f;
	const float arm_stiffness = 62.0f;
	const float arm_damping = 9.0f;
	float omega_camera;
	float omega_arm;

	if (dt <= 0.0f) {
		return;
	}

	omega_camera = sqrtf(camera_stiffness);
	omega_arm = sqrtf(arm_stiffness);

	/* Sway: the view lags the look, so a fast turn drags the arms a little. */
	{
		float target_x = rg_clamp_f(-in->look_yaw * 2.2f, -0.06f, 0.06f);
		float target_y = rg_clamp_f(-in->look_pitch * 2.2f, -0.06f, 0.06f);
		state->sway_x = rg_lerp_f(state->sway_x, target_x, rg_clamp01(9.0f * dt));
		state->sway_y = rg_lerp_f(state->sway_y, target_y, rg_clamp01(9.0f * dt));
	}

	state->phase = frac_f(state->phase + in->speed_ratio * 2.0f * dt);
	state->bob = sinf(state->phase * RG_TAU * 2.0f) * 0.014f * in->speed_ratio;
	state->eye_offset = -0.22f * rg_clamp01(in->crouch) + state->bob;

	/* Two springs from one impulse. A velocity impulse of kick * omega gives a
	   peak deflection near `kick`, so the weapon's numbers are what the camera
	   does; the softer arm spring gets a larger, slower peak on purpose. */
	state->kick_velocity_pitch += in->kick_pitch * omega_camera * KICK_PEAK_GAIN;
	state->kick_velocity_yaw += in->kick_yaw * omega_camera * KICK_PEAK_GAIN;
	state->arm_velocity_pitch += in->kick_pitch * omega_arm * KICK_PEAK_GAIN * 1.8f;
	state->arm_velocity_yaw += in->kick_yaw * omega_arm * KICK_PEAK_GAIN * 1.8f;

	state->kick_velocity_pitch -= (state->pitch_kick * camera_stiffness +
				       state->kick_velocity_pitch * camera_damping) *
				      dt;
	state->kick_velocity_yaw -= (state->yaw_kick * camera_stiffness +
				     state->kick_velocity_yaw * camera_damping) *
				    dt;

	state->arm_velocity_pitch -= (state->arm_kick_pitch * arm_stiffness +
				      state->arm_velocity_pitch * arm_damping) *
				     dt;
	state->arm_velocity_yaw -= (state->arm_kick_yaw * arm_stiffness +
				    state->arm_velocity_yaw * arm_damping) *
				   dt;

	state->pitch_kick += state->kick_velocity_pitch * dt;
	state->yaw_kick += state->kick_velocity_yaw * dt;
	state->arm_kick_pitch += state->arm_velocity_pitch * dt;
	state->arm_kick_yaw += state->arm_velocity_yaw * dt;

	/* The barrels return to battery, so a long burst cannot leave the presentation
	   rig pointed at the sky. */
	state->pitch_kick = rg_clamp_f(state->pitch_kick, -0.09f, 0.09f);
	state->yaw_kick = rg_clamp_f(state->yaw_kick, -0.05f, 0.05f);
	state->arm_kick_pitch = rg_clamp_f(state->arm_kick_pitch, -0.20f, 0.20f);
	state->arm_kick_yaw = rg_clamp_f(state->arm_kick_yaw, -0.12f, 0.12f);

	state->settle = rg_clamp01(1.0f - abs_f(state->arm_kick_pitch) * 6.0f);
}

void rg_rig_fp_camera(const rg_rig_fp_state *state, rg_vec3 *out_offset, float *out_pitch,
		      float *out_yaw)
{
	if (out_offset) {
		*out_offset = rg_v3(state->sway_x, state->eye_offset + state->sway_y, 0.0f);
	}
	if (out_pitch) {
		*out_pitch = state->pitch_kick;
	}
	if (out_yaw) {
		*out_yaw = state->yaw_kick;
	}
}

void rg_rig_fp_pose(const rg_rig *rig, const rg_rig_fp_state *state, const rg_rig_fp_input *in,
		    rg_pose *out_pose)
{
	/* Presentation space is the camera: the root sits behind the eye and the hands
	   are posed in front of it. The legs stay at rest and are never drawn. */
	float aim_pitch = rg_clamp_f(in->aim_pitch, -1.2f, 1.2f);
	float deploy = rg_clamp01(in->cannon_deploy);
	rg_vec3 hand_r;
	rg_vec3 hand_l;
	rg_limb arm_r;
	rg_limb arm_l;

	rg_rig_pose_rest(out_pose);
	/* Presentation space is the camera: drop the rig's rest pelvis onto the eye. */
	out_pose->root_position = rg_v3(0.0f, -0.12f - PELVIS_REST_HEIGHT, 0.0f);

	/* Weapon-specific hand placement, so the arms carry the weapon instead of
	   floating near it. */
	switch (in->weapon) {
	case RG_WEAPON_ARC_L:
		hand_r = rg_v3(0.24f, -0.22f, -0.34f);
		hand_l = rg_v3(-0.02f, -0.16f, -0.52f);
		break;
	case RG_WEAPON_CANNON_BACK:
		hand_r = rg_v3(0.26f, -0.28f, -0.30f);
		hand_l = rg_v3(-0.24f, -0.30f, -0.32f);
		break;
	case RG_WEAPON_PULSE_R:
	default:
		hand_r = rg_v3(0.17f, -0.20f, -0.30f);
		hand_l = rg_v3(-0.10f, -0.22f, -0.44f);
		break;
	}

	/* Bracing low as the cannon comes over the shoulder. */
	hand_r.y -= deploy * 0.06f;
	hand_l.y -= deploy * 0.06f;

	/* Sway and recoil move the hands before the IK solves, so the elbows follow. */
	{
		rg_vec3 body_offset =
			rg_v3(state->sway_x * 1.4f + state->arm_kick_yaw,
			      state->sway_y * 1.4f + state->arm_kick_pitch - aim_pitch * 0.12f, 0.0f);
		hand_r = rg_v3_add(hand_r, body_offset);
		hand_l = rg_v3_add(hand_l, body_offset);
	}

	/* The whole presentation root pitches a little with the aim so the arms do not
	   detach from the eyeline at extreme angles. */
	out_pose->local[RG_BONE_SPINE_LOW] =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), aim_pitch * 0.25f);
	out_pose->local[RG_BONE_SPINE_MID] =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), aim_pitch * 0.20f);
	out_pose->local[RG_BONE_NECK] =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), aim_pitch * 0.30f);

	arm_r = rg_rig_arm(rig, RG_SIDE_RIGHT);
	arm_l = rg_rig_arm(rig, RG_SIDE_LEFT);

	rg_rig_solve_two_bone(rig, out_pose, arm_r.upper, arm_r.lower, arm_r.end, hand_r,
			      rg_v3(0.55f, -0.35f, 0.10f));
	rg_rig_solve_two_bone(rig, out_pose, arm_l.upper, arm_l.lower, arm_l.end, hand_l,
			      rg_v3(-0.55f, -0.35f, 0.10f));

	rg_rig_clamp_pose(rig, out_pose);
}
