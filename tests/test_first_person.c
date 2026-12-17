#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rig.h"
#include "rg_rig_anim.h"
#include "rg_robot_body.h"
#include "tests.h"

/* The first-person presentation rig, as a contract rather than a screenshot: the
 * springs settle, a shot returns to the aim instead of staying off-centre, a
 * planted weapon does not shake while the body walks, and the pose writes only the
 * bones it owns. The last one is why the presentation pose must start from a rest
 * pose: every bone the rig does not touch otherwise keeps the previous frame. */

static void fp_input_idle(rg_rig_fp_input *in)
{
	memset(in, 0, sizeof *in);
	in->grounded = true;
	in->weapon = 1;
}

static void fp_settle(rg_rig_fp_state *fp, const rg_rig_fp_input *in, int ticks)
{
	int i;

	for (i = 0; i < ticks; ++i) {
		rg_rig_fp_update(fp, in, 1.0f / 60.0f);
	}
}

RG_TEST(test_fp_springs_settle_to_rest)
{
	rg_rig_fp_state fp;
	rg_rig_fp_input in;
	rg_vec3 offset;
	float pitch;
	float yaw;

	fp_input_idle(&in);
	rg_rig_fp_reset(&fp);
	fp_settle(&fp, &in, 240);
	rg_rig_fp_camera(&fp, &offset, &pitch, &yaw);

	RG_CHECK(fabsf(pitch) < 0.002f);
	RG_CHECK(fabsf(yaw) < 0.002f);
	RG_CHECK(rg_v3_length(offset) < 0.02f);
	RG_CHECK(fp.settle > 0.95f);
}

RG_TEST(test_fp_recoil_returns_to_the_aim)
{
	rg_rig_fp_state fp;
	rg_rig_fp_input in;
	rg_vec3 offset;
	float pitch;
	float yaw;
	float peak;

	fp_input_idle(&in);
	rg_rig_fp_reset(&fp);
	in.kick_pitch = 0.02f;
	in.kick_yaw = 0.008f;
	rg_rig_fp_update(&fp, &in, 1.0f / 60.0f);
	rg_rig_fp_camera(&fp, &offset, &pitch, &yaw);
	peak = fabsf(pitch) + fabsf(yaw);
	RG_CHECK(peak > 0.004f);

	/* The kick is an impulse, not a level: with it gone the springs must bring the
	 * view back to the aim, or every shot would leave the crosshair off-centre. */
	in.kick_pitch = 0.0f;
	in.kick_yaw = 0.0f;
	fp_settle(&fp, &in, 240);
	rg_rig_fp_camera(&fp, &offset, &pitch, &yaw);
	RG_CHECK(fabsf(pitch) < 0.002f);
	RG_CHECK(fabsf(yaw) < 0.002f);
}

RG_TEST(test_fp_planted_weapon_is_steady_while_walking)
{
	rg_rig_fp_state fp;
	rg_rig_fp_input in;
	rg_vec3 offset;
	float pitch;
	float yaw;
	float previous;
	float largest_step = 0.0f;
	int i;

	fp_input_idle(&in);
	in.speed = 3.0f;
	in.speed_ratio = 0.5f;
	rg_rig_fp_reset(&fp);
	fp_settle(&fp, &in, 180);
	rg_rig_fp_camera(&fp, &offset, &pitch, &yaw);
	previous = pitch;
	for (i = 0; i < 120; ++i) {
		float step;

		rg_rig_fp_update(&fp, &in, 1.0f / 60.0f);
		rg_rig_fp_camera(&fp, &offset, &pitch, &yaw);
		step = fabsf(pitch - previous);
		if (step > largest_step) {
			largest_step = step;
		}
		previous = pitch;
	}
	/* Walking is smooth: the weapon follows the gait without snapping between
	 * frames, which is what a player reads as the hands being attached. */
	RG_CHECK(largest_step < 0.01f);
}

RG_TEST(test_fp_pose_leaves_unowned_bones_at_rest)
{
	rg_rig rig;
	rg_pose pose;
	rg_pose rest;
	rg_rig_fp_state fp;
	rg_rig_fp_input in;
	int i;
	int changed = 0;

	fp_input_idle(&in);
	rg_rig_fp_reset(&fp);
	fp_settle(&fp, &in, 120);
	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_pose_rest(&rest);
	rg_rig_fp_pose(&rig, &fp, &in, &pose);

	/* The legs are not part of the presentation pass, so they must come out exactly
	 * as the rest pose left them. If this fails, the caller forgot the rest pose and
	 * every unpainted bone holds whatever the last frame left in it. */
	{
		const rg_bone_id legs[6] = { RG_BONE_THIGH_L, RG_BONE_SHIN_L, RG_BONE_FOOT_L,
					     RG_BONE_THIGH_R, RG_BONE_SHIN_R, RG_BONE_FOOT_R };

		for (i = 0; i < 6; ++i) {
			rg_quat a = pose.local[legs[i]];
			rg_quat b = rest.local[legs[i]];

			RG_CHECK(fabsf(a.x - b.x) < 1e-6f);
			RG_CHECK(fabsf(a.y - b.y) < 1e-6f);
			RG_CHECK(fabsf(a.z - b.z) < 1e-6f);
			RG_CHECK(fabsf(a.w - b.w) < 1e-6f);
		}
	}
	/* And the arm chain is not left at rest: the pass exists to move it. */
	{
		rg_quat a = pose.local[RG_BONE_UPPERARM_L];
		rg_quat b = rest.local[RG_BONE_UPPERARM_L];

		if (fabsf(a.x - b.x) > 1e-4f || fabsf(a.y - b.y) > 1e-4f ||
		    fabsf(a.z - b.z) > 1e-4f || fabsf(a.w - b.w) > 1e-4f) {
			changed = 1;
		}
	}
	RG_CHECK(changed == 1);
}
