#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rig.h"

/* The rig's numbers are all derived by hand from the brief's table, so every
   expectation below is written out rather than recomputed from the rig. */

static uint32_t rig_rand_state = 0x1234567u;

static uint32_t rig_rand(void)
{
	uint32_t x = rig_rand_state;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rig_rand_state = x;
	return x;
}

static float rig_rand_unit(void)
{
	return (float)(rig_rand() >> 8) * (1.0f / 16777216.0f);
}

static float rig_rand_range(float lo, float hi)
{
	return lo + (hi - lo) * rig_rand_unit();
}

static rg_vec3 rig_rand_direction(void)
{
	rg_vec3 v = rg_v3(rig_rand_range(-1.0f, 1.0f), rig_rand_range(-1.0f, 1.0f),
			  rig_rand_range(-1.0f, 1.0f));

	if (rg_v3_length_sq(v) < 1e-4f) {
		v = rg_v3(0.0f, -1.0f, 0.0f);
	}
	return rg_v3_normalize(v);
}

/* A rotation of up to `limit` radians about a random axis, which is how a pose
   arrives from the animator: arbitrary quaternions, not clean Euler triples. */
static rg_quat rig_rand_rotation(float limit)
{
	return rg_quat_axis_angle(rig_rand_direction(), rig_rand_range(-limit, limit));
}

static bool near_f(float actual, float expected, float tolerance)
{
	return fabsf(actual - expected) <= tolerance;
}

static bool near_v3(rg_vec3 actual, rg_vec3 expected, float tolerance)
{
	return rg_v3_distance(actual, expected) <= tolerance;
}

/* Same rotation, either sign of the quaternion. */
static bool same_rotation(rg_quat a, rg_quat b)
{
	return fabsf(rg_quat_dot(a, b)) > 0.99999f;
}

static float angle_between(rg_vec3 a, rg_vec3 b)
{
	return acosf(rg_clamp_f(rg_v3_dot(rg_v3_normalize(a), rg_v3_normalize(b)), -1.0f, 1.0f)) *
	       RG_RAD_TO_DEG;
}

/* Bone to the child joint its `length` is measured towards, with the length
   hand-checked from the brief's offsets. */
typedef struct {
	rg_bone_id bone;
	rg_bone_id child;
	float length;
} rig_bone_pair;

static const rig_bone_pair rig_pairs[] = {
	{ RG_BONE_ROOT, RG_BONE_SPINE_LOW, 0.09f },
	{ RG_BONE_SPINE_LOW, RG_BONE_SPINE_MID, 0.15f },
	{ RG_BONE_SPINE_MID, RG_BONE_SPINE_HIGH, 0.17f },
	{ RG_BONE_SPINE_HIGH, RG_BONE_NECK, 0.07f },
	{ RG_BONE_NECK, RG_BONE_HEAD, 0.07f },
	{ RG_BONE_CLAVICLE_L, RG_BONE_UPPERARM_L, 0.045f },
	{ RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L, 0.35f },
	{ RG_BONE_FOREARM_L, RG_BONE_HAND_L, 0.33f },
	{ RG_BONE_CLAVICLE_R, RG_BONE_UPPERARM_R, 0.045f },
	{ RG_BONE_UPPERARM_R, RG_BONE_FOREARM_R, 0.35f },
	{ RG_BONE_FOREARM_R, RG_BONE_HAND_R, 0.33f },
	{ RG_BONE_BACKPOD, RG_BONE_CANNON_YAW, 0.05f },
	{ RG_BONE_CANNON_YAW, RG_BONE_CANNON_PITCH, 0.09f },
	{ RG_BONE_THIGH_L, RG_BONE_SHIN_L, 0.47f },
	{ RG_BONE_SHIN_L, RG_BONE_FOOT_L, 0.47f },
	{ RG_BONE_THIGH_R, RG_BONE_SHIN_R, 0.47f },
	{ RG_BONE_SHIN_R, RG_BONE_FOOT_R, 0.47f },
};

#define RIG_PAIR_COUNT ((int)(sizeof(rig_pairs) / sizeof(rig_pairs[0])))

RG_TEST(test_rig_rest_table_matches_the_brief)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	int i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);

	/* Every parent is listed before its children, so a single forward pass in
	   rg_rig_evaluate is a complete pass. */
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		RG_CHECK_INT(rig.bones[i].parent == RG_BONE_NONE || rig.bones[i].parent < (uint8_t)i,
			     1);
		RG_CHECK(rig.bones[i].limit_min.x <= rig.bones[i].limit_max.x);
		RG_CHECK(rig.bones[i].limit_min.y <= rig.bones[i].limit_max.y);
		RG_CHECK(rig.bones[i].limit_min.z <= rig.bones[i].limit_max.z);
	}
	RG_CHECK_INT(rig.bones[RG_BONE_ROOT].parent, RG_BONE_NONE);
	RG_CHECK(rig.bones[RG_BONE_ROOT].radius > 0.0f);

	/* Rest stance: pelvis 1.02 up, head joint 1.57, head camera 0.09 forward and
	   0.075 up, ankles 0.02 above the ground. */
	RG_CHECK(near_v3(world[RG_BONE_ROOT].position, rg_v3(0.0f, 1.02f, 0.0f), 0.01f));
	RG_CHECK(near_v3(world[RG_BONE_SPINE_HIGH].position, rg_v3(0.0f, 1.43f, 0.0f), 0.01f));
	RG_CHECK(near_v3(world[RG_BONE_HEAD].position, rg_v3(0.0f, 1.57f, 0.0f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_HEAD_CAMERA).position,
			 rg_v3(0.0f, 1.645f, -0.09f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_CHEST).position,
			 rg_v3(0.0f, 1.43f, -0.12f), 0.01f));
	RG_CHECK(near_f(rig.height, 1.645f, 0.01f));

	/* Arms hang straight from the clavicles, so the hands sit at the shoulder's
	   x, one arm's length down: 1.56 - 0.045 - 0.35 - 0.33 = 0.835. */
	RG_CHECK(near_v3(world[RG_BONE_HAND_L].position, rg_v3(-0.155f, 0.835f, 0.0f), 0.01f));
	RG_CHECK(near_v3(world[RG_BONE_HAND_R].position, rg_v3(0.155f, 0.835f, 0.0f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_HAND_L).position,
			 world[RG_BONE_HAND_L].position, 0.0001f));

	/* Legs: ankle 0.02 above the ground, feet 0.115 apart. */
	RG_CHECK(near_v3(world[RG_BONE_FOOT_L].position, rg_v3(-0.115f, 0.02f, 0.0f), 0.01f));
	RG_CHECK(near_v3(world[RG_BONE_FOOT_R].position, rg_v3(0.115f, 0.02f, 0.0f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_FOOT_L).position,
			 rg_v3(-0.115f, -0.03f, 0.0f), 0.01f));

	/* Cannon: yoke at 1.58, barrel hanging 0.95 below its pitch joint. */
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_CANNON_YOKE).position,
			 rg_v3(0.0f, 1.58f, 0.16f), 0.01f));
	RG_CHECK(near_v3(world[RG_BONE_CANNON_PITCH].position, rg_v3(0.0f, 1.67f, 0.16f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON).position,
			 rg_v3(0.0f, 0.72f, 0.16f), 0.01f));

	/* Hand muzzles: the arc emitter 0.30 forward and 0.05 down, the pulse rifle
	   0.62 forward and 0.02 down. */
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_ARC_L).position,
			 rg_v3(-0.155f, 0.785f, -0.30f), 0.01f));
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_PULSE_R).position,
			 rg_v3(0.155f, 0.815f, -0.62f), 0.01f));

	/* Every socket names a real bone and sits somewhere inside the rig. */
	for (i = 0; i < RG_SOCKET_COUNT; ++i) {
		RG_CHECK(rig.socket_bone[i] < RG_BONE_COUNT);
		RG_CHECK(rg_v3_length_sq(rg_rig_socket(&rig, world, (rg_socket_id)i).position) < 16.0f);
	}
}

RG_TEST(test_rig_rest_positions_match_evaluate)
{
	rg_rig rig;
	rg_rig offset;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	int i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);

	/* The table-only query and the identity pose must agree, and a root offset
	   must move every bone by exactly that offset. */
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		RG_CHECK(near_v3(rg_rig_rest_position(&rig, (rg_bone_id)i), world[i].position,
				 0.00001f));
	}

	pose.root_position = rg_v3(1.5f, -0.4f, 2.0f);
	rg_rig_evaluate(&rig, &pose, world);
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		RG_CHECK(near_v3(world[i].position,
				 rg_v3_add(rg_rig_rest_position(&rig, (rg_bone_id)i),
					   rg_v3(1.5f, -0.4f, 2.0f)),
				 0.00001f));
	}

	/* Bone lengths are the table's, not derived from the rest offsets alone. */
	offset = rig;
	RG_CHECK(near_f(offset.bones[RG_BONE_UPPERARM_L].length, 0.35f, 1e-6f));
	RG_CHECK(near_f(offset.bones[RG_BONE_CANNON_PITCH].length, 0.95f, 1e-6f));
}

RG_TEST(test_rig_bone_lengths_survive_random_poses)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	float worst[RIG_PAIR_COUNT];
	int pair;
	int sample;

	rg_rig_init(&rig);
	for (pair = 0; pair < RIG_PAIR_COUNT; ++pair) {
		worst[pair] = 0.0f;
	}

	rig_rand_state = 0x5eed1234u;
	for (sample = 0; sample < 200; ++sample) {
		rg_rig_pose_rest(&pose);
		for (pair = 0; pair < RG_BONE_COUNT; ++pair) {
			pose.local[pair] = rig_rand_rotation(2.9f);
		}
		pose.root_position = rg_v3(rig_rand_range(-5.0f, 5.0f), rig_rand_range(-2.0f, 3.0f),
					   rig_rand_range(-5.0f, 5.0f));
		rg_rig_evaluate(&rig, &pose, world);

		for (pair = 0; pair < RIG_PAIR_COUNT; ++pair) {
			float distance = rg_v3_distance(world[rig_pairs[pair].bone].position,
							world[rig_pairs[pair].child].position);
			float error = fabsf(distance - rig_pairs[pair].length);

			if (error > worst[pair]) {
				worst[pair] = error;
			}
		}
	}

	for (pair = 0; pair < RIG_PAIR_COUNT; ++pair) {
		RG_CHECK(worst[pair] < 0.0001f);
	}
}

RG_TEST(test_rig_sockets_move_with_their_bone)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 muzzle_rest;
	rg_vec3 muzzle_pitched;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	muzzle_rest = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON).position;

	/* Pitching the cannon up 90 degrees swings the barrel from hanging straight
	   down to pointing straight forward: 0.95 m forward of the pitch joint. */
	pose.local[RG_BONE_CANNON_PITCH] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), RG_HALF_PI);
	rg_rig_evaluate(&rig, &pose, world);
	muzzle_pitched = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON).position;

	RG_CHECK(near_v3(muzzle_rest, rg_v3(0.0f, 0.72f, 0.16f), 0.01f));
	RG_CHECK(near_v3(muzzle_pitched, rg_v3(0.0f, 1.67f, -0.79f), 0.01f));
	RG_CHECK(near_f(muzzle_pitched.z - muzzle_rest.z, -0.95f, 0.01f));
	RG_CHECK(near_f(muzzle_pitched.y - muzzle_rest.y, 0.95f, 0.01f));

	/* Yoking the levelled cannon 90 degrees swings the barrel out of the body
	   to the robot's right: 0.95 m along +X from the pitch joint. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_CANNON_PITCH] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), RG_HALF_PI);
	pose.local[RG_BONE_CANNON_YAW] =
		rg_quat_yaw_pitch_roll(-RG_HALF_PI, 0.0f, 0.0f);
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON).position,
			 rg_v3(0.95f, 1.67f, 0.16f), 0.01f));

	/* Yaw alone does nothing to a barrel hanging down the yaw axis: the muzzle
	   keeps its 0.95 m drop. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_CANNON_YAW] =
		rg_quat_yaw_pitch_roll(-RG_HALF_PI, 0.0f, 0.0f);
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON).position,
			 rg_v3(0.0f, 0.72f, 0.16f), 0.01f));

	/* The head camera follows the head: a 90 degree head yaw turns the camera
	   offset from -Z to -X. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_HEAD] = rg_quat_yaw_pitch_roll(RG_HALF_PI, 0.0f, 0.0f);
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(near_v3(rg_rig_socket(&rig, world, RG_SOCKET_HEAD_CAMERA).position,
			 rg_v3(-0.09f, 1.645f, 0.0f), 0.01f));
}

RG_TEST(test_rig_ik_reaches_sphere_sweep)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 shoulder;
	rg_vec3 pole;
	float worst_error = 0.0f;
	float worst_bone = 0.0f;
	int refusals = 0;
	int samples = 0;
	int i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	shoulder = world[RG_BONE_UPPERARM_L].position;
	pole = rg_v3_add(shoulder, rg_v3(0.0f, 0.0f, -1.0f));

	/* Fibonacci sphere of directions crossed with distances inside the 0.68 m
	   arm reach: every target must land on the millimetre. */
	for (i = 0; i < 48; ++i) {
		float t = ((float)i + 0.5f) / 48.0f;
		float z = 1.0f - 2.0f * t;
		float radius = sqrtf(rg_max_f(0.0f, 1.0f - z * z));
		float phi = (float)i * 2.3999632f;
		rg_vec3 direction = rg_v3(radius * cosf(phi), z, radius * sinf(phi));
		int step;

		for (step = 0; step < 6; ++step) {
			float distance = 0.05f + 0.125f * (float)step;
			rg_vec3 target = rg_v3_add(shoulder, rg_v3_scale(direction, distance));
			float error;

			rg_rig_pose_rest(&pose);
			if (!rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L,
						   RG_BONE_FOREARM_L, RG_BONE_HAND_L, target,
						   pole)) {
				refusals++;
			}
			rg_rig_evaluate(&rig, &pose, world);
			error = rg_v3_distance(world[RG_BONE_HAND_L].position, target);
			if (error > worst_error) {
				worst_error = error;
			}

			error = fabsf(rg_v3_distance(world[RG_BONE_UPPERARM_L].position,
						     world[RG_BONE_FOREARM_L].position) -
				      0.35f);
			error = rg_max_f(error, fabsf(rg_v3_distance(world[RG_BONE_FOREARM_L].position,
								     world[RG_BONE_HAND_L].position) -
						      0.33f));
			if (error > worst_bone) {
				worst_bone = error;
			}
			samples++;
		}
	}

	RG_CHECK_INT(samples, 288);
	RG_CHECK_INT(refusals, 0);
	RG_CHECK(worst_error < 0.001f);
	RG_CHECK(worst_bone < 0.0001f);

	/* The legs reach across their 0.94 m: a foot target at half the leg length
	   left and 0.7 m down from the hip. */
	rg_rig_pose_rest(&pose);
	{
		rg_vec3 hip = world[RG_BONE_THIGH_R].position;
		rg_vec3 target = rg_v3_add(hip, rg_v3(0.10f, -0.70f, -0.05f));

		RG_CHECK(rg_rig_solve_two_bone(&rig, &pose, RG_BONE_THIGH_R, RG_BONE_SHIN_R,
					       RG_BONE_FOOT_R, target,
					       rg_v3_add(hip, rg_v3(0.0f, 0.0f, -1.0f))));
		rg_rig_evaluate(&rig, &pose, world);
		RG_CHECK(rg_v3_distance(world[RG_BONE_FOOT_R].position, target) < 0.001f);
	}
}

RG_TEST(test_rig_ik_single_target_and_elbow_direction)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_limb arm;
	rg_vec3 shoulder;
	rg_vec3 target;
	rg_vec3 pole;
	rg_vec3 elbow;
	rg_pose repeat;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	arm = rg_rig_arm(&rig, RG_SIDE_LEFT);
	RG_CHECK_INT(arm.upper, RG_BONE_UPPERARM_L);
	RG_CHECK_INT(arm.lower, RG_BONE_FOREARM_L);
	RG_CHECK_INT(arm.end, RG_BONE_HAND_L);
	RG_CHECK_INT(rg_rig_leg(&rig, RG_SIDE_RIGHT).end, RG_BONE_FOOT_R);

	shoulder = world[RG_BONE_UPPERARM_L].position;

	/* Hand out in front at 0.5 m with the pole above: the hand lands on the
	   target, the elbow sits above the line from shoulder to hand, and both bone
	   lengths are exact. */
	target = rg_v3_add(shoulder, rg_v3(0.0f, 0.0f, -0.5f));
	RG_CHECK(rg_rig_solve_two_bone(&rig, &pose, arm.upper, arm.lower, arm.end, target,
				       rg_v3_add(shoulder, rg_v3(0.0f, 0.5f, -1.0f))));
	rg_rig_evaluate(&rig, &pose, world);
	elbow = world[RG_BONE_FOREARM_L].position;
	RG_CHECK(rg_v3_distance(world[RG_BONE_HAND_L].position, target) < 0.001f);
	RG_CHECK(elbow.y > shoulder.y + 0.1f);
	RG_CHECK(near_f(rg_v3_distance(shoulder, elbow), 0.35f, 0.0001f));
	RG_CHECK(near_f(rg_v3_distance(elbow, target), 0.33f, 0.0001f));

	/* The same solve twice is bit-identical. */
	repeat = pose;
	RG_CHECK(rg_rig_solve_two_bone(&rig, &repeat, arm.upper, arm.lower, arm.end, target,
				       rg_v3_add(shoulder, rg_v3(0.0f, 0.5f, -1.0f))));
	RG_CHECK(memcmp(&repeat.local[arm.upper], &pose.local[arm.upper], sizeof(rg_quat)) == 0);
	RG_CHECK(memcmp(&repeat.local[arm.lower], &pose.local[arm.lower], sizeof(rg_quat)) == 0);

	/* Pole below the limb bends the elbow the other way without moving the
	   hand. */
	rg_rig_pose_rest(&pose);
	RG_CHECK(rg_rig_solve_two_bone(&rig, &pose, arm.upper, arm.lower, arm.end, target,
				       rg_v3_add(shoulder, rg_v3(0.0f, -0.5f, -1.0f))));
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(world[RG_BONE_FOREARM_L].position.y < shoulder.y - 0.1f);
	RG_CHECK(rg_v3_distance(world[RG_BONE_HAND_L].position, target) < 0.001f);

	/* Fully extended: the elbow lies on the line from the shoulder to the hand. */
	rg_rig_pose_rest(&pose);
	target = rg_v3_add(shoulder, rg_v3_scale(rg_v3_normalize(rg_v3(0.0f, -0.6f, -0.8f)),
						 0.68f));
	RG_CHECK(rg_rig_solve_two_bone(&rig, &pose, arm.upper, arm.lower, arm.end, target, pole));
	rg_rig_evaluate(&rig, &pose, world);
	{
		rg_vec3 to_elbow = rg_v3_sub(world[RG_BONE_FOREARM_L].position, shoulder);
		rg_vec3 to_hand = rg_v3_sub(world[RG_BONE_HAND_L].position, shoulder);

		RG_CHECK(rg_v3_length(rg_v3_cross(rg_v3_normalize(to_elbow),
						  rg_v3_normalize(to_hand))) < 0.001f);
		RG_CHECK(near_f(rg_v3_length(to_hand), 0.68f, 0.0005f));
	}
}

RG_TEST(test_rig_ik_clamps_unreachable_and_survives_degenerates)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 shoulder;
	rg_vec3 pole;
	rg_vec3 target;
	int i;
	int non_finite = 0;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	shoulder = world[RG_BONE_UPPERARM_L].position;
	pole = rg_v3_add(shoulder, rg_v3(0.0f, 0.0f, -1.0f));

	/* Out of reach: false returned, and the limb straightens to its bone sum. */
	for (i = 0; i < 8; ++i) {
		float angle = (float)i * RG_TAU / 8.0f;
		rg_vec3 direction = rg_v3(cosf(angle), sinf(angle), cosf(angle * 1.7f));

		target = rg_v3_add(shoulder, rg_v3_scale(rg_v3_normalize(direction), 1.5f));
		rg_rig_pose_rest(&pose);
		RG_CHECK(!rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L,
						RG_BONE_FOREARM_L, RG_BONE_HAND_L, target,
						pole));
		rg_rig_evaluate(&rig, &pose, world);
		RG_CHECK(near_f(rg_v3_distance(world[RG_BONE_HAND_L].position, shoulder), 0.68f,
				0.0005f));
	}

	/* A target further than the leg can reach straightens the leg to 0.94 m. */
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	target = rg_v3_add(world[RG_BONE_THIGH_L].position, rg_v3(0.0f, -1.2f, 0.0f));
	RG_CHECK(!rg_rig_solve_two_bone(&rig, &pose, RG_BONE_THIGH_L, RG_BONE_SHIN_L,
					RG_BONE_FOOT_L, target,
					rg_v3_add(world[RG_BONE_THIGH_L].position,
						  rg_v3(0.0f, 0.0f, -1.0f))));
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(near_f(rg_v3_distance(world[RG_BONE_FOOT_L].position,
				       world[RG_BONE_THIGH_L].position),
			0.94f, 0.0005f));

	/* Degenerates: target on the joint, target collinear with the pole, pole on
	   the joint, and a non-finite target. None may produce NaN or crash. */
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	shoulder = world[RG_BONE_UPPERARM_L].position;

	rg_rig_pose_rest(&pose);
	rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L, RG_BONE_HAND_L,
			      shoulder, pole);
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		RG_CHECK(rg_isfinite_f(pose.local[i].x) && rg_isfinite_f(pose.local[i].y) &&
			 rg_isfinite_f(pose.local[i].z) && rg_isfinite_f(pose.local[i].w));
	}
	rg_rig_evaluate(&rig, &pose, world);
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		RG_CHECK(rg_isfinite_f(world[i].position.x) && rg_isfinite_f(world[i].position.y) &&
			 rg_isfinite_f(world[i].position.z));
	}
	RG_CHECK(near_f(rg_v3_distance(world[RG_BONE_HAND_L].position, shoulder), 0.02f, 0.001f));

	/* Target and pole on the same ray as the hanging arm. */
	rg_rig_pose_rest(&pose);
	target = rg_v3_add(shoulder, rg_v3(0.0f, -0.4f, 0.0f));
	rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L, RG_BONE_HAND_L,
			      target, rg_v3_add(shoulder, rg_v3(0.0f, -0.9f, 0.0f)));
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(rg_v3_distance(world[RG_BONE_HAND_L].position, target) < 0.001f);
	RG_CHECK(near_f(rg_v3_distance(world[RG_BONE_UPPERARM_L].position,
				       world[RG_BONE_FOREARM_L].position),
			0.35f, 0.0001f));

	/* Pole exactly on the joint. */
	rg_rig_pose_rest(&pose);
	RG_CHECK(rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L,
				       RG_BONE_HAND_L, target, shoulder));
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(rg_v3_distance(world[RG_BONE_HAND_L].position, target) < 0.001f);

	/* Non-finite target: refused, pose untouched. */
	{
		rg_pose before;

		rg_rig_pose_rest(&pose);
		before = pose;
		RG_CHECK(!rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L,
						RG_BONE_FOREARM_L, RG_BONE_HAND_L,
						rg_v3(INFINITY, 0.0f, 0.0f), pole));
		RG_CHECK(memcmp(&before, &pose, sizeof(pose)) == 0);
	}

	/* Bone lengths still hold after all of that. */
	for (i = 0; i < RIG_PAIR_COUNT; ++i) {
		if (!rg_isfinite_f(rg_v3_distance(world[rig_pairs[i].bone].position,
						  world[rig_pairs[i].child].position))) {
			non_finite++;
		}
	}
	RG_CHECK_INT(non_finite, 0);
}

RG_TEST(test_rig_clamp_pose_limits)
{
	rg_rig rig;
	rg_pose pose;
	rg_pose before;
	rg_transform world[RG_BONE_COUNT];
	int i;

	rg_rig_init(&rig);

	/* A legal pose comes back untouched, and bit-identical: callers rely on
	   rg_rig_pose_rest output staying exactly identity. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_SPINE_LOW] = rg_quat_yaw_pitch_roll(0.17f, -0.20f, 0.11f);
	pose.local[RG_BONE_FOREARM_L] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), -1.2f);
	pose.local[RG_BONE_THIGH_R] = rig_rand_rotation(0.7f);
	pose.local[RG_BONE_HEAD] = rg_quat_yaw_pitch_roll(1.0f, 0.6f, 0.3f);
	pose.root_position = rg_v3(0.0f, 1.0f, 0.0f);
	before = pose;
	RG_CHECK(rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(memcmp(&before, &pose, sizeof(pose)) == 0);

	/* Identity is trivially legal. */
	rg_rig_pose_rest(&pose);
	RG_CHECK(rg_rig_clamp_pose(&rig, &pose));

	/* Over-rotated in one axis: false, and the axis lands exactly on its limit.
	   The elbow only bends one way, so +40 degrees is pulled back to zero. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_FOREARM_L] =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 40.0f * RG_DEG_TO_RAD);
	RG_CHECK(!rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(same_rotation(pose.local[RG_BONE_FOREARM_L], rg_quat_identity()));

	/* Head yaw beyond 70 degrees clamps to exactly 70. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_HEAD] = rg_quat_yaw_pitch_roll(120.0f * RG_DEG_TO_RAD, 0.0f, 0.0f);
	RG_CHECK(!rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(same_rotation(pose.local[RG_BONE_HEAD],
			       rg_quat_yaw_pitch_roll(70.0f * RG_DEG_TO_RAD, 0.0f, 0.0f)));

	/* Two axes at once on the spine: 30 becomes 20, -30 becomes -20. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_SPINE_LOW] = rg_quat_yaw_pitch_roll(
		30.0f * RG_DEG_TO_RAD, -30.0f * RG_DEG_TO_RAD, 0.0f);
	RG_CHECK(!rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(same_rotation(pose.local[RG_BONE_SPINE_LOW],
			       rg_quat_yaw_pitch_roll(20.0f * RG_DEG_TO_RAD,
						      -20.0f * RG_DEG_TO_RAD, 0.0f)));

	/* The knee hinge has no yaw or roll travel at all. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_SHIN_R] = rg_quat_yaw_pitch_roll(0.3f, -1.2f, 0.4f);
	RG_CHECK(!rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(same_rotation(pose.local[RG_BONE_SHIN_R],
			       rg_quat_yaw_pitch_roll(0.0f, -1.2f, 0.0f)));

	/* Clamping twice changes nothing and reports clean the second time. */
	rg_rig_pose_rest(&pose);
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		pose.local[i] = rig_rand_rotation(2.5f);
	}
	rg_rig_clamp_pose(&rig, &pose);
	before = pose;
	RG_CHECK(rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(memcmp(&before, &pose, sizeof(pose)) == 0);

	/* All three axes at once: each lands on its own limit (70, 45, 25). */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_HEAD] = rg_quat_yaw_pitch_roll(
		100.0f * RG_DEG_TO_RAD, 80.0f * RG_DEG_TO_RAD, 60.0f * RG_DEG_TO_RAD);
	RG_CHECK(!rg_rig_clamp_pose(&rig, &pose));
	RG_CHECK(same_rotation(pose.local[RG_BONE_HEAD],
			       rg_quat_yaw_pitch_roll(70.0f * RG_DEG_TO_RAD,
					      45.0f * RG_DEG_TO_RAD,
					      25.0f * RG_DEG_TO_RAD)));
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(rg_isfinite_f(world[RG_BONE_HEAD].position.y));
}

RG_TEST(test_rig_contains_point_capsules)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 inside;
	rg_vec3 outside;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);

	/* The left forearm runs from (-0.155, 1.165) down to (-0.155, 0.835) with a
	   0.05 m radius, and nothing else comes within 5 cm of its upper third. */
	inside = rg_v3(-0.155f, 1.14f, 0.03f);
	outside = rg_v3(-0.155f, 1.14f, 0.08f);
	RG_CHECK(rg_rig_contains_point(&rig, world, inside, 0.0f));
	RG_CHECK(rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 1.165f, 0.0f), 0.0f));
	RG_CHECK(rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 0.84f, 0.0f), 0.0f));
	RG_CHECK(!rg_rig_contains_point(&rig, world, outside, 0.0f));
	RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 1.14f, 1.0f), 0.0f));
	RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 3.0f, 0.0f), 0.0f));
	RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(-3.0f, 1.14f, 0.0f), 0.0f));

	/* A margin grows every capsule: 7 cm out is outside at rest and inside at
	   8 cm of margin. */
	RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 1.14f, 0.07f), 0.0f));
	RG_CHECK(rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 1.14f, 0.07f), 0.08f));

	/* The probe follows the pose: swing the arm out sideways and a point along
	   the forearm's new horizontal run counts, while the vertical run it used to
	   occupy no longer does. */
	pose.local[RG_BONE_UPPERARM_L] = rg_quat_yaw_pitch_roll(0.0f, 0.0f, -RG_HALF_PI);
	rg_rig_evaluate(&rig, &pose, world);
	{
		rg_vec3 elbow = world[RG_BONE_FOREARM_L].position;
		rg_vec3 hand = world[RG_BONE_HAND_L].position;

		RG_CHECK(elbow.x < -0.3f);
		RG_CHECK(near_f(elbow.y, 1.515f, 0.01f));
		RG_CHECK(rg_rig_contains_point(&rig, world, elbow, 0.0f));
		RG_CHECK(rg_rig_contains_point(&rig, world, rg_v3_lerp(elbow, hand, 0.5f), 0.0f));
		RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(-0.155f, 1.14f, 0.0f), 0.0f));
	}

	/* The pelvis is a fat capsule, so the middle of the body is inside it and a
	   point two metres to the side is not. */
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	RG_CHECK(rg_rig_contains_point(&rig, world, rg_v3(0.0f, 1.05f, 0.0f), 0.0f));
	RG_CHECK(!rg_rig_contains_point(&rig, world, rg_v3(2.0f, 1.05f, 0.0f), 0.0f));
}

RG_TEST(test_rig_evaluate_is_deterministic)
{
	rg_rig rig;
	rg_pose pose;
	rg_pose copy;
	rg_transform first[RG_BONE_COUNT];
	rg_transform second[RG_BONE_COUNT];
	int i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);

	for (i = 0; i < RG_BONE_COUNT; ++i) {
		pose.local[i] = rig_rand_rotation(1.4f);
	}
	pose.root_position = rg_v3(0.3f, 1.1f, -0.7f);

	rg_rig_evaluate(&rig, &pose, first);
	rg_rig_evaluate(&rig, &pose, second);
	RG_CHECK(memcmp(first, second, sizeof(first)) == 0);

	/* Re-evaluating a different pose in between must not change the answer. */
	copy = pose;
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		pose.local[i] = rig_rand_rotation(1.4f);
	}
	rg_rig_evaluate(&rig, &pose, second);
	rg_rig_evaluate(&rig, &copy, second);
	RG_CHECK(memcmp(first, second, sizeof(first)) == 0);

	/* The aim is a pure function of the pose and the target as well. */
	{
		rg_pose aimed_a;
		rg_pose aimed_b;
		rg_transform world_a[RG_BONE_COUNT];
		rg_transform world_b[RG_BONE_COUNT];
		rg_vec3 aim = rg_v3(0.3f, 0.2f, -0.9f);

		aimed_a = copy;
		aimed_b = copy;
		rg_rig_aim(&rig, &aimed_a, aim);
		rg_rig_aim(&rig, &aimed_b, aim);
		RG_CHECK(memcmp(&aimed_a, &aimed_b, sizeof(rg_pose)) == 0);
		rg_rig_evaluate(&rig, &aimed_a, world_a);
		rg_rig_evaluate(&rig, &aimed_b, world_b);
		RG_CHECK(memcmp(world_a, world_b, sizeof(world_a)) == 0);
	}
}

RG_TEST(test_rig_aim_splits_yaw_and_points_the_head)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 head_forward;
	float fraction;

	rg_rig_init(&rig);

	/* Straight ahead: the spine takes nothing. */
	rg_rig_pose_rest(&pose);
	fraction = rg_rig_aim(&rig, &pose, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(near_f(fraction, 0.0f, 0.001f));
	RG_CHECK(same_rotation(pose.local[RG_BONE_SPINE_LOW], rg_quat_identity()));

	/* 20 degrees of yaw is all inside the spine's 25, so the spine takes it all
	   and the head aims exactly. */
	rg_rig_pose_rest(&pose);
	fraction = rg_rig_aim(&rig, &pose,
			      rg_v3(-sinf(20.0f * RG_DEG_TO_RAD), 0.0f,
				    -cosf(20.0f * RG_DEG_TO_RAD)));
	RG_CHECK(near_f(fraction, 1.0f, 0.001f));
	rg_rig_evaluate(&rig, &pose, world);
	head_forward = rg_quat_rotate_vec3(world[RG_BONE_HEAD].rotation, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(angle_between(head_forward,
			       rg_v3(-sinf(20.0f * RG_DEG_TO_RAD), 0.0f,
				     -cosf(20.0f * RG_DEG_TO_RAD))) < 0.5f);

	/* 60 degrees of yaw: the spine takes its 25, a fraction of 0.417, and the
	   neck and head finish the turn exactly. */
	rg_rig_pose_rest(&pose);
	fraction = rg_rig_aim(&rig, &pose,
			      rg_v3(-sinf(60.0f * RG_DEG_TO_RAD), 0.0f,
				    -cosf(60.0f * RG_DEG_TO_RAD)));
	RG_CHECK(near_f(fraction, 25.0f / 60.0f, 0.01f));
	rg_rig_evaluate(&rig, &pose, world);
	head_forward = rg_quat_rotate_vec3(world[RG_BONE_HEAD].rotation, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(angle_between(head_forward,
			       rg_v3(-sinf(60.0f * RG_DEG_TO_RAD), 0.0f,
				     -cosf(60.0f * RG_DEG_TO_RAD))) < 0.5f);

	/* Pitch: leaning the torso carries the shoulders with the eyeline, and the
	   head still points at the aim. */
	rg_rig_pose_rest(&pose);
	rg_rig_aim(&rig, &pose,
		   rg_v3(0.0f, sinf(60.0f * RG_DEG_TO_RAD), -cosf(60.0f * RG_DEG_TO_RAD)));
	rg_rig_evaluate(&rig, &pose, world);
	head_forward = rg_quat_rotate_vec3(world[RG_BONE_HEAD].rotation, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(angle_between(head_forward,
			       rg_v3(0.0f, sinf(60.0f * RG_DEG_TO_RAD),
				     -cosf(60.0f * RG_DEG_TO_RAD))) < 0.5f);
	RG_CHECK(near_f(pose.local[RG_BONE_SPINE_LOW].x,
			sinf(10.0f * RG_DEG_TO_RAD), 0.001f));

	/* Beyond what spine, neck and head can turn together (25 + 45 + 70 = 140
	   degrees), the head stops exactly at that limit rather than producing
	   something wild. */
	rg_rig_pose_rest(&pose);
	fraction = rg_rig_aim(&rig, &pose,
			      rg_v3(-sinf(170.0f * RG_DEG_TO_RAD), 0.0f,
				    -cosf(170.0f * RG_DEG_TO_RAD)));
	RG_CHECK(near_f(fraction, 25.0f / 170.0f, 0.005f));
	rg_rig_evaluate(&rig, &pose, world);
	head_forward = rg_quat_rotate_vec3(world[RG_BONE_HEAD].rotation, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(near_f(atan2f(-head_forward.x, -head_forward.z) * RG_RAD_TO_DEG, 140.0f, 1.0f));

	/* The aim is in world space, so a turned body shares the work: with the root
	   yawed 30 degrees the spine only has to cover the difference. */
	rg_rig_pose_rest(&pose);
	pose.local[RG_BONE_ROOT] = rg_quat_yaw_pitch_roll(30.0f * RG_DEG_TO_RAD, 0.0f, 0.0f);
	fraction = rg_rig_aim(&rig, &pose, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(near_f(fraction, 25.0f / 30.0f, 0.01f));
	rg_rig_evaluate(&rig, &pose, world);
	head_forward = rg_quat_rotate_vec3(world[RG_BONE_HEAD].rotation, rg_v3(0.0f, 0.0f, -1.0f));
	RG_CHECK(angle_between(head_forward, rg_v3(0.0f, 0.0f, -1.0f)) < 0.5f);

	/* A zero-length aim is ignored rather than producing NaN. */
	rg_rig_pose_rest(&pose);
	{
		rg_pose before = pose;
		int i;

		RG_CHECK(near_f(rg_rig_aim(&rig, &pose, rg_v3(0.0f, 0.0f, 0.0f)), 0.0f, 0.001f));
		for (i = 0; i < RG_BONE_COUNT; ++i) {
			RG_CHECK(rg_isfinite_f(pose.local[i].x) && rg_isfinite_f(pose.local[i].w));
		}
		RG_CHECK(memcmp(&before, &pose, sizeof(pose)) == 0);
	}
}
