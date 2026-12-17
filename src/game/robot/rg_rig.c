#include "rg_rig.h"

#include <math.h>

/* Skeleton table for the humanoid robot, forward kinematics, joint limits,
 * sockets, two-bone IK and the capsule-chain containment probe.
 *
 * Frame arithmetic. A bone's frame is its parent's frame translated by
 * rest_offset and rotated by the bone's local pose rotation:
 *
 *     world_i.position = world_parent.position + parent.rotation * rest_offset
 *     world_i.rotation = parent.rotation * local_i
 *
 * so with every local rotation at identity the table reproduces the anatomical
 * rest pose, and a local rotation only ever rotates the bone's children about
 * the joint's own origin. That is what keeps bone lengths invariant.
 *
 * The root's parent frame is the world at the origin, and the pose's
 * root_position is the world translation applied to it, so the pelvis sits at
 * root_position + (0, 1.02, 0): the table's rest stance is a robot standing on
 * the ground (feet at y = 0.02, head socket at y = 1.645) and the animator
 * moves it by writing the capsule-derived offset.
 *
 * All angles in the table are authored in degrees and stored in radians.
 */

#define RG_RIG_EPS 1e-6f
/* Below this the bend-plane basis is treated as degenerate. */
#define RG_RIG_BEND_EPS_SQ 1e-10f

static rg_vec3 rg_deg3(float x, float y, float z)
{
	return rg_v3(x * RG_DEG_TO_RAD, y * RG_DEG_TO_RAD, z * RG_DEG_TO_RAD);
}

static rg_bone rg_bone_make(uint8_t parent, rg_vec3 rest_offset, float length, rg_vec3 limit_min,
			    rg_vec3 limit_max, float radius)
{
	rg_bone bone;

	bone.parent = parent;
	bone.rest_offset = rest_offset;
	bone.length = length;
	bone.limit_min = limit_min;
	bone.limit_max = limit_max;
	bone.radius = radius;
	bone.hinge = 0u;
	return bone;
}

static void rg_socket_set(rg_rig *rig, rg_socket_id socket, rg_bone_id bone, rg_vec3 offset)
{
	rig->socket_bone[socket] = (uint8_t)bone;
	rig->socket_offset[socket] = offset;
}

/* Angles of a rotation under the rg_quat_yaw_pitch_roll convention,
   q = Ry(yaw) * Rx(pitch) * Rz(roll). At the pitch poles yaw and roll share an
   axis, so the whole turn is reported as yaw and roll reads zero. */
static void rg_quat_euler(rg_quat q, float *out_yaw, float *out_pitch, float *out_roll)
{
	rg_mat4 m = rg_quat_to_mat4(q);
	float sp = rg_clamp_f(-m.m[1][2], -1.0f, 1.0f);

	*out_pitch = asinf(sp);
	if (fabsf(sp) > 0.99999f) {
		*out_roll = 0.0f;
		*out_yaw = sp > 0.0f ? atan2f(m.m[0][1], m.m[0][0])
				     : atan2f(-m.m[0][1], m.m[0][0]);
		return;
	}
	*out_yaw = atan2f(m.m[0][2], m.m[2][2]);
	*out_roll = atan2f(m.m[1][0], m.m[1][1]);
}

static float rg_wrap_pi(float angle)
{
	float a = fmodf(angle + RG_PI, RG_TAU);

	if (a < 0.0f) {
		a += RG_TAU;
	}
	return a - RG_PI;
}

/* The rest vector from a bone's joint towards the far end of its capsule: the
   joint of the child that `length` names, or, for a leaf, the bone's visual
   extent along the direction it points (the head's hull rises from its joint,
   everything else hangs or projects forward along -Y). */
static rg_vec3 rg_bone_extent(const rg_rig *rig, rg_bone_id bone)
{
	const rg_bone *b = &rig->bones[bone];
	int i;

	for (i = 0; i < RG_BONE_COUNT; ++i) {
		if (rig->bones[i].parent == (uint8_t)bone &&
		    fabsf(rg_v3_length(rig->bones[i].rest_offset) - b->length) < 1e-4f) {
			return rig->bones[i].rest_offset;
		}
	}
	return rg_v3(0.0f, bone == RG_BONE_HEAD ? b->length : -b->length, 0.0f);
}

void rg_rig_init(rg_rig *rig)
{
	rg_vec3 unbound_min = rg_deg3(-180.0f, -180.0f, -180.0f);
	rg_vec3 unbound_max = rg_deg3(180.0f, 180.0f, 180.0f);

	if (!rig) {
		return;
	}

	/* Pelvis. Its own length spans the gap to the base of the spine, which is
	   the joint the pelvis capsule is drawn towards. */
	rig->bones[RG_BONE_ROOT] = rg_bone_make(
		(uint8_t)RG_BONE_NONE, rg_v3(0.0f, 1.02f, 0.0f), 0.09f, unbound_min, unbound_max,
		0.14f);

	/* Spine: 20/25/30 degrees per axis, tightening towards the pelvis. */
	rig->bones[RG_BONE_SPINE_LOW] =
		rg_bone_make((uint8_t)RG_BONE_ROOT, rg_v3(0.0f, 0.09f, 0.0f), 0.15f,
			     rg_deg3(-20.0f, -20.0f, -20.0f), rg_deg3(20.0f, 20.0f, 20.0f), 0.11f);
	rig->bones[RG_BONE_SPINE_MID] =
		rg_bone_make((uint8_t)RG_BONE_SPINE_LOW, rg_v3(0.0f, 0.15f, 0.0f), 0.17f,
			     rg_deg3(-25.0f, -25.0f, -25.0f), rg_deg3(25.0f, 25.0f, 25.0f), 0.11f);
	rig->bones[RG_BONE_SPINE_HIGH] =
		rg_bone_make((uint8_t)RG_BONE_SPINE_MID, rg_v3(0.0f, 0.17f, 0.0f), 0.07f,
			     rg_deg3(-30.0f, -30.0f, -30.0f), rg_deg3(30.0f, 30.0f, 30.0f), 0.11f);

	/* Neck and head: the head covers what the spine's 25 degrees of twist does
	   not, so the two together must clear 70 degrees of yaw. */
	rig->bones[RG_BONE_NECK] =
		rg_bone_make((uint8_t)RG_BONE_SPINE_HIGH, rg_v3(0.0f, 0.07f, 0.0f), 0.07f,
			     rg_deg3(-35.0f, -45.0f, -20.0f), rg_deg3(35.0f, 45.0f, 20.0f), 0.07f);
	rig->bones[RG_BONE_HEAD] =
		rg_bone_make((uint8_t)RG_BONE_NECK, rg_v3(0.0f, 0.07f, 0.0f), 0.36f,
			     rg_deg3(-45.0f, -70.0f, -25.0f), rg_deg3(45.0f, 70.0f, 25.0f), 0.10f);

	/* Left arm: shoulder wide in every axis, elbow one-way, wrist a small gimbal.
	   The upper arm's x limit is the swing (negative swings the arm back and
	   up), y its twist and z its lift away from the body. */
	rig->bones[RG_BONE_CLAVICLE_L] =
		rg_bone_make((uint8_t)RG_BONE_SPINE_HIGH, rg_v3(-0.155f, 0.13f, 0.0f), 0.045f,
			     rg_deg3(-10.0f, -10.0f, -10.0f), rg_deg3(10.0f, 10.0f, 10.0f), 0.06f);
	rig->bones[RG_BONE_UPPERARM_L] =
		rg_bone_make((uint8_t)RG_BONE_CLAVICLE_L, rg_v3(0.0f, -0.045f, 0.0f), 0.35f,
			     rg_deg3(-120.0f, -100.0f, -80.0f), rg_deg3(45.0f, 100.0f, 80.0f), 0.055f);
	rig->bones[RG_BONE_FOREARM_L] = rg_bone_make(
		(uint8_t)RG_BONE_UPPERARM_L, rg_v3(0.0f, -0.35f, 0.0f), 0.33f,
		rg_deg3(-150.0f, -90.0f, -5.0f), rg_deg3(0.0f, 90.0f, 5.0f), 0.05f);
	rig->bones[RG_BONE_HAND_L] =
		rg_bone_make((uint8_t)RG_BONE_FOREARM_L, rg_v3(0.0f, -0.33f, 0.0f), 0.145f,
			     rg_deg3(-45.0f, -20.0f, -20.0f), rg_deg3(45.0f, 20.0f, 20.0f), 0.045f);

	rig->bones[RG_BONE_CLAVICLE_R] =
		rg_bone_make((uint8_t)RG_BONE_SPINE_HIGH, rg_v3(0.155f, 0.13f, 0.0f), 0.045f,
			     rg_deg3(-10.0f, -10.0f, -10.0f), rg_deg3(10.0f, 10.0f, 10.0f), 0.06f);
	rig->bones[RG_BONE_UPPERARM_R] =
		rg_bone_make((uint8_t)RG_BONE_CLAVICLE_R, rg_v3(0.0f, -0.045f, 0.0f), 0.35f,
			     rg_deg3(-120.0f, -100.0f, -80.0f), rg_deg3(45.0f, 100.0f, 80.0f), 0.055f);
	rig->bones[RG_BONE_FOREARM_R] = rg_bone_make(
		(uint8_t)RG_BONE_UPPERARM_R, rg_v3(0.0f, -0.35f, 0.0f), 0.33f,
		rg_deg3(-150.0f, -90.0f, -5.0f), rg_deg3(0.0f, 90.0f, 5.0f), 0.05f);
	rig->bones[RG_BONE_HAND_R] =
		rg_bone_make((uint8_t)RG_BONE_FOREARM_R, rg_v3(0.0f, -0.33f, 0.0f), 0.145f,
			     rg_deg3(-45.0f, -20.0f, -20.0f), rg_deg3(45.0f, 20.0f, 20.0f), 0.045f);

	/* Back cannon: pod on the shoulder blades, a yoke, then the 0.95 m barrel
	   whose muzzle is the far end of the pitch bone along its own -Y. */
	rig->bones[RG_BONE_BACKPOD] = rg_bone_make(
		(uint8_t)RG_BONE_SPINE_HIGH, rg_v3(0.0f, 0.10f, 0.16f), 0.05f,
		rg_deg3(-10.0f, -15.0f, 0.0f), rg_deg3(10.0f, 15.0f, 0.0f), 0.09f);
	rig->bones[RG_BONE_CANNON_YAW] = rg_bone_make(
		(uint8_t)RG_BONE_BACKPOD, rg_v3(0.0f, 0.05f, 0.0f), 0.09f,
		rg_deg3(-5.0f, -130.0f, 0.0f), rg_deg3(5.0f, 130.0f, 0.0f), 0.07f);
	rig->bones[RG_BONE_CANNON_PITCH] = rg_bone_make(
		(uint8_t)RG_BONE_CANNON_YAW, rg_v3(0.0f, 0.09f, 0.0f), 0.95f,
		rg_deg3(-150.0f, -10.0f, 0.0f), rg_deg3(150.0f, 10.0f, 0.0f), 0.055f);
	/* The cannon elevates from stowed over the shoulder (about -120 degrees) to
	   depressed at the feet, so it is a hinge rather than an Euler box. */
	rig->bones[RG_BONE_CANNON_PITCH].hinge = 1u;

	/* Left leg. The thigh is offset from the pelvis rather than from the spine,
	   and the knee is a hinge: pitch only. */
	rig->bones[RG_BONE_THIGH_L] =
		rg_bone_make((uint8_t)RG_BONE_ROOT, rg_v3(-0.115f, -0.06f, 0.0f), 0.47f,
			     rg_deg3(-110.0f, -45.0f, -40.0f), rg_deg3(45.0f, 45.0f, 40.0f), 0.08f);
	rig->bones[RG_BONE_SHIN_L] = rg_bone_make(
		(uint8_t)RG_BONE_THIGH_L, rg_v3(0.0f, -0.47f, 0.0f), 0.47f,
		rg_deg3(-150.0f, 0.0f, 0.0f), rg_deg3(0.0f, 0.0f, 0.0f), 0.07f);
	rig->bones[RG_BONE_FOOT_L] =
		rg_bone_make((uint8_t)RG_BONE_SHIN_L, rg_v3(0.0f, -0.47f, 0.0f), 0.10f,
			     rg_deg3(-35.0f, -35.0f, -35.0f), rg_deg3(35.0f, 35.0f, 35.0f), 0.05f);

	rig->bones[RG_BONE_THIGH_R] =
		rg_bone_make((uint8_t)RG_BONE_ROOT, rg_v3(0.115f, -0.06f, 0.0f), 0.47f,
			     rg_deg3(-110.0f, -45.0f, -40.0f), rg_deg3(45.0f, 45.0f, 40.0f), 0.08f);
	rig->bones[RG_BONE_SHIN_R] = rg_bone_make(
		(uint8_t)RG_BONE_THIGH_R, rg_v3(0.0f, -0.47f, 0.0f), 0.47f,
		rg_deg3(-150.0f, 0.0f, 0.0f), rg_deg3(0.0f, 0.0f, 0.0f), 0.07f);
	rig->bones[RG_BONE_FOOT_R] =
		rg_bone_make((uint8_t)RG_BONE_SHIN_R, rg_v3(0.0f, -0.47f, 0.0f), 0.10f,
			     rg_deg3(-35.0f, -35.0f, -35.0f), rg_deg3(35.0f, 35.0f, 35.0f), 0.05f);

	rg_socket_set(rig, RG_SOCKET_HEAD_CAMERA, RG_BONE_HEAD, rg_v3(0.0f, 0.075f, -0.09f));
	rg_socket_set(rig, RG_SOCKET_CHEST, RG_BONE_SPINE_HIGH, rg_v3(0.0f, 0.0f, -0.12f));
	rg_socket_set(rig, RG_SOCKET_HAND_L, RG_BONE_HAND_L, rg_v3(0.0f, 0.0f, 0.0f));
	rg_socket_set(rig, RG_SOCKET_HAND_R, RG_BONE_HAND_R, rg_v3(0.0f, 0.0f, 0.0f));
	rg_socket_set(rig, RG_SOCKET_MUZZLE_ARC_L, RG_BONE_HAND_L, rg_v3(0.0f, -0.05f, -0.30f));
	rg_socket_set(rig, RG_SOCKET_MUZZLE_PULSE_R, RG_BONE_HAND_R,
		      rg_v3(0.0f, -0.02f, -0.62f));
	rg_socket_set(rig, RG_SOCKET_MUZZLE_CANNON, RG_BONE_CANNON_PITCH,
		      rg_v3(0.0f, -0.95f, 0.0f));
	rg_socket_set(rig, RG_SOCKET_CANNON_YOKE, RG_BONE_CANNON_YAW, rg_v3(0.0f, 0.0f, 0.0f));
	rg_socket_set(rig, RG_SOCKET_FOOT_L, RG_BONE_FOOT_L, rg_v3(0.0f, -0.05f, 0.0f));
	rg_socket_set(rig, RG_SOCKET_FOOT_R, RG_BONE_FOOT_R, rg_v3(0.0f, -0.05f, 0.0f));

	rig->height = rg_rig_rest_position(rig, RG_BONE_HEAD).y +
		      rig->socket_offset[RG_SOCKET_HEAD_CAMERA].y;
}

void rg_rig_pose_rest(rg_pose *pose)
{
	int i;

	if (!pose) {
		return;
	}
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		pose->local[i] = rg_quat_identity();
	}
	pose->root_position = rg_v3(0.0f, 0.0f, 0.0f);
}

void rg_rig_evaluate(const rg_rig *rig, const rg_pose *pose, rg_transform out_world[RG_BONE_COUNT])
{
	int i;

	if (!rig || !pose || !out_world) {
		return;
	}
	/* The enum lists every parent before its children, so one forward walk is a
	   complete pass. */
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		const rg_bone *bone = &rig->bones[i];
		rg_vec3 parent_position;
		rg_quat parent_rotation;

		if (bone->parent == RG_BONE_NONE) {
			parent_position = pose->root_position;
			parent_rotation = rg_quat_identity();
		} else {
			parent_position = out_world[bone->parent].position;
			parent_rotation = out_world[bone->parent].rotation;
		}

		out_world[i].position = rg_v3_add(
			parent_position, rg_quat_rotate_vec3(parent_rotation, bone->rest_offset));
		out_world[i].rotation =
			rg_quat_normalize(rg_quat_mul(parent_rotation, pose->local[i]));
		out_world[i].scale = rg_v3(1.0f, 1.0f, 1.0f);
	}
}

bool rg_rig_clamp_pose(const rg_rig *rig, rg_pose *pose)
{
	bool clean = true;
	int i;

	if (!rig || !pose) {
		return false;
	}
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		const rg_bone *bone = &rig->bones[i];
		float yaw;
		float pitch;
		float roll;
		float clamped_yaw;
		float clamped_pitch;
		float clamped_roll;

		if (bone->hinge) {
			/* Revolute: keep only the X component, clamp its angle to the hinge's
			   travel, and drop any yaw or roll the caller left behind. */
			rg_quat q = pose->local[i];
			float angle;

			if (q.w < 0.0f) {
				q.x = -q.x;
				q.y = -q.y;
				q.z = -q.z;
				q.w = -q.w;
			}
			angle = 2.0f * atan2f(q.x, q.w);
			if (q.y != 0.0f || q.z != 0.0f ||
			    angle < bone->limit_min.x - RG_RIG_EPS ||
			    angle > bone->limit_max.x + RG_RIG_EPS) {
				float clamped = rg_clamp_f(angle, bone->limit_min.x,
							   bone->limit_max.x);

				pose->local[i] =
					rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), clamped);
				clean = false;
			}
			continue;
		}

		rg_quat_euler(pose->local[i], &yaw, &pitch, &roll);
		clamped_yaw = rg_clamp_f(yaw, bone->limit_min.y, bone->limit_max.y);
		clamped_pitch = rg_clamp_f(pitch, bone->limit_min.x, bone->limit_max.x);
		clamped_roll = rg_clamp_f(roll, bone->limit_min.z, bone->limit_max.z);

		if (fabsf(clamped_yaw - yaw) <= RG_RIG_EPS &&
		    fabsf(clamped_pitch - pitch) <= RG_RIG_EPS &&
		    fabsf(clamped_roll - roll) <= RG_RIG_EPS) {
			continue;
		}
		pose->local[i] = rg_quat_yaw_pitch_roll(clamped_yaw, clamped_pitch, clamped_roll);
		clean = false;
	}
	return clean;
}

rg_transform rg_rig_socket(const rg_rig *rig, const rg_transform world[RG_BONE_COUNT],
			   rg_socket_id socket)
{
	rg_transform out = rg_transform_identity();
	uint8_t bone;

	if (!rig || !world || (int)socket < 0 || (int)socket >= RG_SOCKET_COUNT) {
		return out;
	}
	bone = rig->socket_bone[socket];
	out.position = rg_v3_add(world[bone].position,
				 rg_quat_rotate_vec3(world[bone].rotation, rig->socket_offset[socket]));
	out.rotation = world[bone].rotation;
	out.scale = world[bone].scale;
	return out;
}

rg_vec3 rg_rig_rest_position(const rg_rig *rig, rg_bone_id bone)
{
	rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
	int i = (int)bone;

	if (!rig || i < 0 || i >= RG_BONE_COUNT) {
		return position;
	}
	for (;;) {
		position = rg_v3_add(position, rig->bones[i].rest_offset);
		if (rig->bones[i].parent == RG_BONE_NONE) {
			break;
		}
		i = (int)rig->bones[i].parent;
	}
	return position;
}

bool rg_rig_solve_two_bone(const rg_rig *rig, rg_pose *pose, rg_bone_id upper, rg_bone_id lower,
			   rg_bone_id end, rg_vec3 target_world, rg_vec3 pole_world)
{
	rg_transform world[RG_BONE_COUNT];
	rg_vec3 rest_a;
	rg_vec3 rest_b;
	rg_vec3 joint;
	rg_vec3 axis;
	rg_vec3 bend;
	rg_vec3 mid;
	rg_vec3 end_point;
	rg_quat parent_rotation;
	rg_quat local_a;
	rg_quat world_a;
	float len_a;
	float len_b;
	float reach;
	float min_reach;
	float requested;
	float distance;
	float cos_alpha;
	float sin_alpha;

	if (!rig || !pose) {
		return false;
	}
	if ((int)upper < 0 || (int)upper >= RG_BONE_COUNT || (int)lower < 0 ||
	    (int)lower >= RG_BONE_COUNT || (int)end < 0 || (int)end >= RG_BONE_COUNT) {
		return false;
	}
	if (!rg_isfinite_f(target_world.x) || !rg_isfinite_f(target_world.y) ||
	    !rg_isfinite_f(target_world.z)) {
		return false;
	}
	if (!rg_isfinite_f(pole_world.x) || !rg_isfinite_f(pole_world.y) ||
	    !rg_isfinite_f(pole_world.z)) {
		pole_world = target_world;
	}

	rest_a = rig->bones[lower].rest_offset;
	rest_b = rig->bones[end].rest_offset;
	len_a = rg_v3_length(rest_a);
	len_b = rg_v3_length(rest_b);
	if (!(len_a > RG_RIG_EPS) || !(len_b > RG_RIG_EPS)) {
		return false;
	}

	rg_rig_evaluate(rig, pose, world);
	joint = world[upper].position;
	reach = len_a + len_b;
	min_reach = fabsf(len_a - len_b);
	{
		rg_vec3 to_target = rg_v3_sub(target_world, joint);
		requested = rg_v3_length(to_target);

		if (requested > RG_RIG_EPS) {
			axis = rg_v3_scale(to_target, 1.0f / requested);
		} else {
			/* Target on the joint: fold along the direction the limb
			   points in the current pose so the solve stays continuous. */
			axis = rg_quat_rotate_vec3(world[upper].rotation, rg_v3_normalize(rest_a));
			if (rg_v3_length_sq(axis) < 0.5f) {
				axis = rg_v3(0.0f, -1.0f, 0.0f);
			}
			axis = rg_v3_normalize(axis);
		}
	}
	distance = rg_clamp_f(requested, min_reach, reach);
	if (!(distance > RG_RIG_EPS)) {
		distance = RG_RIG_EPS;
	}

	/* Bend plane: the component of the pole's offset perpendicular to the limb
	   axis. When the pole is collinear with the axis (or sits on the joint) the
	   plane is undefined, so keep the bend the pose already has, and failing
	   that pick any fixed perpendicular: the result stays finite. */
	bend = rg_v3_sub(pole_world, joint);
	bend = rg_v3_sub(bend, rg_v3_scale(axis, rg_v3_dot(bend, axis)));
	if (rg_v3_length_sq(bend) < RG_RIG_BEND_EPS_SQ) {
		bend = rg_v3_sub(world[lower].position, joint);
		bend = rg_v3_sub(bend, rg_v3_scale(axis, rg_v3_dot(bend, axis)));
	}
	if (rg_v3_length_sq(bend) < RG_RIG_BEND_EPS_SQ) {
		bend = rg_v3_orthogonal(axis);
	}
	bend = rg_v3_normalize(bend);

	/* Law of cosines for the angle at the joint between the axis and the upper
	   bone: cos = (d^2 + a^2 - b^2) / (2 a d). */
	cos_alpha = rg_clamp_f(
		(distance * distance + len_a * len_a - len_b * len_b) / (2.0f * len_a * distance),
		-1.0f, 1.0f);
	sin_alpha = sqrtf(rg_max_f(0.0f, 1.0f - cos_alpha * cos_alpha));

	mid = rg_v3_add(joint,
			rg_v3_add(rg_v3_scale(axis, len_a * cos_alpha),
				  rg_v3_scale(bend, len_a * sin_alpha)));
	end_point = rg_v3_add(joint, rg_v3_scale(axis, distance));

	parent_rotation = rig->bones[upper].parent == RG_BONE_NONE
				  ? rg_quat_identity()
				  : world[rig->bones[upper].parent].rotation;

	local_a = rg_quat_from_to(rg_v3_normalize(rest_a),
				  rg_quat_rotate_vec3(rg_quat_conjugate(parent_rotation),
						      rg_v3_normalize(rg_v3_sub(mid, joint))));
	pose->local[upper] = local_a;
	world_a = rg_quat_mul(parent_rotation, local_a);
	pose->local[lower] = rg_quat_from_to(
		rg_v3_normalize(rest_b),
		rg_quat_rotate_vec3(rg_quat_conjugate(world_a),
				    rg_v3_normalize(rg_v3_sub(end_point, mid))));

	return requested <= reach;
}

rg_limb rg_rig_arm(const rg_rig *rig, rg_side side)
{
	rg_limb limb;

	(void)rig;
	if (side == RG_SIDE_RIGHT) {
		limb.upper = RG_BONE_UPPERARM_R;
		limb.lower = RG_BONE_FOREARM_R;
		limb.end = RG_BONE_HAND_R;
	} else {
		limb.upper = RG_BONE_UPPERARM_L;
		limb.lower = RG_BONE_FOREARM_L;
		limb.end = RG_BONE_HAND_L;
	}
	return limb;
}

rg_limb rg_rig_leg(const rg_rig *rig, rg_side side)
{
	rg_limb limb;

	(void)rig;
	if (side == RG_SIDE_RIGHT) {
		limb.upper = RG_BONE_THIGH_R;
		limb.lower = RG_BONE_SHIN_R;
		limb.end = RG_BONE_FOOT_R;
	} else {
		limb.upper = RG_BONE_THIGH_L;
		limb.lower = RG_BONE_SHIN_L;
		limb.end = RG_BONE_FOOT_L;
	}
	return limb;
}

float rg_rig_aim(const rg_rig *rig, rg_pose *pose, rg_vec3 forward_world)
{
	static const rg_bone_id spine_chain[5] = { RG_BONE_ROOT, RG_BONE_SPINE_LOW,
						   RG_BONE_SPINE_MID, RG_BONE_SPINE_HIGH,
						   RG_BONE_NECK };
	const float spine_yaw_max = 25.0f * RG_DEG_TO_RAD;
	rg_vec3 aim;
	rg_quat pre;
	rg_quat target;
	rg_quat head_needed;
	float aim_yaw;
	float aim_pitch;
	float root_yaw;
	float root_pitch;
	float root_roll;
	float body_yaw;
	float spine_yaw;
	float remaining;
	float neck_yaw;
	float pitch_low;
	float pitch_mid;
	float head_yaw;
	float head_pitch;
	float head_roll;
	int i;

	if (!rig || !pose) {
		return 0.0f;
	}

	aim = rg_v3_normalize(forward_world);
	if (rg_v3_length_sq(aim) < 0.5f || !rg_isfinite_f(aim.y)) {
		return 0.0f;
	}

	aim_yaw = atan2f(-aim.x, -aim.z);
	aim_pitch = asinf(rg_clamp_f(aim.y, -1.0f, 1.0f));

	/* The look yaw the spine has to cover is measured against the body, which
	   the root may already have turned. */
	rg_quat_euler(pose->local[RG_BONE_ROOT], &root_yaw, &root_pitch, &root_roll);
	(void)root_pitch;
	(void)root_roll;
	body_yaw = rg_wrap_pi(aim_yaw - root_yaw);
	spine_yaw = rg_clamp_f(body_yaw, -spine_yaw_max, spine_yaw_max);
	remaining = body_yaw - spine_yaw;

	/* Spine pitch leans the torso with the aim so the shoulders follow the
	   eyeline; half each, inside each bone's own limit. */
	pitch_low = rg_clamp_f(0.5f * aim_pitch, rig->bones[RG_BONE_SPINE_LOW].limit_min.x,
			       rig->bones[RG_BONE_SPINE_LOW].limit_max.x);
	pitch_mid = rg_clamp_f(0.5f * aim_pitch, rig->bones[RG_BONE_SPINE_MID].limit_min.x,
			       rig->bones[RG_BONE_SPINE_MID].limit_max.x);

	pose->local[RG_BONE_SPINE_LOW] =
		rg_quat_yaw_pitch_roll(0.3f * spine_yaw, pitch_low, 0.0f);
	pose->local[RG_BONE_SPINE_MID] =
		rg_quat_yaw_pitch_roll(0.3f * spine_yaw, pitch_mid, 0.0f);
	pose->local[RG_BONE_SPINE_HIGH] = rg_quat_yaw_pitch_roll(0.4f * spine_yaw, 0.0f, 0.0f);

	/* The neck takes a share of what the spine could not, then the head is
	   solved exactly for whatever is left. */
	neck_yaw = rg_clamp_f(0.4f * remaining, rig->bones[RG_BONE_NECK].limit_min.y,
			      rig->bones[RG_BONE_NECK].limit_max.y);
	pose->local[RG_BONE_NECK] = rg_quat_yaw_pitch_roll(neck_yaw, 0.0f, 0.0f);

	pre = rg_quat_identity();
	for (i = 0; i < 5; ++i) {
		pre = rg_quat_mul(pre, pose->local[spine_chain[i]]);
	}
	target = rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), aim);
	head_needed = rg_quat_mul(rg_quat_conjugate(pre), target);

	rg_quat_euler(head_needed, &head_yaw, &head_pitch, &head_roll);
	pose->local[RG_BONE_HEAD] = rg_quat_yaw_pitch_roll(
		rg_clamp_f(head_yaw, rig->bones[RG_BONE_HEAD].limit_min.y,
			   rig->bones[RG_BONE_HEAD].limit_max.y),
		rg_clamp_f(head_pitch, rig->bones[RG_BONE_HEAD].limit_min.x,
			   rig->bones[RG_BONE_HEAD].limit_max.x),
		rg_clamp_f(head_roll, rig->bones[RG_BONE_HEAD].limit_min.z,
			   rig->bones[RG_BONE_HEAD].limit_max.z));

	if (fabsf(body_yaw) <= RG_RIG_EPS) {
		return 0.0f;
	}
	return rg_clamp01(fabsf(spine_yaw) / fabsf(body_yaw));
}

bool rg_rig_contains_point(const rg_rig *rig, const rg_transform world[RG_BONE_COUNT],
			   rg_vec3 point, float margin)
{
	int i;

	if (!rig || !world) {
		return false;
	}
	for (i = 0; i < RG_BONE_COUNT; ++i) {
		rg_vec3 from = world[i].position;
		rg_vec3 extent = rg_bone_extent(rig, (rg_bone_id)i);
		rg_vec3 to = rg_v3_add(from, rg_quat_rotate_vec3(world[i].rotation, extent));
		float radius = rig->bones[i].radius + margin;
		rg_capsule capsule = rg_capsule_make(from, to, radius);
		float distance = 0.0f;

		rg_capsule_closest_point(capsule, point, &distance);
		if (distance <= radius) {
			return true;
		}
	}
	return false;
}
