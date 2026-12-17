#include "rg_skeleton.h"

#include <math.h>
#include <string.h>

/* A bone's own axis in its frame, the -Y convention the robot's rig also uses. */
static const rg_vec3 bone_axis = { 0.0f, -1.0f, 0.0f };

static rg_quat quat_from_axis_twist(rg_vec3 axis, float radians)
{
	return rg_quat_axis_angle(axis, radians);
}

void rg_skeleton_reset(rg_skeleton *skeleton)
{
	if (!skeleton) {
		return;
	}
	memset(skeleton, 0, sizeof(*skeleton));
}

uint8_t rg_skeleton_add_bone(rg_skeleton *skeleton, uint8_t parent, rg_vec3 rest_position,
			     rg_quat rest_rotation, float length, float radius, float limit_swing,
			     float limit_twist)
{
	rg_skeleton_bone *bone;

	if (!skeleton || skeleton->count >= RG_SKELETON_MAX_BONES) {
		return RG_SKELETON_NONE;
	}
	if (parent != RG_SKELETON_NONE && parent >= skeleton->count) {
		return RG_SKELETON_NONE;
	}

	bone = &skeleton->bones[skeleton->count];
	bone->parent = parent;
	bone->rest.position = rest_position;
	bone->rest.rotation = rg_quat_normalize(rest_rotation);
	bone->rest.scale = rg_v3(1.0f, 1.0f, 1.0f);
	bone->length = length > 0.0f ? length : 0.0f;
	bone->radius = radius > 0.0f ? radius : 0.0f;
	bone->limit_swing = limit_swing > 0.0f ? limit_swing : 0.0f;
	bone->limit_twist = limit_twist > 0.0f ? limit_twist : 0.0f;
	/* Every bone a caller adds is a deformation candidate; a caller that wants a
	   helper (a socket-only node) clears `bind` on the returned bone afterwards. */
	bone->bind = 1;

	return (uint8_t)(skeleton->count++);
}

uint8_t rg_skeleton_add_socket(rg_skeleton *skeleton, uint8_t bone, rg_vec3 local_offset)
{
	uint8_t index;

	if (!skeleton || skeleton->socket_count >= RG_SKELETON_MAX_SOCKETS) {
		return RG_SKELETON_NONE;
	}
	if (bone >= skeleton->count) {
		return RG_SKELETON_NONE;
	}

	index = (uint8_t)skeleton->socket_count;
	skeleton->socket_bone[index] = bone;
	skeleton->socket_offset[index] = local_offset;
	skeleton->socket_count++;
	return index;
}

void rg_skeleton_pose_rest(const rg_skeleton *skeleton, rg_pose *pose)
{
	uint32_t i;
	rg_quat identity = rg_quat_identity();

	if (!pose) {
		return;
	}
	memset(pose, 0, sizeof(*pose));
	if (!skeleton) {
		return;
	}
	for (i = 0; i < skeleton->count; i++) {
		pose->rotation[i] = identity;
	}
	pose->root_position = rg_v3(0.0f, 0.0f, 0.0f);
}

rg_transform rg_skeleton_local(const rg_skeleton *skeleton, const rg_pose *pose, uint32_t bone)
{
	rg_transform local;
	const rg_skeleton_bone *source;

	if (!skeleton || !pose || bone >= skeleton->count) {
		return rg_transform_identity();
	}
	source = &skeleton->bones[bone];
	local.position = source->rest.position;
	local.rotation = rg_quat_normalize(rg_quat_mul(source->rest.rotation, pose->rotation[bone]));
	local.scale = rg_v3(1.0f, 1.0f, 1.0f);

	if (source->parent == RG_SKELETON_NONE) {
		local.position = rg_v3_add(local.position, pose->root_position);
	}
	return local;
}

void rg_skeleton_evaluate(const rg_skeleton *skeleton, const rg_pose *pose,
			  rg_transform out_world[])
{
	uint32_t i;

	if (!skeleton || !pose || !out_world) {
		return;
	}
	for (i = 0; i < skeleton->count; i++) {
		rg_transform local = rg_skeleton_local(skeleton, pose, i);
		uint8_t parent = skeleton->bones[i].parent;

		if (parent == RG_SKELETON_NONE || parent >= i) {
			out_world[i] = local;
		} else {
			out_world[i] = rg_transform_mul(out_world[parent], local);
		}
	}
}

rg_transform rg_skeleton_socket(const rg_skeleton *skeleton,
				const rg_transform world[RG_SKELETON_MAX_BONES], uint32_t socket)
{
	rg_transform offset;

	if (!skeleton || !world || socket >= skeleton->socket_count) {
		return rg_transform_identity();
	}
	offset.position = skeleton->socket_offset[socket];
	offset.rotation = rg_quat_identity();
	offset.scale = rg_v3(1.0f, 1.0f, 1.0f);
	return rg_transform_mul(world[skeleton->socket_bone[socket]], offset);
}

/* Splits a rotation into a twist about the bone axis and the remaining swing. */
static void quat_swing_twist(rg_quat q, rg_vec3 axis, rg_quat *out_twist, rg_quat *out_swing)
{
	float projection = q.x * axis.x + q.y * axis.y + q.z * axis.z;
	rg_quat twist;

	twist.x = axis.x * projection;
	twist.y = axis.y * projection;
	twist.z = axis.z * projection;
	twist.w = q.w;

	if (twist.x * twist.x + twist.y * twist.y + twist.z * twist.z + twist.w * twist.w < 1e-8f) {
		/* Half a turn about a perpendicular axis: no twist component exists. */
		*out_twist = rg_quat_identity();
		*out_swing = q;
		return;
	}

	*out_twist = rg_quat_normalize(twist);
	*out_swing = rg_quat_normalize(rg_quat_mul(q, rg_quat_conjugate(*out_twist)));
}

/* Rotation angle and axis of a quaternion whose w may be negative; both come back
   with the shortest-arc convention. */
static float quat_angle_axis(rg_quat q, rg_vec3 *out_axis)
{
	float w = q.w;
	float x = q.x;
	float y = q.y;
	float z = q.z;
	float length;
	float angle;

	if (w < 0.0f) {
		w = -w;
		x = -x;
		y = -y;
		z = -z;
	}
	length = sqrtf(x * x + y * y + z * z);
	if (length < 1e-7f) {
		*out_axis = rg_v3(0.0f, -1.0f, 0.0f);
		return 0.0f;
	}
	*out_axis = rg_v3(x / length, y / length, z / length);
	angle = 2.0f * atan2f(length, w);
	return angle;
}

static rg_quat quat_clamped(rg_quat q, float limit_swing, float limit_twist)
{
	rg_quat twist;
	rg_quat swing;
	rg_vec3 axis;
	float angle;

	quat_swing_twist(q, bone_axis, &twist, &swing);

	if (limit_twist > 0.0f) {
		angle = quat_angle_axis(twist, &axis);
		if (angle > limit_twist) {
			twist = quat_from_axis_twist(bone_axis, limit_twist);
		}
	}
	if (limit_swing > 0.0f) {
		angle = quat_angle_axis(swing, &axis);
		if (angle > limit_swing) {
			swing = quat_from_axis_twist(axis, limit_swing);
		}
	}
	return rg_quat_normalize(rg_quat_mul(twist, swing));
}

bool rg_skeleton_clamp_pose(const rg_skeleton *skeleton, rg_pose *pose)
{
	uint32_t i;
	bool clean = true;

	if (!skeleton || !pose) {
		return false;
	}
	for (i = 0; i < skeleton->count; i++) {
		const rg_skeleton_bone *bone = &skeleton->bones[i];
		rg_quat clamped;

		if (bone->limit_swing <= 0.0f && bone->limit_twist <= 0.0f) {
			continue;
		}
		/* Twice: recomposing the clamped twist with the clamped swing is not
		   commutive, so one pass can leave the swing a few milliradians over. The
		   second pass converges to well inside the limit. */
		clamped = quat_clamped(pose->rotation[i], bone->limit_swing, bone->limit_twist);
		clamped = quat_clamped(clamped, bone->limit_swing, bone->limit_twist);
		if (fabsf(clamped.x - pose->rotation[i].x) > 1e-5f ||
		    fabsf(clamped.y - pose->rotation[i].y) > 1e-5f ||
		    fabsf(clamped.z - pose->rotation[i].z) > 1e-5f ||
		    fabsf(clamped.w - pose->rotation[i].w) > 1e-5f) {
			clean = false;
			pose->rotation[i] = clamped;
		}
	}
	return clean;
}

rg_vec3 rg_skeleton_rest_position(const rg_skeleton *skeleton, uint32_t bone)
{
	rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t guard = 0;

	if (!skeleton || bone >= skeleton->count) {
		return position;
	}
	while (bone < skeleton->count && guard++ <= RG_SKELETON_MAX_BONES) {
		const rg_skeleton_bone *source = &skeleton->bones[bone];
		position = rg_v3_add(rg_quat_rotate_vec3(source->rest.rotation, position),
				     source->rest.position);
		if (source->parent == RG_SKELETON_NONE) {
			break;
		}
		bone = source->parent;
	}
	return position;
}

void rg_skeleton_inverse_bind(const rg_skeleton *skeleton, rg_mat4 out_inverse_bind[])
{
	rg_pose rest;
	rg_transform world[RG_SKELETON_MAX_BONES];
	uint32_t i;

	if (!skeleton || !out_inverse_bind) {
		return;
	}
	rg_skeleton_pose_rest(skeleton, &rest);
	rg_skeleton_evaluate(skeleton, &rest, world);
	for (i = 0; i < skeleton->count; i++) {
		bool invertible = false;
		rg_mat4 matrix = rg_mat4_from_transform(world[i]);
		out_inverse_bind[i] = rg_mat4_inverse(matrix, &invertible);
		if (!invertible) {
			out_inverse_bind[i] = rg_mat4_identity();
		}
	}
	for (; i < RG_SKELETON_MAX_BONES; i++) {
		out_inverse_bind[i] = rg_mat4_identity();
	}
}

void rg_skeleton_skinning_matrices(const rg_skeleton *skeleton,
				   const rg_transform world[RG_SKELETON_MAX_BONES],
				   const rg_mat4 inverse_bind[RG_SKELETON_MAX_BONES],
				   rg_mat4 out_skin[RG_SKELETON_MAX_BONES])
{
	uint32_t i;

	if (!skeleton || !world || !out_skin) {
		return;
	}
	for (i = 0; i < skeleton->count; i++) {
		rg_mat4 matrix = rg_mat4_from_transform(world[i]);
		out_skin[i] = inverse_bind ? rg_mat4_mul(matrix, inverse_bind[i]) : matrix;
	}
	for (; i < RG_SKELETON_MAX_BONES; i++) {
		out_skin[i] = rg_mat4_identity();
	}
}

void rg_skeleton_bone_segment(const rg_skeleton *skeleton, uint32_t bone,
			      const rg_transform world[RG_SKELETON_MAX_BONES], rg_vec3 *out_start,
			      rg_vec3 *out_end)
{
	if (!skeleton || !world || bone >= skeleton->count) {
		if (out_start) {
			*out_start = rg_v3(0.0f, 0.0f, 0.0f);
		}
		if (out_end) {
			*out_end = rg_v3(0.0f, 0.0f, 0.0f);
		}
		return;
	}
	if (out_start) {
		*out_start = world[bone].position;
	}
	if (out_end) {
		*out_end = rg_v3_add(world[bone].position,
				     rg_quat_rotate_vec3(world[bone].rotation, rg_v3_scale(
									   bone_axis,
									   skeleton->bones[bone].length)));
	}
}

/* Squared distance from a point to a segment. */
static float distance_sq_to_segment(rg_vec3 point, rg_vec3 a, rg_vec3 b)
{
	rg_vec3 ab = rg_v3_sub(b, a);
	float length_sq = rg_v3_dot(ab, ab);
	float t = 0.0f;
	rg_vec3 closest;

	if (length_sq > 1e-12f) {
		t = rg_clamp01(rg_v3_dot(rg_v3_sub(point, a), ab) / length_sq);
	}
	closest = rg_v3_add(a, rg_v3_scale(ab, t));
	return rg_v3_length_sq(rg_v3_sub(point, closest));
}

uint32_t rg_skeleton_weights_for_point(const rg_skeleton *skeleton,
				       const rg_transform world[RG_SKELETON_MAX_BONES],
				       rg_vec3 point, uint32_t count, uint16_t out_bones[4],
				       float out_weights[4])
{
	float best_distance[4];
	float best_weight[4];
	uint16_t best_bone[4];
	uint32_t limit;
	uint32_t i;
	float total = 0.0f;
	uint32_t written = 0;

	if (!skeleton || !world || !out_bones || !out_weights || count == 0) {
		return 0;
	}
	limit = count > RG_SKELETON_MAX_INFLUENCES ? RG_SKELETON_MAX_INFLUENCES : count;
	for (i = 0; i < limit; i++) {
		best_distance[i] = 1e30f;
		best_weight[i] = 0.0f;
		best_bone[i] = 0;
	}

	for (i = 0; i < skeleton->count; i++) {
		rg_vec3 start;
		rg_vec3 end;
		float distance_sq;
		float radius;
		float weight;
		uint32_t slot;

		if (!skeleton->bones[i].bind) {
			continue;
		}
		rg_skeleton_bone_segment(skeleton, i, world, &start, &end);
		distance_sq = distance_sq_to_segment(point, start, end);
		radius = skeleton->bones[i].radius > 1e-4f ? skeleton->bones[i].radius : 0.05f;
		/* Inverse-square against the capsule radius: a vertex near a joint shares
		   between the two bones, a vertex inside a limb is dominated by that limb,
		   and the falloff never reaches zero so no vertex is left unbound. */
		weight = 1.0f / (distance_sq + radius * radius * 0.0625f);
		weight *= weight;

		for (slot = 0; slot < limit; slot++) {
			if (weight > best_weight[slot]) {
				uint32_t move;
				for (move = limit - 1; move > slot; move--) {
					best_weight[move] = best_weight[move - 1];
					best_distance[move] = best_distance[move - 1];
					best_bone[move] = best_bone[move - 1];
				}
				best_weight[slot] = weight;
				best_distance[slot] = distance_sq;
				best_bone[slot] = (uint16_t)i;
				break;
			}
		}
	}

	for (i = 0; i < limit; i++) {
		total += best_weight[i];
	}
	if (total <= 0.0f) {
		out_bones[0] = 0;
		out_weights[0] = 1.0f;
		for (i = 1; i < limit; i++) {
			out_bones[i] = 0;
			out_weights[i] = 0.0f;
		}
		return 1;
	}

	for (i = 0; i < limit; i++) {
		if (best_weight[i] <= 0.0f) {
			continue;
		}
		out_bones[written] = best_bone[i];
		out_weights[written] = best_weight[i] / total;
		written++;
	}
	for (i = written; i < limit; i++) {
		out_bones[i] = 0;
		out_weights[i] = 0.0f;
	}
	return written;
}

bool rg_skeleton_contains_point(const rg_skeleton *skeleton,
				const rg_transform world[RG_SKELETON_MAX_BONES], rg_vec3 point,
				float margin)
{
	uint32_t i;

	if (!skeleton || !world) {
		return false;
	}
	for (i = 0; i < skeleton->count; i++) {
		rg_vec3 start;
		rg_vec3 end;
		float radius;
		float reach;

		if (skeleton->bones[i].radius <= 0.0f) {
			continue;
		}
		rg_skeleton_bone_segment(skeleton, i, world, &start, &end);
		radius = skeleton->bones[i].radius + margin;
		reach = radius * radius;
		if (distance_sq_to_segment(point, start, end) <= reach) {
			return true;
		}
	}
	return false;
}
