#include "rg_sci_build.h"

#include <math.h>
#include <string.h>

void rg_sci_frame_init(rg_sci_frame *frame, const rg_sci_appearance *look,
		       const rg_skeleton *skeleton)
{
	rg_pose rest;

	if (!frame || !look || !skeleton) {
		return;
	}
	memset(frame, 0, sizeof(*frame));
	frame->look = look;
	frame->skeleton = skeleton;
	rg_skeleton_pose_rest(skeleton, &rest);
	rg_skeleton_evaluate(skeleton, &rest, frame->rest);

	/* The skull sits above the head joint; these are the figures every head-mounted
	   piece (hair, helmet, goggles) positions against. */
	frame->head_center = rg_v3_add(frame->rest[RG_SCI_BONE_HEAD].position,
				       rg_v3(0.0f, look->head_height * 0.42f, 0.006f * look->height));
	frame->head_radii = rg_v3(look->head_width * 0.5f, look->head_height * 0.5f,
				  look->head_depth * 0.5f);
}

rg_vec3 rg_sci_bone_point(const rg_sci_frame *frame, rg_sci_bone bone, float along)
{
	rg_vec3 axis;
	rg_vec3 right;
	rg_vec3 front;

	rg_sci_limb_frame(frame, bone, 0.0f, NULL, &axis, &right, &front);
	(void)right;
	(void)front;
	return rg_v3_add(frame->rest[bone].position, rg_v3_scale(axis, along));
}

void rg_sci_limb_frame(const rg_sci_frame *frame, rg_sci_bone bone, float t, rg_vec3 *out_origin,
		       rg_vec3 *out_axis, rg_vec3 *out_right, rg_vec3 *out_front)
{
	rg_vec3 origin;
	rg_vec3 axis;
	rg_vec3 right;
	rg_vec3 front;
	rg_vec3 up = rg_v3(0.0f, 1.0f, 0.0f);
	float length;

	if (!frame || (uint32_t)bone >= frame->skeleton->count) {
		if (out_origin) {
			*out_origin = rg_v3(0.0f, 0.0f, 0.0f);
		}
		if (out_axis) {
			*out_axis = rg_v3(0.0f, -1.0f, 0.0f);
		}
		if (out_right) {
			*out_right = rg_v3(1.0f, 0.0f, 0.0f);
		}
		if (out_front) {
			*out_front = rg_v3(0.0f, 0.0f, -1.0f);
		}
		return;
	}

	length = frame->skeleton->bones[bone].length;
	axis = rg_quat_rotate_vec3(frame->rest[bone].rotation, rg_v3(0.0f, -1.0f, 0.0f));
	origin = rg_v3_add(frame->rest[bone].position, rg_v3_scale(axis, length * t));

	right = rg_v3_cross(axis, up);
	if (rg_v3_length_sq(right) < 1e-8f) {
		right = rg_v3_cross(axis, rg_v3(0.0f, 0.0f, 1.0f));
	}
	right = rg_v3_normalize(right);
	front = rg_v3_normalize(rg_v3_cross(right, axis));

	if (out_origin) {
		*out_origin = origin;
	}
	if (out_axis) {
		*out_axis = axis;
	}
	if (out_right) {
		*out_right = right;
	}
	if (out_front) {
		*out_front = front;
	}
}

float rg_sci_limb_radius(const rg_sci_frame *frame, rg_sci_bone bone, float t)
{
	const rg_sci_appearance *look;
	float tt = rg_clamp01(t);

	if (!frame || !frame->look) {
		return 0.05f;
	}
	look = frame->look;

	switch (bone) {
	case RG_SCI_BONE_UPPERARM_L:
	case RG_SCI_BONE_UPPERARM_R:
		/* Deltoid at the top, biceps through the middle, narrowing to the elbow. */
		return look->upperarm_radius * (1.18f - 0.34f * tt + 0.10f * sinf(tt * 3.0f));
	case RG_SCI_BONE_FOREARM_L:
	case RG_SCI_BONE_FOREARM_R:
		return look->forearm_radius * (1.12f - 0.45f * tt + 0.06f * sinf(tt * 3.4f));
	case RG_SCI_BONE_THIGH_L:
	case RG_SCI_BONE_THIGH_R:
		return look->thigh_radius * (1.05f + 0.16f * sinf(tt * 2.6f) - 0.28f * tt);
	case RG_SCI_BONE_SHIN_L:
	case RG_SCI_BONE_SHIN_R:
		/* The calf bulge sits in the upper third and tapers to a thin ankle. */
		return look->calf_radius * (0.98f + 0.30f * sinf(rg_clamp01(tt * 1.15f) * 3.0f) -
					    0.34f * tt);
	case RG_SCI_BONE_NECK:
		return look->neck_radius * (1.05f - 0.10f * tt);
	case RG_SCI_BONE_HEAD:
		return look->head_width * 0.5f;
	default:
		break;
	}
	return look->wrist_radius;
}

/* Superellipse radius multiplier: round = 1 is a plain ellipse, 0 approaches a
   rounded rectangle. Torso cross-sections sit near 0.6-0.7, which is what a human
   trunk actually is: neither a tube nor a box. */
static float superellipse(float angle, float round)
{
	float c = fabsf(cosf(angle));
	float s = fabsf(sinf(angle));
	float exponent = 2.0f + 3.5f * (1.0f - rg_clamp01(round));
	float a = powf(c, exponent);
	float b = powf(s, exponent);
	return powf(a + b, -1.0f / exponent);
}

static void torso_level(const rg_sci_frame *frame, float t, float *out_y, float *out_half_x,
			float *out_half_z, float *out_round)
{
	const rg_sci_appearance *look = frame->look;
	float scaled;
	uint32_t index;
	float frac;

	t = rg_clamp01(t);
	scaled = t * (float)(RG_SCI_BODY_LEVELS - 1);
	index = (uint32_t)scaled;
	if (index >= RG_SCI_BODY_LEVELS - 1) {
		index = RG_SCI_BODY_LEVELS - 2;
	}
	frac = scaled - (float)index;

	/* Smoothstep between levels so a garment ring never shows a crease at a level
	   boundary. */
	frac = frac * frac * (3.0f - 2.0f * frac);

	*out_y = rg_lerp_f(look->torso[index].y, look->torso[index + 1].y, frac);
	*out_half_x = rg_lerp_f(look->torso[index].half_x, look->torso[index + 1].half_x, frac);
	*out_half_z = rg_lerp_f(look->torso[index].half_z, look->torso[index + 1].half_z, frac);
	*out_round = rg_lerp_f(look->torso[index].round, look->torso[index + 1].round, frac);
}

void rg_sci_torso_ring(const rg_sci_frame *frame, float t, float offset, uint32_t segments,
		       rg_vec3 *out)
{
	float y;
	float half_x;
	float half_z;
	float round;
	uint32_t j;

	if (!frame || !out || segments < 3) {
		return;
	}
	torso_level(frame, t, &y, &half_x, &half_z, &round);

	for (j = 0; j < segments; j++) {
		/* theta 0 is the front (-Z); rings run counter-clockwise seen from above. */
		float theta = RG_TAU * (float)j / (float)segments;
		float shape = superellipse(theta, round);
		float x = sinf(theta) * half_x * shape;
		float z = -cosf(theta) * half_z * shape;
		/* Chest forward, glutes back: the trunk is not front-back symmetric. */
		float front_bias = rg_lerp_f(1.06f, 1.00f, rg_clamp01(t * 1.4f));
		float back_bias = rg_lerp_f(1.10f, 0.98f, rg_clamp01((t - 0.1f) * 1.6f));
		float scale;
		rg_vec3 direction;

		if (z < 0.0f) {
			z *= front_bias;
		} else {
			z *= back_bias;
		}
		direction = rg_v3_normalize(rg_v3(x, 0.0f, z));
		scale = 1.0f + (offset > 0.0f ? offset / rg_max_f(rg_v3_length(rg_v3(half_x, 0.0f, half_z)), 1e-4f)
					     : 0.0f);
		(void)scale;
		out[j] = rg_v3(x, y, z);
		if (offset != 0.0f) {
			out[j] = rg_v3_add(out[j], rg_v3_scale(direction, offset));
		}
	}
}

void rg_sci_limb_ring(const rg_sci_frame *frame, rg_sci_bone bone, float t, float radius_scale,
		      float offset, uint32_t segments, rg_vec3 *out)
{
	rg_vec3 origin;
	rg_vec3 axis;
	rg_vec3 right;
	rg_vec3 front;
	float radius;
	uint32_t j;

	if (!frame || !out || segments < 3) {
		return;
	}
	rg_sci_limb_frame(frame, bone, t, &origin, &axis, &right, &front);
	(void)axis;
	radius = rg_sci_limb_radius(frame, bone, t) * radius_scale + offset;

	for (j = 0; j < segments; j++) {
		float theta = RG_TAU * (float)j / (float)segments;
		rg_vec3 direction = rg_v3_add(rg_v3_scale(right, cosf(theta)),
					      rg_v3_scale(front, sinf(theta)));
		out[j] = rg_v3_add(origin, rg_v3_scale(rg_v3_normalize(direction), radius));
	}
}

float rg_sci_shoulder_height(const rg_sci_frame *frame)
{
	if (!frame || !frame->look) {
		return 1.4f;
	}
	return frame->look->shoulder_y;
}
