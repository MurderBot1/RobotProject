#include "rg_sci_parts.h"

#include <math.h>
#include <string.h>

/* The body skin: torso, neck, arms, hands, legs and feet, all built against the
 * rig so the mesh the animator poses is the mesh that was drawn.
 *
 * Most of this is under the suit, so the effort goes where skin is actually seen —
 * the neck and jaw line, the forearms, and the hands — and the rest is shaped to
 * sit correctly under a garment rather than to look good on its own.
 */

#define TORSO_RINGS 26
#define TORSO_SEGMENTS 36

static void build_torso(const rg_sci_frame *frame, rg_mb *mb)
{
	rg_vec3 rings[TORSO_RINGS * TORSO_SEGMENTS];
	uint32_t r;
	uint32_t j;

	for (r = 0; r < TORSO_RINGS; r++) {
		float t = (float)r / (float)(TORSO_RINGS - 1);

		rg_sci_torso_ring(frame, t, 0.0f, TORSO_SEGMENTS, &rings[r * TORSO_SEGMENTS]);
		for (j = 0; j < TORSO_SEGMENTS; j++) {
			rg_vec3 *point = &rings[r * TORSO_SEGMENTS + j];
			/* Shoulders: pull the top rings out towards the acromion so the deltoid
			   has something to sit on. */
			if (t > 0.86f) {
				float s = (t - 0.86f) / 0.14f;
				point->x *= 1.0f + 0.10f * s;
			}
		}
	}
	rg_mb_loft(mb, rings, TORSO_RINGS, TORSO_SEGMENTS, true, true);
}

static void build_neck(const rg_sci_frame *frame, rg_mb *mb)
{
	rg_vec3 rings[8 * 16];
	uint32_t r;
	uint32_t j;
	rg_vec3 base = frame->rest[RG_SCI_BONE_NECK].position;
	rg_vec3 head = frame->rest[RG_SCI_BONE_HEAD].position;
	float radius = frame->look->neck_radius;

	for (r = 0; r < 8; r++) {
		float t = (float)r / 7.0f;
		rg_vec3 centre = rg_v3_add(base, rg_v3_scale(rg_v3_sub(head, base), rg_lerp_f(-0.35f, 0.55f, t)));
		float r_t = radius * (1.12f - 0.26f * t);
		for (j = 0; j < 16; j++) {
			float a = RG_TAU * (float)j / 16.0f;
			/* The neck is an ellipse deeper than it is wide, and it leans forward. */
			rings[r * 16 + j] = rg_v3(centre.x + sinf(a) * r_t * 0.94f, centre.y,
						  centre.z - cosf(a) * r_t * 1.06f);
		}
	}
	rg_mb_loft(mb, rings, 8, 16, false, true);
}

/* Samples a limb from one joint to another with a radius profile, then hands the
 * polyline to the tube builder. */
static void build_limb_segment(const rg_sci_frame *frame, rg_mb *mb, rg_sci_bone bone,
			       uint32_t samples, float radius_scale)
{
	rg_vec3 points[16];
	float radii[16];
	uint32_t i;

	for (i = 0; i < samples; i++) {
		float t = (float)i / (float)(samples - 1);
		rg_vec3 origin;
		rg_vec3 axis;
		float along;

		rg_sci_limb_frame(frame, bone, t, &origin, &axis, NULL, NULL);
		along = frame->skeleton->bones[bone].length * 0.06f * (i == 0 ? 1.0f : 0.0f);
		points[i] = rg_v3_add(origin, rg_v3_scale(axis, along));
		radii[i] = rg_sci_limb_radius(frame, bone, t) * radius_scale;
	}
	rg_mb_tube(mb, points, radii, samples, 16, false, false);
}

static void build_hand(const rg_sci_frame *frame, rg_mb *mb, uint32_t side)
{
	const rg_sci_appearance *look = frame->look;
	rg_sci_bone hand_bone = side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R;
	rg_sci_bone wrist_bone = side == 0 ? RG_SCI_BONE_FOREARM_L : RG_SCI_BONE_FOREARM_R;
	rg_vec3 origin;
	rg_vec3 axis;
	rg_vec3 right;
	rg_vec3 front;
	float hand_len = look->hand_length;
	float half_width = look->hand_width * 0.5f;
	float thickness = look->palm_thickness;
	rg_vec3 palm_rings[6 * 16];
	uint32_t r;
	uint32_t j;
	uint32_t finger;

	rg_sci_limb_frame(frame, wrist_bone, 1.0f, &origin, NULL, &right, &front);
	rg_sci_limb_frame(frame, hand_bone, 0.0f, NULL, &axis, NULL, NULL);

	/* Palm: a flattened loft from the wrist to the knuckles. */
	for (r = 0; r < 6; r++) {
		float t = (float)r / 5.0f;
		rg_vec3 centre = rg_v3_add(origin, rg_v3_scale(axis, hand_len * (0.12f + 0.52f * t)));
		float w = half_width * (0.86f + 0.30f * sinf(t * RG_PI * 0.9f));
		float th = thickness * (0.92f + 0.20f * sinf(t * RG_PI * 0.8f));

		for (j = 0; j < 16; j++) {
			float a = RG_TAU * (float)j / 16.0f;
			float super = 1.0f / powf(powf(fabsf(cosf(a)), 2.6f) + powf(fabsf(sinf(a)), 2.6f),
						  1.0f / 2.6f);
			palm_rings[r * 16 + j] = rg_v3_add(
				centre, rg_v3_add(rg_v3_scale(right, cosf(a) * w * super),
						  rg_v3_scale(front, sinf(a) * th * super)));
		}
	}
	rg_mb_loft(mb, palm_rings, 6, 16, true, true);

	/* Fingers and thumb: a tube through each phalanx, radius tapering to the tip. */
	for (finger = 0; finger < 5; finger++) {
		uint8_t first = (uint8_t)((side == 0 ? RG_SCI_BONE_THUMB_1_L : RG_SCI_BONE_THUMB_1_R) +
					  (finger == 0 ? 0u : 2u + (finger - 1) * 3u));
		uint32_t segments = finger == 0 ? 2 : 3;
		rg_vec3 points[4];
		float radii[4];
		uint32_t i;
		float base_radius = look->wrist_radius * (finger == 0 ? 0.62f : 0.48f);

		points[0] = frame->rest[first].position;
		for (i = 0; i < segments; i++) {
			rg_vec3 dir = rg_quat_rotate_vec3(
				frame->rest[first + i].rotation, rg_v3(0.0f, -1.0f, 0.0f));
			points[i + 1] = rg_v3_add(frame->rest[first + i].position,
						  rg_v3_scale(dir, frame->skeleton->bones[first + i].length));
			radii[i] = base_radius * (1.0f - 0.16f * (float)i);
			if (i + 1 == segments) {
				radii[i] *= 0.92f;
			}
		}
		radii[segments] = base_radius * 0.72f;
		rg_mb_tube(mb, points, radii, segments + 1, 8, true, true);
	}
}

static void build_foot(const rg_sci_frame *frame, rg_mb *mb, uint32_t side)
{
	const rg_sci_appearance *look = frame->look;
	rg_sci_bone ankle = side == 0 ? RG_SCI_BONE_FOOT_L : RG_SCI_BONE_FOOT_R;
	rg_sci_bone toe = side == 0 ? RG_SCI_BONE_TOE_L : RG_SCI_BONE_TOE_R;
	rg_vec3 ankle_pos = frame->rest[ankle].position;
	rg_vec3 toe_pos = frame->rest[toe].position;
	rg_vec3 points[6];
	float radii[6];
	uint32_t i;

	for (i = 0; i < 6; i++) {
		float t = (float)i / 5.0f;
		points[i] = rg_v3_lerp(ankle_pos, toe_pos, t);
		points[i].y = rg_lerp_f(ankle_pos.y * 0.86f, ankle_pos.y * 0.34f, t);
		radii[i] = look->ankle_radius * rg_lerp_f(1.15f, 0.72f, t);
	}
	rg_mb_tube(mb, points, radii, 6, 12, true, true);
}

void rg_sci_build_body_skin(const rg_sci_frame *frame, rg_mb *skin)
{
	if (!frame || !skin) {
		return;
	}

	build_torso(frame, skin);
	build_neck(frame, skin);

	build_limb_segment(frame, skin, RG_SCI_BONE_UPPERARM_L, 8, 1.0f);
	build_limb_segment(frame, skin, RG_SCI_BONE_FOREARM_L, 8, 1.0f);
	build_hand(frame, skin, 0);

	build_limb_segment(frame, skin, RG_SCI_BONE_UPPERARM_R, 8, 1.0f);
	build_limb_segment(frame, skin, RG_SCI_BONE_FOREARM_R, 8, 1.0f);
	build_hand(frame, skin, 1);

	build_limb_segment(frame, skin, RG_SCI_BONE_THIGH_L, 10, 1.0f);
	build_limb_segment(frame, skin, RG_SCI_BONE_SHIN_L, 10, 1.0f);
	build_foot(frame, skin, 0);

	build_limb_segment(frame, skin, RG_SCI_BONE_THIGH_R, 10, 1.0f);
	build_limb_segment(frame, skin, RG_SCI_BONE_SHIN_R, 10, 1.0f);
	build_foot(frame, skin, 1);
}
