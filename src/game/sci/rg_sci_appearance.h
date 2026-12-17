#ifndef RG_SCI_APPEARANCE_H
#define RG_SCI_APPEARANCE_H

/* What a scientist looks like, decoded from their genome. One decoder, used by the
 * mesh generator, the skeleton builder and the render harness, so the body the
 * animation poses is always the body that was drawn.
 *
 * Contract
 *  - Pure decode: rg_sci_appearance_build + rg_sci_skeleton_build are functions of
 *    the genome alone. Nothing measured from another person, no global state.
 *  - Anatomy drives geometry *and* the rig. Joint positions come from the same
 *    proportion table that sets limb girth, so a 1.58 m person and a 1.94 m person
 *    both have a skeleton that matches their mesh.
 *  - Colour is physical, not a ramp. Skin comes from a melanin/haemoglobin mix
 *    evaluated through CIELAB, so the whole realistic range from very pale cool to
 *    very deep warm is reachable without the "grey or orange" failure of lerping
 *    RGB endpoints.
 *
 * Threading: pure over its inputs. Allocation: none.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_sci_identity.h"
#include "rg_skeleton.h"

/* Bone order. Every part of the character and every animation reads these. */
typedef enum {
	RG_SCI_BONE_PELVIS = 0,
	RG_SCI_BONE_SPINE_LOW,
	RG_SCI_BONE_SPINE_MID,
	RG_SCI_BONE_SPINE_HIGH,
	RG_SCI_BONE_NECK,
	RG_SCI_BONE_HEAD,
	/* Arms, left = the character's own left (world +X when facing -Z). */
	RG_SCI_BONE_CLAVICLE_L,
	RG_SCI_BONE_UPPERARM_L,
	RG_SCI_BONE_FOREARM_L,
	RG_SCI_BONE_HAND_L,
	RG_SCI_BONE_CLAVICLE_R,
	RG_SCI_BONE_UPPERARM_R,
	RG_SCI_BONE_FOREARM_R,
	RG_SCI_BONE_HAND_R,
	/* Fingers: thumb has two phalanges, the rest three. */
	RG_SCI_BONE_THUMB_1_L,
	RG_SCI_BONE_THUMB_2_L,
	RG_SCI_BONE_INDEX_1_L,
	RG_SCI_BONE_INDEX_2_L,
	RG_SCI_BONE_INDEX_3_L,
	RG_SCI_BONE_MIDDLE_1_L,
	RG_SCI_BONE_MIDDLE_2_L,
	RG_SCI_BONE_MIDDLE_3_L,
	RG_SCI_BONE_RING_1_L,
	RG_SCI_BONE_RING_2_L,
	RG_SCI_BONE_RING_3_L,
	RG_SCI_BONE_PINKY_1_L,
	RG_SCI_BONE_PINKY_2_L,
	RG_SCI_BONE_PINKY_3_L,
	RG_SCI_BONE_THUMB_1_R,
	RG_SCI_BONE_THUMB_2_R,
	RG_SCI_BONE_INDEX_1_R,
	RG_SCI_BONE_INDEX_2_R,
	RG_SCI_BONE_INDEX_3_R,
	RG_SCI_BONE_MIDDLE_1_R,
	RG_SCI_BONE_MIDDLE_2_R,
	RG_SCI_BONE_MIDDLE_3_R,
	RG_SCI_BONE_RING_1_R,
	RG_SCI_BONE_RING_2_R,
	RG_SCI_BONE_RING_3_R,
	RG_SCI_BONE_PINKY_1_R,
	RG_SCI_BONE_PINKY_2_R,
	RG_SCI_BONE_PINKY_3_R,
	/* Legs. */
	RG_SCI_BONE_THIGH_L,
	RG_SCI_BONE_SHIN_L,
	RG_SCI_BONE_FOOT_L,
	RG_SCI_BONE_TOE_L,
	RG_SCI_BONE_THIGH_R,
	RG_SCI_BONE_SHIN_R,
	RG_SCI_BONE_FOOT_R,
	RG_SCI_BONE_TOE_R,
	RG_SCI_BONE_COUNT
} rg_sci_bone;

typedef enum {
	RG_SCI_SOCKET_HEAD = 0, /* crown of the skull: helmet, hair anchor */
	RG_SCI_SOCKET_EYES,	/* eye level, on the face: the camera and the "looked at" test */
	RG_SCI_SOCKET_MOUTH,
	RG_SCI_SOCKET_CHEST, /* chest rig, name tag */
	RG_SCI_SOCKET_BACK,  /* pack, sample case */
	RG_SCI_SOCKET_HAND_L,
	RG_SCI_SOCKET_HAND_R,
	RG_SCI_SOCKET_FOOT_L,
	RG_SCI_SOCKET_FOOT_R,
	RG_SCI_SOCKET_COUNT
} rg_sci_socket;

/* One horizontal slice of the torso, from pelvis to neck: the loft profile the
 * body and the suit are both built from, so the suit always fits the body. */
typedef struct {
	float y;      /* height above the ground */
	float half_x; /* half width */
	float half_z; /* half depth */
	float round;  /* 0 = boxy, 1 = elliptical; the torso is never a plain cylinder */
} rg_sci_body_level;

#define RG_SCI_BODY_LEVELS 11

/* Face shape variants and hair, decoded so the mesh generator never re-reads
 * quantised words. */
typedef struct {
	float skull_width, skull_length, skull_height;
	float forehead_slope, forehead_height;
	float brow_ridge, brow_height;
	float orbit_depth, orbit_tilt;
	float cheekbone_height, cheekbone_flare, cheek_fullness;
	float jaw_width, jaw_angle;
	float chin_projection, chin_width, chin_cleft;
	float midface_length;
	float dental_arch;
	float nasal_bridge_height, nasal_bridge_width, nasal_dorsal;
	float nose_length, nose_tip_projection, nose_tip_rotation;
	float nose_width, nostril_flare;
	float upper_lip, lower_lip, mouth_width, philtrum, lip_curl;
	float eye_width, eye_height, eye_spacing, lid_crease;
	float ear_size, ear_protrusion, ear_angle;
	float asymmetry;
} rg_sci_face;

typedef struct {
	/* Proportions, metres. */
	float height; /* crown of the skull */
	float eye_height;
	float shoulder_width; /* acromion to acromion */
	float shoulder_y;
	float chest_width, chest_depth;
	float waist_width, waist_depth;
	float hip_width, hip_depth;
	float neck_radius, neck_length;
	float head_width, head_height, head_depth;
	float leg_length, arm_length;
	float upperarm_radius, forearm_radius, wrist_radius;
	float thigh_radius, calf_radius, ankle_radius;
	float hand_length, hand_width, palm_thickness;
	float foot_length, foot_width;
	rg_sci_body_level torso[RG_SCI_BODY_LEVELS];
	/* Rest-pose arm angle off vertical, radians. The A-pose itself is personal:
	 * a heavy build stands with the arms further off the body than a narrow one. */
	float arm_splay;

	/* Soft tissue, 0..1. Fat and muscle move different parts of the silhouette:
	 * fat rounds the waist and cheeks, muscle squares the shoulders and thighs.
	 * `belly` is where that fat sits - a deep front versus a broad waist - so two
	 * heavy people are two different shapes. */
	float fat;
	float muscle;
	float belly;

	/* Colours, linear-space RGB in [0, 1]. */
	rg_vec3 skin;
	rg_vec3 skin_shadow; /* a darker, redder skin for creases and folds */
	rg_vec3 lip;
	rg_vec3 hair;
	rg_vec3 brow;
	rg_vec3 iris;
	rg_vec3 sclera;

	/* Age and posture, 0..1 in the sense each name implies. */
	float age; /* 0 at 24, 1 at 62 */
	float stoop;
	float head_forward;
	float shoulder_roll;
	float hip_tilt;
	float knee_bend;
	float weight_shift; /* which leg they stand on, 0..1 */

	rg_sci_face face;

	/* Selections the mesh and gear generators switch on. */
	uint32_t hair_style;
	uint32_t facial_hair;
	uint32_t helmet;
	uint32_t glove;
	uint32_t gear_variant;
	uint32_t suit_palette;
	uint32_t suit_accent;
	uint32_t role;
	uint32_t sex;
	float hair_density;
	float hair_grey;
	float iris_size_scale;
	float pupil_scale;
	float brow_thickness;
	float freckles;
	float wrinkles;
} rg_sci_appearance;

/* Decodes the genome into physical proportions, colours and face shape. */
void rg_sci_appearance_build(rg_sci_appearance *out_appearance, const rg_sci_genome *genome);

/* Builds the rest skeleton from the appearance: bones, rest rotations (a relaxed
 * A-pose with the arms about 35 degrees off the body), joint limits, socket
 * offsets and the head height. Every rig the animator poses comes from here. */
void rg_sci_skeleton_build(rg_skeleton *out_skeleton, const rg_sci_appearance *appearance);

/* Colour helpers, exposed because the texture generator needs the same skin model
 * for the pores and the lip tint that the material tint uses. */
rg_vec3 rg_sci_skin_colour(float melanin, float undertone, float redness);
/* Converts a CIELAB triplet to linear sRGB; clamped to the display gamut. */
rg_vec3 rg_sci_lab_to_rgb(float l, float a, float b);

#endif
