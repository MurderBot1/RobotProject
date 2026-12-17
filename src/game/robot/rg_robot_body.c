#include "rg_robot_body.h"

#include <math.h>
#include <string.h>

/* The body table. Numbers are metres in the bone's own frame, which at rest is
   world-aligned: +X is the robot's right, +Y up, -Z forward. Read the silhouette
   claims in docs/design/robot.md against this table — the asymmetric forearms and
   the back cannon are what make the robot recognisable at range. */

#define S(x, y, z) rg_v3((x), (y), (z))
#define NO_ROT rg_quat_identity()

static rg_quat rot_x(float radians)
{
	return rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), radians);
}

static rg_quat rot_z(float radians)
{
	return rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), radians);
}

static rg_robot_part *push(rg_robot_body *body, rg_prim_kind kind, rg_robot_material material,
			   rg_bone_id bone, rg_vec3 size, rg_vec3 offset, rg_quat rotation,
			   uint8_t flags)
{
	rg_robot_part *part;

	if (body->count >= RG_ROBOT_MAX_PARTS) {
		return NULL;
	}
	part = &body->parts[body->count++];
	part->kind = kind;
	part->material = material;
	part->bone = (uint8_t)bone;
	part->flags = flags;
	part->size = size;
	part->offset = offset;
	part->rotation = rotation;
	part->tint = S(1.0f, 1.0f, 1.0f);
	return part;
}

static void head(rg_robot_body *body)
{
	/* One machined helmet: a single shell with a hard brow line and a recessed
	   lens. The head is the only part a first-person player sees of themselves and
	   the first thing anyone looks at, so it is one continuous form rather than a
	   stack of plates, and the lens sits inside the shell instead of proud of it. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_HEAD, S(0.30f, 0.20f, 0.34f),
	     S(0.0f, 0.12f, -0.02f), NO_ROT, 0);
	/* The brow: a lip that overhangs the lens, which is what makes a helmet read as
	   a helmet rather than as a box. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_HEAD, S(0.31f, 0.035f, 0.07f),
	     S(0.0f, 0.205f, -0.165f), NO_ROT, 0);
	/* The lens, set back inside the shell so its surround casts a line. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_GLASS, RG_BONE_HEAD, S(0.235f, 0.075f, 0.02f),
	     S(0.0f, 0.135f, -0.168f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_EMITTER, RG_BONE_HEAD, S(0.20f, 0.012f, 0.012f),
	     S(0.0f, 0.100f, -0.170f), NO_ROT, RG_PART_FLAG_EMISSIVE);
	/* Jaw and cheek vents: the lower third narrows, so the silhouette has a chin. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_HEAD, S(0.20f, 0.055f, 0.26f),
	     S(0.0f, 0.005f, -0.03f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_HEAD, S(0.018f, 0.05f, 0.13f),
	     S(0.152f, 0.075f, -0.07f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_HEAD, S(0.018f, 0.05f, 0.13f),
	     S(-0.152f, 0.075f, -0.07f), NO_ROT, 0);
	/* Rear heat sink and one short antenna, straight up so it reads as a mast. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_HEAD, S(0.16f, 0.06f, 0.04f),
	     S(0.0f, 0.13f, 0.155f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_HEAD, S(0.010f, 0.10f, 0.0f),
	     S(0.105f, 0.26f, 0.075f), NO_ROT, 0);
}

static void neck(rg_robot_body *body)
{
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_NECK, S(0.052f, 0.10f, 0.0f),
	     S(0.0f, 0.02f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, RG_BONE_NECK, S(0.058f, 0.010f, 0.0f),
	     S(0.0f, 0.02f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_NECK, S(0.10f, 0.05f, 0.06f),
	     S(0.0f, -0.02f, 0.03f), NO_ROT, 0);
}

static void spine(rg_robot_body *body)
{
	/* spine_high: chest cage and the radiator fins that the cannon rides on. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_SPINE_HIGH, S(0.40f, 0.11f, 0.28f),
	     S(0.0f, -0.06f, -0.01f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_SPINE_HIGH, S(0.40f, 0.12f, 0.31f),
	     S(0.0f, 0.04f, -0.01f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_SPINE_HIGH, S(0.34f, 0.10f, 0.26f),
	     S(0.0f, 0.16f, -0.01f), NO_ROT, 0);
	/* Serrated chest vent instead of a flat plate: two dark slots read as machinery
	   rather than as a sticker, and the gap between them carries the eye up to the
	   head. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_HIGH, S(0.20f, 0.030f, 0.02f),
	     S(0.0f, 0.06f, -0.152f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_HIGH, S(0.20f, 0.030f, 0.02f),
	     S(0.0f, 0.00f, -0.152f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_TRIM, RG_BONE_SPINE_HIGH, S(0.055f, 0.055f, 0.02f),
	     S(0.135f, 0.03f, -0.152f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_TRIM, RG_BONE_SPINE_HIGH, S(0.055f, 0.055f, 0.02f),
	     S(-0.135f, 0.03f, -0.152f), NO_ROT, 0);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, RG_BONE_SPINE_HIGH, S(0.135f, 0.014f, 0.0f),
	     S(0.0f, 0.17f, 0.0f), NO_ROT, 0);
	for (int i = 0; i < 3; ++i) {
		float x = 0.09f + 0.075f * (float)i;
		float y = 0.06f - 0.03f * (float)i;

		push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_HIGH,
		     S(0.018f, 0.20f, 0.26f), S(x, y, 0.13f), rot_z(0.06f), 0);
		push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_HIGH,
		     S(0.018f, 0.20f, 0.26f), S(-x, y, 0.13f), rot_z(-0.06f), 0);
	}
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_HIGH,
	     S(0.045f, 0.30f, 0.0f), S(0.0f, 0.02f, 0.14f), NO_ROT, 0);

	/* spine_mid: waist, narrow so the shoulders and pelvis read as separate. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_SPINE_MID, S(0.20f, 0.16f, 0.17f),
	     S(0.0f, 0.0f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_MID,
	     S(0.055f, 0.18f, 0.0f), S(0.0f, 0.0f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_MID, S(0.03f, 0.10f, 0.16f),
	     S(0.14f, 0.0f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_SPINE_MID, S(0.03f, 0.10f, 0.16f),
	     S(-0.14f, 0.0f, 0.0f), NO_ROT, 0);

	/* spine_low: belly plate and the pelvis connector. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_SPINE_LOW, S(0.26f, 0.14f, 0.21f),
	     S(0.0f, 0.0f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, RG_BONE_SPINE_LOW, S(0.108f, 0.008f, 0.0f),
	     S(0.0f, -0.05f, 0.0f), NO_ROT, 0);
}

static void pelvis(rg_robot_body *body)
{
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_ROOT, S(0.30f, 0.16f, 0.24f),
	     S(0.0f, -0.02f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_ROOT, S(0.18f, 0.09f, 0.18f),
	     S(0.0f, 0.09f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, RG_BONE_ROOT, S(0.075f, 0.0f, 0.0f),
	     S(0.115f, -0.06f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, RG_BONE_ROOT, S(0.075f, 0.0f, 0.0f),
	     S(-0.115f, -0.06f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_ROOT, S(0.06f, 0.14f, 0.20f),
	     S(0.185f, -0.04f, 0.0f), rot_z(-0.12f), 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_ROOT, S(0.06f, 0.14f, 0.20f),
	     S(-0.185f, -0.04f, 0.0f), rot_z(0.12f), 0);
}

static void arm(rg_robot_body *body, rg_side side)
{
	float sign = side == RG_SIDE_RIGHT ? 1.0f : -1.0f;
	rg_bone_id clavicle = side == RG_SIDE_RIGHT ? RG_BONE_CLAVICLE_R : RG_BONE_CLAVICLE_L;
	rg_bone_id upper = side == RG_SIDE_RIGHT ? RG_BONE_UPPERARM_R : RG_BONE_UPPERARM_L;
	rg_bone_id fore = side == RG_SIDE_RIGHT ? RG_BONE_FOREARM_R : RG_BONE_FOREARM_L;
	rg_bone_id hand = side == RG_SIDE_RIGHT ? RG_BONE_HAND_R : RG_BONE_HAND_L;
	rg_prim_kind housing_kind = RG_PRIM_BOX;
	uint8_t fp = RG_PART_FLAG_FIRST_PERSON;

	/* Shoulder: a ball joint under a plate, so the arm reads as replaceable. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, clavicle, S(0.17f, 0.13f, 0.22f),
	     S(sign * 0.12f, 0.03f, 0.0f), rot_z(sign * 0.16f), 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, clavicle, S(0.075f, 0.0f, 0.0f),
	     S(sign * 0.075f, -0.03f, 0.0f), NO_ROT, 0);

	/* Upper arm: actuator core, hull plate, piston pair. */
	push(body, RG_PRIM_CAPSULE, RG_ROBOT_MAT_ACTUATOR, upper, S(0.052f, 0.24f, 0.0f),
	     S(sign * 0.015f, -0.17f, 0.0f), NO_ROT, fp);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, upper, S(0.115f, 0.21f, 0.145f),
	     S(sign * 0.045f, -0.16f, -0.01f), NO_ROT, fp);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, upper, S(0.016f, 0.20f, 0.0f),
	     S(sign * 0.055f, -0.16f, 0.055f), NO_ROT, fp);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, upper, S(0.062f, 0.010f, 0.0f),
	     S(0.0f, -0.30f, 0.0f), NO_ROT, fp);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, upper, S(0.048f, 0.0f, 0.0f),
	     S(0.0f, -0.35f, 0.0f), NO_ROT, fp);

	if (side == RG_SIDE_LEFT) {
		/* Arc emitter: a wide mouth on a heavy housing, glowing when charged.
		   Bulky on purpose, so the left arm is unmistakable in silhouette. */
		push(body, housing_kind, RG_ROBOT_MAT_WEAPON, fore, S(0.165f, 0.27f, 0.215f),
		     S(0.0f, -0.16f, 0.0f), NO_ROT, fp);
		push(body, RG_PRIM_CONE, RG_ROBOT_MAT_WEAPON, fore, S(0.082f, 0.11f, 0.0f),
		     S(0.0f, -0.31f, 0.0f), rot_x(RG_PI), fp);
		push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_EMITTER, fore, S(0.070f, 0.018f, 0.0f),
		     S(0.0f, -0.355f, 0.0f), NO_ROT, fp | RG_PART_FLAG_EMISSIVE);
		push(body, RG_PRIM_BOX, RG_ROBOT_MAT_EMITTER, fore, S(0.10f, 0.020f, 0.020f),
		     S(0.0f, -0.11f, -0.115f), NO_ROT, fp | RG_PART_FLAG_EMISSIVE);
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, fore, S(0.030f, 0.14f, 0.0f),
		     S(sign * 0.10f, -0.10f, 0.0f), NO_ROT, fp);
		/* The emitter's barrel runs forward out of the fist, level with the muzzle
		   socket the weapon code fires from. */
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_WEAPON, hand, S(0.048f, 0.26f, 0.0f),
		     S(0.0f, -0.055f, -0.19f), rot_x(RG_HALF_PI), fp);
		push(body, RG_PRIM_CONE, RG_ROBOT_MAT_TRIM, hand, S(0.056f, 0.09f, 0.0f),
		     S(0.0f, -0.055f, -0.34f), rot_x(-RG_HALF_PI), fp);
		/* The bore: a dark recess inside the trim mouth, so the muzzle reads as a
		   hole with depth from the front rather than a plate on the end. */
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, hand, S(0.038f, 0.10f, 0.0f),
		     S(0.0f, -0.055f, -0.31f), rot_x(RG_HALF_PI), fp);
		push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_EMITTER, hand, S(0.050f, 0.012f, 0.0f),
		     S(0.0f, -0.055f, -0.30f), rot_x(RG_HALF_PI), fp | RG_PART_FLAG_EMISSIVE);
	} else {
		/* Pulse rifle: slim housing and a long thin barrel past the fist, which is
		   the shape that tells the two arms apart at a glance. */
		push(body, housing_kind, RG_ROBOT_MAT_WEAPON, fore, S(0.135f, 0.29f, 0.155f),
		     S(0.0f, -0.16f, 0.0f), NO_ROT, fp);
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_WEAPON, fore, S(0.023f, 0.40f, 0.0f),
		     S(0.0f, -0.24f, -0.30f), rot_x(RG_PI * 0.5f), fp);
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, fore, S(0.032f, 0.18f, 0.0f),
		     S(0.0f, -0.24f, -0.08f), rot_x(RG_PI * 0.5f), fp);
		push(body, RG_PRIM_CONE, RG_ROBOT_MAT_TRIM, fore, S(0.038f, 0.07f, 0.0f),
		     S(0.0f, -0.24f, -0.52f), rot_x(-RG_PI * 0.5f), fp);
		push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, fore, S(0.023f, 0.08f, 0.0f),
		     S(0.0f, -0.24f, -0.49f), rot_x(RG_PI * 0.5f), fp);
		for (int i = 0; i < 3; ++i) {
			push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, fore, S(0.11f, 0.012f, 0.10f),
			     S(0.0f, -0.05f - 0.04f * (float)i, -0.02f), NO_ROT, fp);
		}
		push(body, RG_PRIM_BOX, RG_ROBOT_MAT_EMITTER, fore, S(0.014f, 0.014f, 0.05f),
		     S(0.055f, -0.02f, -0.06f), NO_ROT, fp | RG_PART_FLAG_EMISSIVE);
	}

	/* Hand: palm, three fingers and an opposed thumb, small but present because
	   the first-person view looks straight at them. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, hand, S(0.118f, 0.10f, 0.135f),
	     S(0.0f, -0.06f, 0.0f), NO_ROT, fp);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, hand, S(0.045f, 0.009f, 0.0f),
	     S(0.0f, 0.0f, 0.0f), NO_ROT, fp);
	for (int i = 0; i < 3; ++i) {
		float x = -0.032f + 0.032f * (float)i;

		push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, hand, S(0.014f, 0.0f, 0.0f),
		     S(x, -0.10f, -0.035f), NO_ROT, fp);
		push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, hand, S(0.03f, 0.075f, 0.03f),
		     S(x, -0.145f, -0.05f), rot_x(-0.35f), fp);
	}
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, hand, S(0.03f, 0.075f, 0.03f),
	     S(sign * 0.062f, -0.10f, 0.02f), rot_z(sign * 0.7f), fp);
}

static void leg(rg_robot_body *body, rg_side side)
{
	float sign = side == RG_SIDE_RIGHT ? 1.0f : -1.0f;
	rg_bone_id thigh = side == RG_SIDE_RIGHT ? RG_BONE_THIGH_R : RG_BONE_THIGH_L;
	rg_bone_id shin = side == RG_SIDE_RIGHT ? RG_BONE_SHIN_R : RG_BONE_SHIN_L;
	rg_bone_id foot = side == RG_SIDE_RIGHT ? RG_BONE_FOOT_R : RG_BONE_FOOT_L;

	push(body, RG_PRIM_CAPSULE, RG_ROBOT_MAT_ACTUATOR, thigh, S(0.068f, 0.34f, 0.0f),
	     S(0.0f, -0.22f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, thigh, S(0.135f, 0.30f, 0.16f),
	     S(0.0f, -0.20f, -0.02f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, thigh, S(0.03f, 0.18f, 0.10f),
	     S(sign * 0.075f, -0.16f, 0.06f), NO_ROT, 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, thigh, S(0.075f, 0.0f, 0.0f),
	     S(0.0f, -0.45f, 0.0f), NO_ROT, 0);

	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, shin, S(0.115f, 0.32f, 0.145f),
	     S(0.0f, -0.21f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, shin, S(0.048f, 0.28f, 0.0f),
	     S(0.0f, -0.19f, 0.065f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_TRIM, shin, S(0.11f, 0.014f, 0.012f),
	     S(0.0f, -0.28f, -0.082f), NO_ROT, 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, shin, S(0.058f, 0.0f, 0.0f),
	     S(0.0f, -0.45f, 0.0f), NO_ROT, 0);

	/* Foot: one sole that meets the ground along its whole length, with the ankle
	   joint standing visibly above it. Separate heel and toe blocks under a narrow
	   plate read as a hovering foot, which is the one thing a planted machine must
	   never do. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, foot, S(0.155f, 0.05f, 0.34f),
	     S(0.0f, -0.025f, -0.07f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, foot, S(0.13f, 0.012f, 0.30f),
	     S(0.0f, -0.052f, -0.07f), NO_ROT, 0);
	/* The toe: a lower wedge that shares the sole's bottom face, so the two read as
	   one casting. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, foot, S(0.145f, 0.035f, 0.10f),
	     S(0.0f, -0.0325f, -0.235f), NO_ROT, 0);
	/* The ankle: a joint you can see, not a foot fused to a shin. */
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, foot, S(0.052f, 0.09f, 0.0f),
	     S(0.0f, 0.025f, 0.01f), NO_ROT, 0);
	push(body, RG_PRIM_SPHERE, RG_ROBOT_MAT_ACTUATOR, foot, S(0.05f, 0.0f, 0.0f),
	     S(0.0f, 0.055f, 0.01f), NO_ROT, 0);
}

static void back_cannon(rg_robot_body *body)
{
	/* The mount: a bracket on the radiator spine, a trunnion across it, and two
	   capacitor drums. This is the tallest thing on the robot when stowed. */
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_BACKPOD, S(0.22f, 0.13f, 0.11f),
	     S(0.0f, 0.0f, -0.02f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_BACKPOD, S(0.042f, 0.26f, 0.0f),
	     S(0.0f, 0.01f, 0.0f), rot_z(RG_PI * 0.5f), 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_BACKPOD, S(0.05f, 0.09f, 0.14f),
	     S(0.0f, -0.02f, 0.08f), NO_ROT, 0);

	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_WEAPON, RG_BONE_CANNON_YAW, S(0.17f, 0.19f, 0.17f),
	     S(0.0f, 0.0f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_CANNON_YAW, S(0.085f, 0.30f, 0.0f),
	     S(0.0f, -0.01f, 0.0f), rot_z(RG_PI * 0.5f), 0);
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_TRIM, RG_BONE_CANNON_YAW, S(0.088f, 0.012f, 0.0f),
	     S(0.16f, -0.01f, 0.0f), rot_z(RG_PI * 0.5f), 0);

	/* The barrel: 0.95 m of it, with a shroud, a muzzle brake and vent rings. */
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_WEAPON, RG_BONE_CANNON_PITCH, S(0.058f, 0.60f, 0.0f),
	     S(0.0f, -0.46f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_HULL, RG_BONE_CANNON_PITCH, S(0.135f, 0.40f, 0.135f),
	     S(0.0f, -0.30f, 0.0f), NO_ROT, 0);
	push(body, RG_PRIM_CONE, RG_ROBOT_MAT_TRIM, RG_BONE_CANNON_PITCH, S(0.092f, 0.17f, 0.0f),
	     S(0.0f, -0.84f, 0.0f), rot_x(RG_PI), 0);
	for (int i = 0; i < 2; ++i) {
		push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_ACTUATOR, RG_BONE_CANNON_PITCH,
		     S(0.064f, 0.012f, 0.0f), S(0.0f, -0.62f + 0.07f * (float)i, 0.0f), NO_ROT, 0);
	}
	push(body, RG_PRIM_TORUS, RG_ROBOT_MAT_EMITTER, RG_BONE_CANNON_PITCH, S(0.062f, 0.016f, 0.0f),
	     S(0.0f, -0.78f, 0.0f), NO_ROT, RG_PART_FLAG_EMISSIVE);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_CANNON_PITCH, S(0.016f, 0.26f, 0.0f),
	     S(0.072f, -0.20f, 0.062f), NO_ROT, 0);
	push(body, RG_PRIM_CYLINDER, RG_ROBOT_MAT_ACTUATOR, RG_BONE_CANNON_PITCH, S(0.016f, 0.26f, 0.0f),
	     S(-0.072f, -0.20f, 0.062f), NO_ROT, 0);
	push(body, RG_PRIM_BOX, RG_ROBOT_MAT_ACTUATOR, RG_BONE_CANNON_PITCH, S(0.10f, 0.06f, 0.02f),
	     S(0.0f, -0.10f, -0.075f), NO_ROT, 0);
}

void rg_robot_body_build(rg_robot_body *body)
{
	uint16_t cursor[RG_BONE_COUNT];

	memset(body, 0, sizeof(*body));

	head(body);
	neck(body);
	spine(body);
	pelvis(body);
	arm(body, RG_SIDE_LEFT);
	arm(body, RG_SIDE_RIGHT);
	leg(body, RG_SIDE_LEFT);
	leg(body, RG_SIDE_RIGHT);
	back_cannon(body);

	memset(cursor, 0, sizeof(cursor));
	for (uint32_t i = 0; i < body->count; ++i) {
		body->per_bone[body->parts[i].bone]++;
	}
	{
		uint32_t offset = 0;

		for (int b = 0; b < RG_BONE_COUNT; ++b) {
			body->per_bone_start[b] = offset;
			offset += body->per_bone[b];
			cursor[b] = (uint16_t)body->per_bone_start[b];
		}
	}
	/* Group the table by bone so the mesh builder walks it once. */
	{
		rg_robot_part sorted[RG_ROBOT_MAX_PARTS];

		for (uint32_t i = 0; i < body->count; ++i) {
			sorted[cursor[body->parts[i].bone]++] = body->parts[i];
		}
		memcpy(body->parts, sorted, (size_t)body->count * sizeof(rg_robot_part));
	}
}

/* Conservative local AABB for one part in its bone's frame. */
static rg_aabb part_bounds(const rg_robot_part *part)
{
	rg_vec3 half;

	switch (part->kind) {
	case RG_PRIM_BOX:
		half = rg_v3_scale(part->size, 0.5f);
		break;
	case RG_PRIM_CYLINDER:
	case RG_PRIM_CONE:
		half = rg_v3(part->size.x, 0.5f * part->size.y, part->size.x);
		break;
	case RG_PRIM_CAPSULE:
		half = rg_v3(part->size.x, 0.5f * part->size.y + part->size.x, part->size.x);
		break;
	case RG_PRIM_SPHERE:
		half = rg_v3_splat(part->size.x);
		break;
	case RG_PRIM_TORUS:
	default:
		half = rg_v3(part->size.x + part->size.y, part->size.x + part->size.y,
			     part->size.x + part->size.y);
		break;
	}
	{
		/* Rotate the extents about the part's own centre: the rotation is local to
		   the part, so transforming a box built at the bone origin would move the
		   centre and claim the barrel hangs where it does not. */
		rg_aabb box = rg_aabb_from_center_half(rg_v3(0.0f, 0.0f, 0.0f), half);
		rg_aabb rotated = rg_aabb_transform(box, rg_quat_to_mat4(part->rotation));

		return rg_aabb_from_center_half(part->offset,
						rg_v3_scale(rg_aabb_extents(rotated), 0.5f));
	}
}

rg_aabb rg_robot_body_bounds(const rg_robot_body *body, const rg_transform world[RG_BONE_COUNT])
{
	rg_aabb total = rg_aabb_empty();

	for (uint32_t i = 0; i < body->count; ++i) {
		const rg_robot_part *part = &body->parts[i];
		rg_mat4 bone_matrix = rg_transform_matrix(world[part->bone]);

		total = rg_aabb_union(total, rg_aabb_transform(part_bounds(part), bone_matrix));
	}
	return total;
}

rg_aabb rg_robot_body_bone_bounds(const rg_robot_body *body, rg_bone_id bone)
{
	rg_aabb total = rg_aabb_empty();

	for (uint32_t i = 0; i < body->count; ++i) {
		if (body->parts[i].bone == (uint8_t)bone) {
			total = rg_aabb_union(total, part_bounds(&body->parts[i]));
		}
	}
	return total;
}

uint32_t rg_robot_body_highest_part(const rg_robot_body *body,
				    const rg_transform world[RG_BONE_COUNT], rg_vec3 *out_point)
{
	uint32_t best = 0xFFFFFFFFu;
	float best_y = -1e30f;

	for (uint32_t i = 0; i < body->count; ++i) {
		const rg_robot_part *part = &body->parts[i];
		rg_mat4 bone_matrix = rg_transform_matrix(world[part->bone]);
		rg_aabb box = rg_aabb_transform(part_bounds(part), bone_matrix);

		if (box.max.y > best_y) {
			best_y = box.max.y;
			best = i;
			if (out_point) {
				*out_point = rg_v3(rg_aabb_center(box).x, box.max.y, rg_aabb_center(box).z);
			}
		}
	}
	return best;
}

uint32_t rg_robot_body_material_count(const rg_robot_body *body, rg_robot_material material)
{
	uint32_t count = 0;

	for (uint32_t i = 0; i < body->count; ++i) {
		if (body->parts[i].material == material) {
			count++;
		}
	}
	return count;
}
