#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rig.h"
#include "rg_rig_anim.h"
#include "rg_robot_body.h"

/* The body table's silhouette claims, checked as numbers: every bone has
   geometry, the robot is the height it says it is, the back cannon is the
   highest point and the two forearms are not mirror images. */

static float flat_ground(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return 0.0f;
}

static void stowed_world(rg_rig *rig, rg_transform world[RG_BONE_COUNT])
{
	rg_rig_anim_state state;
	rg_rig_anim_input in;
	rg_rig_ground ground = { flat_ground, NULL };
	rg_pose pose;

	rg_rig_init(rig);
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

	rg_rig_anim_pose(rig, &state, &in, &ground, &pose);
	rg_rig_evaluate(rig, &pose, world);
}

RG_TEST(test_body_covers_every_bone)
{
	rg_robot_body body;

	rg_robot_body_build(&body);

	RG_CHECK(body.count > 100);
	RG_CHECK(body.count <= RG_ROBOT_MAX_PARTS);
	for (int b = 0; b < RG_BONE_COUNT; ++b) {
		if (body.per_bone[b] == 0) {
			printf("  bone %d has no geometry\n", b);
		}
		RG_CHECK(body.per_bone[b] > 0);
	}
	RG_CHECK_INT(rg_robot_body_material_count(&body, RG_ROBOT_MAT_HULL) >= 20, 1);
	RG_CHECK_INT(rg_robot_body_material_count(&body, RG_ROBOT_MAT_EMITTER) >= 4, 1);
}

RG_TEST(test_body_parts_are_sane)
{
	rg_robot_body body;

	rg_robot_body_build(&body);

	for (uint32_t i = 0; i < body.count; ++i) {
		const rg_robot_part *part = &body.parts[i];

		RG_CHECK(part->size.x > 0.0f);
		RG_CHECK(part->size.y >= 0.0f);
		RG_CHECK(rg_isfinite_f(part->offset.x) && rg_isfinite_f(part->offset.y) &&
			 rg_isfinite_f(part->offset.z));
		/* Nothing on the robot is longer than the back cannon's barrel; a part
		   past that is a units mistake, not a design decision. */
		RG_CHECK(part->size.y < 1.0f);
		RG_CHECK(part->size.x < 0.5f);
	}
}

RG_TEST(test_body_height_and_bulk)
{
	rg_rig rig;
	rg_transform world[RG_BONE_COUNT];
	rg_robot_body body;
	rg_aabb bounds;

	stowed_world(&rig, world);
	rg_robot_body_build(&body);
	bounds = rg_robot_body_bounds(&body, world);

	printf("  body bounds: y %.3f..%.3f x %.3f..%.3f z %.3f..%.3f\n", (double)bounds.min.y,
	       (double)bounds.max.y, (double)bounds.min.x, (double)bounds.max.x,
	       (double)bounds.min.z, (double)bounds.max.z);

	/* 1.86 m of body under a 2.33 m silhouette: the stowed cannon is the top of it,
	   which is the whole point of putting it there. */
	RG_CHECK(bounds.max.y > 1.85f);
	RG_CHECK(bounds.max.y < 2.45f);
	RG_CHECK(bounds.max.x - bounds.min.x < 0.95f);
	/* Depth includes the stowed barrel, which reaches behind the robot, so this is
	   a sanity bound rather than the body's own thickness. */
	RG_CHECK(bounds.max.z - bounds.min.z < 2.10f);
	/* It stands on the ground, not through it. */
	RG_CHECK(bounds.min.y > -0.03f);
	RG_CHECK(bounds.min.y < 0.03f);
}

RG_TEST(test_body_cannon_owns_the_silhouette)
{
	rg_rig rig;
	rg_transform world[RG_BONE_COUNT];
	rg_robot_body body;
	rg_vec3 highest;
	uint32_t index;
	uint8_t bone;

	stowed_world(&rig, world);
	rg_robot_body_build(&body);
	index = rg_robot_body_highest_part(&body, world, &highest);
	RG_CHECK(index != 0xFFFFFFFFu);
	bone = body.parts[index].bone;

	printf("  highest point %.3f m on bone %u\n", (double)highest.y, (unsigned)bone);
	/* The stowed cannon is the highest point on the robot: that is the whole
	   reason it is on the back. */
	RG_CHECK_INT(bone, RG_BONE_CANNON_PITCH);
	RG_CHECK(highest.y > 1.95f);
}

RG_TEST(test_body_forearms_are_asymmetric)
{
	rg_robot_body body;
	rg_aabb left;
	rg_aabb right;

	rg_robot_body_build(&body);
	left = rg_robot_body_bone_bounds(&body, RG_BONE_FOREARM_L);
	right = rg_robot_body_bone_bounds(&body, RG_BONE_FOREARM_R);

	/* The rifle's barrel runs past the fist, so the right forearm is longer, and
	   the emitter's housing is wider than the rifle. If these ever converge the
	   silhouette has lost the thing that makes the robot recognisable. */
	{
		float left_length = left.min.z - right.min.z;
		float right_length = right.min.z;
		float left_width = left.max.x - left.min.x;
		float right_width = right.max.x - right.min.x;

		printf("  forearm left %.2f x %.2f, right %.2f x %.2f\n", (double)left_width,
		       (double)left_length, (double)right_width, (double)right_length);
		RG_CHECK(fabsf(right_length - left_length) > 0.08f);
		RG_CHECK(left_width > right_width);
	}
}

RG_TEST(test_body_muzzles_clear_the_fists)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_transform arc;
	rg_transform pulse;
	rg_transform cannon;
	float arc_out;
	float pulse_out;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);

	arc = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_ARC_L);
	pulse = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_PULSE_R);
	cannon = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_CANNON);

	arc_out = arc.position.z - world[RG_BONE_HAND_L].position.z;
	pulse_out = pulse.position.z - world[RG_BONE_HAND_R].position.z;

	printf("  muzzle past fist: arc %.3f rifle %.3f\n", (double)arc_out, (double)pulse_out);
	RG_CHECK(arc_out < -0.20f);
	RG_CHECK(pulse_out < -0.50f);
	/* Nothing sits on the ground behind the robot where the barrel can clip it. */
	RG_CHECK(cannon.position.y > 0.4f);
}

RG_TEST(test_body_build_is_deterministic)
{
	rg_robot_body a;
	rg_robot_body b;

	rg_robot_body_build(&a);
	rg_robot_body_build(&b);

	RG_CHECK_INT(a.count, b.count);
	RG_CHECK(memcmp(a.parts, b.parts, sizeof(a.parts)) == 0);
	RG_CHECK(memcmp(a.per_bone, b.per_bone, sizeof(a.per_bone)) == 0);
}

RG_TEST(test_body_visor_faces_the_camera_in_the_showcase_pose)
{
	/* The capture scene aims the torso and raises both arms; the head must then be
	 * looking at the lens, or the frame that judges the robot shows the back of its
	 * helmet. This pins the convention down as a number instead of an eyeball. */
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_robot_body body;
	rg_vec3 cam = rg_v3(2.30f, 1.55f, 3.15f);
	rg_vec3 visor = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 normal;
	rg_vec3 to_cam;
	bool found = false;
	uint32_t i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_aim(&rig, &pose, rg_v3(0.34f, 0.02f, 1.0f));
	rg_rig_evaluate(&rig, &pose, world);
	rg_robot_body_build(&body);

	for (i = 0; i < body.count; ++i) {
		if (body.parts[i].material == RG_ROBOT_MAT_GLASS && body.parts[i].bone == RG_BONE_HEAD) {
			/* The visor sits at the head's -Z face, so that is its outward normal. */
			rg_vec3 local_face = rg_v3(0.0f, 0.0f, -1.0f);

			visor = rg_transform_point(world[RG_BONE_HEAD], body.parts[i].offset);
			normal = rg_v3_normalize(rg_transform_direction(world[RG_BONE_HEAD], local_face));
			found = true;
			break;
		}
	}
	RG_CHECK(found);
	to_cam = rg_v3_normalize(rg_v3_sub(cam, visor));
	/* Facing the camera means the visor's normal points at it: a dot product near 1.
	 * Sideways-on (a profile) is 0, and the back is negative. */
	RG_CHECK(rg_v3_dot(normal, to_cam) > 0.55f);
}
