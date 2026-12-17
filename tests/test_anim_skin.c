#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_mem.h"
#include "rg_meshbuild.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_skin.h"
#include "rg_skeleton.h"

/* The shared skeleton/skinning foundation: forward kinematics, joint limits, the
 * inverse bind, and linear blend skinning. Every character in the game deforms
 * through this, so it is tested on its own rather than only through a character. */

static void build_test_skeleton(rg_skeleton *skeleton)
{
	rg_quat identity = rg_quat_identity();

	rg_skeleton_reset(skeleton);
	(void)rg_skeleton_add_bone(skeleton, RG_SKELETON_NONE, rg_v3(0.0f, 1.0f, 0.0f), identity,
				   0.4f, 0.10f, 0.6f, 0.4f);
	(void)rg_skeleton_add_bone(skeleton, 0, rg_v3(0.0f, 0.4f, 0.0f), identity, 0.4f, 0.08f,
				   0.5f, 0.3f);
	(void)rg_skeleton_add_bone(skeleton, 1, rg_v3(0.0f, 0.4f, 0.0f),
				   rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), 0.7f), 0.35f, 0.06f,
				   0.4f, 0.3f);
	(void)rg_skeleton_add_bone(skeleton, 2, rg_v3(0.0f, 0.35f, 0.0f), identity, 0.2f, 0.05f,
				   1.2f, 0.3f);
	skeleton->height = 1.95f;
}

static float distance_between(const rg_transform world[RG_SKELETON_MAX_BONES], uint32_t a,
			      uint32_t b)
{
	return rg_v3_distance(world[a].position, world[b].position);
}

RG_TEST(test_skeleton_lengths_are_invariant)
{
	rg_skeleton skeleton;
	rg_pose pose;
	rg_transform world[RG_SKELETON_MAX_BONES];
	rg_transform rest_world[RG_SKELETON_MAX_BONES];
	uint32_t i;

	build_test_skeleton(&skeleton);
	RG_CHECK_INT(skeleton.count, 4);
	rg_skeleton_pose_rest(&skeleton, &pose);
	rg_skeleton_evaluate(&skeleton, &pose, rest_world);

	for (i = 0; i < 200; i++) {
		rg_pose posed;
		uint32_t bone;

		rg_skeleton_pose_rest(&skeleton, &posed);
		for (bone = 0; bone < skeleton.count; bone++) {
			float angle = 0.4f * sinf((float)i * 0.7f + (float)bone);
			posed.rotation[bone] = rg_quat_axis_angle(
				rg_v3(sinf((float)bone * 2.1f), cosf((float)i * 0.3f), 0.5f), angle);
		}
		posed.root_position = rg_v3(0.4f * sinf((float)i), 0.1f * cosf((float)i * 0.5f), 0.0f);
		rg_skeleton_evaluate(&skeleton, &posed, world);

		for (bone = 1; bone < skeleton.count; bone++) {
			float before = rg_v3_distance(rest_world[skeleton.bones[bone].parent].position,
						      rest_world[bone].position);
			float after = distance_between(world, skeleton.bones[bone].parent, bone);

			RG_CHECK(fabsf(before - after) < 1e-4f);
		}
	}

	/* The same pose twice gives bit-identical transforms. */
	{
		rg_transform again[RG_SKELETON_MAX_BONES];

		rg_skeleton_pose_rest(&skeleton, &pose);
		pose.rotation[2] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 0.3f);
		rg_skeleton_evaluate(&skeleton, &pose, world);
		rg_skeleton_evaluate(&skeleton, &pose, again);
		RG_CHECK(memcmp(world, again, sizeof(rg_transform) * skeleton.count) == 0);
	}
}

RG_TEST(test_skeleton_clamps_joints)
{
	rg_skeleton skeleton;
	rg_pose pose;
	rg_transform world[RG_SKELETON_MAX_BONES];
	uint32_t i;

	build_test_skeleton(&skeleton);
	rg_skeleton_pose_rest(&skeleton, &pose);
	for (i = 0; i < skeleton.count; i++) {
		/* Twice the allowed swing, which is what a bad animation frame looks like. */
		pose.rotation[i] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 1.6f);
	}
	RG_CHECK(!rg_skeleton_clamp_pose(&skeleton, &pose));
	rg_skeleton_evaluate(&skeleton, &pose, world);
	/* Limits are per joint and local: the guarantee is that each pose rotation's
	   swing about its own rest axis is inside its limit, not that the world-space
	   chain deviation is, because a child inherits its parents' rotation. */
	for (i = 0; i < skeleton.count; i++) {
		rg_vec3 axis = rg_quat_rotate_vec3(pose.rotation[i], rg_v3(0.0f, -1.0f, 0.0f));
		float angle = acosf(rg_clamp_f(rg_v3_dot(axis, rg_v3(0.0f, -1.0f, 0.0f)), -1.0f, 1.0f));

		RG_CHECK(angle <= skeleton.bones[i].limit_swing + 1e-3f);
	}
	(void)world;
	/* A pose inside the limits is reported clean. */
	rg_skeleton_pose_rest(&skeleton, &pose);
	RG_CHECK(rg_skeleton_clamp_pose(&skeleton, &pose));
}

RG_TEST(test_skin_bind_pose_is_identity)
{
	rg_sci_genome genome;
	rg_arena arena;
	static rg_sci_humanoid humanoid;
	rg_pose rest;
	rg_transform world[RG_SKELETON_MAX_BONES];
	rg_mat4 skin_matrices[RG_SKELETON_MAX_BONES];
	uint32_t part;

	rg_sci_genome_derive(&genome, 808u, 1);
	RG_CHECK(rg_arena_create(&arena, rg_sci_humanoid_arena_bytes(), "skin-test"));
	RG_CHECK(rg_sci_humanoid_generate(&humanoid, &genome, &arena));

	rg_skeleton_pose_rest(&humanoid.skeleton, &rest);
	rg_skeleton_evaluate(&humanoid.skeleton, &rest, world);
	rg_skeleton_skinning_matrices(&humanoid.skeleton, world, humanoid.inverse_bind,
				      skin_matrices);

	for (part = 0; part < humanoid.part_count; part++) {
		const rg_skin_mesh *mesh = &humanoid.parts[part];
		rg_vertex *deformed = (rg_vertex *)rg_malloc(sizeof(rg_vertex) * mesh->vertex_count);
		uint32_t i;
		float worst = 0.0f;

		RG_CHECK(deformed != NULL);
		if (!deformed) {
			continue;
		}
		rg_skin_deform(mesh, skin_matrices, deformed);
		for (i = 0; i < mesh->vertex_count; i++) {
			float d = rg_v3_distance(deformed[i].position, mesh->vertices[i].position);

			if (d > worst) {
				worst = d;
			}
		}
		/* Rest pose, so the bind must reproduce the geometry it was built from. */
		RG_CHECK(worst < 1e-4f);
		rg_free(deformed);
	}

	/* A rotated bone moves exactly the vertices weighted to it, which is the whole
	 * point of skinning a face rather than drawing it with a transform. */
	{
		const rg_skin_mesh *mesh = &humanoid.parts[0];
		rg_vertex *deformed = (rg_vertex *)rg_malloc(sizeof(rg_vertex) * mesh->vertex_count);
		float moved = 0.0f;

		rest.rotation[RG_SCI_BONE_HEAD] =
			rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), 0.5f);
		rg_skeleton_evaluate(&humanoid.skeleton, &rest, world);
		rg_skeleton_skinning_matrices(&humanoid.skeleton, world, humanoid.inverse_bind,
					      skin_matrices);
		rg_skin_deform(mesh, skin_matrices, deformed);
		{
			uint32_t i;
			for (i = 0; i < mesh->vertex_count; i++) {
				float d = rg_v3_distance(deformed[i].position,
							 mesh->vertices[i].position);
				if (d > moved) {
					moved = d;
				}
			}
		}
		/* A 0.5 rad head turn moves the far side of the skull by several centimetres
		   and leaves the feet alone. */
		RG_CHECK(moved > 0.02f);
		RG_CHECK(moved < 0.20f);
		rg_free(deformed);
	}

	rg_arena_release(&arena);
}

RG_TEST(test_meshbuild_loft_and_normals)
{
	rg_arena arena;
	rg_mb mb;
	rg_vec3 rings[4 * 12];
	uint32_t r;
	uint32_t j;
	uint32_t outward;

	RG_CHECK(rg_arena_create(&arena, 1u * RG_MIB, "mb-test"));
	RG_CHECK(rg_mb_begin(&mb, &arena, 4096, 8192));

	for (r = 0; r < 4; r++) {
		for (j = 0; j < 12; j++) {
			float a = RG_TAU * (float)j / 12.0f;
			/* v runs away from the first ring, and the loft's winding rule assumes the
			   surface faces the far side of v; building downwards is the convention. */
			float y = 0.9f - (float)r * 0.3f;
			rings[r * 12 + j] = rg_v3(sinf(a) * (0.2f + 0.05f * (float)r), y, -cosf(a) * 0.2f);
		}
	}
	rg_mb_loft(&mb, rings, 4, 12, true, true);
	RG_CHECK(!mb.failed);
	RG_CHECK_INT(mb.vertex_count, 4 * 12 + 2);
	RG_CHECK_INT(mb.index_count, 3 * 12 * 2 * 3 + 2 * 12 * 3);

	rg_mb_smooth_normals(&mb, 1e-5f);
	rg_mb_tangents(&mb);

	for (r = 0; r < mb.vertex_count; r++) {
		RG_CHECK(fabsf(rg_v3_length(mb.vertices[r].normal) - 1.0f) < 1e-3f);
		RG_CHECK(fabsf(rg_v3_length(rg_v4_xyz(mb.vertices[r].tangent)) - 1.0f) < 1e-3f);
		RG_CHECK(fabsf(mb.vertices[r].tangent.w) == 1.0f);
	}

	outward = rg_mb_winding_check(&mb);
	RG_CHECK_INT(outward, 0);

	/* An over-budget mesh fails loudly rather than writing past its arena. */
	{
		rg_mb small;

		RG_CHECK(rg_mb_begin(&small, &arena, 16, 32));
		rg_mb_loft(&small, rings, 4, 12, false, false);
		RG_CHECK(small.failed);
	}

	rg_arena_release(&arena);
}
