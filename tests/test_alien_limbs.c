/* A limb must hang from its body: the joints the limb is made of have to sit
 * within the limb's own reach of the joint it is anchored to, and every joint a
 * vertex is weighted to has to exist in the skeleton. A limb that floats beside
 * the torso with a hard-cut end is one of these failing, and it is invisible to
 * "indices in range, normals unit" checks. */
#include "alien/rg_alien.h"
#include <stdio.h>

#include "harness.h"

RG_TEST(test_alien_limbs_reach_from_their_anchor)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_genome genome;
			rg_alien_skeleton skeleton;

			rg_alien_genome_variant(species, 5150u, variant, &genome);
			rg_alien_skeleton_build(&genome, &skeleton);

			for (uint32_t limb_index = 0; limb_index < skeleton.limb_count; limb_index++) {
				const rg_alien_limb *limb = &skeleton.limbs[limb_index];
				rg_vec3 anchor = skeleton.joint_rest[limb->anchor];
				rg_vec3 shoulder = skeleton.joint_rest[limb->upper];
				rg_vec3 tip = skeleton.joint_rest[limb->tip];
				float reach = limb->upper_length + limb->lower_length;

				/* The shoulder sits on the trunk, and the limb hangs from the
				 * shoulder by no more than its own two bones. A limb that fails
				 * either is the floating limb, and it renders as a column beside
				 * the body with a hard-cut end. */
				if (rg_v3_distance(anchor, shoulder) >
				    skeleton.body_radius * 1.30f + 0.02f) {
					printf("anchor far: species %u var %u limb %u "
					       "d %.2f r %.2f off %.2f\n",
					       species, variant, limb_index,
					       (double)rg_v3_distance(anchor, shoulder),
					       (double)skeleton.body_radius,
					       (double)rg_v3_length(limb->anchor_offset));
				}
				RG_CHECK(rg_v3_distance(anchor, shoulder) <=
					 skeleton.body_radius * 1.30f + 0.02f);
				RG_CHECK(rg_v3_distance(shoulder, tip) <= reach * 1.05f + 0.02f);
				RG_CHECK(limb->anchor < skeleton.joint_count);
				RG_CHECK(limb->upper < skeleton.joint_count);
				RG_CHECK(limb->lower < skeleton.joint_count);
				RG_CHECK(limb->tip < skeleton.joint_count);
			}
		}
	}
}

/* The mesh must not reference joints the skeleton does not have: skinning indexes
 * a palette with these without a range check. */
RG_TEST(test_alien_mesh_weights_name_live_joints)
{
	rg_arena arena;

	RG_CHECK(rg_arena_create(&arena, 256u * RG_MIB, "alien weight check"));
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_genome genome;
			rg_alien_skeleton skeleton;
			rg_alien_mesh mesh;

			rg_alien_genome_variant(species, 5150u, variant, &genome);
			rg_alien_skeleton_build(&genome, &skeleton);
			if (!rg_alien_mesh_build(&arena, &genome, 0u, &mesh)) {
				RG_CHECK(false);
				continue;
			}
			for (uint32_t i = 0; i < mesh.vertex_count; i++) {
				const rg_alien_skin *skin = &mesh.skin[i];

				for (uint32_t k = 0; k < 4; k++) {
					if (skin->weight[k] > 0.0001f) {
						RG_CHECK(skin->joint[k] < skeleton.joint_count);
					}
				}
			}
			rg_arena_reset(&arena);
		}
	}
	rg_arena_release(&arena);
}
