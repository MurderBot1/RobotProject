/* The jaw has to be part of the head. A jaw built as its own cone, floating
 * under the snout with a gap behind it, is invisible to "indices in range"
 * checks and to the skeleton, which only knows where the joint is. */
#include "alien/rg_alien.h"
#include "harness.h"

static void joint_bounds(const rg_alien_mesh *mesh, uint16_t joint, rg_vec3 *min,
			 rg_vec3 *max, uint32_t *count)
{
	*count = 0;
	*min = rg_v3(1e9f, 1e9f, 1e9f);
	*max = rg_v3(-1e9f, -1e9f, -1e9f);
	for (uint32_t i = 0; i < mesh->vertex_count; i++) {
		const rg_alien_skin *skin = &mesh->skin[i];
		uint16_t best = skin->joint[0];
		float best_weight = skin->weight[0];

		for (uint32_t k = 1; k < 4; k++) {
			if (skin->weight[k] > best_weight) {
				best_weight = skin->weight[k];
				best = skin->joint[k];
			}
		}
		if (best != joint) {
			continue;
		}
		{
			const rg_vec3 p = mesh->vertices[i].position;

			min->x = p.x < min->x ? p.x : min->x;
			min->y = p.y < min->y ? p.y : min->y;
			min->z = p.z < min->z ? p.z : min->z;
			max->x = p.x > max->x ? p.x : max->x;
			max->y = p.y > max->y ? p.y : max->y;
			max->z = p.z > max->z ? p.z : max->z;
		}
		(*count)++;
	}
}

RG_TEST(test_alien_jaw_is_joined_to_the_skull)
{
	rg_arena arena;

	RG_CHECK(rg_arena_create(&arena, 256u * RG_MIB, "alien jaw check"));
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_genome genome;
			rg_alien_skeleton skeleton;
			rg_alien_mesh mesh;
			rg_vec3 skull_min;
			rg_vec3 skull_max;
			rg_vec3 jaw_min;
			rg_vec3 jaw_max;
			uint32_t skull_count;
			uint32_t jaw_count;
			float depth;

			rg_alien_genome_variant(species, 5150u, variant, &genome);
			rg_alien_skeleton_build(&genome, &skeleton);
			if (!rg_alien_mesh_build(&arena, &genome, 0u, &mesh)) {
				RG_CHECK(false);
				continue;
			}
			joint_bounds(&mesh, skeleton.head_joint, &skull_min, &skull_max,
				     &skull_count);
			joint_bounds(&mesh, skeleton.jaw_joint, &jaw_min, &jaw_max,
				     &jaw_count);
			RG_CHECK(skull_count > 0u);
			RG_CHECK(jaw_count > 0u);
			/* How far the back of the jaw reaches into the skull, along the
			 * body axis. Negative means a gap between the two pieces. */
			depth = skull_max.z - jaw_max.z;
			RG_CHECK(depth > 0.0f);
			/* A jaw narrower than most of the snout is the cone that pokes out
			 * under the chin instead of a mouth. */
			RG_CHECK(jaw_max.x - jaw_min.x >
				 (skull_max.x - skull_min.x) * 0.70f);
			RG_CHECK(jaw_min.y < skull_max.y && jaw_max.y > skull_min.y);
			RG_CHECK(jaw_min.x < skull_max.x && jaw_max.x > skull_min.x);
			rg_arena_reset(&arena);
		}
	}
	rg_arena_release(&arena);
}
