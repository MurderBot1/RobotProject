#include <math.h>
#include <string.h>

#include "harness.h"
#include "rg_alien.h"

static bool vertex_is_finite(rg_alien_vertex v)
{
	return rg_isfinite_f(v.position.x) && rg_isfinite_f(v.position.y) &&
	       rg_isfinite_f(v.position.z) && rg_isfinite_f(v.normal.x) &&
	       rg_isfinite_f(v.normal.y) && rg_isfinite_f(v.normal.z) &&
	       rg_isfinite_f(v.uv.x) && rg_isfinite_f(v.uv.y) &&
	       rg_isfinite_f(v.tangent.w);
}

RG_TEST(test_alien_mesh_builds_every_species_and_lod)
{
	rg_arena arena;
	uint32_t triangle_counts[3] = { 0, 0, 0 };
	uint32_t checked = 0;

	RG_CHECK(rg_arena_create(&arena, 256u * RG_MIB, "alien mesh test"));
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_genome genome;
			uint32_t previous_triangles = 0xFFFFFFFFu;

			rg_alien_genome_variant(species, 991u, variant, &genome);
			for (uint32_t lod = 0; lod < 3; lod++) {
				rg_alien_mesh mesh;
				bool built;

				rg_arena_reset(&arena);
				built = rg_alien_mesh_build(&arena, &genome, lod, &mesh);
				RG_CHECK(built);
				if (!built) {
					continue;
				}
				RG_CHECK(mesh.vertex_count > 0);
				RG_CHECK(mesh.index_count >= 3);
				RG_CHECK(mesh.index_count % 3u == 0);
				RG_CHECK(mesh.lod == lod);
				RG_CHECK(mesh.species == species);
				RG_CHECK(mesh.variant == variant);
				checked++;

				for (uint32_t i = 0; i < mesh.index_count; i++) {
					if (mesh.indices[i] >= mesh.vertex_count) {
						RG_CHECK(false);
						break;
					}
				}
				{
					uint32_t bad_normals = 0;
					uint32_t bad_tangents = 0;
					uint32_t bad_weights = 0;
					uint32_t unreachable = 0;

					rg_alien_skeleton skeleton;
					rg_alien_skeleton_build(&genome, &skeleton);

					for (uint32_t i = 0; i < mesh.vertex_count; i++) {
						float length = rg_v3_length(mesh.vertices[i].normal);
						float weight_sum = mesh.skin[i].weight[0] +
								   mesh.skin[i].weight[1] +
								   mesh.skin[i].weight[2] +
								   mesh.skin[i].weight[3];

						if (!vertex_is_finite(mesh.vertices[i])) {
							RG_CHECK(false);
							break;
						}
						if (fabsf(length - 1.0f) > 0.002f) {
							bad_normals++;
						}
						if (fabsf(fabsf(mesh.vertices[i].tangent.w) - 1.0f) > 0.002f) {
							bad_tangents++;
						}
						if (fabsf(weight_sum - 1.0f) > 0.002f) {
							bad_weights++;
						}
						for (uint32_t k = 0; k < 4; k++) {
							if (mesh.skin[i].weight[k] > 0.0f &&
							    mesh.skin[i].joint[k] >= skeleton.joint_count) {
								unreachable++;
							}
						}
					}
					RG_CHECK_INT(bad_normals, 0);
					RG_CHECK_INT(bad_tangents, 0);
					RG_CHECK_INT(bad_weights, 0);
					RG_CHECK_INT(unreachable, 0);
				}
				{
					float size = rg_v3_distance(mesh.bounds_min, mesh.bounds_max);

					RG_CHECK(size > 0.05f);
					RG_CHECK(rg_isfinite_f(size));
				}
				if (lod == 0) {
					triangle_counts[0] += mesh.index_count / 3u;
				} else if (lod == 1) {
					triangle_counts[1] += mesh.index_count / 3u;
				} else {
					triangle_counts[2] += mesh.index_count / 3u;
				}
				if (previous_triangles != 0xFFFFFFFFu) {
					RG_CHECK(mesh.index_count / 3u < previous_triangles);
				}
				previous_triangles = mesh.index_count / 3u;
			}
		}
	}
	rg_arena_release(&arena);

	RG_CHECK(checked == RG_ALIEN_SPECIES_COUNT * RG_ALIEN_MORPH_VARIANTS * 3u);
	/* Every creature has to be worth looking at: a LOD0 in the thousands of
	 * triangles, and the lower levels a fraction of it. */
	RG_CHECK(triangle_counts[0] > 3000u * RG_ALIEN_SPECIES_COUNT);
	RG_CHECK(triangle_counts[1] < triangle_counts[0]);
	RG_CHECK(triangle_counts[2] < triangle_counts[1]);
}

RG_TEST(test_alien_mesh_is_reproducible)
{
	rg_arena arena;
	rg_alien_genome genome;
	rg_alien_mesh first;
	rg_alien_mesh second;

	RG_CHECK(rg_arena_create(&arena, 64u * RG_MIB, "alien mesh repeat"));
	rg_alien_genome_variant(RG_ALIEN_SPECIES_TITAN, 77u, 2u, &genome);

	RG_CHECK(rg_alien_mesh_build(&arena, &genome, 0, &first));
	RG_CHECK(rg_alien_mesh_build(&arena, &genome, 0, &second));
	RG_CHECK_INT(first.vertex_count, second.vertex_count);
	RG_CHECK_INT(first.index_count, second.index_count);
	RG_CHECK(memcmp(first.indices, second.indices,
			(size_t)first.index_count * sizeof(uint32_t)) == 0);
	RG_CHECK(memcmp(first.vertices, second.vertices,
			(size_t)first.vertex_count * sizeof(rg_alien_vertex)) == 0);
	rg_arena_release(&arena);
}

RG_TEST(test_alien_skeleton_hierarchy_is_sound)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_genome genome;
		rg_alien_skeleton skeleton;

		rg_alien_genome_make(species, 500u + species, &genome);
		rg_alien_skeleton_build(&genome, &skeleton);

		RG_CHECK(skeleton.joint_count > 4);
		RG_CHECK(skeleton.joint_count <= RG_ALIEN_MAX_JOINTS);
		RG_CHECK(skeleton.limb_count <= RG_ALIEN_MAX_LIMBS);
		RG_CHECK(skeleton.head_joint < skeleton.joint_count);
		RG_CHECK(skeleton.jaw_joint < skeleton.joint_count);
		if (genome.locomotion != RG_ALIEN_LOCOMOTION_SLITHER) {
			RG_CHECK(skeleton.stride_length > 0.0f);
		}
		RG_CHECK(skeleton.hip_height > 0.0f);

		for (uint32_t i = 0; i < skeleton.joint_count; i++) {
			RG_CHECK(skeleton.joints[i].parent <= i);
			RG_CHECK(skeleton.joints[i].parent < skeleton.joint_count);
			RG_CHECK(skeleton.joints[i].radius > 0.0f);
		}
		for (uint32_t i = 0; i < skeleton.limb_count; i++) {
			const rg_alien_limb *limb = &skeleton.limbs[i];

			RG_CHECK(limb->upper < skeleton.joint_count);
			RG_CHECK(limb->lower < skeleton.joint_count);
			RG_CHECK(limb->tip < skeleton.joint_count);
			RG_CHECK(limb->upper < limb->lower && limb->lower < limb->tip);
			RG_CHECK(limb->phase >= -0.1f && limb->phase <= 0.6f);
		}
		if (skeleton.tail_count > 0) {
			RG_CHECK(skeleton.tail_first < skeleton.joint_count);
			RG_CHECK(skeleton.tail_first + skeleton.tail_count <= skeleton.joint_count);
		}
		if (genome.locomotion == RG_ALIEN_LOCOMOTION_FLY) {
			RG_CHECK(skeleton.wing_count == 2);
			RG_CHECK(skeleton.wing_limb[0] < skeleton.limb_count);
			RG_CHECK(skeleton.wing_limb[1] < skeleton.limb_count);
		}
	}
}

RG_TEST(test_alien_surface_describes_material)
{
	rg_alien_genome genome;
	rg_alien_surface surface;

	rg_alien_genome_make(RG_ALIEN_SPECIES_BURROWER, 31u, &genome);
	rg_alien_surface_from_genome(&genome, &surface);
	RG_CHECK(surface.roughness > 0.0f && surface.roughness <= 1.0f);
	RG_CHECK(surface.metallic >= 0.0f && surface.metallic <= 1.0f);
	RG_CHECK(surface.pattern_scale > 0.0f);
	RG_CHECK(rg_v3_length(surface.skin_albedo) > 0.01f);
	RG_CHECK(rg_v3_length(surface.accent) > 0.01f);
	RG_CHECK(surface.pattern_seed != 0u);
}
