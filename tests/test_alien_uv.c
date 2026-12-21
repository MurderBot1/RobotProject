/* A hide is a texture in UV space laid over a body in metres. Where the two
 * disagree the cells stretch: the trunk's UV runs four times further along the
 * body than around it, which is why the torso read as stacked ribbons.
 *
 * Measured per triangle: the world-space size of one UV unit in U and in V.
 * Their ratio is the anisotropy, and a hide wants it near one. */
#include "alien/rg_alien.h"
#include <math.h>
#include <stdlib.h>

#include "harness.h"

static int compare_float(const void *a, const void *b)
{
	float fa = *(const float *)a;
	float fb = *(const float *)b;

	if (fa < fb) {
		return -1;
	}
	return fa > fb ? 1 : 0;
}

/* True when the triangle belongs to the trunk rather than to a limb, head or
 * jaw, so the measurement is of the body's own unwrap. */
static bool on_trunk(const rg_alien_mesh *mesh, const rg_alien_skeleton *skeleton, uint32_t index)
{
	const rg_alien_skin *skin;

	if (index >= mesh->vertex_count) {
		return false;
	}
	skin = &mesh->skin[index];
	for (uint32_t k = 0; k < 4u; k++) {
		uint16_t joint = skin->joint[k];

		if (skin->weight[k] < 0.5f || joint >= skeleton->joint_count) {
			continue;
		}
		return skeleton->joints[joint].kind == RG_ALIEN_JOINT_SPINE ||
		       skeleton->joints[joint].kind == RG_ALIEN_JOINT_ROOT;
	}
	return false;
}

RG_TEST(test_alien_trunk_uv_is_isotropic)
{
	enum { MAX_SAMPLES = 60000 };
	static float anisotropy[MAX_SAMPLES];
	rg_arena arena;

	RG_CHECK(rg_arena_create(&arena, 256u * RG_MIB, "alien uv check"));
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_genome genome;
		rg_alien_skeleton skeleton;
		rg_alien_mesh mesh;
		uint32_t used = 0;
		float median;
		float stretched;

		rg_alien_genome_variant(species, 5150u, 0u, &genome);
		rg_alien_skeleton_build(&genome, &skeleton);
		if (!rg_alien_mesh_build(&arena, &genome, 0u, &mesh)) {
			RG_CHECK(false);
			continue;
		}
		for (uint32_t i = 0; i + 2u < mesh.index_count; i += 3u) {
			uint32_t ia = mesh.indices[i];
			uint32_t ib = mesh.indices[i + 1u];
			uint32_t ic = mesh.indices[i + 2u];
			rg_vec3 e1;
			rg_vec3 e2;
			rg_vec2 d1;
			rg_vec2 d2;
			float determinant;
			rg_vec3 tangent;
			rg_vec3 bitangent;
			float along;
			float around;
			float ratio;

			if (!on_trunk(&mesh, &skeleton, ia) || !on_trunk(&mesh, &skeleton, ib) ||
			    !on_trunk(&mesh, &skeleton, ic)) {
				continue;
			}
			e1 = rg_v3_sub(mesh.vertices[ib].position, mesh.vertices[ia].position);
			e2 = rg_v3_sub(mesh.vertices[ic].position, mesh.vertices[ia].position);
			d1 = rg_v2_sub(mesh.vertices[ib].uv, mesh.vertices[ia].uv);
			d2 = rg_v2_sub(mesh.vertices[ic].uv, mesh.vertices[ia].uv);
			determinant = d1.x * d2.y - d1.y * d2.x;
			if (fabsf(determinant) < 1e-9f) {
				continue;
			}
			/* World size of one UV unit along U and along V. */
			tangent = rg_v3_scale(
				rg_v3_sub(rg_v3_scale(e1, d2.y), rg_v3_scale(e2, d1.y)),
				1.0f / determinant);
			bitangent = rg_v3_scale(
				rg_v3_sub(rg_v3_scale(e2, d1.x), rg_v3_scale(e1, d2.x)),
				1.0f / determinant);
			along = rg_v3_length(tangent);
			around = rg_v3_length(bitangent);
			if (along < 1e-6f || around < 1e-6f) {
				continue;
			}
			ratio = along > around ? along / around : around / along;
			if (used < MAX_SAMPLES) {
				anisotropy[used++] = ratio;
			}
		}
		RG_CHECK(used > 100u);
		qsort(anisotropy, used, sizeof(float), compare_float);
		median = anisotropy[used / 2u];
		stretched = 0.0f;
		for (uint32_t i = 0; i < used; i++) {
			if (anisotropy[i] > 3.0f) {
				stretched += 1.0f;
			}
		}
		printf(" uv sp %u median %d stretched %d ", species, (int)(median * 100.0f),
		       (int)(stretched * 100.0f / (float)used));
		/* The median is what measures the hide: a texture that runs four times
		 * further along the trunk than around it draws bands, not scales, and
		 * before this fix the median was 4.65 to 7.71 on every species.
		 *
		 * The bound is on the *fraction* above 3.0 rather than a percentile
		 * because the worst triangles are the tapered ends and cap fans, where a
		 * ring's UV span collapses towards zero and the ratio stops meaning
		 * anything. That was measured, not assumed: centring the cap UVs made no
		 * difference to the tail, which is why the tail is bounded instead of
		 * being used as the measurement. Measured 3% to 15% of trunk triangles
		 * on the current build, so the bound is a fifth of them. */
		RG_CHECK(median < 1.6f);
		RG_CHECK(stretched * 5.0f < (float)used);
		rg_arena_reset(&arena);
	}
	rg_arena_release(&arena);
}
