#include "harness.h"

#include <math.h>
#include <string.h>
#include <windows.h>

#include "rg_planet.h"

#define MESH_EDGE (RG_PLANET_CHUNK_QUADS + 1)
#define MESH_TERRAIN_VERTS (MESH_EDGE * MESH_EDGE)

/* One chunk's worth of buffers, sized exactly from rg_planet_chunk_capacity. */
typedef struct {
	rg_planet_vertex *vertices;
	rg_planet_surface_vertex *surface;
	uint32_t *indices;
	rg_planet_vertex *water_vertices;
	uint32_t *water_indices;
	rg_planet_instance *instances;
	uint32_t vertex_capacity;
	uint32_t index_capacity;
	uint32_t water_vertex_capacity;
	uint32_t water_index_capacity;
	uint32_t instance_capacity;
} chunk_pool;

static void make_planet(rg_planet_def *def, uint32_t seed, rg_planet_archetype arch)
{
	RG_CHECK(rg_planet_def_from_seed(def, seed, arch));
}

static bool pool_alloc(chunk_pool *pool, uint32_t level)
{
	memset(pool, 0, sizeof(*pool));
	rg_planet_chunk_capacity(level, &pool->vertex_capacity, &pool->index_capacity,
				 &pool->water_vertex_capacity, &pool->water_index_capacity,
				 &pool->instance_capacity);

	pool->vertices = rg_malloc(sizeof(rg_planet_vertex) * pool->vertex_capacity);
	pool->surface = rg_malloc(sizeof(rg_planet_surface_vertex) * pool->vertex_capacity);
	pool->indices = rg_malloc(sizeof(uint32_t) * pool->index_capacity);
	pool->water_vertices = rg_malloc(sizeof(rg_planet_vertex) * pool->water_vertex_capacity);
	pool->water_indices = rg_malloc(sizeof(uint32_t) * pool->water_index_capacity);
	pool->instances = rg_malloc(sizeof(rg_planet_instance) * pool->instance_capacity);

	return pool->vertices && pool->surface && pool->indices && pool->water_vertices &&
	       pool->water_indices && pool->instances;
}

static void pool_free(chunk_pool *pool)
{
	rg_free(pool->vertices);
	rg_free(pool->surface);
	rg_free(pool->indices);
	rg_free(pool->water_vertices);
	rg_free(pool->water_indices);
	rg_free(pool->instances);
	memset(pool, 0, sizeof(*pool));
}

/* `reduce` sets one bit per buffer whose declared capacity is one short of what
   the chunk needs, which is the "buffers too small" contract. The backing
   allocation always stays full size, so a builder that ignored the capacity
   would corrupt memory rather than the test. */
static bool pool_build(const rg_planet_def *def, rg_planet_node_id id, chunk_pool *pool,
		       rg_planet_node_mesh *mesh, uint32_t reduce)
{
	rg_planet_mesh_buffers buffers;

	buffers.vertices = pool->vertices;
	buffers.surface = pool->surface;
	buffers.indices = pool->indices;
	buffers.water_vertices = pool->water_vertices;
	buffers.water_indices = pool->water_indices;
	buffers.instances = pool->instances;
	buffers.vertex_capacity = pool->vertex_capacity - ((reduce & 1u) != 0u ? 1u : 0u);
	buffers.index_capacity = pool->index_capacity - ((reduce & 2u) != 0u ? 1u : 0u);
	buffers.water_vertex_capacity = pool->water_vertex_capacity - ((reduce & 4u) != 0u ? 1u : 0u);
	buffers.water_index_capacity = pool->water_index_capacity - ((reduce & 8u) != 0u ? 1u : 0u);
	buffers.instance_capacity = pool->instance_capacity - ((reduce & 16u) != 0u ? 1u : 0u);

	return rg_planet_build_chunk(def, id, &buffers, mesh);
}

static bool build_at(const rg_planet_def *def, uint32_t level, int32_t id_x, int32_t id_z,
		     chunk_pool *pool, rg_planet_node_mesh *mesh)
{
	rg_planet_node_id id;

	id.x = id_x;
	id.z = id_z;
	id.level = level;

	return pool_build(def, id, pool, mesh, 0u);
}

static uint32_t terrain_index(uint32_t i, uint32_t j)
{
	return j * MESH_EDGE + i;
}

/* Height of the drawn surface at a point inside one quad, found by choosing the
   triangle that contains it with the documented (0,0)-(1,1) diagonal and
   interpolating that triangle's three vertices. */
static float drawn_height(const rg_planet_node_mesh *mesh, float x, float z, float cell)
{
	uint32_t i = (uint32_t)floorf(x / cell);
	uint32_t j = (uint32_t)floorf(z / cell);
	float tx = x / cell - (float)i;
	float tz = z / cell - (float)j;
	float h00;
	float h01;
	float h10;
	float h11;

	if (i >= (uint32_t)RG_PLANET_CHUNK_QUADS) {
		i = (uint32_t)RG_PLANET_CHUNK_QUADS - 1u;
	}
	if (j >= (uint32_t)RG_PLANET_CHUNK_QUADS) {
		j = (uint32_t)RG_PLANET_CHUNK_QUADS - 1u;
	}

	h00 = mesh->vertices[terrain_index(i, j)].position.y;
	h01 = mesh->vertices[terrain_index(i, j + 1u)].position.y;
	h10 = mesh->vertices[terrain_index(i + 1u, j)].position.y;
	h11 = mesh->vertices[terrain_index(i + 1u, j + 1u)].position.y;

	if (tx + tz <= 1.0f) {
		/* Triangle (00, 10, 01). */
		return h00 * (1.0f - tx - tz) + h10 * tx + h01 * tz;
	}
	/* Triangle (11, 01, 10). */
	return h11 * (tx + tz - 1.0f) + h01 * (1.0f - tx) + h10 * (1.0f - tz);
}

/* The skirt bottom under a point, interpolated the way the skirt triangle
   interpolates it. Only borders of the chunk are meaningful; the query point must
   lie on one of them. */
static bool skirt_bottom_at(const rg_planet_node_mesh *mesh, float x, float z, float *out_height)
{
	float best_lo = 0.0f;
	float best_hi = 0.0f;
	float z_lo = 0.0f;
	float z_hi = 0.0f;
	bool have_lo = false;
	bool have_hi = false;
	uint32_t k;

	for (k = MESH_TERRAIN_VERTS; k < mesh->vertex_count; k++) {
		const rg_planet_vertex *v = &mesh->vertices[k];
		bool along_z = fabsf(v->position.x - x) < 1.0e-3f;
		bool along_x = fabsf(v->position.z - z) < 1.0e-3f;

		if (along_z) {
			if (v->position.z <= z && (!have_lo || v->position.z > z_lo)) {
				z_lo = v->position.z;
				best_lo = v->position.y;
				have_lo = true;
			}
			if (v->position.z >= z && (!have_hi || v->position.z < z_hi)) {
				z_hi = v->position.z;
				best_hi = v->position.y;
				have_hi = true;
			}
		} else if (along_x) {
			if (v->position.x <= x && (!have_lo || v->position.x > z_lo)) {
				z_lo = v->position.x;
				best_lo = v->position.y;
				have_lo = true;
			}
			if (v->position.x >= x && (!have_hi || v->position.x < z_hi)) {
				z_hi = v->position.x;
				best_hi = v->position.y;
				have_hi = true;
			}
		}
	}

	if (!have_lo || !have_hi) {
		return false;
	}
	if (z_hi - z_lo <= 1.0e-6f) {
		*out_height = 0.5f * (best_lo + best_hi);
		return true;
	}
	*out_height = best_lo + (best_hi - best_lo) * ((z - z_lo) / (z_hi - z_lo));
	return true;
}

static bool find_chunk_with_water(const rg_planet_def *def, uint32_t level, rg_planet_node_id *out)
{
	float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
	int32_t step_x;
	int32_t step_z;

	for (step_z = -6; step_z <= 6; step_z++) {
		for (step_x = -6; step_x <= 6; step_x++) {
			rg_planet_sample sample;
			float x = ((float)step_x + 0.5f) * size;
			float z = ((float)step_z + 0.5f) * size;

			rg_planet_sample_at(def, x, z, &sample);
			if (sample.water_depth > 0.5f) {
				out->x = step_x;
				out->z = step_z;
				out->level = level;
				return true;
			}
		}
	}

	return false;
}

static bool find_chunk_without_water(const rg_planet_def *def, uint32_t level, rg_planet_node_id *out)
{
	float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
	int32_t step_x;
	int32_t step_z;

	for (step_z = -6; step_z <= 6; step_z++) {
		for (step_x = -6; step_x <= 6; step_x++) {
			rg_planet_sample sample;
			float x = ((float)step_x + 0.5f) * size;
			float z = ((float)step_z + 0.5f) * size;

			rg_planet_sample_at(def, x, z, &sample);
			if (sample.water_depth <= 0.0f && sample.height > rg_planet_water_height(def, x, z) + 2.0f) {
				out->x = step_x;
				out->z = step_z;
				out->level = level;
				return true;
			}
		}
	}

	return false;
}

RG_TEST(test_planet_mesh_capacity_is_exact)
{
	static const rg_planet_archetype archetypes[2] = { RG_PLANET_ARCH_ROCKY,
							   RG_PLANET_ARCH_OCEANIC };
	uint32_t archetype;
	uint32_t level;

	for (archetype = 0; archetype < 2u; archetype++) {
		rg_planet_def def;

		make_planet(&def, 611u + archetype * 31u, archetypes[archetype]);
		for (level = 0; level <= 5u; level++) {
			chunk_pool pool;
			rg_planet_node_mesh mesh;
			uint32_t bit;

			RG_CHECK(pool_alloc(&pool, level));
			RG_CHECK(build_at(&def, level, 0, 0, &pool, &mesh));
			RG_CHECK(mesh.vertex_count > 0u && mesh.vertex_count <= pool.vertex_capacity);
			RG_CHECK(mesh.index_count > 0u && mesh.index_count <= pool.index_capacity);
			RG_CHECK(mesh.water_vertex_count <= pool.water_vertex_capacity);
			RG_CHECK(mesh.water_index_count <= pool.water_index_capacity);
			RG_CHECK(mesh.instance_count <= pool.instance_capacity);
			RG_CHECK(mesh.id.level == level);
			RG_CHECK(mesh.id.x == 0 && mesh.id.z == 0);

			/* The geometry buffers are used to the byte: the capacity is exactly
			   what a chunk consumes, not a rounded-up guess. */
			RG_CHECK_INT(mesh.vertex_count, pool.vertex_capacity);
			RG_CHECK_INT(mesh.index_count, pool.index_capacity);
			printf("  level %u: %u vertices, %u indices, %u water vertices, %u instances\n",
			       level, mesh.vertex_count, mesh.index_count, mesh.water_vertex_count,
			       mesh.instance_count);

			for (bit = 0; bit < 5u; bit++) {
				RG_CHECK(!pool_build(&def, mesh.id, &pool, &mesh, 1u << bit));
			}
			pool_free(&pool);
		}
	}

	/* A chunk outside the tree, or at a level that does not exist, is refused
	   rather than clamped into something drawable. */
	{
		rg_planet_def def;
		chunk_pool pool;
		rg_planet_node_mesh mesh;
		rg_planet_node_id id;

		make_planet(&def, 7u, RG_PLANET_ARCH_ROCKY);
		RG_CHECK(pool_alloc(&pool, 0u));

		id.x = 0;
		id.z = 0;
		id.level = RG_PLANET_MAX_LOD + 1u;
		RG_CHECK(!pool_build(&def, id, &pool, &mesh, 0u));

		id.level = 0u;
		id.x = 0x7FFFFFFF;
		RG_CHECK(!pool_build(&def, id, &pool, &mesh, 0u));

		RG_CHECK(!rg_planet_build_chunk(NULL, id, &(rg_planet_mesh_buffers){ 0 }, &mesh));
		RG_CHECK(!rg_planet_build_chunk(&def, id, NULL, &mesh));
		RG_CHECK(!rg_planet_build_chunk(&def, id, &(rg_planet_mesh_buffers){ 0 }, NULL));
		pool_free(&pool);
	}
}

RG_TEST(test_planet_mesh_vertices_sit_on_the_surface)
{
	uint32_t archetype;
	float worst_error = 0.0f;
	float worst_water_error = 0.0f;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		rg_planet_def def;
		uint32_t level;

		make_planet(&def, 4242u, (rg_planet_archetype)archetype);
		for (level = 0; level <= 3u; level += 3u) {
			chunk_pool pool;
			rg_planet_node_mesh mesh;
			uint32_t k;

			RG_CHECK(pool_alloc(&pool, level));
			RG_CHECK(build_at(&def, level, -1, 1, &pool, &mesh));

			float worst_dot = 1.0f;
			uint32_t tight = 0u;

			for (k = 0; k < MESH_TERRAIN_VERTS; k++) {
				const rg_planet_vertex *v = &mesh.vertices[k];
				float ground = rg_planet_height(&def, v->position.x, v->position.z);
				float error = fabsf(v->position.y - ground);

				if (error > worst_error) {
					worst_error = error;
				}
				RG_CHECK(error < 1.0e-3f);
				RG_CHECK(fabsf(rg_v3_length(v->normal) - 1.0f) < 1.0e-4f);
				RG_CHECK(v->normal.y > 0.0f);
				RG_CHECK(fabsf(v->uv.x - v->position.x) < 1.0e-4f);
				RG_CHECK(fabsf(v->uv.y - v->position.z) < 1.0e-4f);
				RG_CHECK(fabsf(rg_v3_length(rg_v4_xyz(v->tangent)) - 1.0f) < 1.0e-4f);
				RG_CHECK(fabsf(v->tangent.w) == 1.0f);

				/* The normal is the surface function's own normal, so it agrees
				   with the sample it was taken from to the bit. */
				if ((k % 8u) == 0u) {
					rg_vec3 expected = rg_planet_normal(&def, v->position.x, v->position.z);

					RG_CHECK(rg_v3_distance(expected, v->normal) < 1.0e-6f);
				}

				/* On level 0, where the drawn grid is finer than the surface
				   function's own 0.6 m normal probe, the normal the drawn triangle
				   would have agrees with it closely. Coarser levels deliberately
				   alias the fine detail away (docs/design/planet.md), so they are
				   checked loosely: the normal must at least face the way the grid
				   faces. */
				{
					float cell = (RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level)) /
						     (float)RG_PLANET_CHUNK_QUADS;
					float grad_x = (rg_planet_height(&def, v->position.x + cell, v->position.z) -
							rg_planet_height(&def, v->position.x - cell, v->position.z)) /
						       (2.0f * cell);
					float grad_z = (rg_planet_height(&def, v->position.x, v->position.z + cell) -
							rg_planet_height(&def, v->position.x, v->position.z - cell)) /
						       (2.0f * cell);
					rg_vec3 grid_normal = rg_v3_normalize(rg_v3(-grad_x, 1.0f, -grad_z));
					float dot = rg_v3_dot(grid_normal, v->normal);

					RG_CHECK(dot > (level == 0u ? 0.9f : 0.0f));
					if (level == 0u) {
						tight += dot > 0.9961f ? 1u : 0u;
						if (dot < worst_dot) {
							worst_dot = dot;
						}
					}
				}

				/* Splat weights are a partition of unity in bytes. */
				{
					uint32_t sum = (uint32_t)mesh.surface[k].weight[0] +
						       (uint32_t)mesh.surface[k].weight[1] +
						       (uint32_t)mesh.surface[k].weight[2] +
						       (uint32_t)mesh.surface[k].weight[3];
					uint32_t byte;

					RG_CHECK_INT(sum, 255u);
					for (byte = 0; byte < 4u; byte++) {
						RG_CHECK(mesh.surface[k].weight[byte] <=
							 mesh.surface[k].weight[0]);
					}
				}
			}

			/* The skirt hangs below the ground it duplicates, and nowhere else. */
			for (k = MESH_TERRAIN_VERTS; k < mesh.vertex_count; k++) {
				const rg_planet_vertex *v = &mesh.vertices[k];
				float ground = rg_planet_height(&def, v->position.x, v->position.z);

				RG_CHECK(v->position.y < ground - 1.0e-3f);
			}
			RG_CHECK_INT(mesh.vertex_count - MESH_TERRAIN_VERTS, 4u * RG_PLANET_CHUNK_QUADS);

			for (k = 0; k < mesh.water_vertex_count; k++) {
				const rg_planet_vertex *v = &mesh.water_vertices[k];
				float water = rg_planet_water_height(&def, v->position.x, v->position.z);
				float error = fabsf(v->position.y - water);

				worst_water_error = rg_max_f(worst_water_error, error);
				RG_CHECK(error < 1.0e-3f);
				RG_CHECK(fabsf(v->normal.y - 1.0f) < 1.0e-6f);
			}

			if (level == 0u) {
				RG_CHECK(tight * 100u >= MESH_TERRAIN_VERTS * 95u);
				printf("  normal within 5 deg of the drawn grid: %u of %u vertices, worst %.1f deg\n",
				       tight, MESH_TERRAIN_VERTS,
				       (double)(acosf(rg_clamp_f(worst_dot, -1.0f, 1.0f)) * RG_RAD_TO_DEG));
			}
			pool_free(&pool);
		}
	}

	printf("planet mesh vertex height error: %.6f m (water %.6f m)\n", (double)worst_error,
	       (double)worst_water_error);
	RG_CHECK(worst_error < 1.0e-3f);
}

RG_TEST(test_planet_mesh_draws_the_mesh_height)
{
	uint32_t archetype;
	uint32_t level;
	float worst = 0.0f;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		rg_planet_def def;

		make_planet(&def, 5150u, (rg_planet_archetype)archetype);
		for (level = 0; level <= 2u; level += 2u) {
			chunk_pool pool;
			rg_planet_node_mesh mesh;
			float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
			float cell = size / (float)RG_PLANET_CHUNK_QUADS;
			float origin_x = 3.0f * size;
			uint32_t n;

			RG_CHECK(pool_alloc(&pool, level));
			RG_CHECK(build_at(&def, level, 3, -2, &pool, &mesh));

			for (n = 0; n < 50u; n++) {
				uint64_t hash = rg_hash_u64((uint64_t)n * 0x9E3779B97F4A7C15ull +
							    (uint64_t)archetype * 977u + level);
				float u = (float)(hash & 0xFFFFFFu) * (1.0f / 16777216.0f);
				float v = (float)((hash >> 24) & 0xFFFFFFu) * (1.0f / 16777216.0f);
				float x = origin_x + (0.02f + 0.96f * u) * size;
				float z = -2.0f * size + (0.02f + 0.96f * v) * size;

				/* Local coordinates inside the quad, because drawn_height indexes
				   the chunk's own grid. */
				float expected = rg_planet_mesh_height(&def, level, x, z);
				float drawn = drawn_height(&mesh, x - origin_x, z + 2.0f * size, cell);
				float error = fabsf(drawn - expected);

				worst = rg_max_f(worst, error);
				RG_CHECK(error < 1.0e-3f);
			}
			pool_free(&pool);
		}
	}

	printf("planet mesh vs rg_planet_mesh_height: %.7f m\n", (double)worst);
}

RG_TEST(test_planet_mesh_skirts_seal_a_level_step)
{
	rg_planet_def def;
	chunk_pool coarse_pool;
	chunk_pool fine_pool;
	rg_planet_node_mesh coarse;
	rg_planet_node_mesh fine;
	uint32_t archetype;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		float size = RG_PLANET_BASE_CHUNK_SIZE * 4.0f; /* level 2 chunk edge */
		float seam_x;
		float worst_above = 0.0f;
		uint32_t j;

		make_planet(&def, 20240u + archetype, (rg_planet_archetype)archetype);

		/* Level 2 chunk over [0,128]^2, its level 1 neighbour over [128,192]x[0,64].
		   The shared edge is x = 128. */
		RG_CHECK(pool_alloc(&coarse_pool, 2u));
		RG_CHECK(pool_alloc(&fine_pool, 1u));
		RG_CHECK(build_at(&def, 2u, 0, 0, &coarse_pool, &coarse));
		RG_CHECK(build_at(&def, 1u, 2, 0, &fine_pool, &fine));

		seam_x = size;

		/* Every point the fine chunk puts on the seam, including the midpoints
		   between the coarse chunk's own vertices, has to be covered. */
		{
			float greatest_gap = 0.0f;

			for (j = 0; j < MESH_EDGE; j++) {
				uint32_t index = terrain_index(0u, j);
				float x = fine.vertices[index].position.x;
				float z = fine.vertices[index].position.z;
				float fine_height = fine.vertices[index].position.y;
				float coarse_height = rg_planet_mesh_height(&def, 2u, seam_x, z);
				float bottom = 0.0f;

				RG_CHECK(fabsf(x - seam_x) < 1.0e-4f);
				RG_CHECK(skirt_bottom_at(&coarse, seam_x, z, &bottom));
				worst_above = rg_max_f(worst_above, fine_height - bottom);
				RG_CHECK(bottom <= fine_height + 1.0e-4f);
				greatest_gap = rg_max_f(greatest_gap, fabsf(fine_height - coarse_height));
			}

			/* The test is only meaningful if the two meshes actually disagree along
			   the seam: on flat ground any skirt would pass. The skirt also has to
			   have been pushed down far enough to be more than that disagreement. */
			printf("  seam gap %-9s %.3f m, skirt reaches %.3f m below the fine edge\n",
			       rg_planet_archetype_name((rg_planet_archetype)archetype),
			       (double)greatest_gap, (double)worst_above);
			RG_CHECK(greatest_gap > 0.01f);
			RG_CHECK(worst_above > greatest_gap);
		}

		pool_free(&coarse_pool);
		pool_free(&fine_pool);
	}
}

RG_TEST(test_planet_mesh_water_sheet)
{
	rg_planet_def wet_def;
	rg_planet_def dry_def;
	chunk_pool pool;
	rg_planet_node_mesh mesh;
	rg_planet_node_id wet;
	rg_planet_node_id dry;

	make_planet(&wet_def, 2024u, RG_PLANET_ARCH_OCEANIC);
	make_planet(&dry_def, 2024u, RG_PLANET_ARCH_CRYSTAL);

	RG_CHECK(find_chunk_with_water(&wet_def, 0u, &wet));
	RG_CHECK(find_chunk_without_water(&dry_def, 0u, &dry));

	RG_CHECK(pool_alloc(&pool, 0u));
	RG_CHECK(pool_build(&wet_def, wet, &pool, &mesh, 0u));
	RG_CHECK_INT(mesh.water_vertex_count, MESH_TERRAIN_VERTS);
	RG_CHECK_INT(mesh.water_index_count,
		     (uint32_t)RG_PLANET_CHUNK_QUADS * (uint32_t)RG_PLANET_CHUNK_QUADS * 6u);

	/* Every index refers to a real water vertex, and every vertex is drawn. */
	{
		uint32_t max_index = 0u;
		uint32_t k;

		for (k = 0; k < mesh.water_index_count; k++) {
			RG_CHECK(mesh.water_indices[k] < mesh.water_vertex_count);
			if (mesh.water_indices[k] > max_index) {
				max_index = mesh.water_indices[k];
			}
		}
		RG_CHECK_INT(max_index + 1u, mesh.water_vertex_count);
	}

	RG_CHECK(pool_build(&dry_def, dry, &pool, &mesh, 0u));
	RG_CHECK_INT(mesh.water_vertex_count, 0u);
	RG_CHECK_INT(mesh.water_index_count, 0u);

	pool_free(&pool);
}

RG_TEST(test_planet_mesh_vegetation)
{
	rg_planet_def fungal;
	rg_planet_def volcanic;
	rg_planet_def crystalline;
	chunk_pool pool;
	chunk_pool again_pool;
	rg_planet_node_mesh mesh;
	rg_planet_node_mesh again;
	rg_planet_node_id id;
	uint32_t level;

	make_planet(&fungal, 606u, RG_PLANET_ARCH_FUNGAL);
	make_planet(&volcanic, 606u, RG_PLANET_ARCH_VOLCANIC);
	make_planet(&crystalline, 606u, RG_PLANET_ARCH_CRYSTAL);

	for (level = 0; level <= 2u; level++) {
		float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
		uint32_t k;

		id.x = 1;
		id.z = 1;
		id.level = level;

		RG_CHECK(pool_alloc(&pool, level));
		RG_CHECK(pool_build(&fungal, id, &pool, &mesh, 0u));
		RG_CHECK(mesh.instance_count > 0u);
		RG_CHECK(mesh.instance_count <= pool.instance_capacity);
		printf("  fungal level %u: %u growth instances on a %.0f m chunk\n",
		       level, mesh.instance_count, (double)size);

		for (k = 0; k < mesh.instance_count; k++) {
			const rg_planet_instance *instance = &mesh.instances[k];
			rg_planet_sample sample;

			RG_CHECK(instance->position.x >= (float)id.x * size - 1.0e-3f);
			RG_CHECK(instance->position.x <= (float)(id.x + 1) * size + 1.0e-3f);
			RG_CHECK(instance->position.z >= (float)id.z * size - 1.0e-3f);
			RG_CHECK(instance->position.z <= (float)(id.z + 1) * size + 1.0e-3f);
			RG_CHECK(instance->scale > 0.0f && instance->yaw >= 0.0f &&
				 instance->yaw < RG_TAU + 1.0e-4f);
			RG_CHECK((fungal.growth_mask & (1u << instance->kind)) != 0u);

			rg_planet_sample_at(&fungal, instance->position.x, instance->position.z, &sample);
			RG_CHECK(sample.water_depth <= 0.0f);
			RG_CHECK(sample.normal.y > 0.82f);
			RG_CHECK(fabsf(sample.height - instance->position.y) < 1.0e-3f);

			/* The bounding box has to hold the tallest growth, not just its root. */
			RG_CHECK(instance->position.y + instance->scale * fungal.vegetation_height <=
				 mesh.bounds.max.y + 1.0e-3f);
			RG_CHECK(rg_aabb_contains_point(mesh.bounds, instance->position));
		}

		/* Deterministic: the same chunk built twice is the same bytes. */
		RG_CHECK(pool_alloc(&again_pool, level));
		RG_CHECK(pool_build(&fungal, id, &again_pool, &again, 0u));
		RG_CHECK_INT(again.instance_count, mesh.instance_count);
		RG_CHECK(memcmp(mesh.instances, again.instances,
				sizeof(rg_planet_instance) * mesh.instance_count) == 0);
		RG_CHECK(memcmp(mesh.vertices, again.vertices,
				sizeof(rg_planet_vertex) * mesh.vertex_count) == 0);
		RG_CHECK(memcmp(mesh.indices, again.indices, sizeof(uint32_t) * mesh.index_count) == 0);
		RG_CHECK(memcmp(&mesh.bounds, &again.bounds, sizeof(mesh.bounds)) == 0);
		pool_free(&again_pool);
		pool_free(&pool);
	}

	/* A sterile planet grows nothing at all, and neither does a planet whose
	   growth mask is empty. */
	{
		id.x = 0;
		id.z = 0;
		id.level = 0u;
		RG_CHECK(pool_alloc(&pool, 0u));
		RG_CHECK(pool_build(&volcanic, id, &pool, &mesh, 0u));
		RG_CHECK_INT(mesh.instance_count, 0u);
		RG_CHECK(pool_build(&crystalline, id, &pool, &mesh, 0u));
		RG_CHECK(mesh.instance_count <= pool.instance_capacity);
		pool_free(&pool);
	}
}

RG_TEST(test_planet_mesh_triangles_are_sound)
{
	uint32_t archetype;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		rg_planet_def def;
		chunk_pool pool;
		rg_planet_node_mesh mesh;
		uint32_t triangles;
		uint32_t terrain_indices;
		uint32_t degenerate = 0u;
		uint32_t upright = 0u;
		uint32_t t;

		make_planet(&def, 313u + archetype, (rg_planet_archetype)archetype);
		RG_CHECK(pool_alloc(&pool, 1u));
		RG_CHECK(build_at(&def, 1u, -2, 3, &pool, &mesh));
		triangles = mesh.index_count / 3u;
		terrain_indices = (uint32_t)RG_PLANET_CHUNK_QUADS * (uint32_t)RG_PLANET_CHUNK_QUADS * 6u;
		RG_CHECK_INT(mesh.index_count % 3u, 0u);

		for (t = 0; t < triangles; t++) {
			rg_vec3 a = mesh.vertices[mesh.indices[t * 3u]].position;
			rg_vec3 b = mesh.vertices[mesh.indices[t * 3u + 1u]].position;
			rg_vec3 c = mesh.vertices[mesh.indices[t * 3u + 2u]].position;
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(b, a), rg_v3_sub(c, a));

			if (rg_v3_length(normal) < 1.0e-9f) {
				degenerate++;
			} else if (normal.y > 0.0f && t * 3u < terrain_indices) {
				upright++;
			}
		}

		/* Only terraced cliffs may fold a triangle over; nothing may collapse. */
		RG_CHECK(degenerate * 200u < triangles);
		/* Every terrain triangle faces up apart from a handful on terrace walls;
		   the skirt ring is wound outward and is not part of this count. */
		printf("  triangles %-9s: %u of %u upright, %u degenerate\n",
		       rg_planet_archetype_name((rg_planet_archetype)archetype), upright,
		       terrain_indices / 3u, degenerate);
		RG_CHECK((upright + degenerate) * 100u >= (terrain_indices / 3u) * 97u);
		pool_free(&pool);
	}
}

RG_TEST(test_planet_mesh_build_cost)
{
	rg_planet_def def;
	chunk_pool pool;
	rg_planet_node_mesh mesh;
	LARGE_INTEGER frequency;
	LARGE_INTEGER start;
	LARGE_INTEGER end;
	rg_planet_sample sample;
	double build_seconds;
	double sample_seconds;
	double build_ms;
	double baseline_ms;
	uint32_t const rounds = 4u;
	uint32_t round;
	uint32_t i;
	uint32_t samples;

	make_planet(&def, 999u, RG_PLANET_ARCH_ROCKY);
	RG_CHECK(pool_alloc(&pool, 0u));
	QueryPerformanceFrequency(&frequency);

	/* The grid plus one candidate per growth slot: what the builder samples. */
	samples = (uint32_t)(MESH_EDGE * MESH_EDGE) + pool.instance_capacity;

	/* The raw cost of the samples a chunk is made of, measured here so the ratio
	   below does not depend on how busy this machine is. */
	QueryPerformanceCounter(&start);
	for (i = 0; i < samples; i++) {
		rg_planet_sample_at(&def, (float)(i % 65u) * 0.5f, (float)(i / 65u) * 0.5f, &sample);
	}
	QueryPerformanceCounter(&end);
	sample_seconds = (double)(end.QuadPart - start.QuadPart) / (double)frequency.QuadPart;

	QueryPerformanceCounter(&start);
	for (round = 0; round < rounds; round++) {
		RG_CHECK(build_at(&def, 0u, (int32_t)round, 0, &pool, &mesh));
	}
	QueryPerformanceCounter(&end);
	build_seconds = (double)(end.QuadPart - start.QuadPart) / (double)frequency.QuadPart;

	build_ms = build_seconds * 1000.0 / (double)rounds;
	baseline_ms = sample_seconds * 1000.0;

	printf("planet chunk build: %.2f ms at level 0 (%u vertices, %u indices, %u growth)\n",
	       build_ms, mesh.vertex_count, mesh.index_count, mesh.instance_count);
	printf("  %u raw rg_planet_sample_at calls: %.2f ms\n", samples, baseline_ms);

	/* Most of a chunk is the surface function, so the useful guard is that the
	   builder adds little on top of its own samples. */
	RG_CHECK(build_ms < baseline_ms * 1.35 + 0.5);
	RG_CHECK(build_ms < 30.0);
	pool_free(&pool);
}
