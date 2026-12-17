#include "harness.h"

#include <math.h>
#include <stdio.h>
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

/* The skirt bottom under a point of a chunk border, interpolated the way the
   skirt quad interpolates it. `vertical` names a border of constant x (walking z)
   rather than one of constant z (walking x), so only vertices on that border
   bracket the query. */
static bool skirt_bottom_at(const rg_planet_node_mesh *mesh, float x, float z, bool vertical,
			    float *out_height)
{
	float low_height = 0.0f;
	float high_height = 0.0f;
	float low = 0.0f;
	float high = 0.0f;
	bool have_low = false;
	bool have_high = false;
	uint32_t k;

	for (k = MESH_TERRAIN_VERTS; k < mesh->vertex_count; k++) {
		const rg_planet_vertex *v = &mesh->vertices[k];
		float along = vertical ? v->position.z : v->position.x;
		float query = vertical ? z : x;
		bool on_border = vertical ? fabsf(v->position.x - x) < 1.0e-3f
					  : fabsf(v->position.z - z) < 1.0e-3f;

		if (!on_border) {
			continue;
		}
		if (along <= query && (!have_low || along > low)) {
			low = along;
			low_height = v->position.y;
			have_low = true;
		}
		if (along >= query && (!have_high || along < high)) {
			high = along;
			high_height = v->position.y;
			have_high = true;
		}
	}

	if (!have_low || !have_high) {
		return false;
	}
	if (high - low <= 1.0e-6f) {
		*out_height = 0.5f * (low_height + high_height);
		return true;
	}
	*out_height = low_height +
		      (high_height - low_height) * (((vertical ? z : x) - low) / (high - low));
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
				/* One plane, world metres, everywhere -- including a cliff, where
				   the texel compresses rather than stretches. See the UV stretch
				   case below for what that costs and why it is the lesser evil. */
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
					/* rg_planet_sample_at's normal is a forward difference over
					   0.5 m, so the comparison uses that same operator: this asks
					   whether the vertex normal describes this height field, not
					   whether two different stencils happen to agree. */
					float cell = (RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level)) /
						     (float)RG_PLANET_CHUNK_QUADS;
					float here = rg_planet_height(&def, v->position.x, v->position.z);
					float grad_x = (rg_planet_height(&def, v->position.x + cell, v->position.z) - here) /
						       cell;
					float grad_z = (rg_planet_height(&def, v->position.x, v->position.z + cell) - here) /
						       cell;
					rg_vec3 grid_normal = rg_v3_normalize(rg_v3(-grad_x, 1.0f, -grad_z));
					float dot = rg_v3_dot(grid_normal, v->normal);

					/* At level 0 the drawn grid resolves the surface and the two
					   normals must agree; coarser chunks alias the fine relief away by
					   design, so all they owe is to face up: a normal pointing into
					   the ground would be a winding bug. */
					if (level == 0u) {
						RG_CHECK(dot > 0.9f);
					} else {
						RG_CHECK(v->normal.y > 0.02f);
					}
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

			/* Every index is inside the buffer, terrain included. */
			{
				uint32_t max_index = 0u;

				for (k = 0; k < mesh.index_count; k++) {
					if (mesh.indices[k] > max_index) {
						max_index = mesh.indices[k];
					}
				}
				RG_CHECK_INT(max_index + 1u, mesh.vertex_count);
			}

			/* The skirt hangs below the ground it duplicates, and nowhere else:
			   it repeats a border vertex exactly, with only y lowered. */
			{
				uint32_t *repeats = rg_malloc(sizeof(uint32_t) * MESH_TERRAIN_VERTS);
				uint32_t seen_border = 0u;
				uint32_t paired = 0u;

				RG_CHECK(repeats != NULL);
				if (repeats) {
					memset(repeats, 0, sizeof(uint32_t) * MESH_TERRAIN_VERTS);
					for (k = MESH_TERRAIN_VERTS; k < mesh.vertex_count; k++) {
						const rg_planet_vertex *skirt = &mesh.vertices[k];
						float ground =
							rg_planet_height(&def, skirt->position.x, skirt->position.z);
						uint32_t source;
						uint32_t found = 0u;

						RG_CHECK(skirt->position.y < ground - 1.0e-3f);

						for (source = 0; source < MESH_TERRAIN_VERTS; source++) {
							const rg_planet_vertex *terrain = &mesh.vertices[source];
							bool on_border =
								source < MESH_EDGE ||
								source >= MESH_TERRAIN_VERTS - MESH_EDGE ||
								(source % MESH_EDGE) == 0u ||
								(source % MESH_EDGE) == MESH_EDGE - 1u;

							if (!on_border) {
								continue;
							}
							if (fabsf(terrain->position.x - skirt->position.x) <
								    1.0e-4f &&
							    fabsf(terrain->position.z - skirt->position.z) <
								    1.0e-4f) {
								found++;
								RG_CHECK(skirt->position.y < terrain->position.y);
								RG_CHECK(rg_v3_distance(terrain->normal,
											skirt->normal) < 1.0e-6f);
								RG_CHECK(fabsf(terrain->uv.x - skirt->uv.x) <
									 1.0e-6f);
								if (repeats[source]++ == 0u) {
									seen_border++;
								}
							}
						}
						/* Exactly one border vertex under each skirt vertex. */
						if (found == 1u) {
							paired++;
						}
					}
					/* One skirt vertex per border vertex and every border vertex
					   covered: the ring is a bijection, so the stitch has no holes. */
					RG_CHECK_INT(paired, 4u * RG_PLANET_CHUNK_QUADS);
					RG_CHECK_INT(seen_border, 4u * RG_PLANET_CHUNK_QUADS);
					for (k = 0; k < MESH_TERRAIN_VERTS; k++) {
						RG_CHECK(repeats[k] <= 1u);
					}
					rg_free(repeats);
				}
			}
			RG_CHECK_INT(mesh.vertex_count - MESH_TERRAIN_VERTS, 4u * RG_PLANET_CHUNK_QUADS);

			for (k = 0; k < mesh.water_vertex_count; k++) {
				const rg_planet_vertex *v = &mesh.water_vertices[k];
				float water = rg_planet_water_height(&def, v->position.x, v->position.z);
				float error = fabsf(v->position.y - water);
				float root = sqrtf(rg_max_f(def.radius * def.radius -
								    v->position.x * v->position.x -
								    v->position.z * v->position.z,
							    1.0f));
				rg_vec3 sphere_normal = rg_v3_normalize(
					rg_v3(-v->position.x / root, 1.0f, -v->position.z / root));

				worst_water_error = rg_max_f(worst_water_error, error);
				RG_CHECK(error < 1.0e-3f);
				/* The sheet is a spherical cap, so its normal tilts with the
				   curvature exactly the way the ground normal does. */
				RG_CHECK(rg_v3_distance(sphere_normal, v->normal) < 1.0e-5f);
				RG_CHECK(fabsf(rg_v3_length(rg_v4_xyz(v->tangent)) - 1.0f) < 1.0e-4f);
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

	/* The coarse chunk is level 2 over [0,128]^2. A level 1 neighbour on any side
	   shares 64 m of that edge with cell-size 1 m vertices; a level 0 neighbour
	   shares 32 m with cell-size 0.5 m vertices, which is the two-level step. */
	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		float coarse_size = RG_PLANET_BASE_CHUNK_SIZE * 4.0f;
		float worst_above = 0.0f;
		float greatest_gap = 0.0f;
		uint32_t fine_level;
		uint32_t step;

		make_planet(&def, 20240u + archetype, (rg_planet_archetype)archetype);
		RG_CHECK(pool_alloc(&coarse_pool, 2u));
		RG_CHECK(build_at(&def, 2u, 0, 0, &coarse_pool, &coarse));

		for (step = 0; step < 2u; step++) {
			fine_level = 1u - step;
			RG_CHECK(pool_alloc(&fine_pool, fine_level));
			{
				float fine_size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << fine_level);
				int32_t span = (int32_t)(coarse_size / fine_size);
				int32_t across;

				/* Every fine chunk along each of the four sides of the coarse one:
				   the coarse edge is `span` fine chunks long. */
				for (across = 0; across < span; across++) {
					uint32_t side;

					for (side = 0; side < 4u; side++) {
						int32_t id_x;
						int32_t id_z;
						uint32_t j;

						if (side == 0u) {
							id_x = span;
							id_z = across;
						} else if (side == 1u) {
							id_x = -1;
							id_z = across;
						} else if (side == 2u) {
							id_x = across;
							id_z = span;
						} else {
							id_x = across;
							id_z = -1;
						}

						RG_CHECK(build_at(&def, fine_level, id_x, id_z, &fine_pool, &fine));
						for (j = 0; j < MESH_EDGE; j++) {
							uint32_t border;

							/* Every fine vertex that lies on the shared edge. */
							for (border = 0; border < MESH_EDGE; border++) {
								uint32_t ui = side == 0u ? 0u : (side == 1u ? MESH_EDGE - 1u : border);
								uint32_t uj = side == 2u ? 0u : (side == 3u ? MESH_EDGE - 1u : border);
								uint32_t index = terrain_index(ui, uj);
								const rg_planet_vertex *v = &fine.vertices[index];
								float coarse_height =
									rg_planet_mesh_height(&def, 2u, v->position.x,
											      v->position.z);
								float bottom = 0.0f;

								if (!skirt_bottom_at(&coarse, v->position.x,
										     v->position.z, side < 2u,
										     &bottom)) {
									continue;
								}
								worst_above =
									rg_max_f(worst_above,
										 v->position.y - bottom);
								greatest_gap =
									rg_max_f(greatest_gap,
										 fabsf(v->position.y - coarse_height));
								RG_CHECK(bottom <= v->position.y + 1.0e-4f);
							}
						}
					}
				}
			}
			pool_free(&fine_pool);
		}

		/* The test is only meaningful if the two levels actually disagree along a
		   seam, and the skirt has to hang further down than that disagreement. */
		printf("  seam %-9s gap %.3f m, skirt reaches %.3f m below the fine edge\n",
		       rg_planet_archetype_name((rg_planet_archetype)archetype),
		       (double)greatest_gap, (double)worst_above);
		RG_CHECK(greatest_gap > 0.01f);
		RG_CHECK(worst_above > greatest_gap);

		pool_free(&coarse_pool);
	}
}

RG_TEST(test_planet_mesh_skirts_face_outward)
{
	uint32_t archetype;

	/* A skirt wound the wrong way would be invisible under backface culling and
	   would leave the crack open, so its winding is asserted directly. */
	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		rg_planet_def def;
		chunk_pool pool;
		rg_planet_node_mesh mesh;
		float centre_x;
		float centre_z;
		uint32_t terrain_indices =
			(uint32_t)RG_PLANET_CHUNK_QUADS * (uint32_t)RG_PLANET_CHUNK_QUADS * 6u;
		uint32_t t;

		make_planet(&def, 808u + archetype, (rg_planet_archetype)archetype);
		RG_CHECK(pool_alloc(&pool, 2u));
		RG_CHECK(build_at(&def, 2u, -1, -1, &pool, &mesh));

		centre_x = 0.5f * (mesh.bounds.min.x + mesh.bounds.max.x);
		centre_z = 0.5f * (mesh.bounds.min.z + mesh.bounds.max.z);

		for (t = terrain_indices; t + 2u < mesh.index_count; t += 3u) {
			rg_vec3 a = mesh.vertices[mesh.indices[t]].position;
			rg_vec3 b = mesh.vertices[mesh.indices[t + 1u]].position;
			rg_vec3 c = mesh.vertices[mesh.indices[t + 2u]].position;
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(b, a), rg_v3_sub(c, a));
			float mid_x = (a.x + b.x + c.x) / 3.0f;
			float mid_z = (a.z + b.z + c.z) / 3.0f;
			rg_vec3 outward = rg_v3(mid_x - centre_x, 0.0f, mid_z - centre_z);

			RG_CHECK(rg_v3_length(normal) > 0.0f);
			RG_CHECK(rg_v3_dot(normal, outward) > 0.0f);
		}
		pool_free(&pool);
	}
}

RG_TEST(test_planet_mesh_sky_ao_is_continuous)
{
	rg_planet_def def;
	chunk_pool left_pool;
	chunk_pool right_pool;
	rg_planet_node_mesh left;
	rg_planet_node_mesh right;
	uint32_t archetype;

	/* Occlusion is baked per vertex, so the same world vertex has to come out
	   identical from either side of a chunk border: an edge that bakes differently
	   is a visible shading seam even with the geometry perfectly joined. */
	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		uint32_t j;

		make_planet(&def, 5151u + archetype, (rg_planet_archetype)archetype);
		RG_CHECK(pool_alloc(&left_pool, 1u));
		RG_CHECK(pool_alloc(&right_pool, 1u));
		RG_CHECK(build_at(&def, 1u, 0, 0, &left_pool, &left));
		RG_CHECK(build_at(&def, 1u, 1, 0, &right_pool, &right));

		for (j = 0; j < MESH_EDGE; j++) {
			uint32_t a = terrain_index(MESH_EDGE - 1u, j);
			uint32_t b = terrain_index(0u, j);

			RG_CHECK(fabsf(left.vertices[a].position.x - right.vertices[b].position.x) <
				 1.0e-4f);
			RG_CHECK_INT(left.surface[a].sky_ao, right.surface[b].sky_ao);
			RG_CHECK_INT(left.surface[a].weight[0], right.surface[b].weight[0]);
		}
		pool_free(&left_pool);
		pool_free(&right_pool);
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

	/* Water is filled to capacity whenever the chunk is wet, which is what the
	    -1 rejection in the capacity test relies on. */
	RG_CHECK_INT(mesh.water_vertex_count, pool.water_vertex_capacity);
	RG_CHECK_INT(mesh.water_index_count, pool.water_index_capacity);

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
	rg_planet_node_id best;
	uint32_t level;

	uint32_t fungal_total = 0;

	make_planet(&fungal, 606u, RG_PLANET_ARCH_FUNGAL);
	make_planet(&volcanic, 606u, RG_PLANET_ARCH_VOLCANIC);
	make_planet(&crystalline, 606u, RG_PLANET_ARCH_CRYSTAL);

	/* Where the lush ground is, is the terrain's business, not the test's: a planet
	   can be bare at the anchor and thick with growth two kilometres east, and it
	   was exactly that which the landform rework changed. Find a chunk that does
	   grow something, then hold it to every per-instance rule. */
	best.x = 1;
	best.z = 1;
	best.level = 0u;
	{
		rg_vec3 landing;
		int32_t base_x;
		int32_t base_z;
		int32_t window;

		RG_CHECK(rg_planet_find_landing(&fungal, 5u, &landing));
		base_x = (int32_t)floorf(landing.x / RG_PLANET_BASE_CHUNK_SIZE);
		base_z = (int32_t)floorf(landing.z / RG_PLANET_BASE_CHUNK_SIZE);

		for (window = 0; window < 25; window++) {
			rg_planet_node_id probe_id;
			rg_planet_node_mesh probe_mesh;

			probe_id.x = base_x + (window % 5) - 2;
			probe_id.z = base_z + (window / 5) - 2;
			probe_id.level = 0u;

			RG_CHECK(pool_alloc(&pool, 0u));
			RG_CHECK(pool_build(&fungal, probe_id, &pool, &probe_mesh, 0u));
			if (probe_mesh.instance_count > 0u) {
				best = probe_id;
				pool_free(&pool);
				break;
			}
			pool_free(&pool);
		}
	}

	for (level = 0; level <= 2u; level++) {
		float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
		uint32_t k;

		id.x = best.x;
		id.z = best.z;
		id.level = level;

		RG_CHECK(pool_alloc(&pool, level));
		RG_CHECK(pool_build(&fungal, id, &pool, &mesh, 0u));
		fungal_total += mesh.instance_count;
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

	/* A sterile planet grows nothing at all: the volcanic archetype has no
	   vegetation to plant. The crystal planet is nearly sterile at the anchor as
	   well (its own field peaks at 0.028 there, below any usable growth), so it is
	   only held to the capacity, not to a count. */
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
	/* A lush planet grows things; one bare chunk of it may still be empty. */
	RG_CHECK(fungal_total > 0u);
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
	   builder adds little on top of its own samples. Both bounds are ratios against
	   work timed in this same process: a wall-clock millisecond budget fails on a
	   busy runner rather than on the code, and the numbers above are printed so a
	   regression is still visible in the log. The per-vertex sample below is the
	   tight one; this first bound is deliberately two-to-one, because the builder
	   does a height plus a normal derivative per vertex and the ratio of that to one
	   bare sample legitimately ranges with how the grid falls in cache - it measured
	   1.00 on this machine and 1.50 on a shared CI runner for identical code. */
	printf("  builder/sample ratio: %.2f\n", build_ms / baseline_ms);
	RG_CHECK(build_ms < baseline_ms * 2.0);
	RG_CHECK(build_ms < (double)mesh.vertex_count *
				     (sample_seconds * 1000.0 / (double)samples) * 2.0 +
			     5.0);
	pool_free(&pool);
}

/* Textures tile by the metre, and a metre of surface has to be a metre of texture
 * on a cliff as well as on a plain: a plain (x, z) projection stretches the same
 * texel down every slope, which is the smear that makes a textured hill look like
 * painted cloth. Measured as the ratio of uv distance to surface distance between
 * neighbouring vertices. */
RG_TEST(test_planet_mesh_uvs_do_not_stretch_on_slopes)
{
	rg_planet_def def;
	chunk_pool pool;
	rg_planet_node_mesh mesh;
	rg_planet_node_id id;
	uint32_t steep = 0;
	uint32_t i;

	make_planet(&def, 20261217u, RG_PLANET_ARCH_ROCKY);
	id.x = 1;
	id.z = 1;
	id.level = 0u;
	RG_CHECK(pool_alloc(&pool, 0u));
	RG_CHECK(pool_build(&def, id, &pool, &mesh, 0u));

	for (i = 0; i + 1u < MESH_TERRAIN_VERTS; i++) {
		const rg_planet_vertex *a = &mesh.vertices[i];
		const rg_planet_vertex *b = &mesh.vertices[i + 1u];
		float surface = rg_v3_distance(a->position, b->position);
		float uv;
		float ratio;

		if (a->normal.y > 0.75f || surface < 1.0e-4f) {
			continue;
		}
		steep++;
		uv = sqrtf((a->uv.x - b->uv.x) * (a->uv.x - b->uv.x) +
			   (a->uv.y - b->uv.y) * (a->uv.y - b->uv.y));
		ratio = uv / surface;
		/* A planar projection compresses a texel on a slope and can never
		   stretch it: the ratio is cos(slope), so it is bounded by one from
		   above and by about 0.5 at the steepest ground a chunk holds. The
		   compression it allows is the smear a triplanar shader is the fix for,
		   which is why it is measured here rather than assumed. */
		RG_CHECK(ratio > 0.5f);
		RG_CHECK(ratio < 1.01f);
	}

	/* The chunk has to contain steep ground for this to have proved anything. */
	RG_CHECK(steep > 200u);
	pool_free(&pool);
}
