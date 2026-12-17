#include "rg_planet.h"

#include <float.h>
#include <math.h>

/* Chunk geometry for the planet.
 *
 * A chunk is a (RG_PLANET_CHUNK_QUADS + 1)^2 height grid over its square, a
 * downward skirt ring around that grid, a water sheet at the sea surface and the
 * growth instances planted on it. Writes go straight into the caller's buffers:
 * nothing here allocates, logs, or keeps state, so any thread may build any
 * chunk concurrently with any other.
 *
 * Grid. Vertices sit on the world lattice of multiples of cell = size / QUADS,
 * with the chunk origin at (id.x * size, id.z * size), which is exactly the
 * lattice rg_planet_mesh_height interpolates on. Vertex (i, j) is at
 * (origin.x + i * cell, origin.z + j * cell) and holds
 * rg_planet_sample_at(...).height, so a mesh vertex is bit-identical to
 * rg_planet_height there.
 *
 * Diagonal. Every quad is split along its (0,0)-(1,1) diagonal: the triangle
 * (i,j)-(i,j+1)-(i+1,j) covers tx + tz <= 1 and (i+1,j+1)-(i,j+1)-(i+1,j) covers
 * the rest. rg_planet_mesh_height reproduces the same split, and
 * tests/test_planet_mesh.c asserts the drawn triangles reproduce it.
 *
 * Winding. Triangles are counter-clockwise seen from above, so their geometric
 * normal points +y and matches the vertex normals. The skirt ring is walked
 * counter-clockwise (bottom +x, right +z, top -x, left -z) and wound so its
 * faces point outward.
 *
 * Skirt. The border ring is duplicated one depth below the terrain and stitched
 * to it. Depth derivation: a neighbour one level finer subdivides this chunk's
 * border segments at their midpoints and two levels finer at their quarters, and
 * draws the true surface at those points. The gap between this chunk's straight
 * edge and the neighbour's polyline therefore peaks at the largest deviation of
 * the surface from the chord at a midpoint or quarter point. That deviation is
 * measured while building (rg_planet_height at the mid and quarter points of
 * every border segment, 256 segments), and the depth is
 *
 *     depth = 1.25 * max_deviation + 0.5 * cell + 0.05
 *
 * so a level step of one or two is covered exactly, with 25% and a half cell of
 * float and thrash headroom, and the constant floor covers perfectly flat ground
 * where the deviation is zero. A neighbour three or more levels finer stays
 * bounded by the same relief but is not measured exactly; restricted quadtree
 * streaming does not produce that at a seam.
 *
 * Water. A chunk with any vertex below sea level emits the full grid at
 * rg_planet_water_height: dry cells are kept rather than dropped, because the
 * index buffer then has one fixed shape at every level and the streaming pool
 * can size it once. The wet vertices below ground are hidden by the terrain.
 *
 * Vegetation. Each chunk draws CHUNK_INSTANCE_SLOTS candidate points from a hash
 * of (seed, id, level, index) - never from a shared sequence - and keeps the ones
 * on ground that is flat enough, dry and vegetated enough for the planet's own
 * vegetation field. A planet with vegetation_density 0 (the volcanic archetype)
 * grows nothing at all, and a chunk of it reports zero instances.
 *
 * Capacity. rg_planet_chunk_capacity reports the exact per-level buffer sizes,
 * and rg_planet_build_chunk rejects buffers smaller than that in any of the five
 * dimensions, before it writes a byte. Counts may be lower than the capacity
 * (a dry chunk has no water, a barren chunk no growth) but the buffers never have
 * to grow, so the streaming layer sizes its pool once.
 *
 * Refusals. rg_planet_build_chunk returns false for a null argument, for a level
 * above RG_PLANET_MAX_LOD, for any of the five buffers below the reported
 * capacity, and for a chunk that reaches past radius * RG_PLANET_CURVATURE_LIMIT
 * where the spherical-cap formula stops being valid. The streaming manager's node
 * selection must keep its tree inside that cap, or its builds will fail. */

#define CHUNK_EDGE ((uint32_t)RG_PLANET_CHUNK_QUADS + 1u)
#define CHUNK_TERRAIN_VERTICES (CHUNK_EDGE * CHUNK_EDGE)
#define CHUNK_QUADS_TOTAL ((uint32_t)RG_PLANET_CHUNK_QUADS * (uint32_t)RG_PLANET_CHUNK_QUADS)
#define CHUNK_SKIRT_VERTICES (4u * (uint32_t)RG_PLANET_CHUNK_QUADS)
#define CHUNK_TERRAIN_INDICES (CHUNK_QUADS_TOTAL * 6u)
#define CHUNK_SKIRT_INDICES (CHUNK_SKIRT_VERTICES * 6u)
#define CHUNK_INSTANCE_SLOTS 256u
/* Ground steeper than this grows nothing: normal.y 0.82 is about 35 degrees. */
#define CHUNK_GROWTH_MAX_SLOPE 0.82f
/* Below this the planet has effectively no growth here, so nothing is planted. */
#define CHUNK_GROWTH_MIN_VEGETATION 0.05f

static uint32_t safe_level(uint32_t level)
{
	return level > RG_PLANET_MAX_LOD ? RG_PLANET_MAX_LOD : level;
}

static float chunk_size(uint32_t level)
{
	return RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << safe_level(level));
}

static float chunk_cell(uint32_t level)
{
	return chunk_size(level) / (float)RG_PLANET_CHUNK_QUADS;
}

static uint8_t quantise(float value)
{
	return (uint8_t)(rg_clamp01(value) * 255.0f + 0.5f);
}

/* The four largest biome weights, renormalised to fill 0..255 exactly. Written in
   descending order. rg_planet_surface_vertex carries no biome indices, so the
   shader cannot tell which four these are: it has to assume the set from the
   planet's palette. Recorded as a contract gap in the report. */
static void pack_biome_weights(const float *weights, uint8_t *out)
{
	float value[4] = { -1.0f, -1.0f, -1.0f, -1.0f };
	float sum = 0.0f;
	uint32_t biome;
	uint32_t slot;

	for (biome = 0; biome < RG_PLANET_BIOME_MAX; biome++) {
		float weight = weights[biome];

		for (slot = 0; slot < 4; slot++) {
			if (weight > value[slot]) {
				uint32_t move;

				for (move = 3; move > slot; move--) {
					value[move] = value[move - 1];
				}
				value[slot] = weight;
				break;
			}
		}
	}

	for (slot = 0; slot < 4; slot++) {
		if (value[slot] > 0.0f) {
			sum += value[slot];
		} else {
			value[slot] = 0.0f;
		}
	}

	if (sum <= 1.0e-6f) {
		out[0] = 255u;
		out[1] = 0u;
		out[2] = 0u;
		out[3] = 0u;
		return;
	}

	for (slot = 0; slot < 4; slot++) {
		out[slot] = (uint8_t)(value[slot] / sum * 255.0f + 0.5f);
	}
	/* Rounding leaves a unit or two on the floor or over the top; the dominant
	   biome takes the correction so the splat weights always sum to exactly 255. */
	{
		int total = (int)out[0] + (int)out[1] + (int)out[2] + (int)out[3];
		int corrected = (int)out[0] + (255 - total);

		out[0] = (uint8_t)(corrected > 255 ? 255 : (corrected < 0 ? 0 : corrected));
	}

	/* The correction can push the largest weight below the one behind it when two
	   biomes are near-equal, which breaks the descending contract the shader reads.
	   Two elements, one pass each -- the array is four long. */
	{
		uint32_t i;

		for (i = 0; i < 3u; i++) {
			uint32_t j;

			for (j = 0; j + 1u < 4u - i; j++) {
				if (out[j] < out[j + 1u]) {
					uint8_t swap = out[j];

					out[j] = out[j + 1u];
					out[j + 1u] = swap;
				}
			}
		}
	}
}

/* uv is the world position in metres, so detail textures tile continuously across
   every chunk and level. +v is +z, which fixes the tangent as +u projected into
   the surface and the handedness w so that w * cross(normal, tangent) is the +z
   bitangent. */
static void write_frame(rg_planet_vertex *vertex, rg_vec3 normal, float x, float y, float z)
{
	rg_vec3 tangent = rg_v3(1.0f - normal.x * normal.x, -normal.x * normal.y, -normal.x * normal.z);
	float handedness;

	tangent = rg_v3_normalize(tangent);
	handedness = rg_v3_dot(rg_v3_cross(normal, tangent), rg_v3(0.0f, 0.0f, 1.0f)) < 0.0f ? -1.0f
											     : 1.0f;

	vertex->position = rg_v3(x, y, z);
	vertex->normal = normal;
	/* UVs are world metres, one plane, no axis switching. A vertical projection
	   blended in by slope is the obvious way to stop a texture smearing down a
	   cliff, and it is wrong here: adjacent vertices pick different axes, so the uv
	   set jumps by metres at every dominance line (measured: 15x stretch). One
	   surface parameterisation cannot be triplanar; the stretch on cliffs is a
	   shader job, and the mesher's contract stays simple and continuous. */
	vertex->uv = rg_v2(x, z);
	vertex->tangent = rg_v4(tangent.x, tangent.y, tangent.z, handedness);
}

static void write_terrain_vertex(rg_planet_vertex *vertex, const rg_planet_sample *sample, float x,
				 float z)
{
	write_frame(vertex, sample->normal, x, sample->height, z);
}

/* The water sheet is a spherical cap, not a plane: its normal is the sphere normal
   at that point, tilted exactly the way the terrain's curvature term tilts the
   ground normal, so water and shore are lit consistently out to the cap limit. */
static void write_water_vertex(rg_planet_vertex *vertex, const rg_planet_def *def, float x,
			       float z, float height)
{
	float radius = def->radius;
	float root = sqrtf(rg_max_f(radius * radius - x * x - z * z, 1.0f));
	rg_vec3 normal = rg_v3_normalize(rg_v3(-x / root, 1.0f, -z / root));

	write_frame(vertex, normal, x, height, z);
}

static void write_surface_vertex(rg_planet_surface_vertex *vertex, const rg_planet_sample *sample,
				 uint8_t sky_ao)
{
	pack_biome_weights(sample->weights, vertex->weight);
	vertex->strata = quantise(sample->strata);
	vertex->rock = quantise(sample->rock);
	vertex->wetness = quantise(sample->wetness);
	vertex->sky_ao = sky_ao;
}

/* Height at a grid tap, which may be outside this chunk. Outside the grid the
   height comes from the surface function rather than from clamping to the border:
   otherwise the same world vertex would bake a different occlusion depending on
   which chunk built it, and every chunk edge would be a shading seam. */
static float tap_height(const rg_planet_def *def, const rg_planet_vertex *vertices, int32_t i,
			int32_t j, float origin_x, float origin_z, float cell)
{
	if (i >= 0 && i < (int32_t)CHUNK_EDGE && j >= 0 && j < (int32_t)CHUNK_EDGE) {
		return vertices[(uint32_t)j * CHUNK_EDGE + (uint32_t)i].position.y;
	}

	return rg_planet_height(def, origin_x + (float)i * cell, origin_z + (float)j * cell);
}

/* Sky occlusion: how far the ground here sits below the ground two cells and five
   cells around it. A hollow gathers less sky than a crest, which is all the
   terrain shader needs to stop a canyon floor looking sunlight-flat. Costs extra
   samples only in the five-vertex border band, where the taps leave the grid. */
static uint8_t sky_ao_of(const rg_planet_def *def, const rg_planet_vertex *vertices, int32_t i,
			 int32_t j, float origin_x, float origin_z, float cell)
{
	float height = vertices[(uint32_t)j * CHUNK_EDGE + (uint32_t)i].position.y;
	float near_average =
		0.25f * (tap_height(def, vertices, i - 2, j, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i + 2, j, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i, j - 2, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i, j + 2, origin_x, origin_z, cell));
	float far_average =
		0.25f * (tap_height(def, vertices, i - 5, j, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i + 5, j, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i, j - 5, origin_x, origin_z, cell) +
			 tap_height(def, vertices, i, j + 5, origin_x, origin_z, cell));
	float depth = 0.5f * (height - near_average) + 0.5f * (height - far_average);

	return quantise(0.62f + depth / (9.0f * cell));
}

/* Border ring, walked counter-clockwise seen from above: bottom edge +x, right
   edge +z, top edge -x, left edge -z. Index k names the k-th border vertex; that
   vertex is the ring vertex CHUNK_TERRAIN_VERTICES + k once the skirt is emitted.
   Each side contributes QUADS vertices, the far corner of a side being the first
   vertex of the next, so every border vertex appears exactly once. */
static uint32_t ring_grid_index(uint32_t k)
{
	uint32_t quads = (uint32_t)RG_PLANET_CHUNK_QUADS;

	if (k < quads) {
		/* Bottom edge, i = k. */
		return k;
	}
	if (k < 2u * quads) {
		/* Right edge, i = quads and j = k - quads running +z. */
		return (k - quads) * CHUNK_EDGE + quads;
	}
	if (k < 3u * quads) {
		/* Top edge, j = quads and i = quads - (k - 2 * quads) running -x. */
		return quads * CHUNK_EDGE + (quads - (k - 2u * quads));
	}
	/* Left edge, i = 0 and j = quads - (k - 3 * quads) running -z. */
	return (quads - (k - 3u * quads)) * CHUNK_EDGE;
}

/* Largest deviation of the surface from each border segment's chord at its
   midpoint and quarter points: the vertices a one or two levels finer neighbour
   puts on this edge. */
static float measure_seam_deviation(const rg_planet_def *def, const rg_planet_vertex *vertices)
{
	float worst = 0.0f;
	uint32_t k;

	for (k = 0; k < CHUNK_SKIRT_VERTICES; k++) {
		uint32_t next = (k + 1u) % CHUNK_SKIRT_VERTICES;
		const rg_planet_vertex *a = &vertices[ring_grid_index(k)];
		const rg_planet_vertex *b = &vertices[ring_grid_index(next)];
		float ax = a->position.x;
		float az = a->position.z;
		float bx = b->position.x;
		float bz = b->position.z;
		float chord = 0.5f * (a->position.y + b->position.y);
		uint32_t step;

		for (step = 1u; step < 4u; step++) {
			float t = (float)step * 0.25f;
			float x = ax + (bx - ax) * t;
			float z = az + (bz - az) * t;
			float deviation = fabsf(rg_planet_height(def, x, z) - chord);

			if (deviation > worst) {
				worst = deviation;
			}
		}
	}
	return worst;
}

static uint64_t chunk_key(const rg_planet_def *def, rg_planet_node_id id)
{
	uint64_t key = rg_hash_u64(((uint64_t)def->seed << 32) ^ (uint64_t)(uint32_t)id.x);
	uint64_t z_key = rg_hash_u64(((uint64_t)(uint32_t)id.z << 16) ^ (uint64_t)id.level);

	return rg_hash_u64(key ^ z_key);
}

/* Picks one growth kind from the planet's mask, weighted by its growth table. A
   planet that masks in kinds but leaves every weight at zero still grows the
   first masked kind rather than nothing. */
static uint8_t choose_growth(const rg_planet_def *def, float unit)
{
	float total = 0.0f;
	float cursor = 0.0f;
	uint32_t kind;
	uint32_t first = RG_GROWTH_KIND_COUNT;

	for (kind = 0; kind < (uint32_t)RG_GROWTH_KIND_COUNT; kind++) {
		if ((def->growth_mask & (1u << kind)) == 0u) {
			continue;
		}
		if (first == RG_GROWTH_KIND_COUNT) {
			first = kind;
		}
		total += rg_max_f(def->growth_weights[kind], 0.0f);
	}
	if (total <= 0.0f) {
		return (uint8_t)first;
	}
	total *= unit;
	for (kind = 0; kind < (uint32_t)RG_GROWTH_KIND_COUNT; kind++) {
		if ((def->growth_mask & (1u << kind)) == 0u) {
			continue;
		}
		cursor += rg_max_f(def->growth_weights[kind], 0.0f);
		if (cursor >= total) {
			return (uint8_t)kind;
		}
	}

	return (uint8_t)first;
}

void rg_planet_chunk_capacity(uint32_t level, uint32_t *out_vertices, uint32_t *out_indices,
			      uint32_t *out_water_vertices, uint32_t *out_water_indices,
			      uint32_t *out_instances)
{
	(void)level;
	if (out_vertices) {
		*out_vertices = CHUNK_TERRAIN_VERTICES + CHUNK_SKIRT_VERTICES;
	}
	if (out_indices) {
		*out_indices = CHUNK_TERRAIN_INDICES + CHUNK_SKIRT_INDICES;
	}
	if (out_water_vertices) {
		*out_water_vertices = CHUNK_TERRAIN_VERTICES;
	}
	if (out_water_indices) {
		*out_water_indices = CHUNK_TERRAIN_INDICES;
	}
	if (out_instances) {
		*out_instances = CHUNK_INSTANCE_SLOTS;
	}
}

static bool buffers_fit(const rg_planet_mesh_buffers *buffers, uint32_t level)
{
	uint32_t vertices;
	uint32_t indices;
	uint32_t water_vertices;
	uint32_t water_indices;
	uint32_t instances;

	rg_planet_chunk_capacity(level, &vertices, &indices, &water_vertices, &water_indices,
				 &instances);

	if (buffers->vertex_capacity < vertices || buffers->index_capacity < indices) {
		return false;
	}
	if (buffers->water_vertex_capacity < water_vertices ||
	    buffers->water_index_capacity < water_indices) {
		return false;
	}
	if (buffers->instance_capacity < instances) {
		return false;
	}

	return buffers->vertices && buffers->surface && buffers->indices && buffers->water_vertices &&
	       buffers->water_indices && buffers->instances;
}

static void emit_triangle(uint32_t *indices, uint32_t *cursor, uint32_t a, uint32_t b, uint32_t c)
{
	indices[(*cursor)++] = a;
	indices[(*cursor)++] = b;
	indices[(*cursor)++] = c;
}

bool rg_planet_build_chunk(const rg_planet_def *def, rg_planet_node_id id,
			   rg_planet_mesh_buffers *buffers, rg_planet_node_mesh *out)
{
	float size;
	float cell;
	float origin_x;
	float origin_z;
	float limit;
	float max_height = -FLT_MAX;
	float min_height = FLT_MAX;
	float skirt_depth;
	float max_instance_y = -FLT_MAX;
	uint32_t wet = 0u;
	uint32_t instance_count = 0u;
	uint32_t index_cursor = 0u;
	uint32_t water_index_cursor = 0u;
	uint32_t j;
	uint32_t i;
	uint64_t key;

	if (!def || !buffers || !out) {
		return false;
	}
	if (id.level > RG_PLANET_MAX_LOD || !buffers_fit(buffers, id.level)) {
		return false;
	}

	size = chunk_size(id.level);
	cell = chunk_cell(id.level);
	origin_x = (float)id.x * size;
	origin_z = (float)id.z * size;

	/* Beyond the curvature cap the spherical-cap formula has lost its meaning, so
	   a chunk out there is not a chunk this builder can describe. */
	limit = def->radius * RG_PLANET_CURVATURE_LIMIT;
	{
		float corner_limit = limit * limit;

		if (!(origin_x * origin_x + origin_z * origin_z < corner_limit) ||
		    !((origin_x + size) * (origin_x + size) + (origin_z + size) * (origin_z + size) <
		      corner_limit)) {
			return false;
		}
	}

	/* Ground: one sample per vertex, on the lattice rg_planet_mesh_height uses. */
	for (j = 0; j < CHUNK_EDGE; j++) {
		for (i = 0; i < CHUNK_EDGE; i++) {
			rg_planet_sample sample;
			float x = origin_x + (float)i * cell;
			float z = origin_z + (float)j * cell;
			uint32_t index = j * CHUNK_EDGE + i;

			rg_planet_sample_at(def, x, z, &sample);
			write_terrain_vertex(&buffers->vertices[index], &sample, x, z);
			write_surface_vertex(&buffers->surface[index], &sample, 0u);

			max_height = rg_max_f(max_height, sample.height);
			min_height = rg_min_f(min_height, sample.height);
			if (sample.water_depth > 0.0f) {
				wet = 1u;
			}
		}
	}

	for (j = 0; j < CHUNK_EDGE; j++) {
		for (i = 0; i < CHUNK_EDGE; i++) {
			uint32_t index = j * CHUNK_EDGE + i;

			buffers->surface[index].sky_ao = sky_ao_of(def, buffers->vertices, (int32_t)i,
								   (int32_t)j, origin_x, origin_z, cell);
		}
	}

	for (j = 0; j < (uint32_t)RG_PLANET_CHUNK_QUADS; j++) {
		for (i = 0; i < (uint32_t)RG_PLANET_CHUNK_QUADS; i++) {
			uint32_t v00 = j * CHUNK_EDGE + i;
			uint32_t v01 = (j + 1u) * CHUNK_EDGE + i;
			uint32_t v10 = j * CHUNK_EDGE + i + 1u;
			uint32_t v11 = (j + 1u) * CHUNK_EDGE + i + 1u;

			/* The (0,0)-(1,1) split: lower triangle keeps the shared diagonal. */
			emit_triangle(buffers->indices, &index_cursor, v00, v01, v10);
			emit_triangle(buffers->indices, &index_cursor, v11, v10, v01);
		}
	}

	/* Skirt: the border ring duplicated below the terrain and stitched to it. */
	skirt_depth = 1.25f * measure_seam_deviation(def, buffers->vertices) + 0.5f * cell + 0.05f;
	for (i = 0; i < CHUNK_SKIRT_VERTICES; i++) {
		uint32_t source = ring_grid_index(i);
		uint32_t target = CHUNK_TERRAIN_VERTICES + i;

		buffers->vertices[target] = buffers->vertices[source];
		buffers->vertices[target].position.y -= skirt_depth;
		buffers->surface[target] = buffers->surface[source];
		min_height = rg_min_f(min_height, buffers->vertices[target].position.y);
	}
	for (i = 0; i < CHUNK_SKIRT_VERTICES; i++) {
		uint32_t next = (i + 1u) % CHUNK_SKIRT_VERTICES;
		uint32_t a = ring_grid_index(i);
		uint32_t b = ring_grid_index(next);
		uint32_t a_skirt = CHUNK_TERRAIN_VERTICES + i;
		uint32_t b_skirt = CHUNK_TERRAIN_VERTICES + next;

		emit_triangle(buffers->indices, &index_cursor, a, b, b_skirt);
		emit_triangle(buffers->indices, &index_cursor, a, b_skirt, a_skirt);
	}

	out->vertices = buffers->vertices;
	out->surface = buffers->surface;
	out->indices = buffers->indices;
	out->vertex_count = CHUNK_TERRAIN_VERTICES + CHUNK_SKIRT_VERTICES;
	out->index_count = index_cursor;

	/* Water: the same grid at the sea surface, one fixed buffer shape. */
	out->water_vertices = buffers->water_vertices;
	out->water_indices = buffers->water_indices;
	out->water_vertex_count = 0u;
	out->water_index_count = 0u;

	if (wet) {
		for (j = 0; j < CHUNK_EDGE; j++) {
			for (i = 0; i < CHUNK_EDGE; i++) {
				float x = origin_x + (float)i * cell;
				float z = origin_z + (float)j * cell;
				float height = rg_planet_water_height(def, x, z);

				write_water_vertex(&buffers->water_vertices[j * CHUNK_EDGE + i], def, x, z,
						   height);
				max_height = rg_max_f(max_height, height);
				min_height = rg_min_f(min_height, height);
			}
		}
		for (j = 0; j < (uint32_t)RG_PLANET_CHUNK_QUADS; j++) {
			for (i = 0; i < (uint32_t)RG_PLANET_CHUNK_QUADS; i++) {
				uint32_t v00 = j * CHUNK_EDGE + i;
				uint32_t v01 = (j + 1u) * CHUNK_EDGE + i;
				uint32_t v10 = j * CHUNK_EDGE + i + 1u;
				uint32_t v11 = (j + 1u) * CHUNK_EDGE + i + 1u;

				emit_triangle(buffers->water_indices, &water_index_cursor, v00, v01, v10);
				emit_triangle(buffers->water_indices, &water_index_cursor, v11, v10, v01);
			}
		}
		out->water_vertex_count = CHUNK_TERRAIN_VERTICES;
		out->water_index_count = water_index_cursor;
	}

	/* Growth: hash-chosen points, kept where the ground can hold them. */
	key = chunk_key(def, id);
	if (def->vegetation_density > 0.0f && def->growth_mask != 0u && def->vegetation_height > 0.0f) {
		uint32_t slot;

		for (slot = 0; slot < CHUNK_INSTANCE_SLOTS; slot++) {
			uint64_t seed = rg_hash_u64(key ^ ((uint64_t)slot * 0x9E3779B97F4A7C15ull));
			uint64_t look = rg_hash_u64(seed ^ 0x165667B19E3779F9ull);
			uint64_t shape = rg_hash_u64(seed + 0xC2B2AE3D27D4EB4Full);
			float u = (float)(seed & 0xFFFFFFu) * (1.0f / 16777216.0f);
			float v = (float)((seed >> 24) & 0xFFFFFFu) * (1.0f / 16777216.0f);
			float x = origin_x + u * size;
			float z = origin_z + v * size;
			rg_planet_sample sample;

			rg_planet_sample_at(def, x, z, &sample);
			if (sample.normal.y <= CHUNK_GROWTH_MAX_SLOPE || sample.water_depth > 0.0f) {
				continue;
			}
			if (sample.vegetation < CHUNK_GROWTH_MIN_VEGETATION) {
				continue;
			}

			/* Thinning proportional to the local vegetation density is what makes a
			   sterile planet have nothing rather than a sparse scatter. */
			{
				float reach = (float)(look & 0xFFFFu) * (1.0f / 65536.0f);

				if (reach > sample.vegetation) {
					continue;
				}
			}

			{
				rg_planet_instance *instance = &buffers->instances[instance_count];
				float scale_unit = (float)(shape & 0xFFFFu) * (1.0f / 65536.0f);
				float yaw_unit = (float)((shape >> 16) & 0xFFFFu) * (1.0f / 65536.0f);
				float kind_unit = (float)((shape >> 32) & 0xFFFFu) * (1.0f / 65536.0f);

				instance->position = rg_v3(x, sample.height, z);
				instance->scale = 0.6f + 0.75f * scale_unit;
				/* yaw is radians in [0, tau): the instance shader rotates the growth
				   about +y by it. */
				instance->yaw = yaw_unit * RG_TAU;
				instance->kind = choose_growth(def, kind_unit);
				instance->variant = (uint8_t)((shape >> 48) & 0xFFu);
				instance->pad[0] = 0u;
				instance->pad[1] = 0u;
				max_instance_y =
					rg_max_f(max_instance_y,
						 sample.height + instance->scale * def->vegetation_height);
			}
			instance_count++;
		}
	}

	out->instances = buffers->instances;
	out->instance_count = instance_count;
	out->id = id;

	/* Bounds cover every vertex, the skirt bottom, the water sheet and the top of
	   the tallest growth. */
	out->bounds.min = rg_v3(origin_x, min_height, origin_z);
	out->bounds.max = rg_v3(origin_x + size, max_height, origin_z + size);
	if (max_instance_y > out->bounds.max.y) {
		out->bounds.max.y = max_instance_y;
	}

	return true;
}
