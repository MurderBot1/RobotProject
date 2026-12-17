#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_asset.h"
#include "rg_job.h"
#include "rg_mem.h"
#include "tests.h"

/* Asset layer tests: terrain shape, procedural meshes and textures, and the
 * registry's cache and budget behaviour with a recording sink. Headless: the
 * sink stands in for the renderer, so nothing here needs a device. */

#define ASSET_TERRAIN_STEP 0.5f

typedef struct {
	int mesh_uploads;
	int texture_uploads;
	int mesh_releases;
	int texture_releases;
	uint64_t next_handle;
	uint32_t last_texture_width;
	uint32_t last_texture_height;
	uint32_t last_texture_mips;
} asset_sink_recorder;

static uint64_t recorder_upload_mesh(void *user, const rg_mesh_data *data)
{
	asset_sink_recorder *recorder = (asset_sink_recorder *)user;

	(void)data;
	recorder->mesh_uploads++;
	return recorder->next_handle++;
}

static void recorder_upload_texture(void *user, const rg_texture_desc *desc,
				    const rg_texture_data *data, uint64_t *out_texture)
{
	asset_sink_recorder *recorder = (asset_sink_recorder *)user;

	(void)desc;
	recorder->texture_uploads++;
	recorder->last_texture_width = data->width;
	recorder->last_texture_height = data->height;
	recorder->last_texture_mips = data->mip_count;
	*out_texture = recorder->next_handle++;
}

static void recorder_release_mesh(void *user, uint64_t mesh)
{
	asset_sink_recorder *recorder = (asset_sink_recorder *)user;

	(void)mesh;
	recorder->mesh_releases++;
}

static void recorder_release_texture(void *user, uint64_t texture)
{
	asset_sink_recorder *recorder = (asset_sink_recorder *)user;

	(void)texture;
	recorder->texture_releases++;
}

static rg_asset_sink recorder_sink(asset_sink_recorder *recorder)
{
	rg_asset_sink sink;

	sink.user = recorder;
	sink.upload_mesh = recorder_upload_mesh;
	sink.upload_texture = recorder_upload_texture;
	sink.release_mesh = recorder_release_mesh;
	sink.release_texture = recorder_release_texture;
	return sink;
}

static rg_terrain_params terrain_params_default(uint32_t seed)
{
	rg_terrain_params params;

	memset(&params, 0, sizeof(params));
	params.seed = seed;
	params.amplitude = 24.0f;
	params.frequency = 0.012f;
	params.octaves = 5;
	params.ridged_mix = 0.35f;
	params.warp = 0.6f;
	params.base_height = 4.0f;
	return params;
}

static rg_texture_gen_desc texture_desc_default(rg_texgen_kind kind, uint32_t seed)
{
	rg_texture_gen_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.kind = kind;
	desc.width = 64;
	desc.height = 64;
	desc.seed = seed;
	desc.scale = 1.0f;
	desc.octaves = 4;
	desc.color_a = rg_v3(0.62f, 0.56f, 0.48f);
	desc.color_b = rg_v3(0.28f, 0.25f, 0.22f);
	desc.roughness_base = 0.8f;
	desc.metallic_base = 0.0f;
	desc.detail_strength = 1.0f;
	return desc;
}

static void check_mesh_sane(const rg_mesh_data *mesh, const char *label)
{
	uint32_t index;
	uint32_t triangle;

	(void)label;
	RG_CHECK(mesh->vertices != NULL);
	RG_CHECK(mesh->indices != NULL);
	RG_CHECK(mesh->vertex_count > 3u);
	RG_CHECK(mesh->index_count >= 3u);
	RG_CHECK_INT(mesh->index_count % 3u, 0);

	for (index = 0; index < mesh->vertex_count; index++) {
		const rg_vertex *vertex = &mesh->vertices[index];
		float length = rg_v3_length(vertex->normal);
		float tangent_length = sqrtf(vertex->tangent.x * vertex->tangent.x +
					     vertex->tangent.y * vertex->tangent.y +
					     vertex->tangent.z * vertex->tangent.z);

		RG_CHECK(rg_isfinite_f(vertex->position.x) && rg_isfinite_f(vertex->position.y) &&
			 rg_isfinite_f(vertex->position.z));
		RG_CHECK(rg_isfinite_f(vertex->uv.x) && rg_isfinite_f(vertex->uv.y));
		RG_CHECK(fabsf(length - 1.0f) < 1e-3f);
		RG_CHECK(fabsf(tangent_length - 1.0f) < 1e-3f);
		RG_CHECK(fabsf(vertex->tangent.w) > 0.99f);
		RG_CHECK(fabsf(rg_v3_dot(vertex->normal,
					 rg_v3(vertex->tangent.x, vertex->tangent.y,
					       vertex->tangent.z))) < 1e-3f);
	}

	for (triangle = 0; triangle < mesh->index_count; triangle += 3) {
		uint32_t a = mesh->indices[triangle];
		uint32_t b = mesh->indices[triangle + 1];
		uint32_t c = mesh->indices[triangle + 2];
		rg_vec3 normal_sum;
		rg_vec3 edge0;
		rg_vec3 edge1;

		RG_CHECK(a < mesh->vertex_count);
		RG_CHECK(b < mesh->vertex_count);
		RG_CHECK(c < mesh->vertex_count);
		if (a >= mesh->vertex_count || b >= mesh->vertex_count ||
		    c >= mesh->vertex_count) {
			continue;
		}

		normal_sum = rg_v3_add(rg_v3_add(mesh->vertices[a].normal, mesh->vertices[b].normal),
				       mesh->vertices[c].normal);
		edge0 = rg_v3_sub(mesh->vertices[b].position, mesh->vertices[a].position);
		edge1 = rg_v3_sub(mesh->vertices[c].position, mesh->vertices[a].position);
		/* Counter-clockwise seen from outside: the face normal agrees with the
		 * vertex normals. */
		RG_CHECK(rg_v3_dot(rg_v3_cross(edge0, edge1), normal_sum) > 0.0f);
	}

	RG_CHECK(mesh->bounds.radius > 0.0f);
	RG_CHECK(mesh->bounds.min.x <= mesh->bounds.max.x);
	RG_CHECK(mesh->bounds.min.y <= mesh->bounds.max.y);
	RG_CHECK(mesh->bounds.min.z <= mesh->bounds.max.z);
}

RG_TEST(test_terrain_height)
{
	rg_terrain_params params = terrain_params_default(1337u);
	rg_terrain_params other = terrain_params_default(1338u);
	rg_vec3 normal;
	float base;
	float height;
	int index;

	base = rg_terrain_height(&params, 12.0f, -7.5f);
	RG_CHECK(rg_isfinite_f(base));
	/* Deterministic from the seed and position alone. */
	RG_CHECK(rg_terrain_height(&params, 12.0f, -7.5f) == base);
	RG_CHECK(fabsf(rg_terrain_height(&other, 12.0f, -7.5f) - base) > 1e-4f);

	/* Continuous: a step of a few centimetres moves the surface by centimetres,
	 * not by tens of metres. */
	for (index = 0; index < 32; index++) {
		float x = (float)index * 3.75f - 60.0f;
		float left = rg_terrain_height(&params, x, 0.0f);
		float right = rg_terrain_height(&params, x + 0.05f, 0.0f);

		RG_CHECK(fabsf(right - left) < 2.0f);
	}

	/* Height is bounded by the amplitude around the base height. */
	for (index = 0; index < 64; index++) {
		float x = (float)(index % 8) * 37.0f - 130.0f;
		float z = (float)(index / 8) * 41.0f - 170.0f;

		height = rg_terrain_height(&params, x, z);
		RG_CHECK(height > params.base_height - params.amplitude * 1.5f);
		RG_CHECK(height < params.base_height + params.amplitude * 1.5f);
	}

	/* The analytic normal is unit length and points up. */
	normal = rg_terrain_normal(&params, 5.0f, 5.0f);
	RG_CHECK(fabsf(rg_v3_length(normal) - 1.0f) < 1e-4f);
	RG_CHECK(normal.y > 0.0f);
	/* ... and agrees with a forward difference of the same field. */
	{
		float dx = (rg_terrain_height(&params, 5.0f + ASSET_TERRAIN_STEP, 5.0f) -
			    rg_terrain_height(&params, 5.0f, 5.0f)) /
			   ASSET_TERRAIN_STEP;

		RG_CHECK((normal.x < 0.0f) == (dx > 0.0f));
	}

	/* Flat parameters (zero amplitude) give a flat world at base height. */
	{
		rg_terrain_params flat = terrain_params_default(9u);

		flat.amplitude = 0.0f;
		RG_CHECK(fabsf(rg_terrain_height(&flat, 30.0f, -12.0f) - flat.base_height) < 1e-4f);
		RG_CHECK(rg_terrain_normal(&flat, 30.0f, -12.0f).y > 0.999f);
	}

	/* Two chunk meshes sharing a border agree vertex for vertex, and their
	 * normals match the analytic field: that is what stops a seam. */
	{
		rg_arena left_arena;
		rg_arena right_arena;
		rg_mesh_data left;
		rg_mesh_data right;
		rg_terrain_chunk_desc left_desc;
		rg_terrain_chunk_desc right_desc;
		uint32_t row;
		uint32_t side;

		memset(&left_desc, 0, sizeof(left_desc));
		left_desc.origin_x = 0.0f;
		left_desc.origin_z = 0.0f;
		left_desc.size = 32.0f;
		left_desc.resolution = 8;
		left_desc.seed = params.seed;
		left_desc.amplitude = params.amplitude;
		left_desc.frequency = params.frequency;
		left_desc.octaves = params.octaves;
		left_desc.ridged_mix = params.ridged_mix;
		left_desc.warp = params.warp;
		left_desc.base_height = params.base_height;
		right_desc = left_desc;
		right_desc.origin_x = 32.0f;

		RG_CHECK(rg_arena_create(&left_arena, RG_MIB, "test_left"));
		RG_CHECK(rg_arena_create(&right_arena, RG_MIB, "test_right"));
		RG_CHECK(rg_mesh_generate_terrain_chunk(&left_desc, &params, &left, &left_arena));
		RG_CHECK(rg_mesh_generate_terrain_chunk(&right_desc, &params, &right, &right_arena));
		/* A chunk is a surface like any other: its faces must wind with their
		 * own normals or back-face culling hides the ground. */
		check_mesh_sane(&left, "terrain_chunk");
		check_mesh_sane(&right, "terrain_chunk");

		side = left_desc.resolution + 1u;
		for (row = 0; row < side; row++) {
			rg_vec3 left_edge = left.vertices[row * side + side - 1u].position;
			rg_vec3 right_edge = right.vertices[row * side].position;

			RG_CHECK(fabsf(left_edge.y - right_edge.y) < 1e-4f);
			RG_CHECK(fabsf(left_edge.x - left_desc.size * 0.5f) < 1e-4f);
			RG_CHECK(fabsf(right_edge.x + right_desc.size * 0.5f) < 1e-4f);
		}

		for (row = 0; row < left.vertex_count; row += 7u) {
			rg_vec3 world = rg_v3(left.vertices[row].position.x + left_desc.origin_x,
					      left.vertices[row].position.y,
					      left.vertices[row].position.z + left_desc.origin_z);
			rg_vec3 expected = rg_terrain_normal(&params, world.x, world.z);

			RG_CHECK(rg_v3_distance(left.vertices[row].normal, expected) < 1e-4f);
			RG_CHECK(fabsf(rg_terrain_height(&params, world.x, world.z) - world.y) < 1e-4f);
		}

		rg_arena_release(&left_arena);
		rg_arena_release(&right_arena);
	}
}

/* The chunk description is the whole description of the surface. Every field of
   rg_terrain_params has to arrive on the desc, or the mesh is built from one
   surface while the scene stands its props and cameras on another -- the way a
   base height used to be dropped on the floor. */
RG_TEST(test_terrain_chunk_desc_complete)
{
	rg_terrain_params params = terrain_params_default(31u);
	rg_terrain_params expected_params = params;
	rg_arena arena;
	rg_terrain_chunk_desc desc;
	rg_mesh_data mesh;
	uint32_t index;

	/* The asset layer hands the generator a zeroed params block and lets the desc
	   fill it in, so the desc is the only place a base height can come from. */
	params.base_height = 0.0f;
	params.amplitude = 4.0f;
	expected_params = params;
	expected_params.base_height = 12.0f;

	memset(&desc, 0, sizeof desc);
	desc.size = 32.0f;
	desc.resolution = 8;
	desc.seed = params.seed;
	desc.amplitude = params.amplitude;
	desc.frequency = params.frequency;
	desc.octaves = params.octaves;
	desc.ridged_mix = params.ridged_mix;
	desc.warp = params.warp;
	desc.base_height = 12.0f;

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 4u, "test_chunk_desc"));
	RG_CHECK(rg_mesh_generate_terrain_chunk(&desc, &params, &mesh, &arena));

	/* Every vertex sits on the analytic field the desc describes, base height
	   included: if the base height were dropped the whole chunk would be 12 m
	   low. */
	for (index = 0; index < mesh.vertex_count; index += 3u) {
		rg_vec3 local = mesh.vertices[index].position;
		float world_x = desc.origin_x + local.x;
		float world_z = desc.origin_z + local.z;

		RG_CHECK(fabsf(local.y - rg_terrain_height(&expected_params, world_x, world_z)) <
			 1e-4f);
		RG_CHECK(local.y > expected_params.base_height - expected_params.amplitude * 1.5f);
	}

	rg_arena_release(&arena);
}

/* A prop is stood on the height the mesh has, so the sampler that reports that
   height has to agree with the triangles the mesh actually contains -- at the
   vertices, across each cell, and on the cell edges where the split runs. */
RG_TEST(test_terrain_mesh_height)
{
	rg_terrain_params params = terrain_params_default(77u);
	rg_arena arena;
	rg_terrain_chunk_desc desc;
	rg_mesh_data mesh;
	uint32_t side;
	uint32_t row;
	uint32_t column;
	float worst = 0.0f;

	memset(&desc, 0, sizeof desc);
	desc.size = 48.0f;
	desc.resolution = 12;
	desc.seed = params.seed;
	desc.amplitude = params.amplitude;
	desc.frequency = params.frequency;
	desc.octaves = params.octaves;
	desc.ridged_mix = params.ridged_mix;
	desc.warp = params.warp;
	desc.base_height = params.base_height;
	desc.origin_x = 64.0f;
	desc.origin_z = -32.0f;

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 4u, "test_mesh_height"));
	RG_CHECK(rg_mesh_generate_terrain_chunk(&desc, &params, &mesh, &arena));

	side = desc.resolution + 1u;
	for (row = 0; row < desc.resolution; row++) {
		for (column = 0; column < desc.resolution; column++) {
			/* a = (col,row), b = a+1, c = a+side+1, d = a+side; the quad is cut
			   on a-c, so both halves of the cell and the diagonal are sampled. */
			const float u[5] = { 0.0f, 0.25f, 0.5f, 0.75f, 1.0f };
			uint32_t s;

			for (s = 0; s < 5u; s++) {
				float fx = u[s];
				float fz = u[(s + 2u) % 5u];
				float h00 = mesh.vertices[row * side + column].position.y;
				float h10 = mesh.vertices[row * side + column + 1u].position.y;
				float h01 = mesh.vertices[(row + 1u) * side + column].position.y;
				float h11 = mesh.vertices[(row + 1u) * side + column + 1u].position.y;
				float expected;
				float step = desc.size / (float)desc.resolution;
				float world_x = desc.origin_x - desc.size * 0.5f +
						((float)column + fx) * step;
				float world_z = desc.origin_z - desc.size * 0.5f +
						((float)row + fz) * step;
				float actual;

				if (fx + fz <= 1.0f) {
					expected = h00 + (h10 - h00) * fx + (h01 - h00) * fz;
				} else {
					expected = h11 + (h01 - h11) * (1.0f - fx) +
						   (h10 - h11) * (1.0f - fz);
				}
				actual = rg_terrain_mesh_height(&desc, &params, world_x, world_z);
				if (fabsf(actual - expected) > worst) {
					worst = fabsf(actual - expected);
				}
			}
			RG_CHECK(worst < 1e-4f);
		}
	}
	RG_CHECK(worst < 1e-4f);

	/* Outside the grid the sampler still answers, clamped to the edge cell,
	   instead of reading outside the mesh. */
	RG_CHECK(isfinite(rg_terrain_mesh_height(&desc, &params, 1e6f, -1e6f)));

	rg_arena_release(&arena);
}

RG_TEST(test_mesh_primitive)
{
	rg_arena arena;
	rg_primitive_desc desc;
	int kind;

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 8u, "test_mesh"));

	for (kind = (int)RG_PRIMITIVE_CUBE; kind <= (int)RG_PRIMITIVE_TORUS; kind++) {
		rg_mesh_data mesh;

		memset(&desc, 0, sizeof(desc));
		desc.kind = (rg_primitive_kind)kind;
		desc.segments = 16;
		desc.rings = 8;
		desc.radius = 1.0f;
		desc.height = 2.0f;

		memset(&mesh, 0, sizeof(mesh));
		RG_CHECK(rg_mesh_generate_primitive(&desc, &mesh, &arena));
		check_mesh_sane(&mesh, "primitive");
	}

	/* A cube is 24 vertices and the tessellation asked for. */
	{
		rg_mesh_data cube;

		memset(&desc, 0, sizeof(desc));
		desc.kind = RG_PRIMITIVE_CUBE;
		desc.radius = 0.5f;
		desc.height = 1.0f;
		RG_CHECK(rg_mesh_generate_primitive(&desc, &cube, &arena));
		RG_CHECK_INT(cube.vertex_count, 24);
		RG_CHECK_INT(cube.index_count, 36);
		RG_CHECK(fabsf(cube.bounds.max.x - 0.5f) < 1e-4f);
		RG_CHECK(fabsf(cube.bounds.max.y - 0.5f) < 1e-4f);
		RG_CHECK(fabsf(cube.bounds.min.z + 0.5f) < 1e-4f);
		RG_CHECK(fabsf(cube.bounds.radius - 0.8660254f) < 1e-3f);
	}

	/* Every vertex of a sphere sits on the requested radius. */
	{
		rg_mesh_data sphere;
		uint32_t index;

		memset(&desc, 0, sizeof(desc));
		desc.kind = RG_PRIMITIVE_SPHERE;
		desc.segments = 2;
		desc.radius = 2.5f;
		RG_CHECK(rg_mesh_generate_primitive(&desc, &sphere, &arena));
		for (index = 0; index < sphere.vertex_count; index++) {
			RG_CHECK(fabsf(rg_v3_length(sphere.vertices[index].position) - 2.5f) <
				 1e-3f);
		}
		check_mesh_sane(&sphere, "sphere");
	}

	/* A plane faces up and spans its half size. */
	{
		rg_mesh_data plane;

		memset(&desc, 0, sizeof(desc));
		desc.kind = RG_PRIMITIVE_PLANE;
		desc.segments = 4;
		desc.radius = 6.0f;
		RG_CHECK(rg_mesh_generate_primitive(&desc, &plane, &arena));
		RG_CHECK(fabsf(plane.bounds.max.x - 6.0f) < 1e-4f);
		RG_CHECK(fabsf(plane.bounds.max.z - 6.0f) < 1e-4f);
		RG_CHECK(fabsf(plane.bounds.max.y) < 1e-6f);
		RG_CHECK(plane.vertices[0].normal.y > 0.999f);
		check_mesh_sane(&plane, "plane");
	}

	/* A capsule respects the requested total height. */
	{
		rg_mesh_data capsule;

		memset(&desc, 0, sizeof(desc));
		desc.kind = RG_PRIMITIVE_CAPSULE;
		desc.segments = 12;
		desc.rings = 6;
		desc.radius = 0.5f;
		desc.height = 3.0f;
		RG_CHECK(rg_mesh_generate_primitive(&desc, &capsule, &arena));
		RG_CHECK(fabsf(capsule.bounds.max.y - 1.5f) < 1e-4f);
		RG_CHECK(fabsf(capsule.bounds.min.y + 1.5f) < 1e-4f);
		check_mesh_sane(&capsule, "capsule");
		{
			/* V must run bottom-to-top like every other lathe here, or a
			 * texture lands upside down on the capsule. */
			float top_v = -1.0f;
			float bottom_v = -1.0f;
			float top_y = -1e9f;
			float bottom_y = 1e9f;
			uint32_t index;

			for (index = 0; index < capsule.vertex_count; index++) {
				const rg_vertex *vertex = &capsule.vertices[index];

				if (vertex->position.y > top_y) {
					top_y = vertex->position.y;
					top_v = vertex->uv.y;
				}
				if (vertex->position.y < bottom_y) {
					bottom_y = vertex->position.y;
					bottom_v = vertex->uv.y;
				}
			}
			RG_CHECK(top_v < 0.01f);
			RG_CHECK(bottom_v > 0.99f);
		}
	}

	rg_arena_release(&arena);
}

RG_TEST(test_texture_gen)
{
	rg_arena arena;
	rg_texture_gen_desc desc;
	rg_texture_data data;
	int kind;

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 64u, "test_texture"));

	for (kind = (int)RG_TEXGEN_ALBEDO; kind < (int)RG_TEXGEN_KIND_COUNT; kind++) {
		uint32_t bytes_per_pixel;
		size_t expected_bytes = 0;
		uint32_t level;
		uint32_t index;
		uint32_t minimum = 255u;
		uint32_t maximum = 0u;

		desc = texture_desc_default((rg_texgen_kind)kind, 99u);
		memset(&data, 0, sizeof(data));
		RG_CHECK(rg_texture_generate(&desc, &data, &arena));
		RG_CHECK_INT(data.width, 64u);
		RG_CHECK_INT(data.height, 64u);
		RG_CHECK_INT(data.mip_count, 7u);
		RG_CHECK(data.pixels != NULL);
		RG_CHECK(data.mip_offsets != NULL);

		if ((rg_texgen_kind)kind == RG_TEXGEN_NORMAL || (rg_texgen_kind)kind == RG_TEXGEN_ORM) {
			RG_CHECK_INT(data.format, RG_TEXTURE_RGBA8);
		} else if ((rg_texgen_kind)kind == RG_TEXGEN_SKY_GRADIENT) {
			RG_CHECK_INT(data.format, RG_TEXTURE_R8);
		} else {
			RG_CHECK_INT(data.format, RG_TEXTURE_RGBA8_SRGB);
		}

		bytes_per_pixel = data.format == RG_TEXTURE_R8 ? 1u
				  : (data.format == RG_TEXTURE_RG8 ? 2u : 4u);
		for (level = 0; level < data.mip_count; level++) {
			uint32_t size = 64u >> level;

			if (size == 0u) {
				size = 1u;
			}
			expected_bytes += (size_t)size * size * bytes_per_pixel;
		}
		RG_CHECK_INT(data.mip_offsets[0], 0u);
		RG_CHECK_INT(data.mip_offsets[data.mip_count - 1u],
			     (uint32_t)(expected_bytes - (size_t)bytes_per_pixel));

		/* The surface must vary: a flat panel means the noise never ran. */
		for (index = 0; index < 64u * 64u; index++) {
			uint8_t value = data.pixels[(size_t)index * bytes_per_pixel];

			if (value < minimum) {
				minimum = value;
			}
			if (value > maximum) {
				maximum = value;
			}
		}
		RG_CHECK(maximum - minimum > 8u);

		if ((rg_texgen_kind)kind == RG_TEXGEN_NORMAL) {
			/* Normals decode to unit vectors that mostly face out of the
			 * surface. */
			for (index = 0; index < 64u * 64u; index += 17u) {
				const uint8_t *texel = data.pixels + (size_t)index * 4u;
				rg_vec3 normal = rg_v3((float)texel[0] / 127.5f - 1.0f,
						       (float)texel[1] / 127.5f - 1.0f,
						       (float)texel[2] / 127.5f - 1.0f);

				RG_CHECK(fabsf(rg_v3_length(normal) - 1.0f) < 0.02f);
				RG_CHECK(normal.z > 0.3f);
			}
		}
	}

	/* Identical descriptors generate identical pixels. */
	{
		rg_texture_data first;
		rg_texture_data second;

		size_t bytes = (size_t)64u * 64u * 4u;

		desc = texture_desc_default(RG_TEXGEN_RUST, 5u);
		RG_CHECK(rg_texture_generate(&desc, &first, &arena));
		RG_CHECK(rg_texture_generate(&desc, &second, &arena));
		RG_CHECK(memcmp(first.pixels, second.pixels, bytes) == 0);
	}

	rg_arena_release(&arena);
}

RG_TEST(test_texture_mips)
{
	rg_arena arena;
	rg_texture_data data;

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 16u, "test_mips"));

	/* A flat colour downsamples to itself at every level. */
	memset(&data, 0, sizeof(data));
	data.width = 8u;
	data.height = 8u;
	data.format = RG_TEXTURE_RGBA8;
	{
		uint8_t *source = rg_arena_alloc(&arena, 8u * 8u * 4u, RG_ARENA_DEFAULT_ALIGN);
		uint32_t index;

		RG_CHECK(source != NULL);
		for (index = 0; index < 8u * 8u; index++) {
			source[index * 4u + 0u] = 40u;
			source[index * 4u + 1u] = 120u;
			source[index * 4u + 2u] = 200u;
			source[index * 4u + 3u] = 255u;
		}
		data.pixels = source;
	}

	rg_texture_build_mips(&data, &arena);
	RG_CHECK_INT(data.mip_count, 4u);
	RG_CHECK(data.mip_offsets != NULL);
	{
		uint32_t level;

		for (level = 1; level < data.mip_count; level++) {
			const uint8_t *texel = data.pixels + data.mip_offsets[level];

			RG_CHECK_INT(texel[0], 40u);
			RG_CHECK_INT(texel[1], 120u);
			RG_CHECK_INT(texel[2], 200u);
			RG_CHECK_INT(texel[3], 255u);
		}
	}
	/* The last mip is a single texel. */
	RG_CHECK_INT(data.mip_offsets[3], 8u * 8u * 4u + 4u * 4u * 4u + 2u * 2u * 4u);

	/* A checkerboard halves into its average, and the chain ends at 1x1. */
	memset(&data, 0, sizeof(data));
	data.width = 4u;
	data.height = 4u;
	data.format = RG_TEXTURE_R8;
	{
		uint8_t *source = rg_arena_alloc(&arena, 4u * 4u, RG_ARENA_DEFAULT_ALIGN);
		uint32_t index;

		RG_CHECK(source != NULL);
		for (index = 0; index < 16u; index++) {
			uint32_t x = index & 3u;
			uint32_t y = index >> 2;
			source[index] = ((x + y) & 1u) ? 255u : 0u;
		}
		data.pixels = source;
	}
	rg_texture_build_mips(&data, &arena);
	RG_CHECK_INT(data.mip_count, 3u);
	RG_CHECK_INT(data.pixels[data.mip_offsets[1]], 128u);
	RG_CHECK_INT(data.pixels[data.mip_offsets[2]], 128u);

	/* Half-float data is not byte-filtered: averaging bit patterns would be
	 * worse than no chain at all. */
	memset(&data, 0, sizeof(data));
	data.width = 8u;
	data.height = 8u;
	data.format = RG_TEXTURE_RGBA16F;
	rg_texture_build_mips(&data, &arena);
	RG_CHECK_INT(data.mip_count, 1u);
	RG_CHECK(data.mip_offsets == NULL);

	rg_arena_release(&arena);
}

static rg_assets *assets_new(rg_job_system *jobs, const rg_asset_sink *sink, uint32_t budget,
			     uint32_t entries)
{
	rg_assets_config config;
	rg_assets *assets = NULL;

	memset(&config, 0, sizeof(config));
	config.cpu_budget_bytes = budget;
	config.max_entries = entries;
	if (!rg_assets_create(&assets, &config, jobs, sink)) {
		return NULL;
	}
	return assets;
}

RG_TEST(test_asset_cache)
{
	rg_job_system *jobs = rg_job_system_create(2);
	asset_sink_recorder recorder;
	rg_asset_sink sink;
	rg_assets *assets;
	rg_texture_gen_desc desc;
	rg_assets_stats stats;
	rg_asset_id first;
	rg_asset_id second;
	rg_asset_id third;
	rg_primitive_desc mesh_desc;
	rg_asset_id mesh_id;
	const rg_mesh_bounds *bounds;

	RG_CHECK(jobs != NULL);
	if (!jobs) {
		return;
	}

	memset(&recorder, 0, sizeof(recorder));
	recorder.next_handle = 1;
	sink = recorder_sink(&recorder);
	assets = assets_new(jobs, &sink, 64u * (uint32_t)RG_MIB, 32u);
	RG_CHECK(assets != NULL);
	if (!assets) {
		rg_job_system_destroy(jobs);
		return;
	}

	desc = texture_desc_default(RG_TEXGEN_ALBEDO, 3u);
	first = rg_assets_request_texture(assets, &desc);
	RG_CHECK(first != RG_ASSET_NONE);
	RG_CHECK_INT(rg_assets_state(assets, first), RG_ASSET_PENDING);
	RG_CHECK_INT(rg_assets_texture(assets, first), 0u);

	/* Generation finishing is not the same as being usable: only the pump
	 * uploads. */
	rg_job_wait_all(jobs);
	RG_CHECK_INT(rg_assets_state(assets, first), RG_ASSET_PENDING);
	RG_CHECK_INT(recorder.texture_uploads, 0);

	rg_assets_pump(assets);
	RG_CHECK_INT(rg_assets_state(assets, first), RG_ASSET_READY);
	RG_CHECK_INT(recorder.texture_uploads, 1);
	RG_CHECK(rg_assets_texture(assets, first) != 0u);
	RG_CHECK_INT(recorder.last_texture_width, 64u);
	RG_CHECK_INT(recorder.last_texture_mips, 7u);

	/* The second identical request is a cache hit with no extra work. */
	second = rg_assets_request_texture(assets, &desc);
	RG_CHECK_INT(second, first);
	RG_CHECK_INT(recorder.texture_uploads, 1);

	/* A request while another identical one is still generating reuses the
	 * pending entry rather than starting a second job. */
	desc.seed = 4u;
	third = rg_assets_request_texture(assets, &desc);
	RG_CHECK(third != RG_ASSET_NONE);
	RG_CHECK_INT(rg_assets_request_texture(assets, &desc), third);
	rg_job_wait_all(jobs);
	rg_assets_pump(assets);
	RG_CHECK_INT(recorder.texture_uploads, 2);
	RG_CHECK_INT(rg_assets_state(assets, third), RG_ASSET_READY);

	stats = rg_assets_get_stats(assets);
	RG_CHECK_INT(stats.entries, 2);
	RG_CHECK_INT(stats.ready, 2);
	RG_CHECK_INT(stats.pending, 0);
	RG_CHECK_INT(stats.uploads, 2);
	RG_CHECK_INT(stats.cache_hits, 2);
	RG_CHECK(stats.cpu_bytes > 0u);

	/* Meshes take the same path, with bounds reported. */
	memset(&mesh_desc, 0, sizeof(mesh_desc));
	mesh_desc.kind = RG_PRIMITIVE_SPHERE;
	mesh_desc.segments = 2;
	mesh_desc.radius = 1.5f;
	mesh_id = rg_assets_request_mesh(assets, &mesh_desc);
	RG_CHECK(mesh_id != RG_ASSET_NONE);
	rg_job_wait_all(jobs);
	rg_assets_pump(assets);
	RG_CHECK_INT(rg_assets_state(assets, mesh_id), RG_ASSET_READY);
	RG_CHECK_INT(recorder.mesh_uploads, 1);
	RG_CHECK(rg_assets_mesh(assets, mesh_id) != 0u);
	RG_CHECK_INT(rg_assets_mesh(assets, first), 0u);
	bounds = rg_assets_bounds(assets, mesh_id);
	RG_CHECK(bounds != NULL);
	if (bounds) {
		RG_CHECK(fabsf(bounds->max.x - 1.5f) < 5e-2f);
		RG_CHECK(fabsf(bounds->min.y + 1.5f) < 5e-2f);
	}
	RG_CHECK(rg_assets_bounds(assets, first) == NULL);

	/* A slot recycled past 65 535 times keeps handing out usable ids. The
	 * generation shares the id with the slot index, so letting it grow out of its
	 * 16 bits makes every later id resolve to nothing. */
	{
		asset_sink_recorder churn_recorder;
		rg_asset_sink churn_sink;
		rg_assets *churn;
		rg_primitive_desc cube;
		int cycle;

		memset(&churn_recorder, 0, sizeof(churn_recorder));
		churn_recorder.next_handle = 1;
		churn_sink = recorder_sink(&churn_recorder);
		/* One slot, and a budget of zero set after creation: every release frees
		 * the slot again, so the same slot is recycled each time. */
		churn = assets_new(NULL, &churn_sink, 1u, 1u);
		RG_CHECK(churn != NULL);
		if (churn) {
			rg_assets_set_budget(churn, 0u);
			rg_asset_id recycled = RG_ASSET_NONE;

			memset(&cube, 0, sizeof(cube));
			cube.kind = RG_PRIMITIVE_CUBE;
			cube.radius = 0.5f;
			cube.height = 1.0f;
			for (cycle = 0; cycle < 65538; cycle++) {
				rg_asset_id id;

				cube.radius = 0.5f + (float)(cycle % 64) * 0.01f;
				id = rg_assets_request_mesh(churn, &cube);
				RG_CHECK(id != RG_ASSET_NONE);
				rg_assets_pump(churn);
				rg_assets_release(churn, id);
				rg_assets_pump(churn);
			}
			cube.radius = 2.0f;
			recycled = rg_assets_request_mesh(churn, &cube);
			rg_assets_pump(churn);
			RG_CHECK_INT(rg_assets_state(churn, recycled), RG_ASSET_READY);
			RG_CHECK(rg_assets_mesh(churn, recycled) != 0u);
			rg_assets_release(churn, recycled);
			rg_assets_destroy(churn);
		}
	}

	rg_assets_release(assets, first);
	rg_assets_release(assets, second);
	rg_assets_release(assets, third);
	rg_assets_release(assets, mesh_id);
	rg_assets_destroy(assets);
	/* Every uploaded handle is released on the way out. */
	RG_CHECK_INT(recorder.texture_releases, 2);
	RG_CHECK_INT(recorder.mesh_releases, 1);
	rg_job_system_destroy(jobs);
}

RG_TEST(test_asset_budget)
{
	rg_job_system *jobs = rg_job_system_create(2);
	asset_sink_recorder recorder;
	rg_asset_sink sink;
	rg_assets *assets;
	rg_texture_gen_desc desc;
	rg_asset_id ids[4];
	rg_assets_stats stats;
	uint32_t index;
	const uint32_t entry_bytes = 64u * 64u * 4u * 3u / 2u;

	RG_CHECK(jobs != NULL);
	if (!jobs) {
		return;
	}

	memset(&recorder, 0, sizeof(recorder));
	recorder.next_handle = 1;
	sink = recorder_sink(&recorder);
	/* Room for one texture, so three of four have to go. */
	assets = assets_new(jobs, &sink, entry_bytes + entry_bytes / 2u, 16u);
	RG_CHECK(assets != NULL);
	if (!assets) {
		rg_job_system_destroy(jobs);
		return;
	}

	for (index = 0; index < 4; index++) {
		desc = texture_desc_default(RG_TEXGEN_GRASS, 100u + index);
		ids[index] = rg_assets_request_texture(assets, &desc);
		RG_CHECK(ids[index] != RG_ASSET_NONE);
	}
	rg_job_wait_all(jobs);
	rg_assets_pump(assets);

	stats = rg_assets_get_stats(assets);
	RG_CHECK_INT(stats.ready, 4);
	RG_CHECK_INT(stats.uploads, 4);
	RG_CHECK_INT(recorder.texture_uploads, 4);
	/* Referenced entries are never evicted, however far over budget. */
	RG_CHECK_INT(stats.evictions, 0);
	RG_CHECK(stats.cpu_bytes > (uint64_t)entry_bytes);

	for (index = 0; index < 4; index++) {
		rg_assets_release(assets, ids[index]);
	}

	rg_assets_pump(assets);
	stats = rg_assets_get_stats(assets);
	RG_CHECK(stats.evictions >= 3u);
	RG_CHECK(stats.cpu_bytes <= (uint64_t)entry_bytes + entry_bytes / 2u);
	RG_CHECK_INT(recorder.texture_releases, (int)stats.evictions);
	/* The least recently used ones went first; the newest survives. */
	RG_CHECK_INT(rg_assets_state(assets, ids[3]), RG_ASSET_READY);
	RG_CHECK_INT(rg_assets_state(assets, ids[0]), RG_ASSET_FAILED);
	RG_CHECK_INT(stats.ready, 1);

	/* Shrinking the budget evicts immediately. */
	rg_assets_set_budget(assets, 1u);
	stats = rg_assets_get_stats(assets);
	RG_CHECK_INT(stats.ready, 0);
	RG_CHECK_INT(stats.entries, 0);
	RG_CHECK(stats.cpu_bytes == 0u);
	RG_CHECK_INT(recorder.texture_releases, 4);

	rg_assets_destroy(assets);
	rg_job_system_destroy(jobs);
}
