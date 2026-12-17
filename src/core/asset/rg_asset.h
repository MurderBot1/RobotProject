#ifndef RG_ASSET_H
#define RG_ASSET_H

/* Procedural asset layer.
 *
 * Nothing in this project is loaded from a file. Meshes, textures and terrain are
 * generated from code, parameterised by a descriptor, keyed by the hash of that
 * descriptor, and cached. This layer owns the whole pipeline:
 *
 *   request(descriptor) -> key -> cache hit? -> job generates CPU data
 *                                        -> rg_assets_pump uploads it
 *                                        -> caller reads a renderer handle
 *
 * Requests are non-blocking: the first call returns an id whose state is
 * RG_ASSET_PENDING, and the game draws nothing for it until pump() reports
 * RG_ASSET_READY. Generation runs on the job system so a new texture never
 * stalls a frame, and completed work is uploaded on the main thread.
 *
 * Budgets: the cache tracks live CPU bytes and drops least-recently-used entries
 * above its budget. GPU handles are released through the sink's destroy calls, so
 * a planet's worth of chunks can stream without leaking.
 *
 * The layer is deliberately device-free: it hands data to an rg_asset_sink the
 * app installs (the real one calls rg_gfx_*), which also makes the cache, budget
 * and key behaviour testable headless with a fake sink.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/job/rg_job.h"
#include "../core/math/rg_math.h"
#include "../gfx/rg_gfx_types.h"

typedef uint32_t rg_asset_id;
#define RG_ASSET_NONE 0u

typedef struct rg_assets rg_assets;

typedef struct {
	rg_vertex *vertices;
	uint32_t vertex_count;
	uint32_t *indices;
	uint32_t index_count;
	rg_mesh_bounds bounds;
} rg_mesh_data;

typedef struct {
	uint32_t width;
	uint32_t height;
	rg_texture_format format;
	uint32_t mip_count;
	uint8_t *pixels; /* all mips, tightly packed, mip 0 first */
	uint32_t *mip_offsets;
} rg_texture_data;

/* The device side. Installed once by the app; tests install a recorder. */
typedef struct {
	void *user;
	uint64_t (*upload_mesh)(void *user, const rg_mesh_data *data);
	void (*upload_texture)(void *user, const rg_texture_desc *desc, const rg_texture_data *data,
			       uint64_t *out_texture);
	void (*release_mesh)(void *user, uint64_t mesh);
	void (*release_texture)(void *user, uint64_t texture);
} rg_asset_sink;

typedef enum {
	RG_ASSET_PENDING = 0,
	RG_ASSET_READY,
	RG_ASSET_FAILED
} rg_asset_state;

typedef enum {
	RG_TEXGEN_ALBEDO = 0,	/* rock/soil colour with wear */
	RG_TEXGEN_NORMAL,	/* normal map derived from the same height field */
	RG_TEXGEN_ORM,		/* occlusion/roughness/metallic pack */
	RG_TEXGEN_GRASS,	/* vegetation-tinted albedo */
	RG_TEXGEN_SAND,
	RG_TEXGEN_CRACKED,
	RG_TEXGEN_SKY_GRADIENT,
	RG_TEXGEN_GLOW,
	RG_TEXGEN_RUST,
	RG_TEXGEN_KIND_COUNT
} rg_texgen_kind;

typedef struct {
	rg_texgen_kind kind;
	uint32_t width;
	uint32_t height;
	uint32_t seed;
	float scale;	   /* noise frequency multiplier */
	int octaves;
	rg_vec3 color_a;   /* base colour */
	rg_vec3 color_b;   /* secondary colour */
	float roughness_base;
	float metallic_base;
	float detail_strength;
} rg_texture_gen_desc;

typedef struct {
	/* Terrain chunk: square patch of heightfield, centred on origin. Every field
	   of rg_terrain_params the surface is built from is here as well: a desc that
	   could not carry one of them would describe a different surface from the one
	   rg_terrain_height returns, and anything anchored to that height -- props,
	   props' shadows, a camera -- would sit above or below the drawn ground. */
	float origin_x;
	float origin_z;
	float size;	  /* metres across */
	uint32_t resolution; /* quads per side */
	uint32_t lod;	 /* 0 = full resolution; each level halves */
	uint32_t seed;
	float amplitude;
	float frequency;
	int octaves;
	float ridged_mix;
	float warp;
	float base_height;
} rg_terrain_chunk_desc;

typedef struct {
	uint32_t cpu_budget_bytes;
	uint32_t max_entries;
} rg_assets_config;

/* --- terrain height, shared with physics --- */
typedef struct {
	uint32_t seed;
	float amplitude;
	float frequency;
	int octaves;
	float ridged_mix;
	float warp;
	float base_height;
} rg_terrain_params;

float rg_terrain_height(const rg_terrain_params *params, float x, float z);

/* The params a chunk's mesh is generated from, built from its descriptor. */
void rg_terrain_params_from_chunk(const rg_terrain_chunk_desc *chunk,
				  rg_terrain_params *out);
rg_vec3 rg_terrain_normal(const rg_terrain_params *params, float x, float z);

/* The params a chunk is built from: the scene's params with the chunk's own
   fields applied. The generator and rg_terrain_mesh_height both go through this,
   so the surface a mesh is made of and the surface a sampler reads back cannot
   drift apart. */
void rg_terrain_chunk_params(const rg_terrain_chunk_desc *desc,
			     const rg_terrain_params *params, rg_terrain_params *out);
/* The height the chunk *mesh* has at a world point: the triangle interpolation
   the drawn grid performs, not the analytic field. A prop placed here sits on
   the ground that is drawn, at the cost of up to half a cell of the field's own
   detail, which the mesh does not have either. */
float rg_terrain_mesh_height(const rg_terrain_chunk_desc *desc,
			     const rg_terrain_params *params, float x, float z);

/* --- lifecycle --- */
bool rg_assets_create(rg_assets **out_assets, const rg_assets_config *config,
		      rg_job_system *jobs, const rg_asset_sink *sink);
void rg_assets_destroy(rg_assets *assets);
/* Main thread, once per frame: uploads finished work, evicts over budget. */
void rg_assets_pump(rg_assets *assets);
/* Statistics for the frame log and the overlay. */
typedef struct {
	uint32_t entries;
	uint32_t pending;
	uint32_t ready;
	uint64_t cpu_bytes;
	uint64_t uploads;
	uint64_t cache_hits;
	uint64_t evictions;
} rg_assets_stats;
rg_assets_stats rg_assets_get_stats(const rg_assets *assets);
void rg_assets_set_budget(rg_assets *assets, uint32_t cpu_budget_bytes);

/* --- requests (any thread) --- */
rg_asset_id rg_assets_request_mesh(rg_assets *assets, const rg_primitive_desc *desc);
rg_asset_id rg_assets_request_terrain(rg_assets *assets, const rg_terrain_chunk_desc *desc);
rg_asset_id rg_assets_request_texture(rg_assets *assets, const rg_texture_gen_desc *desc);
/* Keeps a mesh resident; releases a reference taken by a request. */
void rg_assets_retain(rg_assets *assets, rg_asset_id id);
void rg_assets_release(rg_assets *assets, rg_asset_id id);

rg_asset_state rg_assets_state(const rg_assets *assets, rg_asset_id id);
uint64_t rg_assets_mesh(const rg_assets *assets, rg_asset_id id);
uint64_t rg_assets_texture(const rg_assets *assets, rg_asset_id id);
const rg_mesh_bounds *rg_assets_bounds(const rg_assets *assets, rg_asset_id id);

/* --- generators (pure CPU, usable directly and from tests) --- */
bool rg_mesh_generate_primitive(const rg_primitive_desc *desc, rg_mesh_data *out_data,
				rg_arena *arena);
bool rg_mesh_generate_terrain_chunk(const rg_terrain_chunk_desc *desc,
				    const rg_terrain_params *params, rg_mesh_data *out_data,
				    rg_arena *arena);
bool rg_texture_generate(const rg_texture_gen_desc *desc, rg_texture_data *out_data,
			 rg_arena *arena);
/* Builds the mip chain for 8-bit formats in place (allocates from the arena). */
void rg_texture_build_mips(rg_texture_data *data, rg_arena *arena);
/* Derives a tangent basis for a mesh that has positions, normals and UVs. */
void rg_mesh_generate_tangents(rg_mesh_data *data);

#endif
