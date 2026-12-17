#include <math.h>
#include <stdio.h>
#include <string.h>
#include <windows.h>

#include "diag.h"
#include "rg_alien_material.h"
#include "rg_alien_render.h"
#include "game.h"
#include "rg_asset.h"
#include "rg_audio.h"
#include "rg_gfx.h"
#include "rg_input.h"
#include "rg_job.h"
#include "rg_math.h"
#include "rg_noise.h"
#include "rg_drone.h"
#include "rg_drone_mesh.h"
#include "rg_phys.h"
#include "rg_scene.h"
#include "rg_view.h"
#include "timestep.h"
#include "version.h"

/* The demo planet surface.
 *
 * Five by five chunks of heightfield, procedurally textured, lit by one sun and a
 * sky built from the same code the IBL bake uses. Every rock and crystal is an
 * entity with a transform and a renderable, so the scene layer is exercised by the
 * thing the screenshots show rather than by a test-only path. */

#define CHUNK_GRID 5
#define CHUNK_SIZE 160.0f
#define CHUNK_RESOLUTION 100
#define MAX_ENTITIES_ARENA (8u * RG_MIB)
#define MAX_POINT_LIGHTS 64
#define FRAME_HISTORY 240
#define CAPTURE_WARMUP_FRAMES 48
#define CAPTURE_SETTLE_FRAMES 6

typedef struct {
	rg_asset_id asset;
	rg_mesh mesh;
	float origin_x;
	float origin_z;
	uint32_t lod;
} rg_chunk;

typedef struct {
	const char *name;
	float elevation_deg;
	float azimuth_deg;
	rg_vec3 sun_color;
	float sun_intensity;
	rg_vec3 zenith;
	rg_vec3 horizon;
	rg_vec3 ground;
	float rayleigh;
	float turbidity;
	float cloud_coverage;
	float exposure;
	float camera_dx;
	float camera_dz;
	float camera_height;
	bool map_inset;
	bool look_downhill;
	/* When set, the camera is placed here instead of hunting for a ridge. */
	bool anchored;
	rg_vec3 anchor_eye;
	rg_vec3 anchor_look;
	float fog_density;
	/* Azimuth to look along, and how far down; negative azimuth means "aim at the
	   lowest ground nearby", which is how a shot finds a valley on its own. */
	float look_azimuth_deg;
	float look_pitch_deg;
} rg_shot;

struct rg_game {
	void *window;
	rg_game_config config;

	rg_gfx *gfx;
	rg_audio *audio;
	rg_mixer *mixer;
	rg_job_system *jobs;
	rg_assets *assets;
	rg_scene *scene;
	rg_views *views;
	rg_phys_world *phys;
	rg_input *input;

	rg_clock clock;
	rg_phys_character character;
	rg_terrain_params terrain;

	rg_view_id view_first_person;
	rg_view_id view_map;
	rg_vec3 player_position;
	rg_vec3 player_previous;
	float yaw;
	float pitch;

	rg_chunk chunks[CHUNK_GRID * CHUNK_GRID];
	uint32_t chunk_count;

	rg_texture tex_rock_albedo;
	rg_texture tex_rock_normal;
	rg_texture tex_orm;
	rg_texture tex_sand;
	rg_texture tex_grass;
	rg_mesh mesh_rock;
	rg_mesh mesh_crystal;
	rg_asset_id asset_albedo;
	rg_asset_id asset_normal;
	rg_asset_id asset_orm;
	rg_asset_id asset_sand;
	rg_asset_id asset_grass;
	rg_asset_id asset_rock_mesh;
	rg_asset_id asset_crystal_mesh;

	rg_material material_terrain;
	rg_material material_rock;
	rg_material material_crystal;
	bool materials_ready;

	/* Aliens are drawn by their own module, which only needs the device. They are
	 * not scene entities yet: a shipped planet spawns them through the scene, and
	 * this showcase exists to judge the geometry and the materials. */
	rg_alien_render *aliens;
	rg_alien_maps crystal_maps;
	rg_arena alien_arena;
	rg_vec2 alien_stage;
	rg_vec3 alien_view_eye;
	rg_vec3 alien_view_look;
	bool alien_view_valid;

	rg_component_type type_transform;
	rg_component_type type_renderable;

	rg_gfx_point_light point_lights[MAX_POINT_LIGHTS];
	uint32_t point_light_count;

	rg_gfx_frame_params params;
	double time;
	uint64_t frames;
	double frame_ms[FRAME_HISTORY];
	uint32_t frame_cursor;
	uint32_t frame_filled;

	bool capture_mode;
	bool capture_done;
	bool capture_ready;
	uint32_t capture_preroll;
	uint32_t capture_index;
	uint32_t capture_wait;
	double capture_clock;

	bool wireframe;
	uint32_t pass_mask;
	bool has_audio;
	rg_voice ambient_voice;
};

/* --- asset sink: the only place the asset layer meets the device --- */

typedef struct {
	rg_gfx *gfx;
} rg_sink_user;

static uint64_t sink_upload_mesh(void *user, const rg_mesh_data *data)
{
	rg_gfx *gfx = ((rg_sink_user *)user)->gfx;

	return rg_gfx_mesh_create(gfx, data->vertices, data->vertex_count, data->indices,
				  data->index_count, &data->bounds);
}

static void sink_upload_texture(void *user, const rg_texture_desc *desc, const rg_texture_data *data,
				uint64_t *out_texture)
{
	rg_gfx *gfx = ((rg_sink_user *)user)->gfx;

	*out_texture = rg_gfx_texture_create(gfx, desc, data->pixels, data->mip_count);
}

static void sink_release_mesh(void *user, uint64_t mesh)
{
	rg_gfx_mesh_destroy(((rg_sink_user *)user)->gfx, mesh);
}

static void sink_release_texture(void *user, uint64_t texture)
{
	rg_gfx_texture_destroy(((rg_sink_user *)user)->gfx, texture);
}

/* --- terrain --- */

static bool phys_terrain_query(void *user, float x, float z, float *out_height, rg_vec3 *out_normal)
{
	const rg_game *game = (const rg_game *)user;

	if (out_height) {
		*out_height = rg_terrain_height(&game->terrain, x, z);
	}
	if (out_normal) {
		*out_normal = rg_terrain_normal(&game->terrain, x, z);
	}
	return true;
}

static float terrain_at(const rg_game *game, float x, float z)
{
	return rg_terrain_height(&game->terrain, x, z);
}

static rg_vec3 terrain_normal_at(const rg_game *game, float x, float z)
{
	return rg_terrain_normal(&game->terrain, x, z);
}

static rg_vec3 sun_direction(float elevation_deg, float azimuth_deg)
{
	float elevation = elevation_deg * RG_DEG_TO_RAD;
	float azimuth = azimuth_deg * RG_DEG_TO_RAD;
	rg_vec3 direction = { cosf(elevation) * sinf(azimuth), sinf(elevation),
			      cosf(elevation) * cosf(azimuth) };

	return rg_v3_normalize(direction);
}

/* Picks an eye point on the highest ground within a radius and aims it at the
   lowest, which is how every showcase frame gets a view that shows distance. */
static void pick_viewpoint(const rg_game *game, float centre_x, float centre_z, float radius,
			   float eye_height, rg_vec3 *out_eye, rg_vec3 *out_look)
{
	const int samples = 48;
	float best_height = -1e9f;
	float lowest_height = 1e9f;
	rg_vec3 best = rg_v3(centre_x, 0.0f, centre_z);
	rg_vec3 lowest = best;
	int ix, iz;

	for (iz = 0; iz < samples; iz++) {
		for (ix = 0; ix < samples; ix++) {
			float u = ((float)ix / (float)(samples - 1)) * 2.0f - 1.0f;
			float v = ((float)iz / (float)(samples - 1)) * 2.0f - 1.0f;
			float x = centre_x + u * radius;
			float z = centre_z + v * radius;
			float height = terrain_at(game, x, z);

			if (height > best_height) {
				best_height = height;
				best = rg_v3(x, height, z);
			}
			if (height < lowest_height && rg_v3_length_sq(rg_v3_sub(rg_v3(x, 0.0f, z), rg_v3(centre_x, 0.0f, centre_z))) < radius * radius * 0.5f) {
				lowest_height = height;
				lowest = rg_v3(x, height, z);
			}
		}
	}

	*out_eye = rg_v3(best.x, best.y + eye_height, best.z);
	*out_look = rg_v3(lowest.x, lowest.y + 12.0f, lowest.z);
}

/* --- content --- */

static const rg_shot shots[] = {
	/* Debug frame: fixed camera, a ring of generated geometry at known distance,
	   fog off. Used while tuning the shading path. */
	{ "scene-00-closeup", 34.0f, 210.0f, { 1.0f, 0.95f, 0.88f }, 2.1f,
	  { 0.16f, 0.32f, 0.62f }, { 0.74f, 0.82f, 0.92f }, { 0.30f, 0.27f, 0.24f }, 1.0f, 2.0f, 0.25f,
	  1.15f, 0.0f, 0.0f, 6.0f, false, false, true, { 0.0f, 12.0f, 30.0f }, { 0.0f, 6.0f, 0.0f }, 0.0f,
	  -1.0f, 0.0f },
	/* A low sunrise across eroded ridges: the frame that shows off long shadows,
	   the atmosphere gradient and the terrain detail up close. */
	{ "scene-01-sunrise", 7.5f, 96.0f, { 1.0f, 0.62f, 0.34f }, 3.6f,
	  { 0.14f, 0.26f, 0.54f }, { 0.98f, 0.70f, 0.47f }, { 0.24f, 0.21f, 0.18f }, 1.6f, 2.4f, 0.30f,
	  1.55f, -40.0f, 20.0f, 2.4f, false, false, false, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 0.0f,
	  96.0f, -6.0f },
	/* High sun on a plateau rim, looking along a valley: shadow quality, SSAO and
	   specular response from the rock at close range. */
	{ "scene-02-noon", 54.0f, 140.0f, { 1.0f, 0.96f, 0.90f }, 2.1f,
	  { 0.13f, 0.31f, 0.62f }, { 0.72f, 0.80f, 0.90f }, { 0.30f, 0.27f, 0.24f }, 1.0f, 1.8f, 0.22f,
	  1.15f, 70.0f, -60.0f, 3.0f, false, false, false, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 0.0f,
	  300.0f, -9.0f },
	/* The alien roster on real terrain: seven species in a line, each posed by
	   the procedural animation solver and lit by the full pipeline. */
	{ "scene-04-aliens", 26.0f, 120.0f, { 1.0f, 0.92f, 0.82f }, 3.1f,
	  { 0.16f, 0.34f, 0.62f }, { 0.86f, 0.78f, 0.68f }, { 0.30f, 0.26f, 0.20f }, 1.4f, 2.0f,
	  0.26f, 1.3f, 0.0f, 0.0f, 3.0f, false, false, true, { 0.0f, 5.0f, 17.0f },
	  { 0.0f, 1.2f, 8.0f }, 0.0f, -1.0f, 0.0f },
	/* Dusk, with the squad map inset in the corner: proves the multi-view path. */
	{ "scene-03-dusk-map", 3.0f, 250.0f, { 1.0f, 0.45f, 0.26f }, 4.2f,
	  { 0.09f, 0.15f, 0.36f }, { 0.60f, 0.36f, 0.44f }, { 0.16f, 0.14f, 0.14f }, 2.1f, 3.0f, 0.42f,
	  1.75f, 20.0f, 110.0f, 2.2f, true, true, false, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, 0.0f,
	  210.0f, -7.0f },
	/* Drone close-ups: the airframe hovering at DEMO_DRONE_HEIGHT with both modules
	   fitted, camera anchored a couple of metres away, fog off. */
	{ "drone-three-quarter", 42.0f, 205.0f, { 1.0f, 0.95f, 0.88f }, 2.4f,
	  { 0.16f, 0.32f, 0.62f }, { 0.74f, 0.82f, 0.92f }, { 0.30f, 0.27f, 0.24f }, 1.0f, 2.0f, 0.25f,
	  1.15f, 0.0f, 0.0f, 6.0f, false, false, true, { 1.35f, 6.15f, 2.05f },
	  { 0.0f, 3.0f, 0.0f }, 0.0f, -1.0f, 0.0f },
	{ "drone-underside", 34.0f, 150.0f, { 1.0f, 0.93f, 0.86f }, 2.1f,
	  { 0.15f, 0.30f, 0.60f }, { 0.72f, 0.80f, 0.90f }, { 0.30f, 0.27f, 0.24f }, 1.0f, 2.0f, 0.25f,
	  1.10f, 0.0f, 0.0f, 6.0f, false, false, true, { 1.05f, 4.85f, 1.55f },
	  { 0.0f, 3.15f, 0.0f }, 0.0f, -1.0f, 0.0f },
	{ "drone-modules", 48.0f, 230.0f, { 1.0f, 0.96f, 0.90f }, 2.6f,
	  { 0.16f, 0.32f, 0.62f }, { 0.74f, 0.82f, 0.92f }, { 0.30f, 0.27f, 0.24f }, 1.0f, 2.0f, 0.25f,
	  1.20f, 0.0f, 0.0f, 6.0f, false, false, true, { 0.62f, 4.30f, 0.80f },
	  { 0.0f, 3.05f, 0.0f }, 0.0f, -1.0f, 0.0f },
};

static void request_textures(rg_game *game)
{
	rg_texture_gen_desc desc;

	memset(&desc, 0, sizeof desc);
	desc.kind = RG_TEXGEN_ALBEDO;
	desc.width = 2048;
	desc.height = 2048;
	desc.seed = 1337u;
	desc.scale = 6.0f;
	desc.octaves = 6;
	desc.color_a = rg_v3(0.34f, 0.29f, 0.24f);
	desc.color_b = rg_v3(0.52f, 0.45f, 0.37f);
	desc.roughness_base = 0.82f;
	desc.detail_strength = 0.75f;
	game->asset_albedo = rg_assets_request_texture(game->assets, &desc);

	desc.kind = RG_TEXGEN_NORMAL;
	desc.color_a = rg_v3(0.34f, 0.29f, 0.24f);
	desc.color_b = rg_v3(0.52f, 0.45f, 0.37f);
	game->asset_normal = rg_assets_request_texture(game->assets, &desc);

	desc.kind = RG_TEXGEN_ORM;
	desc.roughness_base = 0.78f;
	desc.metallic_base = 0.04f;
	game->asset_orm = rg_assets_request_texture(game->assets, &desc);

	desc.kind = RG_TEXGEN_SAND;
	desc.width = 1024;
	desc.height = 1024;
	desc.seed = 991u;
	desc.scale = 9.0f;
	desc.color_a = rg_v3(0.62f, 0.52f, 0.36f);
	desc.color_b = rg_v3(0.78f, 0.66f, 0.47f);
	game->asset_sand = rg_assets_request_texture(game->assets, &desc);

	desc.kind = RG_TEXGEN_GRASS;
	desc.seed = 4242u;
	desc.color_a = rg_v3(0.24f, 0.31f, 0.16f);
	desc.color_b = rg_v3(0.38f, 0.44f, 0.22f);
	game->asset_grass = rg_assets_request_texture(game->assets, &desc);
}

static void request_geometry(rg_game *game)
{
	rg_primitive_desc primitive;
	rg_terrain_chunk_desc chunk;
	uint32_t ix, iz;

	memset(&primitive, 0, sizeof primitive);
	primitive.kind = RG_PRIMITIVE_SPHERE;
	primitive.segments = 3;
	primitive.rings = 2;
	primitive.radius = 1.0f;
	game->asset_rock_mesh = rg_assets_request_mesh(game->assets, &primitive);

	primitive.kind = RG_PRIMITIVE_CYLINDER;
	primitive.segments = 6;
	primitive.rings = 2;
	primitive.radius = 0.22f;
	primitive.height = 2.4f;
	game->asset_crystal_mesh = rg_assets_request_mesh(game->assets, &primitive);

	memset(&chunk, 0, sizeof chunk);
	chunk.seed = game->terrain.seed;
	chunk.amplitude = game->terrain.amplitude;
	chunk.frequency = game->terrain.frequency;
	chunk.octaves = game->terrain.octaves;
	chunk.ridged_mix = game->terrain.ridged_mix;
	chunk.warp = game->terrain.warp;
	chunk.resolution = CHUNK_RESOLUTION;
	chunk.size = CHUNK_SIZE;
	chunk.lod = 0;

	game->chunk_count = 0;
	for (iz = 0; iz < CHUNK_GRID; iz++) {
		for (ix = 0; ix < CHUNK_GRID; ix++) {
			rg_chunk *slot = &game->chunks[game->chunk_count];

			chunk.origin_x = ((float)ix - (float)(CHUNK_GRID - 1) * 0.5f) * CHUNK_SIZE;
			chunk.origin_z = ((float)iz - (float)(CHUNK_GRID - 1) * 0.5f) * CHUNK_SIZE;
			slot->asset = rg_assets_request_terrain(game->assets, &chunk);
			slot->mesh = RG_MESH_NONE;
			slot->origin_x = chunk.origin_x;
			slot->origin_z = chunk.origin_z;
			slot->lod = 0;
			game->chunk_count++;
		}
	}
}

static void spawn_anchor_props(rg_game *game)
{
	uint32_t i;

	/* A ring of generated rocks and crystals around the world origin. The
	   deterministic debug frame looks at it, so a regression in the shading path
	   is visible in one screenshot. */
	for (i = 0; i < 9; i++) {
		float angle = (float)i * (RG_TAU / 9.0f);
		float radius = 9.0f + (float)(i % 3) * 4.0f;
		float x = cosf(angle) * radius;
		float z = sinf(angle) * radius;
		float scale = 1.2f + (float)(i % 4) * 0.7f;
		rg_entity entity = rg_scene_spawn(game->scene);
		rg_transform_component *transform = rg_scene_add(game->scene, entity, game->type_transform);
		rg_renderable_component *renderable =
			rg_scene_add(game->scene, entity, game->type_renderable);

		if (!transform || !renderable) {
			rg_scene_destroy_deferred(game->scene, entity);
			continue;
		}
		transform->local.position = rg_v3(x, terrain_at(game, x, z) + scale * 0.3f, z);
		transform->local.rotation =
			rg_quat_axis_angle(rg_v3_normalize(rg_v3(angle, 0.4f, -angle)), angle * 1.7f);
		transform->local.scale = rg_v3(scale, scale * 0.8f, scale);
		transform->parent = RG_ENTITY_NONE;
		transform->dirty = 1;
		renderable->mesh = (i % 3 == 0) ? game->mesh_crystal : game->mesh_rock;
		renderable->material = (i % 3 == 0) ? game->material_crystal : game->material_rock;
		renderable->visible = 1;
	}
}

static void spawn_scenery(rg_game *game)
{
	uint32_t i;
	const uint32_t rocks = 190;

	spawn_anchor_props(game);

	for (i = 0; i < rocks; i++) {
		uint32_t seed = rg_hash_u32(0x51ed + i * 7919u);
		float u = rg_hash_to_unit((float)(seed & 1023u), (float)((seed >> 10) & 1023u));
		float v = rg_hash_to_unit((float)((seed >> 3) & 1023u), (float)((seed >> 13) & 1023u));
		float x = (u * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.46f;
		float z = (v * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.46f;
		float scale = 0.6f + rg_hash_to_unit((float)seed, 3.0f) * 3.4f;
		rg_vec3 normal = terrain_normal_at(game, x, z);
		rg_entity entity = rg_scene_spawn(game->scene);
		rg_transform_component *transform = rg_scene_add(game->scene, entity, game->type_transform);
		rg_renderable_component *renderable =
			rg_scene_add(game->scene, entity, game->type_renderable);

		if (!transform || !renderable || !game->materials_ready) {
			rg_scene_destroy_deferred(game->scene, entity);
			continue;
		}

		transform->local.position = rg_v3(x, terrain_at(game, x, z) - scale * 0.35f, z);
		transform->local.rotation = rg_quat_from_to(rg_v3(0.0f, 1.0f, 0.0f), normal);
		transform->local.scale = rg_v3(scale * (1.0f + 0.5f * rg_hash_to_unit((float)seed, 7.0f)),
					       scale * (0.7f + 0.5f * rg_hash_to_unit((float)seed, 11.0f)),
					       scale);
		transform->parent = RG_ENTITY_NONE;
		transform->dirty = 1;

		renderable->mesh = game->mesh_rock;
		renderable->material = game->material_rock;
		renderable->visible = 1;
	}

	for (i = 0; i < 26; i++) {
		uint32_t seed = rg_hash_u32(0x9a11 + i * 131u);
		float u = rg_hash_to_unit((float)(seed & 511u), (float)((seed >> 9) & 511u));
		float v = rg_hash_to_unit((float)((seed >> 5) & 511u), (float)((seed >> 15) & 511u));
		float x = (u * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.4f;
		float z = (v * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.4f;
		float scale = 1.4f + rg_hash_to_unit((float)seed, 5.0f) * 2.2f;
		rg_entity entity = rg_scene_spawn(game->scene);
		rg_transform_component *transform = rg_scene_add(game->scene, entity, game->type_transform);
		rg_renderable_component *renderable =
			rg_scene_add(game->scene, entity, game->type_renderable);

		if (!transform || !renderable || !game->materials_ready) {
			rg_scene_destroy_deferred(game->scene, entity);
			continue;
		}

		transform->local.position = rg_v3(x, terrain_at(game, x, z) + scale * 0.6f, z);
		transform->local.rotation = rg_quat_axis_angle(
			rg_v3_normalize(rg_v3(u - 0.5f, 0.2f, v - 0.5f)), u * RG_TAU);
		transform->local.scale = rg_v3(scale * 0.5f, scale, scale * 0.5f);
		transform->parent = RG_ENTITY_NONE;
		transform->dirty = 1;

		renderable->mesh = game->mesh_crystal;
		renderable->material = game->material_crystal;
		renderable->visible = 1;
	}

	rg_scene_flush_destroys(game->scene);
	rg_scene_update_hierarchy(game->scene);
}

/* --- drone showcase --- */

/* The drone module's airframe, drawn by the real renderer. Its geometry is body
   space and rebuilt from state, so the showcase is nine entities - one per material
   slot - sharing one transform. Static buffers: the mesh is a few tens of thousands
   of vertices and this runs once at scene build. */
#define DEMO_DRONE_HEIGHT 3.0f

typedef struct {
	bool ready;
	rg_drone drone;
	rg_mesh meshes[RG_DRONE_MATERIAL_COUNT];
	rg_material materials[RG_DRONE_MATERIAL_COUNT];
} rg_drone_showcase;

static rg_drone_showcase g_drone;
static rg_vertex g_drone_vertices[RG_DRONE_MESH_MAX_VERTICES];
static uint32_t g_drone_indices[RG_DRONE_MESH_MAX_INDICES];
static rg_drone_mesh g_drone_mesh;

static void drone_material(rg_game *game, uint32_t slot, rg_vec4 tint, float roughness,
			   float metallic, float emissive)
{
	rg_material_desc desc;

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = RG_TEXTURE_NONE;
	desc.normal = RG_TEXTURE_NONE;
	desc.orm = game->tex_orm;
	desc.albedo_tint = tint;
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	desc.roughness = roughness;
	desc.metallic = metallic;
	desc.normal_strength = 1.0f;
	desc.emissive = emissive;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "drone_slot";
	g_drone.materials[slot] = rg_gfx_material_create(game->gfx, &desc);
}

static void spawn_drone_showcase(rg_game *game)
{
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 origin;
	uint32_t slot;

	if (g_drone.ready) {
		return;
	}

	origin = rg_v3(0.0f, terrain_at(game, 0.0f, 0.0f) + DEMO_DRONE_HEIGHT, 0.0f);
	rg_drone_init(&g_drone.drone, &config, origin, 0.55f);
	rg_drone_set_modules(&g_drone.drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	for (slot = 0; slot < RG_DRONE_ROTOR_COUNT; ++slot) {
		g_drone.drone.state.rotor[slot] = 0.55f;
		g_drone.drone.state.rotor_angle[slot] = 0.4f * (float)slot + 0.7f;
	}

	if (!rg_drone_mesh_build(&g_drone.drone, &g_drone_mesh, g_drone_vertices,
				 RG_DRONE_MESH_MAX_VERTICES, g_drone_indices,
				 RG_DRONE_MESH_MAX_INDICES)) {
		rg_diag_log("demo: drone mesh did not fit its buffers");
		return;
	}
	rg_diag_log("demo: drone mesh %u triangles, %u vertices, origin y=%f, terrain y=%f",
		    g_drone_mesh.triangles, g_drone_mesh.vertex_count, origin.y,
		    terrain_at(game, 0.0f, 0.0f));

	/* Materials, judged in the real renderer: a warm gunmetal shell so the blue sky
	   does not turn the airframe pale blue, one saturated accent that is paint rather
	   than plastic, bare alloy for the machined parts and near-black for the weapon. */
	drone_material(game, RG_DRONE_MATERIAL_HULL, rg_v4(0.235f, 0.225f, 0.205f, 1.0f), 0.58f, 0.0f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_PAINT, rg_v4(0.50f, 0.175f, 0.02f, 1.0f), 0.50f, 0.0f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_ARM, rg_v4(0.115f, 0.115f, 0.11f, 1.0f), 0.46f, 0.25f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_ALLOY, rg_v4(0.58f, 0.59f, 0.60f, 1.0f), 0.26f, 1.0f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_ROTOR, rg_v4(0.045f, 0.045f, 0.05f, 1.0f), 0.50f, 0.15f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_LENS, rg_v4(0.012f, 0.03f, 0.05f, 1.0f), 0.04f, 0.75f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_TURRET, rg_v4(0.075f, 0.075f, 0.075f, 1.0f), 0.44f, 0.30f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_RUBBER, rg_v4(0.03f, 0.03f, 0.032f, 1.0f), 0.90f, 0.0f,
		       0.0f);
	drone_material(game, RG_DRONE_MATERIAL_GLOW, rg_v4(1.0f, 0.30f, 0.04f, 1.0f), 0.35f, 0.0f,
		       8.0f);

	for (slot = 0; slot < RG_DRONE_MATERIAL_COUNT; ++slot) {
		const rg_drone_mesh_slot *part = &g_drone_mesh.slots[slot];
		rg_entity entity;
		rg_transform_component *transform;
		rg_renderable_component *renderable;

		if (part->vertex_count == 0u || part->index_count == 0u) {
			g_drone.meshes[slot] = RG_MESH_NONE;
			continue;
		}

		g_drone.meshes[slot] = rg_gfx_mesh_create(
			game->gfx, &g_drone_vertices[part->first_vertex], part->vertex_count,
			&g_drone_indices[part->first_index], part->index_count,
			&g_drone_mesh.bounds);

		entity = rg_scene_spawn(game->scene);
		transform = rg_scene_add(game->scene, entity, game->type_transform);
		renderable = rg_scene_add(game->scene, entity, game->type_renderable);
		if (!transform || !renderable) {
			rg_scene_destroy_deferred(game->scene, entity);
			continue;
		}
		transform->local.position = origin;
		transform->local.rotation = rg_quat_identity();
		transform->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
		transform->parent = RG_ENTITY_NONE;
		transform->dirty = 1;
		renderable->mesh = g_drone.meshes[slot];
		renderable->material = g_drone.materials[slot];
		renderable->visible = 1;
	}

	/* The demo composes world transforms once, at the end of spawn_scenery; the
	   airframe is spawned later than that, so it composes its own. */
	rg_scene_flush_destroys(game->scene);
	rg_scene_update_hierarchy(game->scene);

	g_drone.ready = true;
}

static void build_materials(rg_game *game)
{
	rg_material_desc desc;

	game->tex_rock_albedo = (rg_texture)rg_assets_texture(game->assets, game->asset_albedo);
	game->tex_rock_normal = (rg_texture)rg_assets_texture(game->assets, game->asset_normal);
	game->tex_orm = (rg_texture)rg_assets_texture(game->assets, game->asset_orm);
	game->tex_sand = (rg_texture)rg_assets_texture(game->assets, game->asset_sand);
	game->tex_grass = (rg_texture)rg_assets_texture(game->assets, game->asset_grass);
	game->mesh_rock = (rg_mesh)rg_assets_mesh(game->assets, game->asset_rock_mesh);
	game->mesh_crystal = (rg_mesh)rg_assets_mesh(game->assets, game->asset_crystal_mesh);

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_TERRAIN;
	desc.albedo = game->tex_rock_albedo;
	desc.normal = game->tex_rock_normal;
	desc.orm = game->tex_orm;
	desc.detail = game->tex_sand;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(16.0f, 16.0f);
	desc.roughness = 1.0f;
	desc.metallic = 0.0f;
	desc.normal_strength = 1.0f;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "terrain";
	game->material_terrain = rg_gfx_material_create(game->gfx, &desc);

	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = game->tex_rock_albedo;
	desc.normal = game->tex_rock_normal;
	desc.orm = game->tex_orm;
	desc.detail = RG_TEXTURE_NONE;
	desc.uv_scale = rg_v2(3.0f, 3.0f);
	desc.roughness = 0.9f;
	desc.normal_strength = 1.2f;
	desc.opacity = 1.0f;
	desc.debug_name = "rock";
	game->material_rock = rg_gfx_material_create(game->gfx, &desc);

	/* Faceted mineral maps, so the prop reads as rock instead of a flat cyan
	 * placeholder slab. */
	if (rg_alien_maps_build_mineral(game->gfx, rg_v3(0.16f, 0.38f, 0.44f), 90210u, 512u,
					&game->crystal_maps)) {
		desc.albedo = game->crystal_maps.albedo;
		desc.normal = game->crystal_maps.normal;
		desc.orm = game->crystal_maps.orm;
	} else {
		desc.albedo = RG_TEXTURE_NONE;
		desc.normal = RG_TEXTURE_NONE;
		desc.orm = game->tex_orm;
	}
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(2.0f, 2.0f);
	desc.roughness = 0.30f;
	desc.metallic = 0.10f;
	desc.normal_strength = 1.0f;
	desc.emissive = 0.04f;
	desc.opacity = 1.0f;
	desc.debug_name = "crystal";
	game->material_crystal = rg_gfx_material_create(game->gfx, &desc);

	game->materials_ready = true;
}

/* --- aliens --- */

/* The showcase stands the row on a level pad at the stage's own height. Feet IK
 * to the terrain would otherwise put each creature on a different slope of a
 * ridge, which reads as half-buried legs and cannot be framed as a lineup. */
static float alien_pad_height;

static float alien_ground_height(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return alien_pad_height;
}

static rg_vec3 alien_ground_normal(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return rg_v3(0.0f, 1.0f, 0.0f);
}

/* One of each species in a line along X, spaced by each creature's own size, plus
 * a small pack behind so the line has depth. */
static void build_aliens(rg_game *game)
{
	static const uint32_t order[] = { RG_ALIEN_SPECIES_TITAN, RG_ALIEN_SPECIES_STALKER,
					  RG_ALIEN_SPECIES_SERPENT, RG_ALIEN_SPECIES_BURROWER,
					  RG_ALIEN_SPECIES_GRAZER, RG_ALIEN_SPECIES_SWARMER,
					  RG_ALIEN_SPECIES_WINGED };
	float cursor = 0.0f;
	rg_vec2 stage;

	if (game->aliens) {
		return;
	}
	stage = rg_v2(0.0f, 11.0f);
	game->alien_stage = stage;
	alien_pad_height = terrain_at(game, stage.x, stage.y) + 0.05f;
	if (!rg_arena_create(&game->alien_arena, 256u * RG_MIB, "alien render meshes")) {
		return;
	}
	game->aliens = rg_alien_render_create(game->gfx, &game->alien_arena, 16u);
	if (!game->aliens) {
		rg_diag_log("demo: alien render create failed");
		return;
	}
	/* Lay the line out first, then place it centred on the origin: a row that
	 * starts at the origin runs away from the camera and the far species end up
	 * behind a rise. */
	{
		rg_alien_genome genomes[sizeof order / sizeof order[0]];
		float half = 0.0f;
		float offsets[sizeof order / sizeof order[0]];

		for (uint32_t i = 0; i < sizeof order / sizeof order[0]; i++) {
			rg_alien_genome_variant(order[i], 5150u, (i * 3u) % RG_ALIEN_MORPH_VARIANTS,
						&genomes[i]);
			offsets[i] = genomes[i].body_radius * genomes[i].scale * 2.6f;
			half += offsets[i] * (i == 0 ? 1.0f : 2.0f);
		}
		cursor = -half * 0.5f;
		/* Frame from the row's real width: half a row's width over the horizontal
		 * half-fov is the distance at which it exactly fills the frame, times a
		 * margin. Guessing this produced a cropped row every time. */
		{
			float fov_y = 68.0f * RG_DEG_TO_RAD;
			float fov_x = 2.0f * atanf(tanf(fov_y * 0.5f) * (16.0f / 9.0f));
			float distance = (half * 0.5f) / tanf(fov_x * 0.5f) * 0.80f;

			float eye_x = stage.x;
			float eye_z = stage.y + distance;

			game->alien_view_eye =
				rg_v3(eye_x, alien_pad_height + distance * 0.12f + 1.5f, eye_z);
			game->alien_view_look = rg_v3(stage.x, alien_pad_height + 1.4f, stage.y);
			game->alien_view_valid = true;
		}
		for (uint32_t i = 0; i < sizeof order / sizeof order[0]; i++) {
			cursor += offsets[i];
			rg_alien_render_place(game->aliens, &genomes[i],
					      rg_v3(cursor + stage.x, alien_pad_height, stage.y),
					      RG_PI + 0.12f * ((float)i - 3.0f));
			cursor += offsets[i];
		}
	}
	for (uint32_t i = 0; i < 4; i++) {
		rg_alien_genome genome;
		float x = -3.5f + 2.4f * (float)i;

		rg_alien_genome_variant(RG_ALIEN_SPECIES_SWARMER, 5150u, i, &genome);
		rg_alien_render_place(game->aliens, &genome,
				      rg_v3(x + stage.x, alien_pad_height, stage.y + 4.5f), RG_PI);
	}
}

/* --- creation --- */

static void configure_terrain(rg_game *game)
{
	memset(&game->terrain, 0, sizeof game->terrain);
	game->terrain.seed = 20261217u;
	game->terrain.amplitude = 60.0f;
	game->terrain.frequency = 0.035f;
	game->terrain.octaves = 7;
	game->terrain.ridged_mix = 0.58f;
	game->terrain.warp = 0.3f;
	game->terrain.base_height = 0.0f;
}

rg_game *rg_demo_create(void *native_window, const rg_game_config *config)
{
	rg_game *game;
	rg_gfx_config gfx_config;
	rg_assets_config assets_config;
	rg_audio_config audio_config;
	rg_scene_config scene_config;
	rg_phys_config phys_config;
	rg_view_config view_config;
	rg_sink_user *sink_user;
	rg_asset_sink sink;

	game = (rg_game *)rg_calloc(1, sizeof *game);
	if (!game) {
		rg_diag_log("demo: out of memory");
		return NULL;
	}

	game->window = native_window;
	game->config = *config;
	game->yaw = 0.0f;
	game->pitch = -0.12f;
	game->capture_mode = config->capture_dir != NULL || config->capture_file != NULL;

	game->jobs = rg_job_system_create(0);
	if (!game->jobs) {
		rg_diag_log("demo: could not start the job system");
		goto fail;
	}

	memset(&gfx_config, 0, sizeof gfx_config);
	gfx_config.native_window = native_window;
	gfx_config.width = config->width;
	gfx_config.height = config->height;
	gfx_config.vsync = config->vsync;
	gfx_config.msaa = RG_GFX_MSAA_4X;
	gfx_config.shadow_map_size = 2048;
	gfx_config.aniso_level = 8;
	if (!rg_gfx_create(&game->gfx, &gfx_config)) {
		rg_diag_log("demo: could not create the renderer");
		goto fail;
	}

	sink_user = (rg_sink_user *)rg_calloc(1, sizeof *sink_user);
	if (!sink_user) {
		goto fail;
	}
	sink_user->gfx = game->gfx;
	sink.user = sink_user;
	sink.upload_mesh = sink_upload_mesh;
	sink.upload_texture = sink_upload_texture;
	sink.release_mesh = sink_release_mesh;
	sink.release_texture = sink_release_texture;

	assets_config.cpu_budget_bytes = 900u * (uint32_t)RG_MIB;
	assets_config.max_entries = 512;
	if (!rg_assets_create(&game->assets, &assets_config, game->jobs, &sink)) {
		rg_diag_log("demo: could not create the asset layer");
		goto fail;
	}

	memset(&scene_config, 0, sizeof scene_config);
	scene_config.max_entities = 4096;
	scene_config.max_components = RG_SCENE_MAX_COMPONENTS;
	scene_config.deferred_capacity = 512;
	if (!rg_scene_create(&game->scene, &scene_config)) {
		rg_diag_log("demo: could not create the scene");
		goto fail;
	}
	game->type_transform = rg_scene_transform_type(game->scene);
	game->type_renderable = rg_scene_renderable_type(game->scene);

	configure_terrain(game);

	memset(&phys_config, 0, sizeof phys_config);
	phys_config.max_bodies = 1024;
	phys_config.cell_size = 8;
	phys_config.hash_size = 4096;
	phys_config.gravity = rg_v3(0.0f, -19.6f, 0.0f);
	if (!rg_phys_world_create(&game->phys, &phys_config)) {
		rg_diag_log("demo: could not create the physics world");
		goto fail;
	}
	rg_phys_set_terrain(game->phys, phys_terrain_query, game);

	game->views = rg_views_create();
	if (!game->views) {
		goto fail;
	}
	memset(&view_config, 0, sizeof view_config);
	view_config.kind = RG_VIEW_FIRST_PERSON;
	view_config.rect = rg_v4(0.0f, 0.0f, 1.0f, 1.0f);
	view_config.fov_y = 68.0f * RG_DEG_TO_RAD;
	view_config.z_near = 0.08f;
	view_config.z_far = 4000.0f;
	view_config.primary = true;
	view_config.enabled = true;
	view_config.show_sky = true;
	game->view_first_person = rg_views_add(game->views, &view_config);

	view_config.kind = RG_VIEW_MAP;
	view_config.rect = rg_v4(0.685f, 0.05f, 0.285f, 0.40f);
	view_config.fov_y = 45.0f * RG_DEG_TO_RAD;
	view_config.near_height_map = 420.0f;
	view_config.primary = false;
	view_config.enabled = false;
	view_config.show_sky = false;
	game->view_map = rg_views_add(game->views, &view_config);
	rg_views_set_control(game->views, game->view_map, RG_CONTROL_MAP);

	game->player_position = rg_v3(0.0f, terrain_at(game, 0.0f, 0.0f), 0.0f);
	game->player_previous = game->player_position;
	rg_phys_character_init(&game->character, game->player_position, 0.45f, 1.8f);

	rg_clock_init(&game->clock, 1.0 / 60.0, 0.25);

	if (config->audio) {
		memset(&audio_config, 0, sizeof audio_config);
		audio_config.sample_rate = 48000;
		audio_config.channels = 2;
		audio_config.buffer_frames = 480;
		if (rg_audio_create(&game->audio, &audio_config) && rg_audio_start(game->audio)) {
			rg_synth_patch tone;
			rg_synth_patch wind;

			game->mixer = rg_audio_mixer(game->audio);
			game->has_audio = true;

			tone = rg_synth_patch_tone(440.0f, 0.20f, 0.9f);
			rg_mixer_play(game->mixer, &tone, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);

			wind = rg_synth_patch_wind(0.32f);
			game->ambient_voice = rg_mixer_play(game->mixer, &wind, RG_BUS_AMBIENT,
							   rg_v3(0.0f, 0.0f, 0.0f), false);
			rg_diag_log("demo: audio running at %u Hz, test tone and wind voices live",
				    rg_audio_sample_rate(game->audio));
		} else {
			rg_diag_log("demo: audio unavailable, continuing silently");
			game->has_audio = false;
		}
	}

	request_textures(game);
	request_geometry(game);

	game->pass_mask = RG_GFX_PASS_DEFAULT;
	game->params.cloud_coverage = 0.30f;
	game->params.cloud_sharpness = 0.55f;
	game->params.fog_density = 0.0018f;
	game->params.fog_height_falloff = 0.06f;
	game->params.fog_max = 0.92f;

	if (game->capture_mode) {
		rg_diag_log("demo: capture run into %s", config->capture_dir);
	}

	return game;

fail:
	rg_demo_destroy(game);
	return NULL;
}

void rg_demo_destroy(rg_game *game)
{
	if (!game) {
		return;
	}
	if (game->audio) {
		rg_audio_stop(game->audio);
		rg_audio_destroy(game->audio);
	}
	if (game->assets) {
		rg_assets_destroy(game->assets);
	}
	if (game->views) {
		rg_views_destroy(game->views);
	}
	if (game->scene) {
		rg_scene_free(game->scene);
	}
	if (game->phys) {
		rg_phys_world_destroy(game->phys);
	}
	if (game->gfx) {
		rg_gfx_destroy(game->gfx);
	}
	if (game->jobs) {
		rg_job_system_destroy(game->jobs);
	}
	rg_free(game);
}

/* --- simulation --- */

static void demo_tick(void *context, double dt)
{
	rg_game *game = (rg_game *)context;
	float step = (float)dt;
	rg_vec3 forward;
	rg_vec3 right;
	rg_vec3 wish = rg_v3(0.0f, 0.0f, 0.0f);
	float speed = 8.5f;

	game->time += dt;

	if (game->capture_mode) {
		game->player_previous = game->player_position;
		return;
	}

	if (game->input) {
		game->yaw -= rg_input_look_delta(game->input, 0.22f, true).x * RG_DEG_TO_RAD;
		game->pitch -= rg_input_look_delta(game->input, 0.22f, true).y * RG_DEG_TO_RAD;
		game->pitch = rg_clamp_f(game->pitch, -1.35f, 1.35f);

		forward = rg_v3(-sinf(game->yaw), 0.0f, -cosf(game->yaw));
		right = rg_v3(cosf(game->yaw), 0.0f, -sinf(game->yaw));

		if (rg_input_down(game->input, 'W')) {
			wish = rg_v3_add(wish, forward);
		}
		if (rg_input_down(game->input, 'S')) {
			wish = rg_v3_sub(wish, forward);
		}
		if (rg_input_down(game->input, 'D')) {
			wish = rg_v3_add(wish, right);
		}
		if (rg_input_down(game->input, 'A')) {
			wish = rg_v3_sub(wish, right);
		}
		if (rg_input_down(game->input, VK_SHIFT)) {
			speed *= 2.4f;
		}
		if (rg_input_pressed(game->input, VK_SPACE) && game->character.grounded) {
			game->character.velocity.y = 7.0f;
			game->character.grounded = false;
		}

		wish = rg_v3_scale(rg_v3_normalize(wish), speed * step);
	}

	game->player_previous = game->player_position;
	rg_phys_character_move(game->phys, &game->character, wish, step);
	game->player_position = rg_v3(game->character.shape.a.x,
				      game->character.shape.a.y - game->character.shape.radius,
				      game->character.shape.a.z);

	if (game->player_position.y < -400.0f) {
		/* Falling off the world: put the camera back on the highest ground nearby. */
		game->player_position = rg_v3(game->player_position.x,
					      terrain_at(game, game->player_position.x,
							 game->player_position.z) + 2.0f,
					      game->player_position.z);
		rg_phys_character_init(&game->character, game->player_position, 0.45f, 1.8f);
	}

	rg_scene_flush_destroys(game->scene);
}

/* --- frame params for a shot --- */

static void apply_shot(rg_game *game, const rg_shot *shot)
{
	rg_gfx_frame_params *params = &game->params;
	rg_vec3 eye;
	rg_vec3 look;

	params->direction = sun_direction(shot->elevation_deg, shot->azimuth_deg);
	params->color = shot->sun_color;
	params->intensity = shot->sun_intensity;
	params->atmosphere_zenith = shot->zenith;
	params->atmosphere_horizon = shot->horizon;
	params->atmosphere_ground = shot->ground;
	params->atmosphere_rayleigh = shot->rayleigh;
	params->atmosphere_turbidity = shot->turbidity;
	params->cloud_coverage = shot->cloud_coverage;
	params->exposure = shot->exposure;
	params->cascade_split_lambda = 0.88f;
	params->shadow_distance = 260.0f;
	params->shadow_depth_bias = 0.0025f;
	params->shadow_normal_bias = 4.0f;
	params->ssao_radius = 1.1f;
	params->ssao_intensity = 1.15f;
	params->bloom_intensity = 0.075f;
	params->bloom_threshold = 1.6f;
	params->vignette = 0.35f;
	params->saturation = 1.06f;
	params->contrast = 1.03f;

	if (!strcmp(shot->name, "scene-04-aliens") && game->alien_view_valid) {
		eye = game->alien_view_eye;
		look = game->alien_view_look;
	} else if (shot->anchored) {
		eye = rg_v3(shot->anchor_eye.x,
			    terrain_at(game, shot->anchor_eye.x, shot->anchor_eye.z) + shot->anchor_eye.y,
			    shot->anchor_eye.z);
		look = rg_v3(shot->anchor_look.x,
			     terrain_at(game, shot->anchor_look.x, shot->anchor_look.z) +
				     shot->anchor_look.y,
			     shot->anchor_look.z);
	} else if (shot->look_azimuth_deg >= 0.0f) {
		/* Find high ground near the given offset, then aim along the requested
		   azimuth with a fixed downward tilt: the frame then holds a foreground
		   slope, a valley and a sky, and the sun can be placed in view. */
		rg_vec3 centre = rg_v3(shot->camera_dx, 0.0f, shot->camera_dz);
		rg_vec3 unused_look;
		float azimuth = shot->look_azimuth_deg * RG_DEG_TO_RAD;
		float pitch = shot->look_pitch_deg * RG_DEG_TO_RAD;
		rg_vec3 direction;

		pick_viewpoint(game, centre.x, centre.z, 220.0f, shot->camera_height, &eye,
			       &unused_look);
		direction = rg_v3(cosf(pitch) * sinf(azimuth), sinf(pitch),
				  cosf(pitch) * cosf(azimuth));
		look = rg_v3_add(eye, rg_v3_scale(direction, 260.0f));
	} else {
		pick_viewpoint(game, shot->camera_dx, shot->camera_dz,
			       shot->look_downhill ? 260.0f : 200.0f, shot->camera_height, &eye, &look);
	}
	params->fog_density = shot->fog_density >= 0.0f ? shot->fog_density : 0.0011f;

	game->player_position = rg_v3(eye.x, eye.y - 1.75f, eye.z);
	game->player_previous = game->player_position;
	rg_phys_character_init(&game->character, game->player_position, 0.45f, 1.8f);

	{
		rg_vec3 direction = rg_v3_normalize(rg_v3_sub(look, eye));
		float horizontal = sqrtf(direction.x * direction.x + direction.z * direction.z);

		game->yaw = atan2f(-direction.x, -direction.z);
		game->pitch = atan2f(direction.y, horizontal > 1e-5f ? horizontal : 1e-5f);
	}

	rg_views_set_enabled(game->views, game->view_map, shot->map_inset);
}

static void demo_update_views(rg_game *game, float alpha)
{
	rg_vec3 eye = rg_v3_lerp(game->player_previous, game->player_position, alpha);
	float speed;

	eye.y += 1.75f;
	rg_views_update_first_person(game->views, game->view_first_person, eye, game->yaw, game->pitch,
				    0.0f);
	rg_views_update_map(game->views, game->view_map, eye, 0.0f, 460.0f);

	speed = rg_v3_length(game->character.velocity);

	if (game->has_audio) {
		rg_audio_listener listener;

		rg_camera_to_listener(&(rg_camera){ .position = eye,
						    .rotation = rg_quat_yaw_pitch_roll(
							    game->yaw, game->pitch, 0.0f),
						    .fov_y = 68.0f * RG_DEG_TO_RAD,
						    .z_near = 0.08f,
						    .z_far = 4000.0f },
				      &game->character.velocity, &listener);
		rg_audio_update(game->audio, &listener);
		rg_mixer_set_bus_gain(game->mixer, RG_BUS_AMBIENT, 0.55f + speed * 0.02f);
	}
}

/* --- rendering --- */

static void demo_draw_scene(rg_game *game, uint32_t view_index)
{
	rg_component_view renderables = rg_scene_view(game->scene, game->type_renderable);
	uint32_t i;

	for (i = 0; i < game->chunk_count; i++) {
		if (game->chunks[i].mesh != RG_MESH_NONE) {
			rg_gfx_draw(game->gfx, view_index, game->chunks[i].mesh, game->material_terrain,
				    rg_mat4_identity());
		}
	}

	if (view_index == 0u && game->aliens) {
		static uint32_t reported;

		if (reported < 3u) {
			rg_diag_log("demo: alien draw call %u, %u creatures", reported,
				    rg_alien_render_count(game->aliens));
			reported++;
		}
		rg_alien_render_draw(game->aliens, game->gfx, view_index);
	}

	for (i = 0; i < renderables.count; i++) {
		const rg_renderable_component *renderable =
			(const rg_renderable_component *)(renderables.data + renderables.stride * i);
		const rg_transform_component *transform;
		rg_vec3 to_camera = rg_v3(0.0f, 0.0f, 0.0f);

		if (!renderable->visible || renderable->mesh == RG_MESH_NONE) {
			continue;
		}
		transform = rg_scene_get_const(game->scene, renderables.entities[i], game->type_transform);
		if (!transform) {
			continue;
		}
		/* Rough distance cull keeps the draw list to what 1440p can show. */
		to_camera = rg_v3_sub(transform->world.position, game->player_position);
		if (rg_v3_length_sq(to_camera) > 520.0f * 520.0f) {
			continue;
		}
		rg_gfx_draw(game->gfx, view_index, renderable->mesh, renderable->material,
			    rg_mat4_from_transform(transform->world));
	}
}

static void demo_draw_overlay(rg_game *game, double average_fps)
{
	char line[160];
	const rg_gfx_stats stats = rg_gfx_frame_stats(game->gfx);
	const rg_assets_stats assets = rg_assets_get_stats(game->assets);
	rg_vec4 white = { 0.92f, 0.95f, 1.0f, 1.0f };
	rg_vec4 dim = { 0.65f, 0.72f, 0.82f, 0.9f };
	float y = 14.0f;

	snprintf(line, sizeof line, "RobotGame %s   %ux%u   msaa 4x", rg_version_current(),
		    game->config.width, game->config.height);
	rg_gfx_text(game->gfx, 14.0f, y, 2.0f, white, line);
	y += 26.0f;

	snprintf(line, sizeof line, "%5.1f fps   %.2f ms   gpu %.2f ms",
		    average_fps, average_fps > 0.0 ? 1000.0 / average_fps : 0.0,
		    stats.gpu_frame_ms);
	rg_gfx_text(game->gfx, 14.0f, y, 2.0f, white, line);
	y += 26.0f;

	snprintf(line, sizeof line, "%u draws   %.2fM tris   %u lights",
		    stats.draw_calls, (double)stats.triangles / 1e6, game->point_light_count);
	rg_gfx_text(game->gfx, 14.0f, y, 1.5f, dim, line);
	y += 20.0f;

	snprintf(line, sizeof line, "assets %u ready / %u pending   %llu MB   %llu hits",
		    assets.ready, assets.pending,
		    (unsigned long long)(assets.cpu_bytes / (uint64_t)RG_MIB),
		    (unsigned long long)assets.cache_hits);
	rg_gfx_text(game->gfx, 14.0f, y, 1.5f, dim, line);

	if (rg_views_enabled(game->views, game->view_map)) {
		rg_gfx_rect(game->gfx, 14.0f, (float)rg_gfx_height(game->gfx) - 34.0f, 120.0f, 20.0f,
			    (rg_vec4){ 0.0f, 0.0f, 0.0f, 0.35f });
		rg_gfx_text(game->gfx, 20.0f, (float)rg_gfx_height(game->gfx) - 31.0f, 1.5f, dim,
			    "SQUAD MAP");
	}
}

static bool demo_render_frame(rg_game *game, double frame_seconds)
{
	rg_gfx_frame frame;
	uint32_t view_count = 0;
	uint32_t width = rg_gfx_width(game->gfx);
	uint32_t height = rg_gfx_height(game->gfx);
	double average_fps;

	rg_assets_pump(game->assets);

	if (game->aliens) {
		rg_alien_ground ground;

		ground.height = alien_ground_height;
		ground.normal = alien_ground_normal;
		ground.user = game;
		rg_alien_render_tick(game->aliens, (float)frame_seconds, &ground);
	}

	if (!game->materials_ready) {
		rg_assets_stats stats = rg_assets_get_stats(game->assets);

		if (stats.pending == 0 && stats.ready >= 6) {
			uint32_t i;

			build_materials(game);
			build_aliens(game);
			for (i = 0; i < game->chunk_count; i++) {
				game->chunks[i].mesh =
					(rg_mesh)rg_assets_mesh(game->assets, game->chunks[i].asset);
			}
			spawn_scenery(game);
			{
				const rg_mesh_bounds *b = rg_assets_bounds(game->assets, game->chunks[0].asset);
				const rg_mesh_bounds *r = rg_assets_bounds(game->assets, game->asset_rock_mesh);

				rg_diag_log("demo: chunk0 bounds c=(%f %f %f) r=%f | rock r=%f",
					    b ? b->center.x : -1.0f, b ? b->center.y : -1.0f,
					    b ? b->center.z : -1.0f, b ? b->radius : -1.0f,
					    r ? r->radius : -1.0f);
			}
			rg_diag_log("demo: materials built, rock mesh %llu, chunk0 mesh %llu, %u chunks",
				    (unsigned long long)game->mesh_rock,
				    (unsigned long long)game->chunks[0].mesh, game->chunk_count);
		}
	}

	/* Chunk meshes appear as their jobs finish. */
	{
		uint32_t i;

		for (i = 0; i < game->chunk_count; i++) {
			if (game->chunks[i].mesh == RG_MESH_NONE) {
				game->chunks[i].mesh =
					(rg_mesh)rg_assets_mesh(game->assets, game->chunks[i].asset);
			}
		}
	}

	rg_clock_advance(&game->clock, frame_seconds, demo_tick, game);
	demo_update_views(game, (float)rg_clock_alpha(&game->clock));

	memset(&frame, 0, sizeof frame);
	memset(&frame.params, 0, sizeof frame.params);
	frame.params = game->params;
	frame.point_lights = game->point_lights;
	frame.point_light_count = game->point_light_count;
	frame.pass_mask = game->pass_mask ? game->pass_mask : RG_GFX_PASS_DEFAULT;
	frame.clear_color = rg_v4(0.02f, 0.03f, 0.05f, 1.0f);

	if (rg_views_enabled(game->views, game->view_first_person)) {
		rg_views_to_gfx(game->views, game->view_first_person, width, height,
				&frame.views[view_count++]);
	}
	if (rg_views_enabled(game->views, game->view_map)) {
		rg_views_to_gfx(game->views, game->view_map, width, height,
				&frame.views[view_count++]);
	}
	frame.view_count = view_count;

	rg_gfx_frame_begin(game->gfx, &frame);

	if (view_count > 0) {
		demo_draw_scene(game, 0);
	}
	if (view_count > 1) {
		demo_draw_scene(game, 1);
	}

	rg_game_frame_rate(game, &average_fps, NULL);
	/* A capture is presented as the game, not as a debug view: no fps readout, no
	 * asset counters burned into the frame. */
	if (!game->capture_mode) {
		demo_draw_overlay(game, average_fps);
	}

	rg_gfx_frame_end(game->gfx);

	game->frames++;
	game->frame_ms[game->frame_cursor] = frame_seconds * 1000.0;
	game->frame_cursor = (game->frame_cursor + 1) % FRAME_HISTORY;
	if (game->frame_filled < FRAME_HISTORY) {
		game->frame_filled++;
	}

	return rg_gfx_device_ok(game->gfx);
}

/* --- capture --- */

static void ensure_directory(const char *path);

static void ensure_parent_directory(const char *path)
{
	char buffer[512];
	char *slash;
	char *backslash;
	char *last;

	if (strlen(path) >= sizeof buffer) {
		return;
	}
	strcpy(buffer, path);
	slash = strrchr(buffer, '/');
	backslash = strrchr(buffer, '\\');
	last = slash > backslash ? slash : backslash;
	if (!last || last == buffer) {
		return;
	}
	*last = '\0';
	ensure_directory(buffer);
}

static void ensure_directory(const char *path)
{
	char buffer[512];
	size_t i;

	if (strlen(path) >= sizeof buffer) {
		return;
	}
	strcpy(buffer, path);
	for (i = 1; i < strlen(buffer); i++) {
		if (buffer[i] == '/' || buffer[i] == '\\') {
			char saved = buffer[i];

			buffer[i] = '\0';
			CreateDirectoryA(buffer, NULL);
			buffer[i] = saved;
		}
	}
	CreateDirectoryA(buffer, NULL);
}

/* Picks the scene a single-frame capture should shoot: by name when one was
   asked for, otherwise the first one. An unknown name is logged and falls back
   to the first scene rather than failing silently. */
static uint32_t capture_scene_index(const rg_game *game)
{
	const uint32_t shot_count = (uint32_t)(sizeof shots / sizeof shots[0]);
	uint32_t i;

	if (game->config.capture_scene && game->config.capture_scene[0]) {
		for (i = 0; i < shot_count; i++) {
			if (!strcmp(shots[i].name, game->config.capture_scene)) {
				return i;
			}
		}
		rg_diag_log("demo: unknown scene '%s', capturing '%s' instead",
			    game->config.capture_scene, shots[0].name);
	}
	return 0;
}

bool rg_game_frame(rg_game *game, rg_input *input, double frame_seconds)
{
	game->input = input;

	/* The airframe needs its own meshes and one generated ORM texture and nothing
	   else, so it does not wait for the whole scenery set to finish uploading. */
	if (game->materials_ready) {
		spawn_drone_showcase(game);
	}

	if (game->capture_mode) {
		uint32_t shot_count = (uint32_t)(sizeof shots / sizeof shots[0]);
		uint32_t shot_index = game->capture_index;
		uint32_t warmup = CAPTURE_WARMUP_FRAMES;

		/* Single-frame offscreen capture: one scene, one file. */
		if (game->config.capture_file) {
			shot_count = 1u;
			shot_index = capture_scene_index(game);
			warmup = game->config.capture_frames >= 8u ? game->config.capture_frames
								   : CAPTURE_WARMUP_FRAMES;
		}

		/* Generation is asynchronous: never shoot a frame until the terrain is
		   uploaded, or the screenshots come out empty. */
		if (!game->capture_ready) {
			bool ready = game->materials_ready;

			game->capture_preroll++;
			if (ready) {
				uint32_t i;

				for (i = 0; i < game->chunk_count; i++) {
					if (game->chunks[i].mesh == RG_MESH_NONE) {
						ready = false;
						break;
					}
				}
			}
			if (ready || game->capture_preroll > 60000) {
				if (!ready) {
					rg_assets_stats pending_stats =
						rg_assets_get_stats(game->assets);

					rg_diag_log("demo: capture shot with %u assets still pending",
						    pending_stats.pending);
				}
				game->capture_ready = true;
				rg_diag_log("demo: capture scene ready after %u frames",
					    game->capture_preroll);
			}
			return demo_render_frame(game, 1.0 / 60.0);
		}

		if (game->capture_index >= shot_count) {
			game->capture_done = true;
			return false;
		}

		if (game->capture_wait == 0) {
			apply_shot(game, &shots[shot_index]);
			game->capture_wait = warmup;
			game->capture_clock = 0.0;
		} else {
			game->capture_clock += 1.0 / 60.0;
		}

		frame_seconds = 1.0 / 60.0;
		if (!demo_render_frame(game, frame_seconds)) {
			return false;
		}

		game->capture_wait--;
		if (game->capture_wait == CAPTURE_SETTLE_FRAMES) {
			char path[512];

			if (game->config.capture_file) {
				snprintf(path, sizeof path, "%s", game->config.capture_file);
				ensure_parent_directory(path);
			} else {
				snprintf(path, sizeof path, "%s/%s.png", game->config.capture_dir,
					    shots[shot_index].name);
				ensure_directory(game->config.capture_dir);
			}
			if (rg_gfx_capture(game->gfx, path)) {
				rg_diag_log("demo: captured %s", path);
			} else {
				rg_diag_log("demo: capture failed for %s", path);
			}
			game->capture_index++;
			game->capture_wait = 0;
		}
		return true;
	}

	return demo_render_frame(game, frame_seconds);
}

bool rg_game_capture_done(const rg_game *game)
{
	return game->capture_done;
}

void rg_game_frame_rate(const rg_game *game, double *out_average, double *out_low)
{
	uint32_t i;
	double total = 0.0;
	double worst[FRAME_HISTORY];
	uint32_t count = game->frame_filled;
	uint32_t slow_count;

	if (count == 0) {
		if (out_average) {
			*out_average = 0.0;
		}
		if (out_low) {
			*out_low = 0.0;
		}
		return;
	}

	for (i = 0; i < count; i++) {
		total += game->frame_ms[i];
		worst[i] = game->frame_ms[i];
	}

	/* Insertion sort of at most 240 doubles, once per frame: cheap and exact. */
	for (i = 1; i < count; i++) {
		double value = worst[i];
		uint32_t j = i;

		while (j > 0 && worst[j - 1] < value) {
			worst[j] = worst[j - 1];
			j--;
		}
		worst[j] = value;
	}

	if (out_average) {
		double average_ms = total / (double)count;

		*out_average = average_ms > 0.0 ? 1000.0 / average_ms : 0.0;
	}
	if (out_low) {
		slow_count = count / 100;
		if (slow_count == 0) {
			slow_count = 1;
		}
		*out_low = worst[slow_count - 1] > 0.0 ? 1000.0 / worst[slow_count - 1] : 0.0;
	}
}

void rg_game_log_summary(const rg_game *game)
{
	const rg_gfx_stats stats = rg_gfx_frame_stats(game->gfx);
	const rg_assets_stats assets = rg_assets_get_stats(game->assets);

	rg_diag_log("demo: %llu frames, %u draws, %.2fM triangles, %u assets (%llu MB), %u textures",
		    (unsigned long long)game->frames, stats.draw_calls,
		    (double)stats.triangles / 1e6, assets.entries,
		    (unsigned long long)(assets.cpu_bytes / (uint64_t)RG_MIB), stats.textures);
}

void rg_game_set_wireframe(rg_game *game, bool enabled)
{
	game->wireframe = enabled;
	rg_gfx_set_wireframe(game->gfx, enabled);
}

void rg_game_set_pass_mask(rg_game *game, uint32_t mask)
{
	game->pass_mask = mask;
}

rg_game *rg_game_create(void *native_window, const rg_game_config *config)
{
	return rg_demo_create(native_window, config);
}

void rg_game_destroy(rg_game *game)
{
	if (game && game->aliens) {
		rg_alien_render_destroy(game->gfx, game->aliens);
		game->aliens = NULL;
		rg_arena_release(&game->alien_arena);
	}
	rg_demo_destroy(game);
}
