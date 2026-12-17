#include <math.h>
#include <stdio.h>
#include <string.h>
#include <windows.h>

#include "diag.h"
#include "rg_alien_render.h"
#include "game.h"
#include "rg_asset.h"
#include "rg_audio.h"
#include "rg_gfx.h"
#include "rg_input.h"
#include "rg_job.h"
#include "rg_math.h"
#include "rg_mat.h"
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
	rg_arena alien_arena;
	rg_vec2 alien_stage;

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

	/* The showcase scene this run shoots, resolved from the generated table. */
	const rg_demo_scene *scene_desc;
	uint32_t scene_index;
	bool scene_content_built;
};

/* The demo is one instance per process, and the scene host helpers are called
   from scene files that have no handle of their own. */
static rg_game *g_demo;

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

/* --- scene host ------------------------------------------------------------
 *
 * The demo owns the frame, the views, the terrain and the content pipeline; a
 * scene file decides where to stand and what to look at, and these are the only
 * doors it needs. Every height here is resolved against the generated terrain at
 * call time, never against a number sampled once and baked into a table.
 */

#define SCENE_EYE_HEIGHT 1.75f

static void scene_camera_set(rg_vec3 eye, float yaw, float pitch)
{
	g_demo->player_position = rg_v3(eye.x, eye.y - SCENE_EYE_HEIGHT, eye.z);
	g_demo->player_previous = g_demo->player_position;
	rg_phys_character_init(&g_demo->character, g_demo->player_position, 0.45f, 1.8f);
	g_demo->yaw = yaw;
	g_demo->pitch = pitch;
}

/* The highest ground and the lowest ground within a radius of a centre, which is
   how a showcase frame gets a foreground ridge and a valley to look across. */
static void pick_viewpoint(float centre_x, float centre_z, float radius, float eye_height,
			   rg_vec3 *out_eye, rg_vec3 *out_look)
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
			float height = terrain_at(g_demo, x, z);

			if (height > best_height) {
				best_height = height;
				best = rg_v3(x, height, z);
			}
			if (height < lowest_height &&
			    rg_v3_length_sq(rg_v3_sub(rg_v3(x, 0.0f, z),
						      rg_v3(centre_x, 0.0f, centre_z))) <
				    radius * radius * 0.5f) {
				lowest_height = height;
				lowest = rg_v3(x, height, z);
			}
		}
	}

	*out_eye = rg_v3(best.x, best.y + eye_height, best.z);
	*out_look = rg_v3(lowest.x, lowest.y + 12.0f, lowest.z);
}

static void scene_aim_view(rg_gfx_frame *frame, rg_vec3 eye, rg_vec3 look, float fov_deg)
{
	rg_gfx_view *view;
	rg_camera camera;
	rg_vec3 direction;
	float horizontal;
	float yaw;
	float pitch;
	float aspect;

	if (!frame || frame->view_count == 0) {
		return;
	}

	direction = rg_v3_normalize(rg_v3_sub(look, eye));
	horizontal = sqrtf(direction.x * direction.x + direction.z * direction.z);
	yaw = atan2f(-direction.x, -direction.z);
	pitch = atan2f(direction.y, horizontal > 1e-5f ? horizontal : 1e-5f);

	view = &frame->views[0];
	aspect = view->height > 0.0f ? view->width / view->height : 1.0f;
	camera.position = eye;
	camera.rotation = rg_quat_yaw_pitch_roll(yaw, pitch, 0.0f);
	camera.fov_y = fov_deg > 0.0f ? fov_deg * RG_DEG_TO_RAD : view->fov_y;
	camera.z_near = view->z_near;
	camera.z_far = view->z_far;
	camera.kind = RG_VIEW_FIRST_PERSON;

	view->view = rg_camera_view_matrix(&camera);
	view->projection = rg_camera_projection_matrix(&camera, aspect);
	view->view_projection = rg_mat4_mul(view->projection, view->view);
	view->position = camera.position;
	view->rotation = camera.rotation;
	view->fov_y = camera.fov_y;

	scene_camera_set(eye, yaw, pitch);
}

void rg_demo_scene_aim(rg_gfx_frame *frame, rg_vec3 eye, rg_vec3 look, float fov_deg)
{
	rg_vec3 ground_eye;
	rg_vec3 ground_look;

	if (!frame || !g_demo) {
		return;
	}

	ground_eye = rg_v3(eye.x, terrain_at(g_demo, eye.x, eye.z) + eye.y, eye.z);
	ground_look = rg_v3(look.x, terrain_at(g_demo, look.x, look.z) + look.y, look.z);
	scene_aim_view(frame, ground_eye, ground_look, fov_deg);
}

/* The same aim, with eye and look given as absolute world points. A camera framed
   on something that is itself positioned in the world needs this: the terrain-
   relative form would add the ground height to a height that already includes it. */
void rg_demo_scene_aim_world(rg_gfx_frame *frame, rg_vec3 eye, rg_vec3 look, float fov_deg)
{
	if (!frame || !g_demo) {
		return;
	}
	scene_aim_view(frame, eye, look, fov_deg);
}

void rg_demo_scene_aim_ridge(rg_gfx_frame *frame, float x, float z, float radius,
			     float eye_height, float azimuth_deg, float pitch_deg, float fov_deg)
{
	float azimuth = azimuth_deg * RG_DEG_TO_RAD;
	float pitch = pitch_deg * RG_DEG_TO_RAD;
	rg_vec3 eye;
	rg_vec3 unused_look;
	rg_vec3 direction;
	rg_vec3 look;

	if (!frame || !g_demo) {
		return;
	}

	pick_viewpoint(x, z, radius, eye_height, &eye, &unused_look);
	direction = rg_v3(cosf(pitch) * sinf(azimuth), sinf(pitch), cosf(pitch) * cosf(azimuth));
	look = rg_v3_add(eye, rg_v3_scale(direction, 260.0f));
	scene_aim_view(frame, eye, look, fov_deg);
}

bool rg_demo_scene_add_map(rg_gfx_frame *frame)
{
	rg_views *views;
	uint32_t width;
	uint32_t height;

	if (!frame || !g_demo || frame->view_count == 0 || frame->view_count >= RG_GFX_MAX_VIEWS) {
		return false;
	}

	views = g_demo->views;
	width = (uint32_t)frame->views[0].width;
	height = (uint32_t)frame->views[0].height;

	rg_views_update_map(views, g_demo->view_map, frame->views[0].position, 0.0f, 460.0f);
	if (!rg_views_to_gfx(views, g_demo->view_map, width, height, &frame->views[frame->view_count])) {
		return false;
	}
	frame->view_count++;
	return true;
}

static void build_aliens(rg_game *game);
static void spawn_drone_showcase(rg_game *game);

void rg_demo_spawn_aliens(void)
{
	if (g_demo && g_demo->materials_ready) {
		build_aliens(g_demo);
	}
}

void rg_demo_spawn_drone(void)
{
	if (g_demo && g_demo->materials_ready) {
		spawn_drone_showcase(g_demo);
	}
}

void rg_demo_scene_sky(rg_gfx_frame *frame, const rg_demo_sky *sky)
{
	rg_gfx_frame_params *params;

	if (!frame || !sky) {
		return;
	}

	params = &frame->params;
	params->direction = sun_direction(sky->elevation_deg, sky->azimuth_deg);
	params->color = sky->sun_color;
	params->intensity = sky->sun_intensity;
	params->atmosphere_zenith = sky->zenith;
	params->atmosphere_horizon = sky->horizon;
	params->atmosphere_ground = sky->ground;
	params->atmosphere_rayleigh = sky->rayleigh;
	params->atmosphere_turbidity = sky->turbidity;
	params->cloud_coverage = sky->cloud_coverage;
	params->exposure = sky->exposure;
	params->fog_density = sky->fog_density;
}

float rg_demo_terrain_height(float x, float z)
{
	return g_demo ? terrain_at(g_demo, x, z) : 0.0f;
}

rg_vec3 rg_demo_terrain_normal(float x, float z)
{
	return g_demo ? terrain_normal_at(g_demo, x, z) : rg_v3(0.0f, 1.0f, 0.0f);
}

rg_assets *rg_demo_assets(void)
{
	return g_demo ? g_demo->assets : NULL;
}

rg_scene *rg_demo_world(void)
{
	return g_demo ? g_demo->scene : NULL;
}

rg_gfx *rg_demo_gfx(void)
{
	return g_demo ? g_demo->gfx : NULL;
}

/* --- content --- */

/* One description of the demo's terrain, used for both the chunk meshes the
   scene is drawn from and the height props are stood on. Two descriptions of the
   same ground is how a prop ends up floating over it. */
static void demo_chunk_desc(const rg_game *game, uint32_t ix, uint32_t iz,
			    rg_terrain_chunk_desc *out)
{
	memset(out, 0, sizeof *out);
	out->seed = game->terrain.seed;
	out->amplitude = game->terrain.amplitude;
	out->frequency = game->terrain.frequency;
	out->octaves = game->terrain.octaves;
	out->ridged_mix = game->terrain.ridged_mix;
	out->warp = game->terrain.warp;
	out->base_height = game->terrain.base_height;
	out->resolution = CHUNK_RESOLUTION;
	out->size = CHUNK_SIZE;
	out->lod = 0;
	out->origin_x = ((float)ix - (float)(CHUNK_GRID - 1) * 0.5f) * CHUNK_SIZE;
	out->origin_z = ((float)iz - (float)(CHUNK_GRID - 1) * 0.5f) * CHUNK_SIZE;
}

/* The height of the ground *as drawn* under a world point: the chunk covering it,
   sampled through the same triangle interpolation its mesh has. Props stand on
   this rather than on the analytic field, so a prop cannot hover over a mesh that
   does not have the field's detail. */
static float drawn_height(const rg_game *game, float x, float z)
{
	rg_terrain_chunk_desc desc;
	float span = (float)CHUNK_GRID * CHUNK_SIZE;
	int ix = (int)floorf((x + span * 0.5f) / CHUNK_SIZE);
	int iz = (int)floorf((z + span * 0.5f) / CHUNK_SIZE);

	if (ix < 0) {
		ix = 0;
	}
	if (iz < 0) {
		iz = 0;
	}
	if (ix >= CHUNK_GRID) {
		ix = CHUNK_GRID - 1;
	}
	if (iz >= CHUNK_GRID) {
		iz = CHUNK_GRID - 1;
	}
	demo_chunk_desc(game, (uint32_t)ix, (uint32_t)iz, &desc);
	return rg_terrain_mesh_height(&desc, &game->terrain, x, z);
}

/* Cheap grounding check, run once the scenery exists: the analytic ground the
   scene reasons about and the mesh ground it is drawn on must agree inside the
   chunk grid. A field missing from the chunk description -- the way base_height
   used to be -- shows up here as a gap rather than as props hanging in the air. */
#define PROP_GROUND_TOLERANCE 0.75f

static void check_prop_grounding(const rg_game *game)
{
	const uint32_t samples = 24;
	float worst = 0.0f;
	float x = 0.0f;
	float z = 0.0f;
	uint32_t i;

	for (i = 0; i < samples; i++) {
		float u = rg_hash_to_unit((float)i, 17.0f);
		float v = rg_hash_to_unit((float)i, 31.0f);
		float gap;

		x = (u * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.46f;
		z = (v * 2.0f - 1.0f) * (float)CHUNK_GRID * CHUNK_SIZE * 0.46f;
		gap = fabsf(terrain_at(game, x, z) - drawn_height(game, x, z));
		if (gap > worst) {
			worst = gap;
		}
	}

	if (worst > PROP_GROUND_TOLERANCE) {
		rg_diag_log("demo: prop grounding is off by %.2f m at (%.1f, %.1f): the "
			    "chunk description does not match the terrain the props use",
			    (double)worst, (double)x, (double)z);
	} else {
		rg_diag_log("demo: prop grounding within %.2f m of the drawn ground",
			    (double)worst);
	}
}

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

			demo_chunk_desc(game, ix, iz, &chunk);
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
		transform->local.position = rg_v3(x, rg_prop_seat_height(drawn_height(game, x, z), scale, RG_PROP_SINK_ANCHOR), z);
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

		transform->local.position = rg_v3(x, rg_prop_seat_height(drawn_height(game, x, z), scale, RG_PROP_SINK_ROCK), z);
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

		transform->local.position = rg_v3(x, rg_prop_seat_height(drawn_height(game, x, z), scale, RG_PROP_SINK_BOULDER), z);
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
	check_prop_grounding(game);
}

/* --- drone showcase --- */

/* The drone module's airframe, drawn by the real renderer. Its geometry is body
   space and rebuilt from state, so the showcase is nine entities - one per material
   slot - sharing one transform. Static buffers: the mesh is a few tens of thousands
   of vertices and this runs once at scene build. */
#define DEMO_DRONE_HEIGHT 14.0f

typedef struct {
	bool ready;
	bool materials_ready;
	rg_drone drone;
	rg_mesh meshes[RG_DRONE_MATERIAL_COUNT];
	rg_material materials[RG_DRONE_MATERIAL_COUNT];
	rg_entity entities[RG_DRONE_MATERIAL_COUNT];
} rg_drone_showcase;

static rg_drone_showcase g_drone;
static rg_vertex g_drone_vertices[RG_DRONE_MESH_MAX_VERTICES];
static uint32_t g_drone_indices[RG_DRONE_MESH_MAX_INDICES];
static rg_drone_mesh g_drone_mesh;

#define DRONE_MAT_TEX 512u

static rg_texture drone_upload_map(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
				   const char *name)
{
	rg_texture_desc desc;

	memset(&desc, 0, sizeof desc);
	desc.width = size;
	desc.height = size;
	desc.format = srgb ? RG_TEXTURE_RGBA8_SRGB : RG_TEXTURE_RGBA8;
	desc.generate_mips = true;
	desc.repeat = true;
	desc.debug_name = name;
	return rg_gfx_texture_create(gfx, &desc, pixels, 1u);
}

/* One slot from the shared material library: a family, a seed, the colour the part is
 * painted and how worn it is. Triplanar projection means the generated part list needs
 * no UV layout at all, which is why it is the right path for hard-surface geometry built
 * from primitives. The library's ORM pack already carries the family's roughness and
 * metalness, so the material multiplies them by one rather than restating them. */
static void drone_material(rg_game *game, rg_arena *arena, uint32_t slot,
			   rg_mat_family family, uint32_t seed, rg_vec3 tint, rg_vec3 accent,
			   float tile_metres, float wear, float emissive)
{
	rg_mat_desc mat;
	rg_mat_maps maps;
	rg_material_desc desc;

	rg_mat_desc_default(family, &mat);
	mat.seed = seed;
	mat.tint = tint;
	mat.accent = accent;
	mat.tile_metres = tile_metres;
	mat.wear = wear;
	mat.emissive = emissive;
	if (!rg_mat_generate(&mat, DRONE_MAT_TEX, &maps, arena)) {
		rg_diag_log("demo: drone material %s failed to generate",
			    rg_mat_family_name(family));
		return;
	}

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = drone_upload_map(game->gfx, maps.albedo, maps.size, true, "drone albedo");
	desc.normal = drone_upload_map(game->gfx, maps.normal, maps.size, false, "drone normal");
	desc.orm = drone_upload_map(game->gfx, maps.orm, maps.size, false, "drone orm");
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	desc.roughness = 1.0f;
	desc.metallic = 1.0f;
	desc.normal_strength = 1.0f;
	desc.emissive = emissive;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1u;
	desc.receives_shadow = 1u;
	desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
	desc.world_uv_scale = 1.0f / (tile_metres > 0.0f ? tile_metres : 1.0f);
	desc.projection_sharpness = 8.0f;
	desc.slope_blend = 0.8f;
	desc.debug_name = rg_mat_family_name(family);
	g_drone.materials[slot] = rg_gfx_material_create(game->gfx, &desc);
}

/* Clear of the anchor props and the material fixture the demo keeps around the
   world origin, so the airframe is judged against open terrain. */
#define DEMO_DRONE_ORIGIN_X 42.0f

static rg_vec3 g_drone_origin;

rg_vec3 rg_demo_drone_origin(void)
{
	return g_drone_origin;
}

static void spawn_drone_showcase(rg_game *game)
{
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 origin;
	uint32_t slot;

	/* A scene reset clears the world, so the airframe is respawned per reset. Only the
	   generated materials are kept: nine 512-square sets are too expensive to rebuild
	   for every scene. */
	origin = rg_v3(DEMO_DRONE_ORIGIN_X, terrain_at(game, DEMO_DRONE_ORIGIN_X, 0.0f) + DEMO_DRONE_HEIGHT,
		       0.0f);
	g_drone_origin = origin;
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
	rg_diag_log("demo: drone mesh %u triangles, %u vertices, origin=(%f %f %f), terrain y=%f",
		    g_drone_mesh.triangles, g_drone_mesh.vertex_count, origin.x, origin.y,
		    origin.z, terrain_at(game, DEMO_DRONE_ORIGIN_X, 0.0f));

	/* Materials, judged in the real renderer: a warm gunmetal shell so the blue sky
	   does not turn the airframe pale blue, one saturated accent that is paint rather
	   than plastic, bare alloy for the machined parts and near-black for the weapon. */
	if (!g_drone.materials_ready) {
		rg_arena arena;

		if (!rg_arena_create(&arena, 160u * 1024u * 1024u, "drone materials")) {
			rg_diag_log("demo: drone materials arena refused");
			return;
		}
		/* The library implements painted metal, rubber and the organics today; the
		   other families are declared but not yet generated, and asking for one
		   returns no material at all. So each slot is painted metal or rubber and the
		   family's own roughness comes from its ORM pack, while tint, wear and tile
		   size are what separate an anodised arm from a machined mount. */
		drone_material(game, &arena, RG_DRONE_MATERIAL_HULL, RG_MAT_PAINTED_METAL, 7u,
			       rg_v3(0.235f, 0.240f, 0.230f), rg_v3(0.36f, 0.37f, 0.38f), 1.20f,
			       0.35f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_PAINT, RG_MAT_PAINTED_METAL, 11u,
			       rg_v3(0.60f, 0.235f, 0.045f), rg_v3(0.30f, 0.30f, 0.31f), 0.90f,
			       0.50f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_ARM, RG_MAT_PAINTED_METAL, 13u,
			       rg_v3(0.105f, 0.108f, 0.112f), rg_v3(0.30f, 0.31f, 0.32f), 0.50f,
			       0.25f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_ALLOY, RG_MAT_PAINTED_METAL, 17u,
			       rg_v3(0.42f, 0.43f, 0.44f), rg_v3(0.34f, 0.35f, 0.36f), 0.40f, 0.15f,
			       0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_ROTOR, RG_MAT_PAINTED_METAL, 19u,
			       rg_v3(0.050f, 0.052f, 0.055f), rg_v3(0.16f, 0.16f, 0.17f), 0.35f,
			       0.10f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_LENS, RG_MAT_PAINTED_METAL, 23u,
			       rg_v3(0.030f, 0.034f, 0.040f), rg_v3(0.55f, 0.62f, 0.68f), 0.30f,
			       0.0f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_TURRET, RG_MAT_PAINTED_METAL, 29u,
			       rg_v3(0.075f, 0.077f, 0.080f), rg_v3(0.28f, 0.29f, 0.30f), 0.50f,
			       0.40f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_RUBBER, RG_MAT_RUBBER, 31u,
			       rg_v3(0.055f, 0.055f, 0.057f), rg_v3(0.12f, 0.12f, 0.12f), 0.40f,
			       0.30f, 0.0f);
		drone_material(game, &arena, RG_DRONE_MATERIAL_GLOW, RG_MAT_PAINTED_METAL, 37u,
			       rg_v3(0.90f, 0.30f, 0.05f), rg_v3(0.55f, 0.18f, 0.03f), 0.30f, 0.0f,
			       1.0f);
		rg_arena_release(&arena);
		g_drone.materials_ready = true;
		rg_diag_log("demo: drone materials generated from the library");
	}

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
		g_drone.entities[slot] = entity;
	}

	/* The demo composes world transforms once, at the end of spawn_scenery; the
	   airframe is spawned later than that, so it composes its own. */
	rg_scene_flush_destroys(game->scene);
	rg_scene_update_hierarchy(game->scene);

	{
		uint32_t i;

		for (i = 0; i < RG_DRONE_MATERIAL_COUNT; ++i) {
			const rg_drone_mesh_slot *part = &g_drone_mesh.slots[i];

			{
				rg_vec3 lo = rg_v3(1e30f, 1e30f, 1e30f);
				rg_vec3 hi = rg_v3(-1e30f, -1e30f, -1e30f);
				uint32_t v;

				for (v = 0; v < part->vertex_count; ++v) {
					rg_vec3 q = g_drone_vertices[part->first_vertex + v].position;

					lo.x = q.x < lo.x ? q.x : lo.x;
					lo.y = q.y < lo.y ? q.y : lo.y;
					lo.z = q.z < lo.z ? q.z : lo.z;
					hi.x = q.x > hi.x ? q.x : hi.x;
					hi.y = q.y > hi.y ? q.y : hi.y;
					hi.z = q.z > hi.z ? q.z : hi.z;
				}
				rg_diag_log("demo: drone slot %u verts=%u mesh=%llu material=%llu aabb lo=(%f %f %f) hi=(%f %f %f)",
					    i, part->vertex_count,
					    (unsigned long long)g_drone.meshes[i],
					    (unsigned long long)g_drone.materials[i], lo.x, lo.y, lo.z,
					    hi.x, hi.y, hi.z);
			}
		}
	}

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
	/* World UVs are metres over eight, so scale 1 gives an eight metre tile. At 16
	   the tile is half a metre and resolves to the top mip: flat mush. */
	desc.uv_scale = rg_v2(2.0f, 2.0f);
	desc.roughness = 1.0f;
	desc.metallic = 0.0f;
	/* The generated normal map carries detail down to a few millimetres; at full
	   strength over an eight metre tile that aliases into hard shards, so the
	   terrain keeps the albedo detail and a gentle normal. */
	desc.normal_strength = 0.35f;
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

	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = RG_TEXTURE_NONE;
	desc.normal = RG_TEXTURE_NONE;
	desc.orm = game->tex_orm;
	desc.albedo_tint = rg_v4(0.10f, 0.42f, 0.52f, 1.0f);
	desc.roughness = 0.22f;
	desc.metallic = 0.15f;
	desc.normal_strength = 0.0f;
	desc.emissive = 0.30f;
	desc.opacity = 1.0f;
	desc.debug_name = "crystal";
	game->material_crystal = rg_gfx_material_create(game->gfx, &desc);

	game->materials_ready = true;
}

/* --- aliens --- */

static float alien_ground_height(void *user, float x, float z)
{
	return terrain_at((const rg_game *)user, x, z);
}

static rg_vec3 alien_ground_normal(void *user, float x, float z)
{
	return terrain_normal_at((const rg_game *)user, x, z);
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
	if (!rg_arena_create(&game->alien_arena, 256u * RG_MIB, "alien render meshes")) {
		return;
	}
	game->aliens = rg_alien_render_create(game->gfx, &game->alien_arena, 16u);
	if (!game->aliens) {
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
			offsets[i] = genomes[i].body_radius * genomes[i].scale * 3.4f;
			half += offsets[i] * (i == 0 ? 1.0f : 2.0f);
		}
		cursor = -half * 0.5f;
		for (uint32_t i = 0; i < sizeof order / sizeof order[0]; i++) {
			cursor += offsets[i];
			rg_alien_render_place(game->aliens, &genomes[i],
					      rg_v3(cursor + stage.x - 0.0f,
						    terrain_at(game, cursor + stage.x, stage.y),
						    stage.y),
					      RG_PI + 0.12f * ((float)i - 3.0f));
			cursor += offsets[i];
		}
	}
	for (uint32_t i = 0; i < 4; i++) {
		rg_alien_genome genome;
		float x = -3.5f + 2.4f * (float)i;

		rg_alien_genome_variant(RG_ALIEN_SPECIES_SWARMER, 5150u, i, &genome);
		rg_alien_render_place(game->aliens, &genome,
				      rg_v3(x + stage.x, terrain_at(game, x + stage.x, stage.y + 4.5f),
					    stage.y + 4.5f), RG_PI);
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

static void select_scene(rg_game *game, uint32_t index);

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
	game->params.fog_height_falloff = 0.06f;
	game->params.fog_max = 0.92f;
	game->params.cloud_sharpness = 0.55f;
	g_demo = game;

	/* Interactive runs start in the first scene and then let the player walk: the
	   scene camera hook runs every frame only for a capture, where the frame is
	   the scene's. */
	select_scene(game, 0);

	rg_diag_log("demo: rg-demo-scene-registry, %u scenes", rg_demo_scene_count);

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

/* --- frame params --- */

/* Everything a frame needs that is not the scene's business: shadow, SSAO,
   bloom and grade. Scenes set the sun, the sky and the fog over the top. */
static void base_frame_params(rg_gfx_frame_params *params)
{
	params->cascade_split_lambda = 0.88f;
	/* 260 m over a 2048 map is 13 cm a texel at best and worse in the outer
	   cascades: at that size the terrain self-shadows into hard triangular shards.
	   Tight cascades and no far shadows read better than shadow noise. */
	params->shadow_distance = 90.0f;
	params->shadow_depth_bias = 0.02f;
	params->shadow_normal_bias = 12.0f;
	params->ssao_radius = 1.1f;
	params->ssao_intensity = 1.15f;
	params->bloom_intensity = 0.075f;
	params->bloom_threshold = 1.6f;
	params->vignette = 0.35f;
	params->saturation = 1.06f;
	params->contrast = 1.03f;
	params->fog_density = 0.0011f;
}

/* A scene switch has to remove what the outgoing scene spawned. Ownership is
   recorded once, before the very first scene reset: whatever the demo owns by then
   — the player, the scenery, the rocks, the lights — is the baseline, and anything
   appearing in the world after that came from a scene. Sweeping against a snapshot
   cannot delete the demo's own entities, and nothing has to guess which helper
   spawned what, so a helper shared by two scenes still behaves. */
#define DEMO_BASELINE_CAPACITY 512u

static rg_entity g_demo_baseline[DEMO_BASELINE_CAPACITY];
static uint32_t g_demo_baseline_count;
static bool g_demo_baseline_taken;

static const rg_component_type *demo_scene_stores(rg_game *game, rg_component_type *out, uint32_t *count)
{
	out[0] = rg_scene_renderable_type(game->scene);
	out[1] = rg_scene_identity_type(game->scene);
	out[2] = rg_scene_light_type(game->scene);
	out[3] = rg_scene_camera_type(game->scene);
	out[4] = rg_scene_motion_type(game->scene);
	*count = 5;
	return out;
}

static bool demo_entity_is_baseline(rg_entity entity)
{
	uint32_t i;

	for (i = 0; i < g_demo_baseline_count; i++) {
		if (g_demo_baseline[i] == entity) {
			return true;
		}
	}
	return false;
}

static void demo_record_baseline(rg_game *game)
{
	rg_component_type stores[5];
	uint32_t store_count;
	uint32_t s;

	demo_scene_stores(game, stores, &store_count);
	g_demo_baseline_count = 0;
	for (s = 0; s < store_count; s++) {
		rg_component_view view = rg_scene_view(game->scene, stores[s]);
		uint32_t i;

		for (i = 0; i < view.count; i++) {
			rg_entity entity = view.entities[i];
			if (g_demo_baseline_count < DEMO_BASELINE_CAPACITY &&
			    !demo_entity_is_baseline(entity)) {
				g_demo_baseline[g_demo_baseline_count++] = entity;
			}
		}
	}
	g_demo_baseline_taken = true;
	rg_diag_log("demo: scene baseline is %u entities", g_demo_baseline_count);
}

static void demo_sweep_scene_content(rg_game *game)
{
	rg_component_type stores[5];
	uint32_t store_count;
	uint32_t destroyed = 0;
	uint32_t s;

	if (!g_demo_baseline_taken) {
		return;
	}
	demo_scene_stores(game, stores, &store_count);
	for (s = 0; s < store_count; s++) {
		rg_component_view view = rg_scene_view(game->scene, stores[s]);
		uint32_t i;

		for (i = 0; i < view.count; i++) {
			rg_entity entity = view.entities[i];

			if (!demo_entity_is_baseline(entity) && rg_scene_alive(game->scene, entity)) {
				rg_scene_destroy(game->scene, entity);
				destroyed++;
			}
		}
	}
	rg_scene_flush_destroys(game->scene);
	if (destroyed > 0) {
		rg_diag_log("demo: swept %u entities the previous scene left", destroyed);
	}
}

/* The one reset path, so the baseline is recorded at a single known-good moment
   and no call site can drift from the sweep. */
static void demo_scene_reset(rg_game *game)
{
	if (game->scene_desc == NULL || game->scene_desc->reset == NULL) {
		return;
	}
	if (!g_demo_baseline_taken) {
		demo_record_baseline(game);
	}
	demo_sweep_scene_content(game);
	game->scene_desc->reset();
	game->scene_content_built = true;
}

/* Selects a scene by index: its content is rebuilt now if the assets are
   already resident, and its camera is applied on the next frame through its
   frame hook, which sees the real render target size. */
static void select_scene(rg_game *game, uint32_t index)
{
	if (index >= rg_demo_scene_count) {
		index = 0;
	}
	game->scene_index = index;
	game->scene_desc = rg_demo_scenes[index];
	game->scene_content_built = false;
	if (game->scene_desc && game->scene_desc->reset && game->materials_ready) {
		demo_scene_reset(game);
	}
	rg_diag_log("demo: scene %u is '%s'", index, game->scene_desc ? game->scene_desc->name : "?");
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
	bool scene_owns_ground = game->scene_desc != NULL && game->scene_desc->owns_ground;
	uint32_t i;

	if (!scene_owns_ground) {
		for (i = 0; i < game->chunk_count; i++) {
			if (game->chunks[i].mesh != RG_MESH_NONE) {
				/* A chunk mesh is built in its own space, centred on its own
				   origin, so it has to be placed: drawing it at identity stacks
				   all 25 chunks on the world origin. */
				rg_gfx_draw(game->gfx, view_index, game->chunks[i].mesh,
					    game->material_terrain,
					    rg_mat4_translate(rg_v3(game->chunks[i].origin_x, 0.0f,
								    game->chunks[i].origin_z)));
			}
		}
	}

	if (view_index == 0u && game->aliens) {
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

	/* A scene selected before its assets were ready builds its content here. */
	if (game->materials_ready && !game->scene_content_built && game->scene_desc &&
	    game->scene_desc->reset) {
		demo_scene_reset(game);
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
	base_frame_params(&frame.params);
	frame.point_lights = game->point_lights;
	frame.point_light_count = game->point_light_count;
	frame.pass_mask = game->pass_mask ? game->pass_mask : RG_GFX_PASS_DEFAULT;
	frame.clear_color = rg_v4(0.02f, 0.03f, 0.05f, 1.0f);

	if (rg_views_enabled(game->views, game->view_first_person)) {
		rg_views_to_gfx(game->views, game->view_first_person, width, height,
				&frame.views[view_count++]);
	}
	frame.view_count = view_count;

	/* The scene runs here, with the default view in place and the frame not yet
	   begun: it owns the camera, the sky and the fog, and may append the squad map
	   as a second view. Only a capture hands the camera to the scene; an
	   interactive run keeps the camera the player is driving. */
	{
		bool applied = rg_demo_apply_scene_frame(&frame, game->scene_desc,
							 game->capture_mode);

		if (game->capture_mode) {
			rg_diag_log("demo: apply probe scene='%s' applied=%d cam=(%f %f %f) fov=%f",
				    game->scene_desc ? game->scene_desc->name : "?", applied ? 1 : 0,
				    frame.views[0].position.x, frame.views[0].position.y,
				    frame.views[0].position.z, frame.views[0].fov_y);
		}
	}
	if (game->capture_mode) {
		rg_diag_log("demo: frame probe scene='%s' hook=%d views=%u",
			    game->scene_desc ? game->scene_desc->name : "?",
			    (game->scene_desc && game->scene_desc->frame) ? 1 : 0,
			    frame.view_count);
	}

	rg_gfx_frame_begin(game->gfx, &frame);

	if (frame.view_count > 0) {
		demo_draw_scene(game, 0);
	}
	if (frame.view_count > 1) {
		demo_draw_scene(game, 1);
	}
	if (game->scene_desc && game->scene_desc->draw) {
		game->scene_desc->draw(game->gfx, &frame.params);
	}

	rg_game_frame_rate(game, &average_fps, NULL);
	/* A capture is a frame someone judges on its own, so it carries no debug
	 * overlay: fps, draw counts and the asset line are for the live window. */
	if (game->config.capture_file == NULL && game->config.capture_dir == NULL) {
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
   to the first scene rather than failing silently, so a typo in a capture
   command shows up as a wrong picture and a log line, never as no picture. */
static uint32_t capture_scene_index(const rg_game *game)
{
	uint32_t i;

	if (game->config.capture_scene && game->config.capture_scene[0]) {
		for (i = 0; i < rg_demo_scene_count; i++) {
			if (!strcmp(rg_demo_scenes[i]->name, game->config.capture_scene)) {
				return i;
			}
		}
		rg_diag_log("demo: unknown scene '%s', capturing '%s' instead",
			    game->config.capture_scene, rg_demo_scenes[0]->name);
	}
	return 0;
}

bool rg_game_frame(rg_game *game, rg_input *input, double frame_seconds)
{
	game->input = input;

	if (game->capture_mode) {
		uint32_t scene_count = rg_demo_scene_count;
		uint32_t scene_index = game->capture_index;
		uint32_t warmup = CAPTURE_WARMUP_FRAMES;

		/* Single-frame offscreen capture: one scene, one file. */
		if (game->config.capture_file) {
			scene_count = 1u;
			scene_index = capture_scene_index(game);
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
			if (ready || game->capture_preroll > 3000) {
				game->capture_ready = true;
				rg_diag_log("demo: capture scene ready after %u frames",
					    game->capture_preroll);
			}
			return demo_render_frame(game, 1.0 / 60.0);
		}

		if (game->capture_index >= scene_count) {
			game->capture_done = true;
			return false;
		}

		if (game->capture_wait == 0) {
			select_scene(game, scene_index);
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

			{
				const rg_transform_component *t = rg_scene_get_const(
					game->scene, g_drone.entities[0], game->type_transform);

				rg_diag_log("demo: capture probe renderables=%u live=%u drone=(%f %f %f) hull=(%f %f %f)",
					    rg_scene_count(game->scene, game->type_renderable),
					    rg_scene_live_count(game->scene), g_drone_origin.x,
					    g_drone_origin.y, g_drone_origin.z,
					    t ? t->world.position.x : -999.0f,
					    t ? t->world.position.y : -999.0f,
					    t ? t->world.position.z : -999.0f);
			}

			if (game->config.capture_file) {
				snprintf(path, sizeof path, "%s", game->config.capture_file);
				ensure_parent_directory(path);
			} else {
				snprintf(path, sizeof path, "%s/%s.png", game->config.capture_dir,
					    rg_demo_scenes[scene_index]->name);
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
