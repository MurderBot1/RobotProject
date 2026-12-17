#include "game.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rg_view.h"
#include "rg_planet.h"
#include "rg_planet_material.h"

/* The planet, drawn by the game's own renderer: chunk geometry from the planet's
 * surface function and material from the planet's biome palette, rather than the
 * demo's stand-in terrain. This is the scene the planet is judged in, so it is the
 * one place where a capture is the actual article.
 *
 * The camera is placed from `rg_planet_height` itself -- the ground under the
 * intended eye point is sampled and the eye is offset from it -- because a height
 * written into this file is a height that the terrain can move out from under. */

#define PLANET_TILES 5u
#define PLANET_CHUNK_LEVEL 1u /* 64 m chunks, ~1 m cells */
#define PLANET_SEED 20261217u
#define PLANET_ARCHETYPE RG_PLANET_ARCH_ROCKY

static rg_planet_def g_def;
static rg_vec3 g_eye;
static rg_vec3 g_look;
static rg_mesh g_meshes[PLANET_TILES * PLANET_TILES];
static uint32_t g_mesh_count;
static rg_material g_material = RG_MATERIAL_NONE;
static rg_texture g_albedo;
static rg_texture g_normal;
static rg_texture g_orm;
static rg_planet_mesh_buffers g_buffers;
static bool g_built;

static rg_texture upload_texture(rg_gfx *gfx, const rg_texture_gen_desc *desc, rg_arena *arena,
				 bool srgb)
{
	rg_texture_data data;
	rg_texture_desc texture_desc;
	rg_texture texture;

	memset(&data, 0, sizeof(data));
	if (!rg_texture_generate(desc, &data, arena)) {
		return RG_TEXTURE_NONE;
	}
	memset(&texture_desc, 0, sizeof(texture_desc));
	texture_desc.width = data.width;
	texture_desc.height = data.height;
	texture_desc.format = srgb ? RG_TEXTURE_RGBA8_SRGB : data.format;
	texture_desc.generate_mips = false;
	texture_desc.repeat = true;
	texture_desc.debug_name = "planet";
	texture = rg_gfx_texture_create(gfx, &texture_desc, data.pixels, data.mip_count);

	return texture;
}

static void planet_destroy_gpu(void)
{
	rg_gfx *gfx = rg_demo_gfx();
	uint32_t i;

	if (!gfx) {
		return;
	}
	for (i = 0; i < g_mesh_count; i++) {
		if (g_meshes[i] != RG_MESH_NONE) {
			rg_gfx_mesh_destroy(gfx, g_meshes[i]);
			g_meshes[i] = RG_MESH_NONE;
		}
	}
	g_mesh_count = 0;
	if (g_material != RG_MATERIAL_NONE) {
		rg_gfx_material_destroy(gfx, g_material);
		g_material = RG_MATERIAL_NONE;
	}
	if (g_albedo != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, g_albedo);
		g_albedo = RG_TEXTURE_NONE;
	}
	if (g_normal != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, g_normal);
		g_normal = RG_TEXTURE_NONE;
	}
	if (g_orm != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, g_orm);
		g_orm = RG_TEXTURE_NONE;
	}
}

static bool planet_build(void)
{
	rg_gfx *gfx = rg_demo_gfx();
	rg_arena arena;
	rg_planet_material_desc material;
	rg_material_desc desc;
	rg_vec3 landing;
	int32_t base_x;
	int32_t base_z;
	uint32_t vt_capacity;
	uint32_t ix_capacity;
	uint32_t water_vt;
	uint32_t water_ix;
	uint32_t instances;
	uint32_t tx;
	uint32_t tz;

	if (!gfx) {
		return false;
	}
	if (g_built) {
		return true;
	}

	rg_planet_def_from_seed(&g_def, PLANET_SEED, PLANET_ARCHETYPE);
	if (!rg_planet_find_landing(&g_def, 5u, &landing)) {
		return false;
	}

	rg_planet_chunk_capacity(PLANET_CHUNK_LEVEL, &vt_capacity, &ix_capacity, &water_vt, &water_ix,
				 &instances);
	if (vt_capacity == 0u || ix_capacity == 0u) {
		return false;
	}

	memset(&g_buffers, 0, sizeof(g_buffers));
	g_buffers.vertex_capacity = vt_capacity;
	g_buffers.index_capacity = ix_capacity;
	g_buffers.water_vertex_capacity = water_vt;
	g_buffers.water_index_capacity = water_ix;
	g_buffers.instance_capacity = instances;
	g_buffers.vertices = (rg_planet_vertex *)rg_malloc(sizeof(rg_planet_vertex) * vt_capacity);
	g_buffers.surface =
		(rg_planet_surface_vertex *)rg_malloc(sizeof(rg_planet_surface_vertex) * vt_capacity);
	g_buffers.indices = (uint32_t *)rg_malloc(sizeof(uint32_t) * ix_capacity);
	g_buffers.water_vertices =
		(rg_planet_vertex *)rg_malloc(sizeof(rg_planet_vertex) * (water_vt ? water_vt : 1u));
	g_buffers.water_indices = (uint32_t *)rg_malloc(sizeof(uint32_t) * (water_ix ? water_ix : 1u));
	g_buffers.instances =
		(rg_planet_instance *)rg_malloc(sizeof(rg_planet_instance) * (instances ? instances : 1u));
	if (!g_buffers.vertices || !g_buffers.surface || !g_buffers.indices || !g_buffers.water_vertices ||
	    !g_buffers.water_indices || !g_buffers.instances) {
		return false;
	}

	base_x = (int32_t)floorf(landing.x / (RG_PLANET_BASE_CHUNK_SIZE * 2.0f)) - (int32_t)PLANET_TILES / 2;
	base_z = (int32_t)floorf(landing.z / (RG_PLANET_BASE_CHUNK_SIZE * 2.0f)) - (int32_t)PLANET_TILES / 2;

	for (tz = 0; tz < PLANET_TILES; tz++) {
		for (tx = 0; tx < PLANET_TILES; tx++) {
			rg_planet_node_id id;
			rg_planet_node_mesh mesh;

			id.x = base_x + (int32_t)tx;
			id.z = base_z + (int32_t)tz;
			id.level = PLANET_CHUNK_LEVEL;

			if (!rg_planet_build_chunk(&g_def, id, &g_buffers, &mesh)) {
				continue;
			}
			/* rg_planet_vertex is the renderer's own 48-byte vertex, so the copy is
			   a reinterpretation and not a conversion. */
			g_meshes[g_mesh_count] = rg_gfx_mesh_create(gfx, (const rg_vertex *)mesh.vertices,
								    mesh.vertex_count, mesh.indices,
								    mesh.index_count, (const rg_mesh_bounds *)&mesh.bounds);
			if (g_meshes[g_mesh_count] != RG_MESH_NONE) {
				g_mesh_count++;
			}
		}
	}
	if (g_mesh_count == 0u) {
		return false;
	}

	/* Material: the generator the planet names for its ground, uploaded once. */
	if (!rg_arena_create(&arena, RG_MIB * 128u, "planet_scene_textures")) {
		return false;
	}
	rg_planet_material_desc_for(&g_def, RG_BIOME_REGOLITH, &material);
	g_albedo = upload_texture(gfx, &material.desc, &arena, true);

	{
		rg_texture_gen_desc normal_desc = material.desc;

		normal_desc.kind = RG_TEXGEN_NORMAL;
		g_normal = upload_texture(gfx, &normal_desc, &arena, false);
		normal_desc.kind = RG_TEXGEN_ORM;
		g_orm = upload_texture(gfx, &normal_desc, &arena, false);
	}

	memset(&desc, 0, sizeof(desc));
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = g_albedo;
	desc.normal = g_normal;
	desc.orm = g_orm;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f / material.tile_metres, 1.0f / material.tile_metres);
	desc.roughness = material.desc.roughness_base;
	desc.metallic = material.desc.metallic_base;
	desc.normal_strength = 1.0f;
	desc.casts_shadow = 1u;
	desc.receives_shadow = 1u;
	desc.debug_name = "planet ground";
	g_material = rg_gfx_material_create(gfx, &desc);


	/* The camera is placed from the height field itself, never from a number typed
	 * here: stand on the highest ground within 400 m and look the way the ground
	 * falls away, so the shot has a foreground and a valley in it. A height written
	 * into this file is a height the terrain can move out from under. */
	{
		float best_x = landing.x;
		float best_z = landing.z;
		float best_height = -1.0e9f;
		float low_x = landing.x;
		float low_z = landing.z;
		float low_height = 1.0e9f;
		int32_t gx;
		int32_t gz;

		for (gz = -8; gz <= 8; gz++) {
			for (gx = -8; gx <= 8; gx++) {
				float px = landing.x + (float)gx * 50.0f;
				float pz = landing.z + (float)gz * 50.0f;
				rg_planet_sample probe;

				rg_planet_sample_at(&g_def, px, pz, &probe);
				if (probe.water_depth > 0.0f || probe.normal.y < 0.86f) {
					continue;
				}
				if (probe.height > best_height) {
					best_height = probe.height;
					best_x = px;
					best_z = pz;
				}
			}
		}

		/* Look towards the lowest ground a few hundred metres out: downhill is
		   where the view opens up. */
		for (gz = -3; gz <= 3; gz++) {
			for (gx = -3; gx <= 3; gx++) {
				float px = best_x + (float)gx * 110.0f;
				float pz = best_z + (float)gz * 110.0f;
				float h = rg_planet_height(&g_def, px, pz);

				if (h < low_height) {
					low_height = h;
					low_x = px;
					low_z = pz;
				}
			}
		}

		g_eye = rg_v3(best_x, best_height + 2.6f, best_z);
		g_look = rg_v3(low_x, low_height + 30.0f, low_z);
	}

	g_built = true;

	return g_material != RG_MATERIAL_NONE;
}

static void planet_reset(void)
{
	planet_destroy_gpu();
	g_built = false;
	(void)planet_build();
}

static void planet_frame(rg_gfx_frame *frame)
{
	rg_planet_weather weather;
	rg_planet_sky_state state;
	rg_demo_sky sky;
	rg_gfx_view *view;
	float elevation;
	float azimuth;
	float aspect;
	float fov_y;

	if (!planet_build()) {
		return;
	}

	/* The planet's own sky at mid-morning, so the scene's light is the light the
	 * planet module computed rather than a set of numbers beside it. */
	rg_planet_weather_init(&weather, &g_def);
	rg_planet_sky_evaluate(&g_def, &weather, g_def.day_length * 0.34, 1200u, &state);

	elevation = asinf(rg_clamp_f(state.sun_direction.y, -1.0f, 1.0f)) * RG_RAD_TO_DEG;
	azimuth = atan2f(state.sun_direction.x, state.sun_direction.z) * RG_RAD_TO_DEG;

	memset(&sky, 0, sizeof(sky));
	sky.elevation_deg = elevation;
	sky.azimuth_deg = azimuth;
	sky.sun_color = state.sun_colour;
	sky.sun_intensity = 1.0f;
	sky.zenith = state.zenith_colour;
	sky.horizon = state.horizon_colour;
	sky.ground = g_def.palette.soil;
	sky.rayleigh = 1.2f;
	sky.turbidity = 2.2f;
	sky.cloud_coverage = state.cloud_coverage;
	sky.exposure = 1.35f;
	sky.fog_density = state.fog_density;
	rg_demo_scene_sky(frame, &sky);

	/* Yaw and pitch from the look direction, then the same camera helpers the demo
	   itself uses: a view matrix assembled by a different route is a camera looking
	   somewhere else. */
	view = &frame->views[0];
	fov_y = 62.0f * RG_DEG_TO_RAD;
	aspect = view->height > 0.0f ? view->width / view->height : 16.0f / 9.0f;
	{
		rg_vec3 direction = rg_v3_sub(g_look, g_eye);
		float horizontal = sqrtf(direction.x * direction.x + direction.z * direction.z);
		rg_camera camera;

		memset(&camera, 0, sizeof(camera));
		camera.position = g_eye;
		camera.rotation = rg_quat_yaw_pitch_roll(atan2f(direction.x, -direction.z),
							atan2f(direction.y, horizontal > 1.0e-5f ? horizontal
											       : 1.0e-5f),
							0.0f);
		camera.fov_y = fov_y;
		camera.z_near = 0.15f;
		camera.z_far = 3000.0f;
		camera.kind = RG_VIEW_FIRST_PERSON;

		view->view = rg_camera_view_matrix(&camera);
		view->projection = rg_camera_projection_matrix(&camera, aspect);
		view->view_projection = rg_mat4_mul(view->projection, view->view);
		view->position = camera.position;
		view->rotation = camera.rotation;
		view->fov_y = fov_y;
		view->z_near = camera.z_near;
		view->z_far = camera.z_far;
	}
}

static void planet_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	uint32_t i;

	(void)params;
	if (g_material == RG_MATERIAL_NONE) {
		return;
	}
	for (i = 0; i < g_mesh_count; i++) {
		rg_gfx_draw(gfx, 0u, g_meshes[i], g_material, rg_mat4_identity());
	}
}

RG_DEMO_SCENE(planet) = {
	.name = "planet",
	.frame = planet_frame,
	.draw = planet_draw,
	.reset = planet_reset,
	.owns_ground = true,
};
