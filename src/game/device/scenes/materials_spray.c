/* Two painted panels at a metre, drawn side by side with the library's two paint
 * families.
 *
 * This scene exists to answer one question with pixels rather than adjectives: a
 * sprayed panel and a brushed plate are the same colour in these frames -- the
 * tints are set identical, on purpose -- and the difference between them has to be
 * the surface. That difference is the whole reason `RG_MAT_SPRAYED_PAINT` exists: at
 * a panel-sized tile the brushed family's directional band stops reading as a
 * finish and starts reading as brush marks, and the robot's hull and the drone's
 * panels both hit it.
 *
 * The third plate is the same sprayed family at half the tile, so one frame shows
 * the tile choice as well as the family choice.
 */

#include <string.h>

#include "game.h"
#include "rg_asset.h"
#include "rg_gfx.h"
#include "rg_mat.h"
#include "rg_math.h"

#define SPRAY_MAP_SIZE 1024u
#define SPRAY_PLATE_HALF 0.15f
#define SPRAY_PLATE_GAP 0.42f

typedef struct {
	bool built;
	float ground_y;
	rg_mesh plate;
	rg_material material[3];
} spray_scene;

static spray_scene g_scene;

static const rg_demo_sky spray_sky = {
	.elevation_deg = 38.0f,
	.azimuth_deg = 26.0f,
	.sun_color = { 1.0f, 0.95f, 0.88f },
	.sun_intensity = 3.2f,
	.zenith = { 0.17f, 0.31f, 0.60f },
	.horizon = { 0.74f, 0.80f, 0.89f },
	.ground = { 0.32f, 0.29f, 0.25f },
	.rayleigh = 1.1f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.20f,
	.exposure = 1.12f,
	.fog_density = 0.0012f,
};

static rg_texture spray_upload(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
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

static rg_material spray_panel(rg_gfx *gfx, rg_arena *arena, rg_mat_family family, uint32_t seed,
			       rg_vec3 tint, float tile_metres, const char *name)
{
	rg_mat_desc mat;
	rg_mat_maps maps;
	rg_material_desc desc;

	rg_mat_desc_default(family, &mat);
	mat.seed = seed;
	mat.tint = tint;
	mat.accent = rg_v3(0.44f, 0.45f, 0.46f);
	mat.tile_metres = tile_metres;
	if (!rg_mat_generate(&mat, SPRAY_MAP_SIZE, &maps, arena)) {
		return RG_MATERIAL_NONE;
	}
	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = spray_upload(gfx, maps.albedo, maps.size, true, name);
	desc.normal = spray_upload(gfx, maps.normal, maps.size, false, name);
	desc.orm = spray_upload(gfx, maps.orm, maps.size, false, name);
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	/* The ORM pack carries the family's roughness and metalness. */
	desc.roughness = 1.0f;
	desc.metallic = 1.0f;
	desc.normal_strength = 1.0f;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
	desc.world_uv_scale = 1.0f / tile_metres;
	desc.projection_sharpness = 6.0f;
	desc.slope_blend = 0.6f;
	desc.debug_name = name;
	return rg_gfx_material_create(gfx, &desc);
}

static void build_plates(rg_gfx *gfx)
{
	rg_arena arena;
	rg_primitive_desc desc;
	rg_mesh_data data;
	rg_vec3 tint = rg_v3(0.31f, 0.35f, 0.29f);

	if (g_scene.built) {
		return;
	}
	memset(&g_scene, 0, sizeof g_scene);
	g_scene.ground_y = rg_demo_terrain_height(0.0f, 0.0f);
	if (!rg_arena_create(&arena, 64u * 1024u * 1024u, "spray scene")) {
		return;
	}
	memset(&desc, 0, sizeof desc);
	desc.kind = RG_PRIMITIVE_BEVEL_BOX;
	desc.segments = 2u;
	desc.rings = 0u;
	desc.radius = SPRAY_PLATE_HALF;
	desc.height = SPRAY_PLATE_HALF * 2.0f;
	memset(&data, 0, sizeof data);
	if (rg_mesh_generate_primitive(&desc, &data, &arena)) {
		rg_mesh_generate_tangents(&data);
		g_scene.plate = rg_gfx_mesh_create(gfx, data.vertices, data.vertex_count,
						   data.indices, data.index_count, &data.bounds);
	}
	/* Same colour, same seed, same wear: only the family and the tile differ. */
	g_scene.material[0] = spray_panel(gfx, &arena, RG_MAT_PAINTED_METAL, 0x5eedu, tint, 1.10f,
					  "brushed plate");
	g_scene.material[1] = spray_panel(gfx, &arena, RG_MAT_SPRAYED_PAINT, 0x5eedu, tint, 1.10f,
					  "sprayed plate");
	g_scene.material[2] = spray_panel(gfx, &arena, RG_MAT_SPRAYED_PAINT, 0x5eedu, tint, 0.55f,
					  "sprayed plate fine");
	rg_arena_release(&arena);
	g_scene.built = true;
}

static void set_camera(rg_gfx_view *view, rg_vec3 eye, rg_vec3 target, float fov_deg)
{
	float aspect = view->width > 1.0f && view->height > 1.0f ? view->width / view->height
							       : 2560.0f / 1440.0f;

	view->view = rg_mat4_look_at(eye, target, rg_v3(0.0f, 1.0f, 0.0f));
	view->projection = rg_mat4_perspective(fov_deg * 3.14159265f / 180.0f, aspect, 0.05f,
					       600.0f);
	view->view_projection = rg_mat4_mul(view->projection, view->view);
	view->position = eye;
	view->rotation = rg_quat_identity();
	view->fov_y = fov_deg * 3.14159265f / 180.0f;
	view->z_near = 0.05f;
	view->z_far = 600.0f;
}

/* Close enough that a 0.30 m plate fills a third of the frame: the distance a player
 * stands from a hull panel, not a material chart's polite half a metre. */
static void spray_frame(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &spray_sky);
	frame->params.shadow_distance = 9.0f;
	frame->params.shadow_normal_bias = 1.1f;
	frame->params.ssao_radius = 0.28f;
	frame->params.ssao_intensity = 1.3f;
	frame->params.bloom_threshold = 1.05f;
	frame->params.bloom_intensity = 0.18f;
	if (frame->view_count == 0) {
		return;
	}
	set_camera(&frame->views[0], rg_v3(0.0f, g + 0.34f, 1.05f), rg_v3(0.0f, g + 0.17f, 0.0f),
		   36.0f);
}

static void draw_plates(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	uint32_t i;

	(void)params;
	build_plates(gfx);
	if (!g_scene.built || g_scene.plate == RG_MESH_NONE) {
		return;
	}
	for (i = 0; i < 3u; i++) {
		rg_mat4 transform;

		if (g_scene.material[i] == RG_MATERIAL_NONE) {
			continue;
		}
		transform = rg_mat4_translate(rg_v3((float)i * SPRAY_PLATE_GAP - SPRAY_PLATE_GAP,
						   g_scene.ground_y + SPRAY_PLATE_HALF, 0.0f));
		rg_gfx_draw(gfx, 0, g_scene.plate, g_scene.material[i], transform);
	}
}

RG_DEMO_SCENE(materials_spray) = {
	.name = "materials-spray",
	.frame = spray_frame,
	.draw = draw_plates,
	.reset = NULL,
	.owns_ground = false,
};
