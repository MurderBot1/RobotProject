/* A scientist's face at half a metre, drawn with the shared material library.
 *
 * The scientists thread owns the people -- identity, genome, geometry, animation.
 * This file owns nothing but the frame: it generates one person, uploads their
 * parts in the bind pose and draws them with `RG_MAT_SKIN` on the skin and
 * `RG_MAT_CLOTH` on the suit. It exists because their own close-up camera is in
 * their file and mid-pass, and skin has to be judged at the distance a player
 * stands from a face rather than at lineup range.
 */

#include <math.h>
#include <string.h>

#include "game.h"
#include "rg_gfx.h"
#include "rg_mat.h"
#include "rg_math.h"
#include "rg_mem.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"

#define SKIN_MAP_SIZE 1024u
#define SKIN_STAND_DISTANCE 4.6f

typedef struct {
	bool built;
	float ground_y;
	rg_mesh mesh[RG_SCI_MAX_PARTS];
	rg_material material[RG_SCI_MAX_PARTS];
	uint32_t part_count;
	rg_vec3 head;
	rg_material skin;
	rg_material cloth;
	rg_material other;
} skin_scene;

static skin_scene g_scene;

static const rg_demo_sky skin_sky = {
	.elevation_deg = 40.0f,
	.azimuth_deg = 18.0f,
	.sun_color = { 1.0f, 0.95f, 0.89f },
	.sun_intensity = 3.0f,
	.zenith = { 0.16f, 0.30f, 0.58f },
	.horizon = { 0.72f, 0.79f, 0.88f },
	.ground = { 0.31f, 0.28f, 0.24f },
	.rayleigh = 1.1f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.20f,
	.exposure = 1.15f,
	.fog_density = 0.0015f,
};

static rg_texture skin_upload(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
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

static rg_material skin_family_material(rg_gfx *gfx, rg_arena *arena, rg_mat_family family,
					uint32_t seed, rg_vec3 tint, rg_vec3 accent,
					float tile_metres, const char *name)
{
	rg_mat_desc mat;
	rg_mat_maps maps;
	rg_material_desc desc;

	rg_mat_desc_default(family, &mat);
	mat.seed = seed;
	mat.tint = tint;
	mat.accent = accent;
	mat.tile_metres = tile_metres;
	if (!rg_mat_generate(&mat, SKIN_MAP_SIZE, &maps, arena)) {
		return RG_MATERIAL_NONE;
	}
	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = skin_upload(gfx, maps.albedo, maps.size, true, name);
	desc.normal = skin_upload(gfx, maps.normal, maps.size, false, name);
	desc.orm = skin_upload(gfx, maps.orm, maps.size, false, name);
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

static void build_person(rg_gfx *gfx)
{
	rg_arena arena;
	rg_sci_humanoid person;
	rg_sci_genome genome;
	uint32_t part;

	if (g_scene.built) {
		return;
	}
	memset(&g_scene, 0, sizeof g_scene);
	g_scene.ground_y = rg_demo_terrain_height(0.0f, 0.0f);
	if (!rg_arena_create(&arena, 48u * 1024u * 1024u, "skin scene")) {
		return;
	}
	rg_sci_genome_derive(&genome, 20261217u, 3u);
	if (!rg_sci_humanoid_generate(&person, &genome, &arena)) {
		rg_arena_release(&arena);
		return;
	}

	/* Skin at a face's scale, cloth at a fabric's. `tile_metres` is the whole
	   difference between a forearm and a face here: the family's relief is right for
	   both, only the repeat has to change. */
	g_scene.skin = skin_family_material(gfx, &arena, RG_MAT_SKIN, 0x5103u,
					    rg_v3(0.66f, 0.47f, 0.36f),
					    rg_v3(0.44f, 0.24f, 0.20f), 0.15f, "scientist skin");
	g_scene.cloth = skin_family_material(gfx, &arena, RG_MAT_CLOTH, 0x7c01u,
					     rg_v3(0.30f, 0.33f, 0.30f),
					     rg_v3(0.20f, 0.21f, 0.19f), 0.22f,
					     "scientist cloth");
	g_scene.other = skin_family_material(gfx, &arena, RG_MAT_RUBBER, 0x2201u,
					     rg_v3(0.10f, 0.10f, 0.11f),
					     rg_v3(0.16f, 0.16f, 0.17f), 0.20f, "scientist boots");

	for (part = 0; part < person.part_count && part < RG_SCI_MAX_PARTS; part++) {
		const rg_skin_mesh *piece = &person.parts[part];
		rg_material material = g_scene.other;

		if (piece->material == RG_SCI_MAT_SKIN) {
			material = g_scene.skin;
		} else if (piece->material == RG_SCI_MAT_CLOTH ||
			   piece->material == RG_SCI_MAT_SUIT) {
			material = g_scene.cloth;
		}
		g_scene.mesh[part] = rg_gfx_mesh_create(gfx, piece->vertices,
							piece->vertex_count, piece->indices,
							piece->index_count, &piece->bounds);
		g_scene.material[part] = material;
	}
	g_scene.part_count = person.part_count < RG_SCI_MAX_PARTS ? person.part_count
								  : RG_SCI_MAX_PARTS;
	g_scene.head = rg_v3(0.0f, person.bounds.max.y, person.bounds.max.z);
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

/* Half a metre from the face, at eye height. The people face -Z at yaw 0, so the
 * camera stands on that side instead of behind the head. */
static void skin_frame_face(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);
	float head_y = g + 1.62f;

	rg_demo_scene_sky(frame, &skin_sky);
	frame->params.shadow_distance = 8.0f;
	frame->params.ssao_radius = 0.20f;
	frame->params.ssao_intensity = 1.2f;
	frame->params.bloom_threshold = 1.05f;
	frame->params.bloom_intensity = 0.18f;
	if (frame->view_count == 0) {
		return;
	}
	set_camera(&frame->views[0], rg_v3(0.12f, head_y, -SKIN_STAND_DISTANCE - 0.95f),
		   rg_v3(0.0f, head_y - 0.03f, -SKIN_STAND_DISTANCE), 22.0f);
}

/* The torso patch: a metre back from the chest, which is how a suit reads. */
static void skin_frame_torso(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &skin_sky);
	frame->params.shadow_distance = 8.0f;
	frame->params.ssao_radius = 0.25f;
	frame->params.ssao_intensity = 1.2f;
	frame->params.bloom_threshold = 1.05f;
	frame->params.bloom_intensity = 0.18f;
	if (frame->view_count == 0) {
		return;
	}
	set_camera(&frame->views[0], rg_v3(0.16f, g + 1.30f, -SKIN_STAND_DISTANCE - 1.05f),
		   rg_v3(0.0f, g + 1.22f, -SKIN_STAND_DISTANCE), 28.0f);
}

static void skin_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	uint32_t part;
	rg_mat4 place;

	(void)params;
	build_person(gfx);
	if (!g_scene.built) {
		return;
	}
	place = rg_mat4_translate(rg_v3(0.0f, g_scene.ground_y, -SKIN_STAND_DISTANCE));
	for (part = 0; part < g_scene.part_count; part++) {
		if (g_scene.mesh[part] == RG_MESH_NONE ||
		    g_scene.material[part] == RG_MATERIAL_NONE) {
			continue;
		}
		rg_gfx_draw(gfx, 0, g_scene.mesh[part], g_scene.material[part], place);
	}
}

RG_DEMO_SCENE(materials_skin) = {
	.name = "materials-skin",
	.frame = skin_frame_face,
	.draw = skin_draw,
	.reset = NULL,
	.owns_ground = false,
};

RG_DEMO_SCENE(materials_torso) = {
	.name = "materials-torso",
	.frame = skin_frame_torso,
	.draw = skin_draw,
	.reset = NULL,
	.owns_ground = false,
};
