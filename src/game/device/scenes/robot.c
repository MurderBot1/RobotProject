/* The robot, as capture scenes: its own geometry, its own cameras and its own
 * framing, standing on the demo's ground.
 *
 * `--scene robot` is the three-quarter at eye height and `--scene robot-hud` is the
 * same frame with the outfit's HUD over it. The first-person framing is not here:
 * it needs the first-person arm rig, not the body pose, or the frame fills with
 * the inside of a chest plate.
 *
 * Everything is the shipped path: meshes from the engine's primitive generator
 * through `rg_gfx_mesh_create`, materials from `rg_robot_material_desc`, poses from
 * `rg_rig`, and draw order from `rg_robot_draw_list_build`. The scene adds no
 * second renderer and no fake studio: the robot stands where the world is.
 */

#include <math.h>
#include <string.h>

#include "game.h"
#include "rg_asset.h"
#include "rg_gfx.h"
#include "rg_hud.h"
#include "rg_math.h"
#include "rg_rig.h"
#include "diag.h"
#include "rg_rig_anim.h"
#include "rg_robot_body.h"
#include "rg_robot_mesh.h"
#include "rg_mat.h"

/* The head reads 1.86 m in the body table and the stowed cannon tip 2.33 m. Both
 * are asserted in the headless suite; the cameras below are framed against them so
 * a regression shows up as a badly cropped frame as well as a failed check. */

typedef struct {
	bool built;
	float ground_y;
	rg_primitive_desc descs[RG_ROBOT_MAX_PARTS];
	rg_mesh meshes[RG_ROBOT_MAX_PARTS];
	uint32_t mesh_count;
	uint16_t part_mesh[RG_ROBOT_MAX_PARTS];
	rg_material materials[RG_ROBOT_MAT_COUNT];
	rg_transform muzzle;
	rg_robot_body body;
	rg_robot_mesh layout;
	rg_robot_draw_list list;
} robot_scene_state;

static robot_scene_state g_scene;
static rg_hud_list g_hud;

static const rg_demo_sky robot_sky_three_quarter = {
	.elevation_deg = 35.0f,
	.azimuth_deg = 32.0f,
	.sun_color = { 1.0f, 0.95f, 0.88f },
	.sun_intensity = 2.6f,
	.zenith = { 0.16f, 0.30f, 0.58f },
	.horizon = { 0.70f, 0.78f, 0.88f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.28f,
	.exposure = 1.15f,
	/* Just enough air to separate a limb from the ground behind it, no more: the
	 * machine's own occlusion has to carry the read at five metres. */
	.fog_density = 0.0015f,
};

static bool same_desc(const rg_primitive_desc *a, const rg_primitive_desc *b)
{
	return a->kind == b->kind && a->segments == b->segments && a->rings == b->rings &&
	       a->radius == b->radius && a->height == b->height;
}

/* The robot's surfaces come from the shared procedural library, projected
 * triplanar. Nothing in the body table is unwrapped: every part is a generated
 * primitive, so the triplanar path is what lets a 1024-texel painted-metal set
 * land on a box, a capsule and a torus without a UV layout in sight.
 *
 * The maps carry the family's roughness and metalness in the ORM pack, so the
 * material multiplies by 1.0 instead of restating them; only the tint stays the
 * robot's own colour. Glass and the emitters keep their flat materials: one is a
 * transparent surface with no family behind it, the other is a level, not a
 * surface. */
#define ROBOT_MAT_TEX_SIZE 1024u

typedef struct {
	rg_mat_family family;
	float tile_metres;
	uint32_t seed;
} robot_material_surface;

static const robot_material_surface robot_material_surfaces[RG_ROBOT_MAT_COUNT] = {
	{ RG_MAT_PAINTED_METAL, 1.35f, 0x51c0u },  /* hull */
	{ RG_MAT_MACHINED_METAL, 0.22f, 0x51c1u }, /* actuator */
	{ RG_MAT_GUNMETAL, 0.24f, 0x51c2u },	   /* weapon */
	{ RG_MAT_FAMILY_COUNT, 0.0f, 0u },	   /* emitter: a level, not a surface */
	{ RG_MAT_ANODISED, 0.20f, 0x51c3u },	   /* trim */
	{ RG_MAT_FAMILY_COUNT, 0.0f, 0u },	   /* glass: transparent, no family */
};

static rg_texture robot_material_map(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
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

static void build_robot_materials(rg_gfx *gfx)
{
	rg_arena arena;
	uint32_t i;
	uint32_t tile = (uint32_t)ROBOT_MAT_TEX_SIZE;

	if (rg_arena_create(&arena, rg_mat_arena_bytes(tile), "robot materials")) {
		for (i = 0; i < (uint32_t)RG_ROBOT_MAT_COUNT; ++i) {
			const robot_material_surface *surface = &robot_material_surfaces[i];
			rg_material_desc desc = rg_robot_material_desc((rg_robot_material)i,
								      rg_v3(1.0f, 0.42f, 0.12f));
			rg_mat_desc md;
			rg_mat_maps maps;

			desc.albedo = RG_TEXTURE_NONE;
			desc.normal = RG_TEXTURE_NONE;
			desc.orm = RG_TEXTURE_NONE;
			desc.detail = RG_TEXTURE_NONE;

			if (surface->family == RG_MAT_FAMILY_COUNT ||
			    !rg_mat_family_supported(surface->family)) {
				g_scene.materials[i] = rg_gfx_material_create(gfx, &desc);
				continue;
			}

			rg_arena_reset(&arena);
			rg_mat_desc_default(surface->family, &md);
			md.seed = surface->seed;
			md.tile_metres = surface->tile_metres;
			/* A robot hull is painted once and kept: the family's default wear is
			 * a scrapyard, and at this plate size it reads as camouflage. */
			if (surface->family == RG_MAT_PAINTED_METAL) {
				md.wear = 0.30f;
			}
			md.tint = rg_v3(desc.albedo_tint.x, desc.albedo_tint.y, desc.albedo_tint.z);
			if (!rg_mat_generate(&md, tile, &maps, &arena)) {
				g_scene.materials[i] = rg_gfx_material_create(gfx, &desc);
				continue;
			}
			desc.albedo = robot_material_map(gfx, maps.albedo, maps.size, true, "robot albedo");
			desc.normal = robot_material_map(gfx, maps.normal, maps.size, false,
							 "robot normal");
			desc.orm = robot_material_map(gfx, maps.orm, maps.size, false, "robot orm");
			desc.roughness = 1.0f;
			desc.metallic = 1.0f;
			desc.normal_strength = 1.0f;
			desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
			desc.world_uv_scale = 1.0f / surface->tile_metres;
			desc.projection_sharpness = 8.0f;
			desc.slope_blend = 0.8f;
			g_scene.materials[i] = rg_gfx_material_create(gfx, &desc);
		}
		rg_arena_release(&arena);
		return;
	}

	for (i = 0; i < (uint32_t)RG_ROBOT_MAT_COUNT; ++i) {
		rg_material_desc desc =
			rg_robot_material_desc((rg_robot_material)i, rg_v3(1.0f, 0.42f, 0.12f));

		desc.albedo = RG_TEXTURE_NONE;
		desc.normal = RG_TEXTURE_NONE;
		desc.orm = RG_TEXTURE_NONE;
		desc.detail = RG_TEXTURE_NONE;
		g_scene.materials[i] = rg_gfx_material_create(gfx, &desc);
	}
}

static void build_body(rg_gfx *gfx)
{
	rg_arena arena;
	uint32_t i;

	if (g_scene.built) {
		return;
	}
	memset(&g_scene, 0, sizeof g_scene);
	g_scene.ground_y = rg_demo_terrain_height(0.0f, 0.0f);
	rg_robot_body_build(&g_scene.body);
	if (!rg_arena_create(&arena, 32u * 1024u * 1024u, "robot scene")) {
		return;
	}

	/* One mesh per distinct primitive: the armour plates are all one cube and the
	 * pistons all one cylinder, so a 117-part body is a handful of buffers. */
	for (i = 0; i < g_scene.body.count && i < RG_ROBOT_MAX_PARTS; ++i) {
		rg_primitive_desc desc;
		rg_mesh_data data;
		uint32_t match = g_scene.mesh_count;
		uint32_t d;

		if (!rg_robot_part_primitive(&g_scene.body.parts[i], RG_ROBOT_LOD_HIGH, &desc)) {
			continue;
		}
		for (d = 0; d < g_scene.mesh_count; ++d) {
			if (same_desc(&g_scene.descs[d], &desc)) {
				match = d;
				break;
			}
		}
		if (match == g_scene.mesh_count) {
			memset(&data, 0, sizeof data);
			if (!rg_mesh_generate_primitive(&desc, &data, &arena)) {
				continue;
			}
			rg_mesh_generate_tangents(&data);
			g_scene.meshes[g_scene.mesh_count] =
				rg_gfx_mesh_create(gfx, data.vertices, data.vertex_count, data.indices,
						   data.index_count, &data.bounds);
			if (g_scene.meshes[g_scene.mesh_count] == RG_MESH_NONE) {
				continue;
			}
			g_scene.descs[g_scene.mesh_count] = desc;
			g_scene.mesh_count++;
		}
		g_scene.part_mesh[i] = match < g_scene.mesh_count ? (uint16_t)match : (uint16_t)-1;
	}
	rg_arena_release(&arena);

	memset(&g_scene.layout, 0, sizeof g_scene.layout);
	g_scene.layout.count = g_scene.body.count;
	g_scene.layout.lod = RG_ROBOT_LOD_HIGH;
	for (i = 0; i < g_scene.body.count && i < RG_ROBOT_MAX_PARTS; ++i) {
		/* Only `parts[]` is meaningful here: the draw list carries it as a tag and
		   nothing indexes the asset registry with it. A part with no mesh gets tag
		   0 and is skipped in the draw. */
		g_scene.layout.parts[i] = g_scene.part_mesh[i] == (uint16_t)-1
						 ? 0u
						 : (rg_asset_id)g_scene.part_mesh[i] + 1u;
	}

	build_robot_materials(gfx);

	/* One pose for all three cameras: torso turned a little off the lens, left arm
	 * up so a hand weapon and its emitter read in silhouette. */
	{
		rg_rig rig;
		rg_pose pose;
		rg_transform world[RG_BONE_COUNT];

		rg_rig_init(&rig);
		rg_rig_pose_rest(&pose);
		pose.root_position.y = g_scene.ground_y;
		/* A ready stance facing the camera: the body turned a little off the lens,
		   both hands out in front of the chest so the weapons and the arms that hold
		   them are in the same frame. Forward is +Z here because that is the way the
		   pose is aimed. */
		float g = g_scene.ground_y;

		rg_rig_aim(&rig, &pose, rg_v3(0.34f, 0.02f, 1.0f));
		rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L,
				      RG_BONE_HAND_L, rg_v3(0.22f, g + 1.38f, 0.98f),
				      rg_v3(0.95f, g + 1.05f, -0.10f));
		rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_R, RG_BONE_FOREARM_R,
				      RG_BONE_HAND_R, rg_v3(-0.27f, g + 1.46f, 0.74f),
				      rg_v3(-0.95f, g + 1.05f, -0.05f));
		rg_rig_evaluate(&rig, &pose, world);
		/* The arc emitter's muzzle, kept so a close pass can be framed from the one
		   point the weapon actually fires from rather than from a typed-in guess. */
		g_scene.muzzle = rg_rig_socket(&rig, world, RG_SOCKET_MUZZLE_ARC_L);
		rg_robot_draw_list_build(&g_scene.body, &g_scene.layout, world, &g_scene.list);
	}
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

/* The demo's cascades cover 260 m, which is right for a landscape and wastes the
 * near cascade on a subject five metres away; a scene that studies one object
 * narrows them. */
static void tighten_for_close_up(rg_gfx_frame *frame)
{
	frame->params.shadow_distance = 26.0f;
	frame->params.shadow_normal_bias = 1.5f;
	frame->params.ssao_radius = 0.55f;
	frame->params.ssao_intensity = 1.25f;
	frame->params.bloom_threshold = 1.05f;
	frame->params.bloom_intensity = 0.25f;
}

static void robot_frame_three_quarter(rg_gfx_frame *frame)
{
	float ground = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &robot_sky_three_quarter);
	tighten_for_close_up(frame);
	if (frame->view_count == 0) {
		return;
	}
	/* Eye height, three metres off the left shoulder: the whole silhouette, the
	 * chest plate and the raised weapon in one look. */
	set_camera(&frame->views[0], rg_v3(2.30f, ground + 1.55f, 3.15f),
		   rg_v3(0.0f, ground + 1.08f, 0.0f), 36.0f);
}

/* A close pass on the head: the part every player looks at first, judged at the
 * distance a first-person camera actually sees it from. */
static void robot_frame_head(rg_gfx_frame *frame)
{
	float ground = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &robot_sky_three_quarter);
	tighten_for_close_up(frame);
	if (frame->view_count == 0) {
		return;
	}
	/* At the visor's own height and far enough back that the brow does not shade it:
	   from closer and above, the helmet's top panel fills the frame instead of its
	   face. */
	/* Above the lens line, looking slightly down into the recess: level with it, the
	   brow shades the lens and the frame shows a blank panel where the face should
	   be. */
	set_camera(&frame->views[0], rg_v3(0.26f, ground + 1.775f, 1.65f),
		   rg_v3(0.0f, ground + 1.665f, 0.0f), 30.0f);
}

/* The HUD draws through the renderer's own overlay primitives: a quad is a
 * rectangle and a label is text, which is what `rg_gfx_rect` and `rg_gfx_text`
 * take. A quad carrying an icon index draws as its rectangle; icons are a renderer
 * feature this scene does not need to prove. */
static void build_hud(rg_gfx *gfx)
{
	rg_hud_state state;

	memset(&state, 0, sizeof state);
	/* The HUD lays itself out in pixels of the target, and a zero size collapses
	 * every element into the top-left corner. */
	state.pixels = rg_v2((float)rg_gfx_width(gfx), (float)rg_gfx_height(gfx));
	state.weapon = 1;
	state.heat[0] = 0.34f;
	state.heat[1] = 0.66f;
	state.heat[2] = 0.08f;
	state.energy[0] = 1.0f;
	state.energy[1] = 0.82f;
	state.energy[2] = 0.55f;
	state.ready[0] = true;
	state.ready[1] = true;
	state.ready[2] = false;
	state.spread = 0.012f;
	state.fov_y = 1.20f;
	state.deploy = 1.0f;
	state.battery = 0.72f;
	state.speed = 3.4f;
	state.prompt = "M  squad map      LMB  fire      RMB  aim";
	state.subtitle = "MURDERBOT-1 / FIRST PERSON";
	state.markers_count = 3;
	state.markers[0].kind = RG_SQUAD_DRONE;
	state.markers[0].label = "D1";
	state.markers[0].battery = 0.9f;
	state.markers[0].pixels = rg_v2(1980.0f, 300.0f);
	state.markers[1].kind = RG_SQUAD_DRONE;
	state.markers[1].label = "D2";
	state.markers[1].battery = 0.4f;
	state.markers[1].flags = RG_SQUAD_FLAG_ALERT;
	state.markers[1].pixels = rg_v2(2110.0f, 470.0f);
	state.markers[2].kind = RG_SQUAD_ROVER;
	state.markers[2].label = "R1";
	state.markers[2].battery = 1.0f;
	state.markers[2].pixels = rg_v2(2240.0f, 620.0f);
	rg_hud_build(&g_hud, &state);
}

static void draw_hud(rg_gfx *gfx)
{
	uint32_t i;

	build_hud(gfx);
	for (i = 0; i < g_hud.quad_count; ++i) {
		const rg_hud_quad *quad = &g_hud.quads[i];

		rg_gfx_rect(gfx, quad->min.x, quad->min.y, quad->max.x - quad->min.x,
			    quad->max.y - quad->min.y, quad->color);
	}
	for (i = 0; i < g_hud.text_count; ++i) {
		const rg_hud_text *text = &g_hud.texts[i];
		/* The overlay's scale multiplies a 16 px glyph cell, so a HUD size in
		   pixels is size / 16. */
		float scale = text->size / 16.0f;

		if (scale < 0.5f) {
			scale = 0.5f;
		}
		float width = (float)strlen(text->text) * 16.0f * scale * 0.62f;
		float x = text->position.x;

		if (text->align == RG_HUD_ALIGN_CENTER) {
			x -= 0.5f * width;
		} else if (text->align == RG_HUD_ALIGN_RIGHT) {
			x -= width;
		}
		rg_gfx_text(gfx, x, text->position.y, scale, text->color, text->text);
	}
}

static void draw_body(rg_gfx *gfx)
{
	uint32_t i;

	build_body(gfx);
	if (!g_scene.built || g_scene.mesh_count == 0) {
		return;
	}
	for (i = 0; i < g_scene.list.count; ++i) {
		const rg_robot_draw_item *item = &g_scene.list.items[i];
		uint32_t mesh_index = (uint32_t)(item->mesh - 1u);

		if (item->material >= RG_ROBOT_MAT_COUNT || mesh_index >= g_scene.mesh_count) {
			continue;
		}
		if (g_scene.meshes[mesh_index] == RG_MESH_NONE ||
		    g_scene.materials[item->material] == RG_MATERIAL_NONE) {
			continue;
		}
		rg_gfx_draw(gfx, 0, g_scene.meshes[mesh_index], g_scene.materials[item->material],
			    rg_robot_draw_item_matrix(item));
	}
}

static void robot_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	(void)params;
	draw_body(gfx);
}

static void robot_hud_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	(void)params;
	draw_body(gfx);
	draw_hud(gfx);
}

/* The map: the robot as a drone sees it, with the squad map inset in the corner of
 * the same frame. One capture then proves two things at once — the robot standing
 * in the world it belongs to, and the multi-view path that draws a second camera
 * over the first.
 *
 * The inset is a real second view, not a picture of a map: `rg_demo_scene_add_map`
 * builds a camera 460 m above the first view and appends it, so whatever the scene
 * draws appears in both. The draw below therefore fills every view rather than only
 * the primary one, which is what makes the robot visible on the map as well as in
 * the frame. */
static bool g_map_inset;

static void robot_frame_map(rg_gfx_frame *frame)
{
	float ground = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &robot_sky_three_quarter);
	if (frame->view_count == 0) {
		return;
	}
	/* Drone height, looking down the line the unit would fly: high enough that the
	 * ground reads as terrain rather than as a stage. */
	set_camera(&frame->views[0], rg_v3(4.0f, ground + 3.4f, 6.4f),
		   rg_v3(0.0f, ground + 1.15f, 0.0f), 38.0f);
	g_map_inset = rg_demo_scene_add_map(frame);
}

static void robot_map_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	uint32_t view;
	uint32_t i;

	(void)params;
	build_body(gfx);
	if (!g_scene.built || g_scene.mesh_count == 0) {
		return;
	}
	for (view = 0; view < (g_map_inset ? 2u : 1u); ++view) {
		for (i = 0; i < g_scene.list.count; ++i) {
			const rg_robot_draw_item *item = &g_scene.list.items[i];
			uint32_t mesh_index = (uint32_t)(item->mesh - 1u);

			if (item->material >= RG_ROBOT_MAT_COUNT || mesh_index >= g_scene.mesh_count) {
				continue;
			}
			if (g_scene.meshes[mesh_index] == RG_MESH_NONE ||
			    g_scene.materials[item->material] == RG_MATERIAL_NONE) {
				continue;
			}
			rg_gfx_draw(gfx, view, g_scene.meshes[mesh_index],
				    g_scene.materials[item->material],
				    rg_robot_draw_item_matrix(item));
		}
	}
}

/* Down the barrel. The muzzle is the one surface a player looks into every time
 * they fire, and this is the frame that judges it: the camera sits in front of the
 * emitter's own socket, looking back along the bore, so the recess, the trim mouth
 * and the emitter ring are all visible at once. */
static void robot_frame_muzzle(rg_gfx_frame *frame)
{
	rg_vec3 axis;
	rg_vec3 eye;
	rg_vec3 look;

	rg_demo_scene_sky(frame, &robot_sky_three_quarter);
	build_body(rg_demo_gfx());
	if (!g_scene.built || frame->view_count == 0) {
		return;
	}
	axis = rg_quat_forward(g_scene.muzzle.rotation);
	look = g_scene.muzzle.position;
	eye = rg_v3_add(look, rg_v3_scale(axis, 0.42f));
	rg_diag_log("muzzle: at %f %f %f axis %f %f %f eye %f %f %f", (double)look.x,
		    (double)look.y, (double)look.z, (double)axis.x, (double)axis.y,
		    (double)axis.z, (double)eye.x, (double)eye.y, (double)eye.z);
	set_camera(&frame->views[0], eye, look, 42.0f);
}

RG_DEMO_SCENE(robot_muzzle) = {
	.name = "robot-muzzle",
	.frame = robot_frame_muzzle,
	.draw = robot_draw,
	.reset = NULL,
};

RG_DEMO_SCENE(robot_map) = {
	.name = "robot-map",
	.frame = robot_frame_map,
	.draw = robot_map_draw,
	.reset = rg_demo_spawn_drone,
};

RG_DEMO_SCENE(robot) = {
	.name = "robot",
	.frame = robot_frame_three_quarter,
	.draw = robot_draw,
	.reset = NULL,
};

/* The HUD is a screen-space layer, so the frame that proves it is the frame that
 * shows the machine it addresses. First-person arms need their own rig pass (the
 * body pose puts them behind the lens) and are not what this scene is for. */

/* First person. The arms come from `rg_rig_fp_pose`, which put the rig's root at the
 * eye and lays the hands out in camera space; the camera transform is applied to
 * those bones and only the parts the body table flags for first person are drawn.
 * A body pose would put the arms behind the lens, which is why this is not a
 * camera move on the three-quarter scene. */
static void robot_frame_first_person(rg_gfx_frame *frame)
{
	float ground = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &robot_sky_three_quarter);
	tighten_for_close_up(frame);
	if (frame->view_count == 0) {
		return;
	}
	/* Eye inside the head, looking slightly down the barrels at a player's field of
	 * view rather than a photographer's. */
	set_camera(&frame->views[0], rg_v3(0.0f, ground + 1.72f, 0.10f),
		   rg_v3(0.06f, ground + 1.34f, 3.20f), 75.0f);
}

static void robot_fp_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	rg_rig rig;
	rg_pose pose;
	rg_rig_fp_state fp;
	rg_rig_fp_input in;
	rg_transform world[RG_BONE_COUNT];
	rg_transform camera;
	rg_vec3 eye_offset;
	float kick_pitch = 0.0f;
	float kick_yaw = 0.0f;
	uint32_t i;

	(void)params;
	build_body(gfx);
	if (!g_scene.built || g_scene.mesh_count == 0) {
		return;
	}

	memset(&in, 0, sizeof in);
	in.speed = 0.0f;
	in.speed_ratio = 0.0f;
	in.grounded = true;
	in.weapon = 1;
	rg_rig_fp_reset(&fp);
	rg_rig_init(&rig);
	/* Settle the springs before the frame is taken, so the hands rest instead of
	 * still travelling from wherever they started. */
	for (i = 0; i < 90; ++i) {
		rg_rig_fp_update(&fp, &in, 1.0f / 60.0f);
	}
	/* The first-person pose writes only what it owns, so the rest of the rig has to
	 * start from a known pose rather than whatever the last frame left. */
	rg_rig_pose_rest(&pose);
	rg_rig_fp_pose(&rig, &fp, &in, &pose);
	rg_rig_fp_camera(&fp, &eye_offset, &kick_pitch, &kick_yaw);
	rg_rig_evaluate(&rig, &pose, world);

	/* The pose is in camera space, so the camera is the rig's parent. */
	memset(&camera, 0, sizeof camera);
	camera.position = rg_v3(0.0f, g_scene.ground_y + 1.72f, 0.10f);
	camera.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), 0.0f);
	camera.scale = rg_v3(1.0f, 1.0f, 1.0f);
	/* The presentation rig lays the hands out around the eye, so the arm set needs
	 * a presentation offset to become a first-person view at all. Measured, not
	 * guessed: at this offset the arm bones sit 0.5 to 1.2 m ahead of the lens and
	 * project to the lower third of a 75 degree frame, and the barrels point away
	 * from the eye. Moving the set 0.4 m further out leaves the arms floating in
	 * the middle of the frame with a hand's width of empty sky beneath them.
	 *
	 * The pitch is small on purpose: the pose already aims the hands, so any real
	 * pitch here tips the muzzles into the ground rather than lowering the arms. */
	{
		rg_transform presentation;

		memset(&presentation, 0, sizeof presentation);
		presentation.position = rg_v3(0.04f, -0.52f, 0.40f);
		/* The presentation rig is authored with the body's forward, -Z, so a
		 * camera that looks along +Z sees the inside of the arms without this
		 * half turn. */
		presentation.rotation = rg_quat_mul(
			rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), RG_PI),
			rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), -0.10f));
		presentation.scale = rg_v3(1.0f, 1.0f, 1.0f);
		for (i = 0; i < RG_BONE_COUNT; ++i) {
			world[i] = rg_transform_mul(rg_transform_mul(camera, presentation), world[i]);
		}
	}
	rg_robot_draw_list_build(&g_scene.body, &g_scene.layout, world, &g_scene.list);

	for (i = 0; i < g_scene.list.count; ++i) {
		const rg_robot_draw_item *item = &g_scene.list.items[i];
		uint32_t mesh_index = (uint32_t)(item->mesh - 1u);

		if ((item->flags & RG_PART_FLAG_FIRST_PERSON) == 0) {
			continue;
		}
		if (item->material >= RG_ROBOT_MAT_COUNT || mesh_index >= g_scene.mesh_count) {
			continue;
		}
		if (g_scene.meshes[mesh_index] == RG_MESH_NONE ||
		    g_scene.materials[item->material] == RG_MATERIAL_NONE) {
			continue;
		}
		rg_gfx_draw(gfx, 0, g_scene.meshes[mesh_index], g_scene.materials[item->material],
			    rg_robot_draw_item_matrix(item));
	}
}

RG_DEMO_SCENE(robot_fp) = {
	.name = "robot-fp",
	.frame = robot_frame_first_person,
	.draw = robot_fp_draw,
	.reset = NULL,
};

RG_DEMO_SCENE(robot_head) = {
	.name = "robot-head",
	.frame = robot_frame_head,
	.draw = robot_draw,
	.reset = NULL,
};

RG_DEMO_SCENE(robot_hud) = {
	.name = "robot-hud",
	.frame = robot_frame_three_quarter,
	.draw = robot_hud_draw,
	.reset = NULL,
};
