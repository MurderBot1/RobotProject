/* The material library, judged on surfaces that already exist in the game: the
 * robot's chest and helmet, and a rover's wheel hub.
 *
 * Both are the shipped geometry -- `rg_robot_body_build` with the rig pose the
 * robot thread authored, and `rg_rover_body_node_mesh` for a wheel node -- drawn
 * by the shipped renderer. What differs between `materials` and `materials-flat`
 * is only the material: one samples generated albedo/normal/ORM maps through the
 * triplanar path, the other is the flat colour those surfaces had before. Two
 * scenes rather than one, because a before-and-after that cannot be framed
 * identically cannot be compared.
 *
 * The robot material is painted metal with its wear raised: the same family as a
 * hull plate, worn enough that the coat breaks through to metal on the edges, which
 * is what a machine that lives on a planet actually looks like. The rover hub is
 * the same family with the wear turned up and a steel tint, because a hub is metal
 * with paint left only in the places nothing touches.
 */

#include <math.h>
#include <string.h>

#include "game.h"
#include "rg_alien.h"
#include "rg_asset.h"
#include "rg_gfx.h"
#include "rg_mat.h"
#include "rg_math.h"
#include "rg_rig.h"
#include "rg_robot_body.h"
#include "rg_robot_mesh.h"
#include "rg_rover_body.h"

#define MAT_TEX_SIZE 1024u

typedef struct {
	bool built;
	float ground_y;
	rg_primitive_desc descs[RG_ROBOT_MAX_PARTS];
	rg_mesh meshes[RG_ROBOT_MAX_PARTS];
	uint32_t mesh_count;
	uint16_t part_mesh[RG_ROBOT_MAX_PARTS];
	rg_material materials[RG_ROBOT_MAT_COUNT];
	rg_robot_body body;
	rg_robot_mesh layout;
	rg_robot_draw_list list;
	rg_mesh hub_mesh;
	rg_material hub_material;
	rg_texture albedo;
	rg_texture normal;
	rg_texture orm;
	rg_texture hide_albedo;
	rg_texture hide_normal;
	rg_texture hide_orm;
	rg_material hide_material;
	rg_mesh alien_mesh;
	rg_mesh_bounds alien_bounds;
	rg_mat_maps maps;
	rg_mat_maps hide_maps;
	rg_mat_desc mat_desc;
	rg_mat_desc hide_desc;
} materials_scene_state;

static materials_scene_state g_scene;

static const rg_demo_sky materials_sky = {
	.elevation_deg = 38.0f,
	.azimuth_deg = 26.0f,
	.sun_color = { 1.0f, 0.94f, 0.86f },
	.sun_intensity = 2.8f,
	.zenith = { 0.15f, 0.28f, 0.56f },
	.horizon = { 0.68f, 0.76f, 0.86f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.24f,
	.exposure = 1.12f,
	/* Just enough air to separate a plate from the ground behind it. */
	.fog_density = 0.0012f,
};

static bool same_desc(const rg_primitive_desc *a, const rg_primitive_desc *b)
{
	return a->kind == b->kind && a->segments == b->segments && a->rings == b->rings &&
	       a->radius == b->radius && a->height == b->height;
}

static rg_texture upload_map(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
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

/* Generates the maps once and builds the two materials that use them. */
static void build_materials(rg_gfx *gfx)
{
	rg_arena arena;
	rg_material_desc desc;

	if (g_scene.albedo != RG_TEXTURE_NONE) {
		return;
	}
	if (!rg_arena_create(&arena, 96u * 1024u * 1024u, "materials scene")) {
		return;
	}
	/* A hull plate a metre across, worn where hands and ground have been. */
	rg_mat_desc_default(RG_MAT_PAINTED_METAL, &g_scene.mat_desc);
	g_scene.mat_desc.seed = 0x5eedu;
	g_scene.mat_desc.tint = rg_v3(0.34f, 0.38f, 0.31f);
	/* The wheel is the darker mix: paint left only in the hollows, metal showing on
	   every edge it has been dragged over. */
	g_scene.mat_desc.accent = rg_v3(0.34f, 0.35f, 0.36f);
	g_scene.mat_desc.tile_metres = 1.10f;
	g_scene.mat_desc.wear = 0.55f;
	if (!rg_mat_generate(&g_scene.mat_desc, MAT_TEX_SIZE, &g_scene.maps, &arena)) {
		rg_arena_release(&arena);
		return;
	}
	g_scene.albedo = upload_map(gfx, g_scene.maps.albedo, g_scene.maps.size, true, "mat albedo");
	g_scene.normal = upload_map(gfx, g_scene.maps.normal, g_scene.maps.size, false, "mat normal");
	g_scene.orm = upload_map(gfx, g_scene.maps.orm, g_scene.maps.size, false, "mat orm");
	/* The creature's own hide, at its own scale: a hand-sized repeat rather than a
	   panel-sized one, which is what makes the scales read at a metre. */
	rg_mat_desc_default(RG_MAT_HIDE, &g_scene.hide_desc);
	g_scene.hide_desc.seed = 0xa11e4u;
	g_scene.hide_desc.tint = rg_v3(0.26f, 0.23f, 0.19f);
	g_scene.hide_desc.accent = rg_v3(0.42f, 0.20f, 0.16f);
	g_scene.hide_desc.tile_metres = 0.85f;
	if (rg_mat_generate(&g_scene.hide_desc, MAT_TEX_SIZE, &g_scene.hide_maps, &arena)) {
		g_scene.hide_albedo = upload_map(gfx, g_scene.hide_maps.albedo,
						 g_scene.hide_maps.size, true, "hide albedo");
		g_scene.hide_normal = upload_map(gfx, g_scene.hide_maps.normal,
						 g_scene.hide_maps.size, false, "hide normal");
		g_scene.hide_orm = upload_map(gfx, g_scene.hide_maps.orm,
					      g_scene.hide_maps.size, false, "hide orm");
	}
	rg_arena_release(&arena);

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = g_scene.albedo;
	desc.normal = g_scene.normal;
	desc.orm = g_scene.orm;
	/* The wheel shares the hull's maps, so its steel mix comes from the tint: the
	   same worn coat, darker and cooler, which is what a hub dragged over rock looks
	   like next to a hull plate. */
	desc.albedo_tint = rg_v4(0.52f, 0.54f, 0.57f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	/* The ORM pack already carries the family's roughness and metalness, so the
	   material multiplies them by one. */
	desc.roughness = 1.0f;
	desc.metallic = 1.0f;
	desc.normal_strength = 1.0f;
	desc.emissive = 0.0f;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1u;
	desc.receives_shadow = 1u;
	desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
	desc.world_uv_scale = 1.0f / (g_scene.mat_desc.tile_metres > 0.0f
					      ? g_scene.mat_desc.tile_metres
					      : 1.0f);
	desc.projection_sharpness = 8.0f;
	desc.slope_blend = 0.8f;
	desc.debug_name = "painted metal hull";
	g_scene.hub_material = rg_gfx_material_create(gfx, &desc);

	if (g_scene.hide_albedo != RG_TEXTURE_NONE) {
		desc.albedo = g_scene.hide_albedo;
		desc.normal = g_scene.hide_normal;
		desc.orm = g_scene.hide_orm;
		desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
		desc.world_uv_scale = 1.0f / 0.85f;
		desc.debug_name = "alien hide";
		g_scene.hide_material = rg_gfx_material_create(gfx, &desc);
	}
}

static void build_body(rg_gfx *gfx)
{
	rg_arena arena;
	uint32_t i;
	rg_arena scratch;
	rg_mesh_data hub;

	if (g_scene.built) {
		return;
	}
	memset(&g_scene, 0, sizeof g_scene);
	g_scene.ground_y = rg_demo_terrain_height(0.0f, 0.0f);
	rg_robot_body_build(&g_scene.body);
	if (!rg_arena_create(&arena, 48u * 1024u * 1024u, "materials meshes")) {
		return;
	}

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
			g_scene.meshes[g_scene.mesh_count] = rg_gfx_mesh_create(
				gfx, data.vertices, data.vertex_count, data.indices,
				data.index_count, &data.bounds);
			if (g_scene.meshes[g_scene.mesh_count] == RG_MESH_NONE) {
				continue;
			}
			g_scene.descs[g_scene.mesh_count] = desc;
			g_scene.mesh_count++;
		}
		g_scene.part_mesh[i] =
			match < g_scene.mesh_count ? (uint16_t)match : (uint16_t)-1;
	}

	memset(&g_scene.layout, 0, sizeof g_scene.layout);
	g_scene.layout.count = g_scene.body.count;
	g_scene.layout.lod = RG_ROBOT_LOD_HIGH;
	for (i = 0; i < g_scene.body.count && i < RG_ROBOT_MAX_PARTS; ++i) {
		g_scene.layout.parts[i] = g_scene.part_mesh[i] == (uint16_t)-1
						 ? 0u
						 : (rg_asset_id)g_scene.part_mesh[i] + 1u;
	}

	build_materials(gfx);
	for (i = 0; i < (uint32_t)RG_ROBOT_MAT_COUNT; ++i) {
		rg_material_desc desc =
			rg_robot_material_desc((rg_robot_material)i, rg_v3(1.0f, 0.42f, 0.12f));
		/* The hull, trim and weapons are the surfaces this scene is about: they take
		   the generated maps. Emitters and glass keep their authored materials, which
		   are unlit and transparent respectively and would not survive a PBR map. */
		if ((rg_robot_material)i == RG_ROBOT_MAT_HULL ||
		    (rg_robot_material)i == RG_ROBOT_MAT_TRIM ||
		    (rg_robot_material)i == RG_ROBOT_MAT_ACTUATOR) {
			if (g_scene.hub_material != RG_MATERIAL_NONE) {
				desc.albedo = g_scene.albedo;
				desc.normal = g_scene.normal;
				desc.orm = g_scene.orm;
				desc.roughness = 1.0f;
				desc.metallic = 1.0f;
				desc.normal_strength = 1.0f;
				desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
				desc.world_uv_scale = 1.0f / 1.10f;
				desc.projection_sharpness = 8.0f;
				desc.slope_blend = 0.8f;
			}
		} else {
			desc.albedo = RG_TEXTURE_NONE;
			desc.normal = RG_TEXTURE_NONE;
			desc.orm = RG_TEXTURE_NONE;
			desc.detail = RG_TEXTURE_NONE;
		}
		g_scene.materials[i] = rg_gfx_material_create(gfx, &desc);
	}

	/* One wheel hub, in its own frame: the part the rover thread said comes out
	 * near-white, and the smallest object that shows whether a material survives
	 * being seen from half a metre. */
	if (rg_arena_create(&scratch, 4u * 1024u * 1024u, "materials hub")) {
		rg_rover_body rover;

		rg_rover_body_build(&rover);
		memset(&hub, 0, sizeof hub);
		if (rg_rover_body_node_mesh(&rover, RG_ROVER_NODE_WHEEL_FRONT_LEFT, &hub, &arena,
					    &scratch)) {
			rg_mesh_generate_tangents(&hub);
			g_scene.hub_mesh = rg_gfx_mesh_create(gfx, hub.vertices, hub.vertex_count,
							      hub.indices, hub.index_count,
							      &hub.bounds);
		}
		rg_arena_release(&scratch);
	}
	rg_arena_release(&arena);

	/* One creature, in growth order, so the hide is judged on the shape it will
	   actually be seen on rather than on a sphere. */
	{
		rg_arena alien_arena;
		rg_alien_genome genome;
		rg_alien_mesh mesh;

		if (rg_arena_create(&alien_arena, 24u * 1024u * 1024u, "materials alien")) {
			rg_alien_genome_make(1u, 20261217u, &genome);
			memset(&mesh, 0, sizeof mesh);
			if (rg_alien_mesh_build(&alien_arena, &genome, 0u, &mesh)) {
				rg_mesh_bounds bounds;

				memset(&bounds, 0, sizeof bounds);
				bounds.min = mesh.bounds_min;
				bounds.max = mesh.bounds_max;
				bounds.center = rg_v3_scale(rg_v3_add(mesh.bounds_min, mesh.bounds_max),
							    0.5f);
				bounds.radius = rg_v3_length(rg_v3_sub(mesh.bounds_max,
								       mesh.bounds_min)) *
						0.5f;
				/* rg_alien_vertex is the renderer's vertex without the skin
				   arrays, so the buffer uploads as-is. */
				g_scene.alien_mesh = rg_gfx_mesh_create(
					gfx, (const rg_vertex *)mesh.vertices, mesh.vertex_count,
					mesh.indices, mesh.index_count, &bounds);
				g_scene.alien_bounds = bounds;
			}
			rg_arena_release(&alien_arena);
		}
	}

	{
		rg_rig rig;
		rg_pose pose;
		rg_transform world[RG_BONE_COUNT];
		float g = g_scene.ground_y;

		rg_rig_init(&rig);
		rg_rig_pose_rest(&pose);
		pose.root_position.y = g;
		rg_rig_aim(&rig, &pose, rg_v3(0.34f, 0.02f, 1.0f));
		rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_L, RG_BONE_FOREARM_L,
				      RG_BONE_HAND_L, rg_v3(0.22f, g + 1.38f, 0.98f),
				      rg_v3(0.95f, g + 1.05f, -0.10f));
		rg_rig_solve_two_bone(&rig, &pose, RG_BONE_UPPERARM_R, RG_BONE_FOREARM_R,
				      RG_BONE_HAND_R, rg_v3(-0.27f, g + 1.46f, 0.74f),
				      rg_v3(-0.95f, g + 1.05f, -0.05f));
		rg_rig_evaluate(&rig, &pose, world);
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

static void tighten(rg_gfx_frame *frame)
{
	frame->params.shadow_distance = 14.0f;
	frame->params.shadow_normal_bias = 1.2f;
	frame->params.ssao_radius = 0.35f;
	frame->params.ssao_intensity = 1.4f;
	frame->params.bloom_threshold = 1.05f;
	frame->params.bloom_intensity = 0.2f;
}

/* Chest and helmet at 0.9 m: the closest a player's own body is ever seen. */
static void materials_frame_chest(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &materials_sky);
	tighten(frame);
	if (frame->view_count == 0) {
		return;
	}
	set_camera(&frame->views[0], rg_v3(1.02f, g + 1.66f, 1.62f),
		   rg_v3(0.02f, g + 1.44f, 0.0f), 42.0f);
}

/* The hub, framed so the wheel's rim, its bolts and the tyre's edge are all in
 * shot at once. */
static void materials_frame_hub(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &materials_sky);
	tighten(frame);
	if (frame->view_count == 0) {
		return;
	}
	set_camera(&frame->views[0], rg_v3(1.75f, g + 0.92f, 1.42f),
		   rg_v3(1.05f, g + 0.30f, 0.0f), 32.0f);
}

/* The creature at 1:1: half a metre from its back, which is the distance the hide
 * has to hold up at. */
static void materials_frame_hide(rg_gfx_frame *frame)
{
	float g = rg_demo_terrain_height(0.0f, 0.0f);

	rg_demo_scene_sky(frame, &materials_sky);
	tighten(frame);
	if (frame->view_count == 0) {
		return;
	}
	/* The creature stands two and a half metres off the robot, so the frame holds
	   the hide and the robot's shoulder as a scale reference rather than the robot's
	   own chest. */
	set_camera(&frame->views[0], rg_v3(-1.25f, g + 1.05f, -1.20f),
		   rg_v3(0.0f, g + 0.72f, -2.55f), 38.0f);
}

static void draw_scene(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	(void)params;
	uint32_t i;
	rg_mat4 hub_transform;

	build_body(gfx);
	if (!g_scene.built) {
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

	if (g_scene.alien_mesh != RG_MESH_NONE && g_scene.hide_material != RG_MATERIAL_NONE) {
		rg_gfx_draw(gfx, 0, g_scene.alien_mesh,
			    g_scene.hide_material,
			    rg_mat4_translate(rg_v3(0.0f, g_scene.ground_y, -2.55f)));
	}

	if (g_scene.hub_mesh != RG_MESH_NONE && g_scene.hub_material != RG_MATERIAL_NONE) {
		/* Placed where the stand-in ground is, at the height a hub sits above it,
		   so the frame has a ground contact to read the metal against. */
		hub_transform = rg_mat4_translate(
			rg_v3(1.05f, g_scene.ground_y + 0.28f, 0.0f));
		rg_gfx_draw(gfx, 0, g_scene.hub_mesh, g_scene.hub_material, hub_transform);
	}
}

/* The before: identical geometry and camera, flat materials with no maps, which is
 * what every one of these surfaces draws as today. */
static void draw_flat(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	(void)params;
	uint32_t i;
	rg_material flat[RG_ROBOT_MAT_COUNT];
	rg_mat4 hub_transform;

	build_body(gfx);
	if (!g_scene.built) {
		return;
	}
	for (i = 0; i < (uint32_t)RG_ROBOT_MAT_COUNT; ++i) {
		rg_material_desc desc =
			rg_robot_material_desc((rg_robot_material)i, rg_v3(1.0f, 0.42f, 0.12f));

		desc.albedo = RG_TEXTURE_NONE;
		desc.normal = RG_TEXTURE_NONE;
		desc.orm = RG_TEXTURE_NONE;
		desc.detail = RG_TEXTURE_NONE;
		flat[i] = rg_gfx_material_create(gfx, &desc);
	}
	for (i = 0; i < g_scene.list.count; ++i) {
		const rg_robot_draw_item *item = &g_scene.list.items[i];
		uint32_t mesh_index = (uint32_t)(item->mesh - 1u);

		if (item->material >= RG_ROBOT_MAT_COUNT || mesh_index >= g_scene.mesh_count) {
			continue;
		}
		if (g_scene.meshes[mesh_index] == RG_MESH_NONE ||
		    flat[item->material] == RG_MATERIAL_NONE) {
			continue;
		}
		rg_gfx_draw(gfx, 0, g_scene.meshes[mesh_index], flat[item->material],
			    rg_robot_draw_item_matrix(item));
	}
	if (g_scene.hub_mesh != RG_MESH_NONE) {
		rg_material_desc desc = rg_robot_material_desc(RG_ROBOT_MAT_ACTUATOR,
							      rg_v3(1.0f, 0.42f, 0.12f));
		rg_material plain;

		desc.albedo = RG_TEXTURE_NONE;
		desc.normal = RG_TEXTURE_NONE;
		desc.orm = RG_TEXTURE_NONE;
		desc.detail = RG_TEXTURE_NONE;
		plain = rg_gfx_material_create(gfx, &desc);
		hub_transform = rg_mat4_translate(
			rg_v3(1.05f, g_scene.ground_y + 0.28f, 0.0f));
		rg_gfx_draw(gfx, 0, g_scene.hub_mesh, plain, hub_transform);
	}
}

RG_DEMO_SCENE(materials) = {
	.name = "materials",
	.frame = materials_frame_chest,
	.draw = draw_scene,
	.reset = NULL,
	.owns_ground = false,
};

RG_DEMO_SCENE(materials_flat) = {
	.name = "materials-flat",
	.frame = materials_frame_chest,
	.draw = draw_flat,
	.reset = NULL,
	.owns_ground = false,
};

RG_DEMO_SCENE(materials_hide) = {
	.name = "materials-hide",
	.frame = materials_frame_hide,
	.draw = draw_scene,
	.reset = NULL,
	.owns_ground = false,
};

RG_DEMO_SCENE(materials_hub) = {
	.name = "materials-hub",
	.frame = materials_frame_hub,
	.draw = draw_scene,
	.reset = NULL,
	.owns_ground = false,
};
