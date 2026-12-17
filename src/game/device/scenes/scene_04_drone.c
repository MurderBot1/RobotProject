#include "game.h"

#include "diag.h"
#include "rg_drone.h"
#include "rg_drone_mesh.h"

/* The drone module's airframe, drawn by the real renderer. Its geometry is body
   space and rebuilt from state, so the showcase is one entity per material slot
   sharing one transform. Static buffers: the mesh is a few tens of thousands of
   vertices and this runs once, when the scene is first selected.
 *
 * This file is the drones thread's to own; it lives here rather than in the demo
 * because that is what the scene registry is for. */

#define DRONE_HEIGHT 3.0f

typedef struct {
	bool ready;
	rg_drone drone;
	rg_mesh meshes[RG_DRONE_MATERIAL_COUNT];
	rg_material materials[RG_DRONE_MATERIAL_COUNT];
} drone_showcase;

static drone_showcase g_drone;
static rg_vertex g_drone_vertices[RG_DRONE_MESH_MAX_VERTICES];
static uint32_t g_drone_indices[RG_DRONE_MESH_MAX_INDICES];
static rg_drone_mesh g_drone_mesh;

static void drone_material(uint32_t slot, rg_vec4 tint, float roughness, float metallic,
			   float emissive)
{
	rg_material_desc desc;

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = RG_TEXTURE_NONE;
	desc.normal = RG_TEXTURE_NONE;
	desc.orm = RG_TEXTURE_NONE;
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
	g_drone.materials[slot] = rg_gfx_material_create(rg_demo_gfx(), &desc);
}

static void drone_reset(void)
{
	rg_drone_config config = rg_drone_config_default();
	rg_scene *world;
	rg_vec3 origin;
	uint32_t slot;

	if (g_drone.ready || !rg_demo_gfx() || !rg_demo_world()) {
		return;
	}
	world = rg_demo_world();

	origin = rg_v3(0.0f, rg_demo_terrain_height(0.0f, 0.0f) + DRONE_HEIGHT, 0.0f);
	rg_drone_init(&g_drone.drone, &config, origin, 0.55f);
	rg_drone_set_modules(&g_drone.drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	for (slot = 0; slot < RG_DRONE_ROTOR_COUNT; ++slot) {
		g_drone.drone.state.rotor[slot] = 0.55f;
		g_drone.drone.state.rotor_angle[slot] = 0.4f * (float)slot + 0.7f;
	}

	if (!rg_drone_mesh_build(&g_drone.drone, &g_drone_mesh, g_drone_vertices,
				 RG_DRONE_MESH_MAX_VERTICES, g_drone_indices,
				 RG_DRONE_MESH_MAX_INDICES)) {
		rg_diag_log("scene: drone mesh did not fit its buffers");
		return;
	}

	/* Materials, judged in the real renderer: a warm gunmetal shell so the blue sky
	   does not turn the airframe pale blue, one saturated accent that is paint
	   rather than plastic, bare alloy for the machined parts and near-black for the
	   weapon. */
	drone_material(RG_DRONE_MATERIAL_HULL, rg_v4(0.235f, 0.225f, 0.205f, 1.0f), 0.58f, 0.0f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_PAINT, rg_v4(0.50f, 0.175f, 0.02f, 1.0f), 0.50f, 0.0f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_ARM, rg_v4(0.115f, 0.115f, 0.11f, 1.0f), 0.46f, 0.25f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_ALLOY, rg_v4(0.58f, 0.59f, 0.60f, 1.0f), 0.26f, 1.0f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_ROTOR, rg_v4(0.045f, 0.045f, 0.05f, 1.0f), 0.50f, 0.15f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_LENS, rg_v4(0.012f, 0.03f, 0.05f, 1.0f), 0.04f, 0.75f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_TURRET, rg_v4(0.075f, 0.075f, 0.075f, 1.0f), 0.44f, 0.30f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_RUBBER, rg_v4(0.03f, 0.03f, 0.032f, 1.0f), 0.90f, 0.0f,
		       0.0f);
	drone_material(RG_DRONE_MATERIAL_GLOW, rg_v4(1.0f, 0.30f, 0.04f, 1.0f), 0.35f, 0.0f, 8.0f);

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
			rg_demo_gfx(), &g_drone_vertices[part->first_vertex], part->vertex_count,
			&g_drone_indices[part->first_index], part->index_count,
			&g_drone_mesh.bounds);

		entity = rg_scene_spawn(world);
		transform = rg_scene_add(world, entity, rg_demo_transform_type());
		renderable = rg_scene_add(world, entity, rg_demo_renderable_type());
		if (!transform || !renderable) {
			rg_scene_destroy_deferred(world, entity);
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

	/* The demo composes world transforms at the end of its own scenery build; the
	   airframe arrives after that, so it composes its own. */
	rg_scene_flush_destroys(world);
	rg_scene_update_hierarchy(world);

	g_drone.ready = true;
}

/* Three framings of the same airframe: a hero three-quarter with both modules
   fitted, an underside that shows the turret, and a close pass on the module
   decks. Anchors are heights above the terrain at that point. */

static const rg_demo_sky drone_sky_three_quarter = {
	.elevation_deg = 42.0f,
	.azimuth_deg = 205.0f,
	.sun_color = { 1.0f, 0.95f, 0.88f },
	.sun_intensity = 2.4f,
	.zenith = { 0.16f, 0.32f, 0.62f },
	.horizon = { 0.74f, 0.82f, 0.92f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.15f,
	.fog_density = 0.0f,
};

static const rg_demo_sky drone_sky_underside = {
	.elevation_deg = 34.0f,
	.azimuth_deg = 150.0f,
	.sun_color = { 1.0f, 0.93f, 0.86f },
	.sun_intensity = 2.1f,
	.zenith = { 0.15f, 0.30f, 0.60f },
	.horizon = { 0.72f, 0.80f, 0.90f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.10f,
	.fog_density = 0.0f,
};

static const rg_demo_sky drone_sky_modules = {
	.elevation_deg = 48.0f,
	.azimuth_deg = 230.0f,
	.sun_color = { 1.0f, 0.96f, 0.90f },
	.sun_intensity = 2.6f,
	.zenith = { 0.16f, 0.32f, 0.62f },
	.horizon = { 0.74f, 0.82f, 0.92f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.20f,
	.fog_density = 0.0f,
};

static void drone_frame_three_quarter(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_three_quarter);
	rg_demo_scene_aim(frame, rg_v3(1.35f, 6.15f, 2.05f), rg_v3(0.0f, 3.0f, 0.0f), 50.0f);
}

static void drone_frame_underside(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_underside);
	rg_demo_scene_aim(frame, rg_v3(1.05f, 4.85f, 1.55f), rg_v3(0.0f, 3.15f, 0.0f), 50.0f);
}

static void drone_frame_modules(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_modules);
	rg_demo_scene_aim(frame, rg_v3(0.62f, 4.30f, 0.80f), rg_v3(0.0f, 3.05f, 0.0f), 45.0f);
}

RG_DEMO_SCENE(drone_three_quarter) = {
	.name = "drone-three-quarter",
	.frame = drone_frame_three_quarter,
	.draw = NULL,
	.reset = drone_reset,
};

RG_DEMO_SCENE(drone_underside) = {
	.name = "drone-underside",
	.frame = drone_frame_underside,
	.draw = NULL,
	.reset = drone_reset,
};

RG_DEMO_SCENE(drone_modules) = {
	.name = "drone-modules",
	.frame = drone_frame_modules,
	.draw = NULL,
	.reset = drone_reset,
};
