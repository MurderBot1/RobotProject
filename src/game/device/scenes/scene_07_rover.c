#include "game.h"

#include <math.h>
#include <string.h>

#include "rg_view.h"
#include "rg_mat.h"
#include "rg_planet.h"
#include "rg_planet_material.h"
#include "rg_rover_body.h"

/* The rover, standing on the planet's own surface.
 *
 * The ground is the planet module's — its chunks, its material, its sky — so the rover
 * is standing on the ground the game will actually be driven on rather than on the
 * demo's stand-in terrain. The rover's own content is the rover thread's part table,
 * composed into five meshes; the camera is placed from the height field itself, so the
 * shot follows the ground instead of a height typed into this file.
 *
 * Two framings: a hero three-quarter that shows the silhouette, and a wheel-level pass
 * that shows the suspension, the tyres and the lamps close up. */

#define ROVER_SEED 20261217u
#define ROVER_ARCHETYPE RG_PLANET_ARCH_ROCKY

/* The model's rest ride height: the body origin sits this far above the ground. */
#define ROVER_RIDE_HEIGHT 0.75f
#define ROVER_YAW_RAD (0.55f * 3.14159265f)

typedef struct {
	bool ready;
	/* Ground. */
	rg_planet_def def;
	rg_planet_mesh_buffers buffers;
	rg_mesh ground_mesh;
	rg_texture ground_albedo;
	rg_texture ground_normal;
	rg_texture ground_orm;
	rg_material ground;
	/* Rover. */
	rg_texture hull_albedo;
	rg_texture hull_normal;
	rg_texture hull_orm;
	rg_texture tyre_albedo;
	rg_texture tyre_normal;
	rg_texture tyre_orm;
	rg_mesh chassis;
	rg_mesh chassis_metal;
	rg_mesh chassis_lamp;
	rg_mesh chassis_trim;
	rg_mesh wheel_paint;
	rg_mesh wheel_tyre;
	rg_mesh wheel_metal;
	rg_material hull;
	rg_material metal;
	rg_material lamp;
	rg_material trim;
	rg_material rim;
	float tyre_tile;
	rg_material tyre;
	rg_vec3 position;
	rg_quat rotation;
	rg_mat4 chassis_xform;
	rg_mat4 wheel_xform[6];
} rover_scene_state;

static rover_scene_state g_rover;

static const rg_demo_sky rover_sky_hero = {
	.elevation_deg = 27.0f,
	.azimuth_deg = 196.0f,
	.sun_color = { 1.0f, 0.90f, 0.78f },
	.sun_intensity = 2.30f,
	.zenith = { 0.11f, 0.26f, 0.58f },
	.horizon = { 0.70f, 0.76f, 0.86f },
	.ground = { 0.30f, 0.26f, 0.22f },
	.rayleigh = 1.15f,
	.turbidity = 2.2f,
	.cloud_coverage = 0.18f,
	.exposure = 1.15f,
	.fog_density = 0.0f,
};

static const rg_demo_sky rover_sky_low = {
	.elevation_deg = 16.0f,
	.azimuth_deg = 168.0f,
	.sun_color = { 1.0f, 0.82f, 0.62f },
	.sun_intensity = 2.00f,
	.zenith = { 0.10f, 0.22f, 0.50f },
	.horizon = { 0.80f, 0.70f, 0.62f },
	.ground = { 0.28f, 0.24f, 0.20f },
	.rayleigh = 1.45f,
	.turbidity = 2.8f,
	.cloud_coverage = 0.12f,
	.exposure = 1.25f,
	.fog_density = 0.0f,
};

static rg_texture generate_texture(rg_gfx *gfx, rg_texgen_kind kind, uint32_t seed, float scale,
				   rg_vec3 color_a, rg_vec3 color_b, float roughness, float metallic,
				   rg_texture_format format)
{
	static unsigned char texture_memory[16u * 1024u * 1024u];
	rg_arena arena;
	rg_texture_gen_desc desc;
	rg_texture_data data;
	rg_texture_desc texture;
	rg_texture out;

	rg_arena_init(&arena, texture_memory, sizeof(texture_memory), "rover-textures");
	memset(&desc, 0, sizeof desc);
	desc.kind = kind;
	desc.width = 512;
	desc.height = 512;
	desc.seed = seed;
	desc.scale = scale;
	desc.octaves = 5;
	desc.color_a = color_a;
	desc.color_b = color_b;
	desc.roughness_base = roughness;
	desc.metallic_base = metallic;
	desc.detail_strength = 0.8f;
	if (!rg_texture_generate(&desc, &data, &arena)) {
		rg_arena_reset(&arena);
		return RG_TEXTURE_NONE;
	}
	rg_texture_build_mips(&data, &arena);
	memset(&texture, 0, sizeof texture);
	texture.width = data.width;
	texture.height = data.height;
	texture.format = format;
	texture.generate_mips = true;
	texture.repeat = true;
	texture.debug_name = "rover-texture";
	out = rg_gfx_texture_create(gfx, &texture, data.pixels, data.mip_count);
	rg_arena_reset(&arena);
	return out;
}

static rg_texture upload_mat_map(rg_gfx *gfx, const unsigned char *pixels, uint32_t size, bool srgb,
				 const char *name)
{
	rg_texture_desc desc;

	if (!pixels || size == 0u) {
		return RG_TEXTURE_NONE;
	}
	memset(&desc, 0, sizeof desc);
	desc.width = size;
	desc.height = size;
	desc.format = srgb ? RG_TEXTURE_RGBA8_SRGB : RG_TEXTURE_RGBA8;
	desc.generate_mips = true;
	desc.repeat = true;
	desc.debug_name = name;
	return rg_gfx_texture_create(gfx, &desc, pixels, 1u);
}

static rg_texture upload_texture(rg_gfx *gfx, const rg_texture_gen_desc *desc, rg_arena *arena,
				 bool srgb)
{
	rg_texture_data data;
	rg_texture_desc texture_desc;

	memset(&data, 0, sizeof data);
	if (!rg_texture_generate(desc, &data, arena)) {
		return RG_TEXTURE_NONE;
	}
	memset(&texture_desc, 0, sizeof texture_desc);
	texture_desc.width = data.width;
	texture_desc.height = data.height;
	texture_desc.format = srgb ? RG_TEXTURE_RGBA8_SRGB : data.format;
	texture_desc.generate_mips = false;
	texture_desc.repeat = true;
	texture_desc.debug_name = "rover-ground";
	return rg_gfx_texture_create(gfx, &texture_desc, data.pixels, data.mip_count);
}

static rg_mesh compose_node(rg_gfx *gfx, const rg_rover_body *body, rg_rover_node node,
			    uint32_t materials)
{
	static unsigned char arena_memory[12u * 1024u * 1024u];
	static unsigned char scratch_memory[1024u * 1024u];
	rg_arena arena;
	rg_arena scratch;
	rg_mesh_data data;
	rg_mesh mesh;

	rg_arena_init(&arena, arena_memory, sizeof(arena_memory), "rover-scene");
	rg_arena_init(&scratch, scratch_memory, sizeof(scratch_memory), "rover-scene-scratch");
	if (!rg_rover_body_node_mesh_material(body, node, materials, &data, &arena, &scratch)) {
		return RG_MESH_NONE;
	}
	mesh = rg_gfx_mesh_create(gfx, data.vertices, data.vertex_count, data.indices,
				  data.index_count, &data.bounds);
	rg_arena_reset(&scratch);
	rg_arena_reset(&arena);
	return mesh;
}

/* Somewhere near the landing where the rover can stand: dry, and flat enough that its
   six hubs all reach the ground. Scanned rather than typed, so a change to the planet
   moves the rover with it. */
static bool find_standing_ground(const rg_planet_def *def, rg_vec3 landing, rg_vec3 *out)
{
	float best = 1.0e9f;
	rg_vec3 found = landing;
	bool any = false;
	int32_t gx;
	int32_t gz;

	for (gz = -10; gz <= 10; gz++) {
		for (gx = -10; gx <= 10; gx++) {
			const float px = landing.x + (float)gx * 12.0f;
			const float pz = landing.z + (float)gz * 12.0f;
			rg_planet_sample centre;
			float worst = 0.0f;

			rg_planet_sample_at(def, px, pz, &centre);
			if (centre.water_depth > 0.0f || centre.normal.y < 0.94f) {
				continue;
			}
			for (int k = 0; k < 8; ++k) {
				const float ox = (k & 1 ? 6.5f : -6.5f);
				const float oz = (k & 2 ? 6.5f : -6.5f);
				const float delta =
					fabsf(rg_planet_height(def, px + ox, pz + oz) - centre.height);

				if (delta > worst) {
					worst = delta;
				}
			}
			if (worst < best) {
				best = worst;
				found = rg_v3(px, centre.height, pz);
				any = true;
			}
		}
	}
	if (!any) {
		return false;
	}
	*out = found;
	return true;
}

/* The ground: a grid sampled from the planet's own height function, so the rover
 * stands on the same surface the rest of the game uses. It is one mesh rather than
 * the chunk pool because this scene only ever needs the few hundred metres around
 * the rover, and one draw is enough for that. */
static bool build_ground(rg_gfx *gfx, const rg_vec3 standing)
{
	const int32_t cells = 128;
	const float cell = 1.5f;
	const int32_t side = cells + 1;
	const uint32_t vertex_count = (uint32_t)(side * side);
	const uint32_t index_count = (uint32_t)(cells * cells * 6);
	rg_planet_material_desc material;
	rg_texture_gen_desc normal_desc;
	rg_arena arena;
	rg_material_desc desc;
	rg_mesh_bounds bounds;
	rg_vertex *verts;
	uint32_t *indices;
	int32_t iz;
	int32_t ix;

	verts = (rg_vertex *)rg_malloc(sizeof(rg_vertex) * vertex_count);
	indices = (uint32_t *)rg_malloc(sizeof(uint32_t) * index_count);
	if (!verts || !indices) {
		rg_free(verts);
		rg_free(indices);
		return false;
	}

	bounds.min = rg_v3(1.0e9f, 1.0e9f, 1.0e9f);
	bounds.max = rg_v3(-1.0e9f, -1.0e9f, -1.0e9f);

	for (iz = 0; iz < side; ++iz) {
		for (ix = 0; ix < side; ++ix) {
			rg_vertex *v = &verts[(uint32_t)iz * (uint32_t)side + (uint32_t)ix];
			const float x = standing.x + ((float)ix - (float)cells * 0.5f) * cell;
			const float z = standing.z + ((float)iz - (float)cells * 0.5f) * cell;
			const float h = rg_planet_height(&g_rover.def, x, z);
			const float hx = rg_planet_height(&g_rover.def, x + 0.5f, z) -
					 rg_planet_height(&g_rover.def, x - 0.5f, z);
			const float hz = rg_planet_height(&g_rover.def, x, z + 0.5f) -
					 rg_planet_height(&g_rover.def, x, z - 0.5f);

			memset(v, 0, sizeof(*v));
			v->position = rg_v3(x, h, z);
			v->normal = rg_v3_normalize(rg_v3(-hx, 1.0f, -hz));
			v->uv = rg_v2(x, z);
			v->tangent = rg_v4(1.0f, 0.0f, 0.0f, 1.0f);

			bounds.min = rg_v3(fminf(bounds.min.x, x), fminf(bounds.min.y, h),
					   fminf(bounds.min.z, z));
			bounds.max = rg_v3(fmaxf(bounds.max.x, x), fmaxf(bounds.max.y, h),
					   fmaxf(bounds.max.z, z));
		}
	}

	for (iz = 0; iz < cells; ++iz) {
		for (ix = 0; ix < cells; ++ix) {
			const uint32_t base = (uint32_t)iz * (uint32_t)side + (uint32_t)ix;
			uint32_t *dst = &indices[((uint32_t)iz * (uint32_t)cells + (uint32_t)ix) * 6u];

			dst[0] = base;
			dst[1] = base + (uint32_t)side;
			dst[2] = base + 1u;
			dst[3] = base + 1u;
			dst[4] = base + (uint32_t)side;
			dst[5] = base + (uint32_t)side + 1u;
		}
	}

	bounds.center = rg_v3_scale(rg_v3_add(bounds.min, bounds.max), 0.5f);
	bounds.radius = 0.5f * rg_v3_length(rg_v3_sub(bounds.max, bounds.min));
	g_rover.ground_mesh = rg_gfx_mesh_create(gfx, verts, vertex_count, indices, index_count, &bounds);
	rg_free(verts);
	rg_free(indices);
	if (g_rover.ground_mesh == RG_MESH_NONE) {
		return false;
	}

	if (!rg_arena_create(&arena, RG_MIB * 128u, "rover_ground_textures")) {
		return false;
	}
	rg_planet_material_desc_for(&g_rover.def, RG_BIOME_REGOLITH, &material);
	g_rover.ground_albedo = upload_texture(gfx, &material.desc, &arena, true);
	normal_desc = material.desc;
	normal_desc.kind = RG_TEXGEN_NORMAL;
	g_rover.ground_normal = upload_texture(gfx, &normal_desc, &arena, false);
	normal_desc.kind = RG_TEXGEN_ORM;
	g_rover.ground_orm = upload_texture(gfx, &normal_desc, &arena, false);
	rg_arena_release(&arena);
	if (g_rover.ground_albedo == RG_TEXTURE_NONE) {
		return false;
	}

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = g_rover.ground_albedo;
	desc.normal = g_rover.ground_normal;
	desc.orm = g_rover.ground_orm;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f / 6.0f, 1.0f / 6.0f);
	/* The regolith descriptor carries a metalness that turns a flat surface into a
	   sky mirror at grazing angles, which reads as a blown-out white floor. */
	desc.roughness = 0.92f;
	desc.metallic = 0.0f;
	desc.normal_strength = 1.0f;
	desc.casts_shadow = 1u;
	desc.receives_shadow = 1u;
	desc.debug_name = "rover ground";
	g_rover.ground = rg_gfx_material_create(gfx, &desc);

	return g_rover.ground != RG_MATERIAL_NONE;
}

static void build_rover_assets(rg_gfx *gfx)
{
	const uint32_t painted = RG_ROVER_MAT_BIT(RG_ROVER_MAT_HULL) | RG_ROVER_MAT_BIT(RG_ROVER_MAT_PANEL);
	const uint32_t trim = RG_ROVER_MAT_BIT(RG_ROVER_MAT_TRIM);
	const uint32_t lit = RG_ROVER_MAT_BIT(RG_ROVER_MAT_EMISSIVE) | RG_ROVER_MAT_BIT(RG_ROVER_MAT_GLASS);
	const uint32_t metal = RG_ROVER_MAT_BIT(RG_ROVER_MAT_ACTUATOR);
	const uint32_t rubber = RG_ROVER_MAT_BIT(RG_ROVER_MAT_TYRE);
	rg_rover_body body;
	rg_material_desc desc;

	rg_rover_body_build(&body);
	g_rover.chassis = compose_node(gfx, &body, RG_ROVER_NODE_CHASSIS, painted);
	g_rover.chassis_metal = compose_node(gfx, &body, RG_ROVER_NODE_CHASSIS, metal);
	g_rover.chassis_lamp = compose_node(gfx, &body, RG_ROVER_NODE_CHASSIS, lit);
	g_rover.chassis_trim = compose_node(gfx, &body, RG_ROVER_NODE_CHASSIS, trim);
	g_rover.wheel_tyre = compose_node(gfx, &body, RG_ROVER_NODE_WHEEL_FRONT_LEFT, rubber);
	g_rover.wheel_metal = compose_node(gfx, &body, RG_ROVER_NODE_WHEEL_FRONT_LEFT, metal);
	g_rover.wheel_paint = compose_node(gfx, &body, RG_ROVER_NODE_WHEEL_FRONT_LEFT, painted);

	g_rover.hull_albedo = generate_texture(
		gfx, RG_TEXGEN_RUST, 4711u, 5.0f, rg_v3(0.44f, 0.36f, 0.22f), rg_v3(0.62f, 0.52f, 0.34f),
		0.60f, 0.15f, RG_TEXTURE_RGBA8_SRGB);
	g_rover.hull_normal = generate_texture(
		gfx, RG_TEXGEN_NORMAL, 4711u, 5.0f, rg_v3(0.44f, 0.36f, 0.22f), rg_v3(0.62f, 0.52f, 0.34f),
		0.60f, 0.15f, RG_TEXTURE_RGBA8);
	g_rover.hull_orm = generate_texture(
		gfx, RG_TEXGEN_ORM, 4711u, 5.0f, rg_v3(0.44f, 0.36f, 0.22f), rg_v3(0.62f, 0.52f, 0.34f),
		0.60f, 0.15f, RG_TEXTURE_RGBA8);
	{
		/* Rubber is a family in the material library, not a texture of this scene's
		   own: the tyre is the surface RG_MAT_RUBBER was written for. */
		static unsigned char rubber_memory[64u * 1024u * 1024u];
		rg_mat_desc rubber_desc;
		rg_mat_maps maps;
		rg_arena arena;

		rg_arena_init(&arena, rubber_memory, sizeof(rubber_memory), "rover-rubber");
		rg_mat_desc_default(RG_MAT_RUBBER, &rubber_desc);
		rubber_desc.seed = 991u;
		rubber_desc.tint = rg_v3(0.055f, 0.055f, 0.058f);
		rubber_desc.tile_metres = 0.55f;
		if (rg_mat_generate(&rubber_desc, 1024u, &maps, &arena)) {
			g_rover.tyre_albedo = upload_mat_map(gfx, maps.albedo, maps.size, true, "tyre albedo");
			g_rover.tyre_normal = upload_mat_map(gfx, maps.normal, maps.size, false, "tyre normal");
			g_rover.tyre_orm = upload_mat_map(gfx, maps.orm, maps.size, false, "tyre orm");
			g_rover.tyre_tile = rubber_desc.tile_metres;
		}
		rg_arena_reset(&arena);
	}

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = g_rover.hull_albedo;
	desc.normal = g_rover.hull_normal;
	desc.orm = g_rover.hull_orm;
	desc.albedo_tint = rg_v4(0.84f, 0.80f, 0.70f, 1.0f);
	desc.uv_scale = rg_v2(2.5f, 2.5f);
	desc.roughness = 0.55f;
	desc.metallic = 0.15f;
	desc.normal_strength = 1.0f;
	desc.opacity = 1.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "rover-hull";
	g_rover.hull = rg_gfx_material_create(gfx, &desc);

	desc.albedo = rg_gfx_texture_white(gfx);
	desc.normal = rg_gfx_texture_flat_normal(gfx);
	desc.orm = rg_gfx_texture_white(gfx);
	desc.albedo_tint = rg_v4(0.09f, 0.09f, 0.095f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	desc.roughness = 0.62f;
	desc.metallic = 0.22f;
	desc.normal_strength = 0.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "rover-metal";
	g_rover.metal = rg_gfx_material_create(gfx, &desc);

	/* Trim, hubs and rims: dark anodised metal, so they read as detail against the
	   painted hull instead of matching it. */
	desc.albedo = rg_gfx_texture_white(gfx);
	desc.normal = rg_gfx_texture_flat_normal(gfx);
	desc.orm = rg_gfx_texture_white(gfx);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo_tint = rg_v4(0.075f, 0.075f, 0.082f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	desc.roughness = 0.60f;
	desc.metallic = 0.08f;
	desc.normal_strength = 0.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "rover-trim";
	g_rover.trim = rg_gfx_material_create(gfx, &desc);

	desc.albedo_tint = rg_v4(0.17f, 0.17f, 0.18f, 1.0f);
	desc.roughness = 0.58f;
	desc.metallic = 0.15f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "rover-rim";
	g_rover.rim = rg_gfx_material_create(gfx, &desc);

	desc.shader = RG_SHADER_UNLIT;
	desc.albedo_tint = rg_v4(1.0f, 0.93f, 0.74f, 1.0f);
	desc.emissive = 3.0f;
	desc.metallic = 0.0f;
	desc.roughness = 0.3f;
	desc.debug_name = "rover-lamp";
	g_rover.lamp = rg_gfx_material_create(gfx, &desc);

	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = g_rover.tyre_albedo;
	desc.normal = g_rover.tyre_normal;
	desc.orm = g_rover.tyre_orm;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f / 0.55f, 1.0f / 0.55f);
	/* The ORM pack already carries the family's roughness and metalness. */
	desc.roughness = 1.0f;
	desc.metallic = 1.0f;
	desc.normal_strength = 1.0f;
	desc.emissive = 0.0f;
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.debug_name = "rover-tyre";
	g_rover.tyre = rg_gfx_material_create(gfx, &desc);
}

static bool rover_build(void)
{
	rg_gfx *gfx = rg_demo_gfx();
	rg_vec3 landing;
	rg_vec3 standing;

	if (!gfx) {
		return false;
	}
	if (g_rover.ready) {
		return true;
	}

	rg_planet_def_from_seed(&g_rover.def, ROVER_SEED, ROVER_ARCHETYPE);
	if (!rg_planet_find_landing(&g_rover.def, 5u, &landing)) {
		return false;
	}
	if (!find_standing_ground(&g_rover.def, landing, &standing)) {
		return false;
	}
	if (!build_ground(gfx, standing)) {
		return false;
	}
	build_rover_assets(gfx);

	/* Standing on the planet's surface function, which is the surface the chunks were
	   built from: no fudge factor between the two. */
	g_rover.position = rg_v3(standing.x, rg_planet_height(&g_rover.def, standing.x, standing.z) + ROVER_RIDE_HEIGHT,
				 standing.z);
	g_rover.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), ROVER_YAW_RAD);
	g_rover.chassis_xform = rg_mat4_mul(rg_mat4_translate(g_rover.position),
					    rg_quat_to_mat4(g_rover.rotation));

	for (rg_rover_node node = RG_ROVER_NODE_WHEEL_FRONT_LEFT; node < RG_ROVER_NODE_COUNT; ++node) {
		const int slot = (int)node - (int)RG_ROVER_NODE_WHEEL_FRONT_LEFT;
		const rg_vec3 hub = rg_v3_add(
			g_rover.position,
			rg_quat_rotate_vec3(g_rover.rotation, rg_rover_body_node_offset(node)));

		g_rover.wheel_xform[slot] = rg_mat4_mul(rg_mat4_translate(hub),
						       rg_quat_to_mat4(g_rover.rotation));
	}

	g_rover.ready = true;
	return true;
}

static void rover_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	(void)params;

	if (!rover_build()) {
		return;
	}
	rg_gfx_draw(gfx, 0u, g_rover.ground_mesh, g_rover.ground, rg_mat4_identity());
	rg_gfx_draw(gfx, 0, g_rover.chassis, g_rover.hull, g_rover.chassis_xform);
	rg_gfx_draw(gfx, 0, g_rover.chassis_metal, g_rover.metal, g_rover.chassis_xform);
	rg_gfx_draw(gfx, 0, g_rover.chassis_lamp, g_rover.lamp, g_rover.chassis_xform);
	rg_gfx_draw(gfx, 0, g_rover.chassis_trim, g_rover.trim, g_rover.chassis_xform);
	for (int i = 0; i < 6; ++i) {
		rg_gfx_draw(gfx, 0, g_rover.wheel_tyre, g_rover.tyre, g_rover.wheel_xform[i]);
		rg_gfx_draw(gfx, 0, g_rover.wheel_metal, g_rover.metal, g_rover.wheel_xform[i]);
		rg_gfx_draw(gfx, 0, g_rover.wheel_paint, g_rover.rim, g_rover.wheel_xform[i]);
	}
}

/* Aims the frame's first view at the rover from `distance` metres out and `height`
   above its own ground, so the framing follows the planet instead of this file. */
static void rover_aim(rg_gfx_frame *frame, float side, float distance, float height, float look_up,
		      float fov_deg)
{
	rg_vec3 eye;
	rg_vec3 look;

	if (!rover_build()) {
		return;
	}

	eye = rg_v3(g_rover.position.x + side, 0.0f, g_rover.position.z - distance);
	eye.y = rg_planet_height(&g_rover.def, eye.x, eye.z) + height;
	look = rg_v3(g_rover.position.x, g_rover.position.y + look_up, g_rover.position.z);
	{
		rg_gfx_view *view = &frame->views[0];
		rg_vec3 direction = rg_v3_sub(look, eye);
		float horizontal = sqrtf(direction.x * direction.x + direction.z * direction.z);
		float fov_y = fov_deg * RG_DEG_TO_RAD;
		float aspect = view->height > 0.0f ? view->width / view->height : 16.0f / 9.0f;
		rg_camera camera;


		memset(&camera, 0, sizeof(camera));
		camera.position = eye;
		camera.rotation = rg_quat_yaw_pitch_roll(
			atan2f(-direction.x, -direction.z),
			atan2f(direction.y, horizontal > 1.0e-5f ? horizontal : 1.0e-5f), 0.0f);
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

static void rover_frame_hero(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &rover_sky_hero);
	rover_aim(frame, 4.4f, 9.2f, 2.5f, 0.85f, 38.0f);
}

static void rover_frame_low(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &rover_sky_low);
	rover_aim(frame, 3.0f, 7.6f, 1.15f, 0.55f, 44.0f);
}

/* A wheel close-up, for judging the tyre against the hub rather than guessing at
   it in a wide shot. */
static void rover_frame_tyre(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &rover_sky_low);
	rover_aim(frame, 1.9f, 3.3f, 0.80f, 0.42f, 42.0f);
}

RG_DEMO_SCENE(rover_hero) = {
	.name = "rover",
	.frame = rover_frame_hero,
	.draw = rover_draw,
	.reset = NULL,
	.owns_ground = true,
};

RG_DEMO_SCENE(rover_tyre) = {
	.name = "rover-tyre",
	.frame = rover_frame_tyre,
	.draw = rover_draw,
	.reset = NULL,
	.owns_ground = true,
};

RG_DEMO_SCENE(rover_low) = {
	.name = "rover-low",
	.frame = rover_frame_low,
	.draw = rover_draw,
	.reset = NULL,
	.owns_ground = true,
};
