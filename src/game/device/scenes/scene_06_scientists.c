#include "game.h"

#include <math.h>
#include <string.h>

#include "diag.h"

#include "rg_mem.h"
#include "rg_mat.h"
#include "rg_sci_anim.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_skeleton.h"
#include "rg_skin.h"

/* Eight generated scientists on the ground, lit and framed by the real renderer.
 *
 * The crew system owns the people: identity, genome, geometry, animation. This file
 * owns the framing and the draw path, which is the same one every character scene
 * needs - a dynamic mesh per material slot, CPU skinning into it each frame, and one
 * rg_gfx_draw per part. The people are generated once at reset and never reallocated;
 * only the deformed vertex buffer is rewritten per frame.
 *
 * One framing: a lineup that has to show eight different people rather than one
 * person repeated. A second scene in this file does not honour its frame hook - the
 * capture comes back on the demo's default vista - so the close-up is a crop of this
 * frame until that is fixed in the demo's scene path. */

#define SCI_SCENE_PEOPLE 8
#define SCI_SCENE_ARENA_BYTES (48u * RG_MIB)
#define SCI_SCENE_SPACING_M 1.02f
/* The camera sits on +Z and the humanoids face -Z at yaw 0, which is towards it. */
#define SCI_SCENE_FACE_CAMERA RG_PI

typedef struct {
	bool generated;
	bool uploaded;
	bool logged;
	rg_arena arena;
	uint32_t seed;
	rg_sci_humanoid people[SCI_SCENE_PEOPLE];
	rg_sci_anim_state anim[SCI_SCENE_PEOPLE];
	rg_sci_anim_input input[SCI_SCENE_PEOPLE];
	rg_vec3 home[SCI_SCENE_PEOPLE];
	float yaw[SCI_SCENE_PEOPLE];
	rg_vertex *deformed[SCI_SCENE_PEOPLE];
	size_t deformed_bytes[SCI_SCENE_PEOPLE];
	rg_mesh mesh[SCI_SCENE_PEOPLE][RG_SCI_MAX_PARTS];
	rg_material material[SCI_SCENE_PEOPLE][RG_SCI_MAT_COUNT];
	uint32_t mesh_count[SCI_SCENE_PEOPLE];
	float last_time;
} sci_scene;

static sci_scene g_scene;

static const rg_demo_sky sci_sky_lineup = {
	.elevation_deg = 38.0f,
	.azimuth_deg = 26.0f,
	.sun_color = { 1.0f, 0.94f, 0.86f },
	.sun_intensity = 3.4f,
	.zenith = { 0.17f, 0.33f, 0.60f },
	.horizon = { 0.80f, 0.83f, 0.87f },
	.ground = { 0.34f, 0.30f, 0.25f },
	.rayleigh = 1.2f,
	.turbidity = 2.1f,
	.cloud_coverage = 0.22f,
	.exposure = 1.20f,
	.fog_density = 0.006f,
};

/* One person's home on the ground, straight from the genome order so the same
 * mission seed always puts the same people in the same places. */
static void place_people(void)
{
	float const centre = (float)(SCI_SCENE_PEOPLE - 1) * 0.5f;
	uint32_t i;

	for (i = 0; i < SCI_SCENE_PEOPLE; i++) {
		float x = ((float)i - centre) * SCI_SCENE_SPACING_M;
		/* A little depth stagger and a few degrees of turn, so the row is a group
		   rather than a decal. Both come from the slot, not from time. */
		float z = ((float)((i * 7u) % 5u) - 2.0f) * 0.22f;

		/* A level row: everyone on the height under the middle of the line, so the
		   group is not scattered up and down a slope the eye reads as people
		   floating at different heights. */
		g_scene.home[i] = rg_v3(x, rg_demo_terrain_height(0.0f, 0.0f), z);
		g_scene.yaw[i] = SCI_SCENE_FACE_CAMERA + ((float)((i * 5u) % 7u) - 3.0f) * 0.05f;
	}
}

static void generate_people(void)
{
	uint32_t i;
	uint32_t j;

	if (g_scene.generated) {
		return;
	}
	memset(&g_scene.people, 0, sizeof g_scene.people);
	memset(&g_scene.anim, 0, sizeof g_scene.anim);
	g_scene.deformed[0] = NULL;
	if (!rg_arena_create(&g_scene.arena, SCI_SCENE_ARENA_BYTES, "sci-showcase")) {
		rg_diag_log("scientists: arena did not come up");
		return;
	}
	for (i = 0; i < SCI_SCENE_PEOPLE; i++) {
		rg_sci_genome genome;
		size_t bytes = 0;

		rg_sci_genome_derive(&genome, g_scene.seed, i);
		if (!rg_sci_humanoid_generate(&g_scene.people[i], &genome, &g_scene.arena)) {
			rg_diag_log("scientists: person %u did not generate", i);
			return;
		}
		rg_sci_anim_reset(&g_scene.anim[i], &genome);
		/* A person turns towards a new facing at a walking turn rate, so a scene that
		   starts them in the other direction spends its first second spinning. They
		   have been facing this way all their lives: set it, do not walk there. */
		g_scene.anim[i].yaw = g_scene.yaw[i];
		memset(&g_scene.input[i], 0, sizeof g_scene.input[i]);
		g_scene.input[i].position = g_scene.home[i];
		g_scene.input[i].yaw = g_scene.yaw[i];
		g_scene.input[i].grounded = true;
		g_scene.input[i].wanted = RG_SCI_ANIM_IDLE;

		for (j = 0; j < g_scene.people[i].part_count; j++) {
			bytes += (size_t)g_scene.people[i].parts[j].vertex_count * sizeof(rg_vertex);
		}
		g_scene.deformed_bytes[i] = bytes;
		g_scene.deformed[i] = (rg_vertex *)rg_malloc(bytes);
		if (!g_scene.deformed[i]) {
			rg_diag_log("scientists: no deformed buffer for person %u", i);
			return;
		}
	}
	place_people();
	{
		uint32_t k;
		for (k = 0; k < SCI_SCENE_PEOPLE; k++) {
			rg_diag_log("scientists: person %u home %.3f %.3f %.3f yaw %.3f", k,
				    (double)g_scene.home[k].x, (double)g_scene.home[k].y,
				    (double)g_scene.home[k].z, (double)g_scene.yaw[k]);
		}
	}
	g_scene.generated = true;
	rg_diag_log("scientists: %u people, %u parts each, %.1f MiB arena",
		    SCI_SCENE_PEOPLE, g_scene.people[0].part_count,
		    (double)SCI_SCENE_ARENA_BYTES / (1024.0 * 1024.0));
}

/* --- the shared material library, on the people -------------------------------
 *
 * Skin and cloth come from `rg_mat`, not from the suit texture set: the library is
 * where surface response is written, and a person is the object the player stands
 * closest to. The geometry is the scientists thread's and is untouched here; this
 * only changes which material a slot is handed.
 *
 * Per-person variation is real but bounded: four skin surfaces at 512 with their own
 * seeds and tints, two cloth surfaces, chosen by the person's index. Nine people are
 * then not nine copies of one face and not nine texture sets either -- the budgets
 * are what a character scene can actually afford, and the genome's own tint still
 * varies the colour on top.
 */

#define SCI_LIB_SKIN_VARIANTS 4u
#define SCI_LIB_CLOTH_VARIANTS 2u
#define SCI_LIB_MAP_SIZE 512u

typedef struct {
	rg_material skin[SCI_LIB_SKIN_VARIANTS];
	rg_material cloth[SCI_LIB_CLOTH_VARIANTS];
	bool built;
} sci_library;

static sci_library g_library;

static rg_texture sci_upload_map(rg_gfx *gfx, const uint8_t *pixels, uint32_t size, bool srgb,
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

static rg_material sci_library_material(rg_gfx *gfx, rg_arena *arena, rg_mat_family family,
					uint32_t seed, rg_vec3 tint, rg_vec3 accent,
					float tile_metres, const char *name)
{
	rg_mat_desc mat;
	rg_mat_maps maps;
	rg_material_desc desc;
	rg_texture albedo;
	rg_texture normal;
	rg_texture orm;
	rg_material material;

	rg_mat_desc_default(family, &mat);
	mat.seed = seed;
	mat.tint = tint;
	mat.accent = accent;
	mat.tile_metres = tile_metres;
	if (!rg_mat_generate(&mat, SCI_LIB_MAP_SIZE, &maps, arena)) {
		return RG_MATERIAL_NONE;
	}
	albedo = sci_upload_map(gfx, maps.albedo, maps.size, true, name);
	normal = sci_upload_map(gfx, maps.normal, maps.size, false, name);
	orm = sci_upload_map(gfx, maps.orm, maps.size, false, name);

	memset(&desc, 0, sizeof desc);
	desc.shader = RG_SHADER_STANDARD;
	desc.albedo = albedo;
	desc.normal = normal;
	desc.orm = orm;
	desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	/* The ORM pack carries the family's roughness and metalness already. */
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
	material = rg_gfx_material_create(gfx, &desc);
	return material;
}

static void build_library_materials(rg_gfx *gfx)
{
	/* Nine skins are four surfaces: a face is 15 cm across, so a repeat that size
	   puts pores at the right scale, and four seeds is enough that no two people in
	   a lineup of eight read as the same surface. */
	static const rg_vec3 tints[SCI_LIB_SKIN_VARIANTS] = {
		{ 0.72f, 0.56f, 0.46f }, { 0.52f, 0.38f, 0.30f },
		{ 0.66f, 0.47f, 0.36f }, { 0.40f, 0.29f, 0.23f },
	};
	rg_arena arena;
	uint32_t i;

	if (g_library.built) {
		return;
	}
	if (!rg_arena_create(&arena, 24u * 1024u * 1024u, "sci materials")) {
		return;
	}
	for (i = 0; i < SCI_LIB_SKIN_VARIANTS; i++) {
		g_library.skin[i] = sci_library_material(gfx, &arena, RG_MAT_SKIN,
							 0x5100u + i * 977u, tints[i],
							 rg_v3(0.44f, 0.24f, 0.20f), 0.15f,
							 "scientist skin");
	}
	for (i = 0; i < SCI_LIB_CLOTH_VARIANTS; i++) {
		g_library.cloth[i] = sci_library_material(gfx, &arena, RG_MAT_CLOTH,
							 0x7c00u + i * 613u,
							 rg_v3(0.30f, 0.33f, 0.30f),
							 rg_v3(0.20f, 0.21f, 0.19f), 0.22f,
							 "scientist cloth");
	}
	rg_arena_release(&arena);
	g_library.built = true;
}

/* Uploads geometry and materials once the device is up. Every part gets its own
 * dynamic mesh because it has its own material slot; nothing is re-created after
 * this, only overwritten. */
static void upload_people(rg_gfx *gfx)
{
	uint32_t i;
	uint32_t j;

	build_library_materials(gfx);
	for (i = 0; i < SCI_SCENE_PEOPLE; i++) {
		const rg_sci_humanoid *person = &g_scene.people[i];
		uint32_t kind;

		for (kind = 0; kind < RG_SCI_MAT_COUNT; kind++) {
			rg_material_desc desc;
			rg_vec4 tint = rg_sci_humanoid_tint(person, (rg_sci_material_kind)kind);
			float roughness = 0.6f;
			float metallic = 0.0f;

			rg_sci_humanoid_material(person, (rg_sci_material_kind)kind, &roughness,
						 &metallic);
			memset(&desc, 0, sizeof desc);
			desc.shader = RG_SHADER_STANDARD;
			desc.albedo = RG_TEXTURE_NONE;
			desc.normal = RG_TEXTURE_NONE;
			desc.albedo_tint = tint;
			desc.uv_scale = rg_v2(1.0f, 1.0f);
			desc.roughness = roughness;
			desc.metallic = metallic;
			desc.normal_strength = 1.0f;
			desc.emissive = 0.0f;
			desc.opacity = 1.0f;
			desc.casts_shadow = 1;
			desc.receives_shadow = 1;
			desc.debug_name = "scientist";
			g_scene.material[i][kind] = rg_gfx_material_create(gfx, &desc);
			/* Skin and cloth are the two slots the shared library owns; the tint the
			   genome asked for still multiplies on top, so the library supplies the
			   response and the genome supplies the person. */
			if ((rg_sci_material_kind)kind == RG_SCI_MAT_SKIN &&
			    g_library.skin[i % SCI_LIB_SKIN_VARIANTS] != RG_MATERIAL_NONE) {
				g_scene.material[i][kind] =
					g_library.skin[i % SCI_LIB_SKIN_VARIANTS];
			} else if (((rg_sci_material_kind)kind == RG_SCI_MAT_CLOTH ||
				    (rg_sci_material_kind)kind == RG_SCI_MAT_SUIT) &&
				   g_library.cloth[i % SCI_LIB_CLOTH_VARIANTS] != RG_MATERIAL_NONE) {
				g_scene.material[i][kind] =
					g_library.cloth[i % SCI_LIB_CLOTH_VARIANTS];
			}
		}

		g_scene.mesh_count[i] = 0;
		for (j = 0; j < person->part_count && j < RG_SCI_MAX_PARTS; j++) {
			const rg_skin_mesh *part = &person->parts[j];

			g_scene.mesh[i][j] = rg_gfx_mesh_create_dynamic(gfx, part->vertex_count,
								       part->index_count);
			g_scene.mesh_count[i] = j + 1;
		}
	}
	g_scene.uploaded = true;
}

/* Poses one person, skins every part into their buffer and rewrites the meshes.
 * Skinning is CPU-side on purpose: it is the same code the tests exercise headless,
 * so what the capture shows is what the suite verified. */
static void draw_person(rg_gfx *gfx, const rg_gfx_frame_params *params, uint32_t index,
			float dt)
{
	rg_sci_humanoid *person = &g_scene.people[index];
	rg_sci_anim_state *state = &g_scene.anim[index];
	rg_sci_anim_input *in = &g_scene.input[index];
	rg_pose pose;
	rg_transform world[RG_SKELETON_MAX_BONES];
	rg_mat4 skin[RG_SKELETON_MAX_BONES];
	rg_mat4 model;
	rg_vertex *cursor = g_scene.deformed[index];
	uint32_t j;

	in->position = rg_v3(0.0f, 0.0f, 0.0f);
	in->yaw = g_scene.yaw[index];
	/* Each person breathes on their own clock rather than the scene's. */
	rg_sci_anim_update(state, in, dt);
	rg_sci_anim_pose(&person->skeleton, &person->look, state, in, NULL, &pose);
	rg_skeleton_evaluate(&person->skeleton, &pose, world);
	rg_skeleton_skinning_matrices(&person->skeleton, world, person->inverse_bind, skin);

	/* Skinning lands the body in world X and Z with its feet on y = 0, so the draw
	   lifts it onto the ground it stands on and nothing else: passing the whole home
	   position here would translate X and Z twice, and the pose's own height field
	   would put the feet underground. */
	{
		rg_transform lift;

		lift.position = g_scene.home[index];
		lift.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), g_scene.yaw[index]);
		lift.scale = rg_v3(1.0f, 1.0f, 1.0f);
		model = rg_mat4_from_transform(lift);
	}

	for (j = 0; j < person->part_count && j < g_scene.mesh_count[index]; j++) {
		const rg_skin_mesh *part = &person->parts[j];
		rg_material material;

		rg_skin_deform(part, skin, cursor);
		if (!rg_gfx_mesh_update(gfx, g_scene.mesh[index][j], cursor, part->vertex_count,
					part->indices, part->index_count)) {
			rg_diag_log("scientists: mesh update failed for person %u part %u", index, j);
		}
		material = g_scene.material[index][part->material < RG_SCI_MAT_COUNT ? part->material
										      : 0u];
		rg_gfx_draw(gfx, 0, g_scene.mesh[index][j], material, model);
		cursor += part->vertex_count;
	}
	if (index == 0 && !g_scene.logged) {
		rg_mesh_bounds bounds = rg_skin_deformed_bounds(&person->parts[0],
								g_scene.deformed[0]);

		g_scene.logged = true;
		rg_diag_log("scientists: person 0 head bounds min %.2f %.2f %.2f max %.2f %.2f %.2f",
			    (double)bounds.min.x, (double)bounds.min.y, (double)bounds.min.z,
			    (double)bounds.max.x, (double)bounds.max.y, (double)bounds.max.z);
	}
	(void)params;
}

static void scientists_draw(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	float dt;
	uint32_t i;

	if (!g_scene.generated) {
		return;
	}
	if (!g_scene.uploaded) {
		upload_people(gfx);
	}
	/* The capture path runs a fixed number of settle frames; a clamped step keeps a
	   long first frame from throwing everyone into the middle of an idle tell. */
	dt = params->time_seconds - g_scene.last_time;
	if (!(dt > 0.0f) || dt > 0.1f) {
		dt = 1.0f / 60.0f;
	}
	g_scene.last_time = params->time_seconds;

	for (i = 0; i < SCI_SCENE_PEOPLE; i++) {
		draw_person(gfx, params, i, dt);
	}
}

/* Frames the row through the demo's own aim helper, which is the only camera path
 * a scene is given. It lifts each anchor to the ground under it, so the height that
 * actually lands is measured first by aiming at zero and reading back where the eye
 * went; on a hilltop that error is metres, and without it the eye ends up in the sky. */
static float aim_probe(rg_gfx_frame *frame, float x, float z, float fov_deg)
{
	rg_demo_scene_aim(frame, rg_v3(x, 0.0f, z), rg_v3(x, 0.0f, z - 1.0f), fov_deg);
	return frame->views[0].position.y;
}

static void aim_on_row(rg_gfx_frame *frame, rg_vec3 eye, rg_vec3 look, float fov_deg)
{
	float row = rg_demo_terrain_height(0.0f, 0.0f);
	float eye_ground = aim_probe(frame, eye.x, eye.z, fov_deg);
	float look_ground = aim_probe(frame, look.x, look.z, fov_deg);

	rg_demo_scene_aim(frame, rg_v3(eye.x, row + eye.y - eye_ground, eye.z),
			  rg_v3(look.x, row + look.y - look_ground, look.z), fov_deg);
}

static void scientists_frame_lineup(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &sci_sky_lineup);
	/* Eye a little above head height, looking slightly down the row. */
	aim_on_row(frame, rg_v3(0.0f, 1.90f, 6.4f), rg_v3(0.0f, 1.05f, 0.0f), 43.0f);
}

static void scientists_reset(void)
{
	if (g_scene.uploaded) {
		/* A re-selected scene keeps its geometry; only the animation restarts so the
		   capture is reproducible frame for frame. */
		uint32_t i;

		for (i = 0; i < SCI_SCENE_PEOPLE && g_scene.generated; i++) {
			rg_sci_anim_reset(&g_scene.anim[i], &g_scene.people[i].genome);
		}
		g_scene.last_time = 0.0f;
		return;
	}
	generate_people();
}

static void scientists_frame_face(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &sci_sky_lineup);
	/* Eye level, a little over a metre in front of the middle person: at this range
	   the face either holds up or it does not, which is the point of the shot. */
	aim_on_row(frame, rg_v3(-0.51f, 1.60f, -1.15f), rg_v3(-0.51f, 1.50f, 0.0f), 30.0f);
}

RG_DEMO_SCENE(scientists) = {
	.name = "scientists",
	.frame = scientists_frame_lineup,
	.draw = scientists_draw,
	.reset = scientists_reset,
};

RG_DEMO_SCENE(scientists_face) = {
	.name = "scientists-face",
	.frame = scientists_frame_face,
	.draw = scientists_draw,
	.reset = scientists_reset,
};
