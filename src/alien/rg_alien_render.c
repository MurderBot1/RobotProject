/* The device half of the alien system: uploads the generated geometry, skins a
 * posed creature on the CPU and submits it to the renderer. */

#include "rg_alien_render.h"

#include "../core/asset/rg_mat.h"
#include "../gfx/passes/gfx_shader.h"
#include "../win32/diag.h"
#include "rg_alien_material.h"

#include <stdlib.h>
#include <string.h>

#define RG_ALIEN_RENDER_MAX_INSTANCES 32u

typedef struct {
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	rg_alien_pose pose;
	const rg_alien_mesh *source;
	rg_alien_vertex *skinned;
	rg_mesh mesh;
	/* The eyes are a second draw: a lens material on their own mesh. */
	const rg_alien_mesh *eye_source;
	rg_alien_vertex *eye_skinned;
	rg_mesh eye_mesh;
	rg_vec3 position;
	rg_vec3 facing;
	float yaw;
	bool placed;
} rg_alien_instance;

struct rg_alien_render {
	uint32_t capacity;
	uint32_t count;
	rg_gfx *gfx;
	rg_alien_instance instances[RG_ALIEN_RENDER_MAX_INSTANCES];
	rg_mesh meshes[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	rg_material materials[RG_ALIEN_SPECIES_COUNT];
	rg_material eye_materials[RG_ALIEN_SPECIES_COUNT];
	rg_mesh eye_meshes[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	rg_alien_mesh eye_sources[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	bool eye_ready[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	rg_alien_maps maps[RG_ALIEN_SPECIES_COUNT];
	rg_alien_maps eye_maps[RG_ALIEN_SPECIES_COUNT];
	/* The generated meshes live in the caller's arena; the descriptor structs are
	 * kept here so the pointers into that arena stay valid. */
	rg_alien_mesh sources[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	bool source_ready[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS];
	rg_alien_surface surfaces[RG_ALIEN_SPECIES_COUNT];
	float time;
};

rg_alien_render *rg_alien_render_create(rg_gfx *gfx, rg_arena *arena, uint32_t capacity)
{
	rg_alien_render *render;
	rg_texture white;
	rg_texture flat_normal;

	if (!gfx || !arena) {
		return NULL;
	}
	if (capacity == 0u || capacity > RG_ALIEN_RENDER_MAX_INSTANCES) {
		capacity = RG_ALIEN_RENDER_MAX_INSTANCES;
	}
	render = calloc(1, sizeof(*render));
	if (!render) {
		return NULL;
	}
	render->capacity = capacity;
	render->gfx = gfx;
	white = rg_gfx_texture_white(gfx);
	flat_normal = rg_gfx_texture_flat_normal(gfx);

	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_genome genome;
		rg_alien_surface surface;
		rg_material_desc desc;

		rg_alien_genome_variant(species, 5150u, 2u, &genome);
		rg_alien_surface_from_genome(&genome, &surface);
		render->surfaces[species] = surface;

		/* Generated skin maps, not a tinted white texture: that is what made every
		 * creature read as pale clay and then, once lit, as chrome. */
		{
			/* One hide repeat per 0.5 m to 1.1 m of creature, so the scales
			 * read at 1:1 on a stalker and stay fine on a hatchling: the
			 * library's hide family was authored against a tile near 0.85 m. */
			float tile = genome.body_radius * genome.scale * 1.8f;

			if (tile < 0.45f) {
				tile = 0.45f;
			} else if (tile > 1.10f) {
				tile = 1.10f;
			}

			/* The shared hide family is preferred, so an alien wears the same
			 * surface detail as the rest of the world; the private generator is
			 * the fallback when this build does not generate the family. */
			if (rg_alien_maps_build_hide(gfx, &surface, tile, 512u,
						     &render->maps[species])) {
				rg_diag_log("alien hide: library family hide, tile %.3f m, "
					    "species %u", (double)tile, species);
			} else if (rg_alien_maps_build(gfx, &surface, 512u,
						       &render->maps[species])) {
				rg_diag_log("alien hide: FALLBACK generator, species %u",
					    species);
			} else {
				render->maps[species].albedo = white;
				render->maps[species].normal = flat_normal;
				render->maps[species].orm = white;
			}
		}
		memset(&desc, 0, sizeof(desc));
		desc.shader = RG_SHADER_STANDARD;
		desc.albedo = render->maps[species].albedo;
		desc.normal = render->maps[species].normal;
		desc.orm = render->maps[species].orm;
		desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
		desc.uv_scale = rg_v2(2.0f, 2.0f);
		/* Triplanar at a world scale set by the creature's own size: the hide is
		 * generated per metre, so a hatchling's scales stay smaller than a
		 * titan's and no UV seam runs down the flank. */
		desc.projection = RG_MATERIAL_PROJECTION_TRIPLANAR;
		desc.world_uv_scale = 1.0f / (genome.body_radius * genome.scale * 1.8f);
		desc.projection_sharpness = 8.0f;
		desc.slope_blend = 0.8f;
		/* Hide, not metal. The genome's roughness and metallic are hints for the
		 * ORM map; passing them straight through made the creatures chrome. */
		/* The ORM map already carries the family's roughness and metalness. */
		desc.roughness = 1.0f;
		desc.metallic = 1.0f;
		desc.normal_strength = 1.1f;
		desc.emissive = surface.glow * 0.12f;
		desc.opacity = 1.0f;
		desc.casts_shadow = 1u;
		desc.receives_shadow = 1u;
		desc.debug_name = "alien";
		render->materials[species] = rg_gfx_material_create(gfx, &desc);

		/* The eye is the one place the hide is wrong: a lens is dark and wet, and
		 * the contrast against the scaled rim is what makes the socket read. The
		 * glass family carries its own tight highlight, which no tint of a hide
		 * imitates. Tiled from the feature wanted on an eye a few centimetres
		 * across, so the fine scratches do not alias into a checker. */
		{
			float eye_tile = 0.40f;

			if (rg_alien_maps_build_eye(gfx, eye_tile, 256u,
						    &render->eye_maps[species])) {
				desc.albedo = render->eye_maps[species].albedo;
				desc.normal = render->eye_maps[species].normal;
				desc.orm = render->eye_maps[species].orm;
				desc.albedo_tint = rg_v4(1.0f, 1.0f, 1.0f, 1.0f);
				desc.roughness = 1.0f;
				desc.metallic = 1.0f;
				desc.normal_strength = 0.6f;
				desc.world_uv_scale = 1.0f / eye_tile;
				rg_diag_log("alien eye: glass family, tile %.2f m, species %u",
					    (double)eye_tile, species);
			} else {
				desc.albedo = flat_normal;
				desc.normal = flat_normal;
				desc.orm = flat_normal;
				desc.albedo_tint = rg_v4(0.04f, 0.045f, 0.06f, 1.0f);
				desc.roughness = 0.16f;
				desc.metallic = 0.20f;
				desc.normal_strength = 0.2f;
				rg_diag_log("alien eye: FALLBACK tinted hide, species %u",
					    species);
			}
			desc.emissive = surface.glow * 0.05f;
			desc.debug_name = "alien eye";
			render->eye_materials[species] = rg_gfx_material_create(gfx, &desc);
		}

		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_mesh *mesh = &render->sources[species][variant];
			rg_mesh_bounds bounds;
			rg_alien_genome morph;

			/* The whole body comes from the variant's own seed, so overwriting
			 * `.variant` alone would build the same animal eight times and leave
			 * every other instance's skeleton describing a different creature. */
			rg_alien_genome_variant(species, 5150u, variant, &morph);
			if (!rg_alien_mesh_build_body(arena, &morph, 0u, mesh)) {
				continue;
			}
			bounds.min = mesh->bounds_min;
			bounds.max = mesh->bounds_max;
			bounds.center =
				rg_v3_scale(rg_v3_add(mesh->bounds_min, mesh->bounds_max), 0.5f);
			bounds.radius = rg_v3_distance(mesh->bounds_min, mesh->bounds_max) * 0.5f;
			/* rg_alien_vertex is the renderer's vertex: the same 48-byte layout,
			 * position/normal/uv/tangent, so this is a cast and not a conversion. */
			render->meshes[species][variant] = rg_gfx_mesh_create(
				gfx, (const rg_vertex *)mesh->vertices, mesh->vertex_count,
				mesh->indices, mesh->index_count, &bounds);
			render->source_ready[species][variant] = true;
			{
				rg_alien_genome eye_genome;

				rg_alien_genome_variant(species, 5150u, variant, &eye_genome);
				render->eye_ready[species][variant] = rg_alien_mesh_build_eyes(
					arena, &eye_genome, 0u, &render->eye_sources[species][variant]);
			}
		}
	}
	return render;
}

void rg_alien_render_destroy(rg_gfx *gfx, rg_alien_render *render)
{
	if (!render) {
		return;
	}
	for (uint32_t i = 0; i < render->capacity; i++) {
		if (render->instances[i].mesh != RG_MESH_NONE) {
			rg_gfx_mesh_destroy(gfx, render->instances[i].mesh);
		}
		free(render->instances[i].skinned);
		free(render->instances[i].eye_skinned);
		if (render->instances[i].eye_mesh != RG_MESH_NONE) {
			rg_gfx_mesh_destroy(gfx, render->instances[i].eye_mesh);
		}
	}
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			if (render->meshes[species][variant] != RG_MESH_NONE) {
				rg_gfx_mesh_destroy(gfx, render->meshes[species][variant]);
			}
		}
		if (render->materials[species] != RG_MATERIAL_NONE) {
			rg_gfx_material_destroy(gfx, render->materials[species]);
		}
		if (render->eye_materials[species] != RG_MATERIAL_NONE) {
			rg_gfx_material_destroy(gfx, render->eye_materials[species]);
		}
		rg_alien_maps_destroy(gfx, &render->maps[species]);
		rg_alien_maps_destroy(gfx, &render->eye_maps[species]);
	}
	free(render);
}

bool rg_alien_render_place(rg_alien_render *render, const rg_alien_genome *genome,
			   rg_vec3 position, float yaw)
{
	rg_alien_instance *instance;
	uint32_t variant;

	if (!render || !genome || render->count >= render->capacity) {
		return false;
	}
	if (genome->species >= RG_ALIEN_SPECIES_COUNT) {
		return false;
	}
	variant = genome->variant % RG_ALIEN_MORPH_VARIANTS;
	if (!render->source_ready[genome->species][variant]) {
		return false;
	}
	instance = &render->instances[render->count];
	memset(instance, 0, sizeof(*instance));
	/* Take the variant's own genome, not the caller's: the mesh and the skeleton
	 * have to describe the same animal or every limb skins to the wrong joint. */
	rg_alien_genome_variant(genome->species, 5150u, variant, &instance->genome);
	instance->source = &render->sources[genome->species][variant];
	rg_alien_skeleton_build(&instance->genome, &instance->skeleton);
	rg_alien_anim_init(&instance->genome, 31u + render->count, &instance->anim);
	instance->skinned =
		malloc(sizeof(rg_alien_vertex) * (size_t)instance->source->vertex_count);
	if (!instance->skinned) {
		return false;
	}
	instance->mesh = rg_gfx_mesh_create_dynamic(render->gfx, instance->source->vertex_count,
						   instance->source->index_count);
	if (instance->mesh == RG_MESH_NONE) {
		free(instance->skinned);
		instance->skinned = NULL;
		return false;
	}
	if (render->eye_ready[genome->species][variant]) {
		instance->eye_source = &render->eye_sources[genome->species][variant];
		instance->eye_skinned = malloc(sizeof(rg_alien_vertex) *
					       (size_t)instance->eye_source->vertex_count);
		if (instance->eye_skinned) {
			instance->eye_mesh = rg_gfx_mesh_create_dynamic(
				render->gfx, instance->eye_source->vertex_count,
				instance->eye_source->index_count);
		}
	}
	instance->position = position;
	instance->yaw = yaw;
	instance->placed = true;
	render->count++;
	return true;
}

uint32_t rg_alien_render_count(const rg_alien_render *render)
{
	return render ? render->count : 0u;
}

void rg_alien_render_tick(rg_alien_render *render, float dt, const rg_alien_ground *ground)
{
	rg_mat4 palette[RG_ALIEN_MAX_JOINTS];

	if (!render) {
		return;
	}
	/* A vertex may reference a joint the skeleton does not have if a mesh and a
	 * skeleton ever disagree; an identity palette makes that a wrong shape rather
	 * than a read of stack garbage. */
	memset(palette, 0, sizeof(palette));
	for (uint32_t i = 0; i < RG_ALIEN_MAX_JOINTS; i++) {
		palette[i] = rg_mat4_identity();
	}
	render->time += dt;
	for (uint32_t i = 0; i < render->count; i++) {
		rg_alien_instance *instance = &render->instances[i];
		rg_transform root;

		if (!instance->placed || !instance->source) {
			continue;
		}
		rg_alien_anim_tick(&instance->genome, &instance->anim, dt,
				   instance->genome.speed * 0.45f, 0.1f);
		root.position = instance->position;
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), instance->yaw);
		root.scale = rg_v3_splat(1.0f);
		rg_alien_pose_solve(&instance->genome, &instance->skeleton, &instance->anim, ground,
				    root, &instance->pose);
		rg_alien_pose_palette(&instance->skeleton, &instance->pose, palette);
		rg_alien_skin_cpu(instance->source, palette, instance->skinned);
		if (instance->eye_source && instance->eye_skinned) {
			rg_alien_skin_cpu(instance->eye_source, palette, instance->eye_skinned);
		}
	}
}

void rg_alien_render_draw(rg_alien_render *render, rg_gfx *gfx, uint32_t view_index)
{
	if (!render) {
		return;
	}
	for (uint32_t i = 0; i < render->count; i++) {
		rg_alien_instance *instance = &render->instances[i];
		rg_transform root;

		if (!instance->placed || !instance->source || !instance->skinned) {
			continue;
		}
		if (!rg_gfx_mesh_update(gfx, instance->mesh,
					(const rg_vertex *)instance->skinned,
					instance->source->vertex_count, instance->source->indices,
					instance->source->index_count)) {
			continue;
		}
		root.position = instance->position;
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), instance->yaw);
		root.scale = rg_v3_splat(1.0f);
		rg_gfx_draw(gfx, view_index, instance->mesh,
			    render->materials[instance->genome.species],
			    rg_mat4_from_transform(root));
		if (instance->eye_mesh != RG_MESH_NONE && instance->eye_skinned &&
		    render->eye_materials[instance->genome.species] != RG_MATERIAL_NONE &&
		    rg_gfx_mesh_update(gfx, instance->eye_mesh,
				       (const rg_vertex *)instance->eye_skinned,
				       instance->eye_source->vertex_count,
				       instance->eye_source->indices,
				       instance->eye_source->index_count)) {
			rg_gfx_draw(gfx, view_index, instance->eye_mesh,
				    render->eye_materials[instance->genome.species],
				    rg_mat4_from_transform(root));
		}
	}
}

void rg_alien_render_bounds(const rg_alien_render *render, rg_vec3 *centre, float *radius)
{
	rg_vec3 low = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 high = rg_v3(0.0f, 0.0f, 0.0f);
	bool any = false;

	if (centre) {
		*centre = rg_v3(0.0f, 1.0f, 0.0f);
	}
	if (radius) {
		*radius = 4.0f;
	}
	if (!render) {
		return;
	}
	for (uint32_t i = 0; i < render->count; i++) {
		const rg_alien_instance *instance = &render->instances[i];
		rg_vec3 low_point;
		rg_vec3 high_point;
		float reach;

		if (!instance->placed || !instance->source) {
			continue;
		}
		reach = instance->source->bounds_max.y;
		low_point = rg_v3(instance->position.x - reach, instance->position.y,
				  instance->position.z - reach);
		high_point = rg_v3(instance->position.x + reach,
				   instance->position.y + reach * 2.0f, instance->position.z + reach);
		if (!any) {
			low = low_point;
			high = high_point;
			any = true;
		} else {
			low = rg_v3_min(low, low_point);
			high = rg_v3_max(high, high_point);
		}
	}
	if (!any) {
		return;
	}
	if (centre) {
		*centre = rg_v3_scale(rg_v3_add(low, high), 0.5f);
	}
	if (radius) {
		*radius = rg_v3_distance(low, high) * 0.5f;
	}
}
