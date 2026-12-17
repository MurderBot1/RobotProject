#include "rg_robot_mesh.h"

#include <string.h>

/* Segments around and along the axis for each tier. The low tier keeps enough
   to stay round at silhouette scale; it exists for the map view, where a limb is
   a few pixels. */
static const uint32_t k_segments[RG_ROBOT_LOD_COUNT] = { 24u, 14u, 8u };
static const uint32_t k_rings[RG_ROBOT_LOD_COUNT] = { 14u, 8u, 5u };

static rg_primitive_desc unit_desc(rg_primitive_kind kind, rg_robot_lod lod)
{
	rg_primitive_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.kind = kind;
	desc.segments = k_segments[lod];
	desc.rings = k_rings[lod];
	desc.radius = 1.0f;
	desc.height = 1.0f;
	return desc;
}

bool rg_robot_part_primitive(const rg_robot_part *part, rg_robot_lod lod,
			     rg_primitive_desc *out_desc)
{
	rg_primitive_desc desc;

	if (part == NULL || out_desc == NULL || (uint32_t)lod >= RG_ROBOT_LOD_COUNT) {
		return false;
	}
	switch (part->kind) {
	case RG_PRIM_BOX:
		/* The generator's cube spans +/-radius in x and z but +/-height/2 in y, so a
		   unit cube is radius 0.5, height 1; the draw transform then scales it to the
		   authored extents. */
		desc = unit_desc(RG_PRIMITIVE_CUBE, lod);
		desc.radius = 0.5f;
		break;
	case RG_PRIM_CYLINDER:
		/* Unit radius and length in Y; the draw transform scales x/z by the
		   radius and y by the length, which stays a cylinder. */
		desc = unit_desc(RG_PRIMITIVE_CYLINDER, lod);
		break;
	case RG_PRIM_CAPSULE:
		desc = unit_desc(RG_PRIMITIVE_CAPSULE, lod);
		desc.radius = part->size.x > 0.0f ? part->size.x : 0.05f;
		desc.height = part->size.y > 0.0f ? part->size.y : 0.05f;
		break;
	case RG_PRIM_SPHERE:
		desc = unit_desc(RG_PRIMITIVE_UV_SPHERE, lod);
		desc.radius = part->size.x > 0.0f ? part->size.x : 0.05f;
		break;
	case RG_PRIM_CONE:
		desc = unit_desc(RG_PRIMITIVE_CONE, lod);
		desc.radius = part->size.x > 0.0f ? part->size.x : 0.05f;
		desc.height = part->size.y > 0.0f ? part->size.y : 0.05f;
		break;
	case RG_PRIM_TORUS:
		desc = unit_desc(RG_PRIMITIVE_TORUS, lod);
		desc.radius = part->size.x > 0.0f ? part->size.x : 0.05f;
		/* The generator takes the tube radius in `height`. */
		desc.height = part->size.y > 0.0f ? part->size.y : 0.01f;
		break;
	default:
		return false;
	}
	*out_desc = desc;
	return true;
}

/* The scale that turns the generated primitive into the authored extents. Only
   the unit-generated kinds scale; the rest are already the right size. */
static rg_vec3 part_scale(const rg_robot_part *part)
{
	switch (part->kind) {
	case RG_PRIM_BOX:
		return rg_v3(part->size.x > 0.0f ? part->size.x : 0.01f,
			     part->size.y > 0.0f ? part->size.y : 0.01f,
			     part->size.z > 0.0f ? part->size.z : 0.01f);
	case RG_PRIM_CYLINDER:
		return rg_v3(part->size.x > 0.0f ? part->size.x : 0.01f,
			     part->size.y > 0.0f ? part->size.y : 0.01f,
			     part->size.x > 0.0f ? part->size.x : 0.01f);
	default:
		return rg_v3(1.0f, 1.0f, 1.0f);
	}
}

static bool desc_equal(const rg_primitive_desc *a, const rg_primitive_desc *b)
{
	return a->kind == b->kind && a->segments == b->segments && a->rings == b->rings &&
	       a->radius == b->radius && a->height == b->height;
}

bool rg_robot_mesh_build(rg_assets *assets, const rg_robot_body *body, rg_robot_lod lod,
			 rg_robot_mesh *out_mesh)
{
	rg_primitive_desc distinct[RG_ROBOT_MAX_PARTS];
	rg_asset_id distinct_ids[RG_ROBOT_MAX_PARTS];
	uint32_t distinct_count = 0;
	uint32_t i;
	uint32_t bone;

	if (assets == NULL || body == NULL || out_mesh == NULL ||
	    (uint32_t)lod >= RG_ROBOT_LOD_COUNT) {
		return false;
	}
	memset(out_mesh, 0, sizeof(*out_mesh));
	out_mesh->lod = lod;
	out_mesh->count = body->count;

	for (i = 0; i < body->count; ++i) {
		rg_primitive_desc desc;
		uint32_t match = distinct_count;
		uint32_t d;

		if (i >= RG_ROBOT_MAX_PARTS ||
		    !rg_robot_part_primitive(&body->parts[i], lod, &desc)) {
			rg_robot_mesh_destroy(assets, out_mesh);
			return false;
		}
		/* The parts table repeats the same handful of descriptors, so a linear
		   scan over the distinct set is cheaper than a hash and has no state. */
		for (d = 0; d < distinct_count; ++d) {
			if (desc_equal(&distinct[d], &desc)) {
				match = d;
				break;
			}
		}
		if (match == distinct_count) {
			distinct[distinct_count] = desc;
			distinct_ids[distinct_count] =
				rg_assets_request_mesh(assets, &distinct[distinct_count]);
			if (distinct_ids[distinct_count] == RG_ASSET_NONE) {
				rg_robot_mesh_destroy(assets, out_mesh);
				return false;
			}
			distinct_count++;
		}
		out_mesh->parts[i] = distinct_ids[match];
	}
	out_mesh->asset_count = distinct_count;

	/* A bone's parts must be contiguous for its range to mean anything, and the
	   body builder emits them that way; prove it rather than assume it, because a
	   wrong range would draw one bone's plate on another limb. */
	{
		uint16_t cursor = 0;

		for (bone = 0; bone < RG_BONE_COUNT; ++bone) {
			uint32_t used = 0;

			out_mesh->bone_start[bone] = cursor;
			for (i = 0; i < body->count; ++i) {
				if (body->parts[i].bone == bone) {
					if ((uint16_t)i != cursor + used) {
						rg_robot_mesh_destroy(assets, out_mesh);
						return false;
					}
					used++;
				}
			}
			cursor = (uint16_t)(cursor + used);
		}
		out_mesh->bone_start[RG_BONE_COUNT] = cursor;
		if (cursor != (uint16_t)body->count) {
			rg_robot_mesh_destroy(assets, out_mesh);
			return false;
		}
	}
	return true;
}

void rg_robot_mesh_destroy(rg_assets *assets, rg_robot_mesh *mesh)
{
	uint32_t i;

	if (assets == NULL || mesh == NULL) {
		return;
	}
	for (i = 0; i < mesh->count && i < RG_ROBOT_MAX_PARTS; ++i) {
		rg_asset_id id = mesh->parts[i];
		uint32_t j;

		if (id == RG_ASSET_NONE) {
			continue;
		}
		rg_assets_release(assets, id);
		/* Shared descriptors were requested once, so release once, and clear the
		   duplicates so a second destroy cannot double-release. */
		for (j = i + 1; j < mesh->count && j < RG_ROBOT_MAX_PARTS; ++j) {
			if (mesh->parts[j] == id) {
				mesh->parts[j] = RG_ASSET_NONE;
			}
		}
		mesh->parts[i] = RG_ASSET_NONE;
	}
	mesh->count = 0;
	mesh->asset_count = 0;
}

rg_material_desc rg_robot_material_desc(rg_robot_material material, rg_vec3 squad_tint)
{
	rg_material_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.shader = RG_SHADER_STANDARD;
	desc.uv_scale = rg_v2(1.0f, 1.0f);
	desc.casts_shadow = 1;
	desc.receives_shadow = 1;
	desc.normal_strength = 1.0f;
	desc.opacity = 1.0f;

	switch (material) {
	case RG_ROBOT_MAT_HULL:
		desc.albedo_tint = rg_v4(0.36f, 0.38f, 0.31f, 1.0f);
		desc.roughness = 0.72f;
		desc.metallic = 0.05f;
		desc.debug_name = "robot hull";
		break;
	case RG_ROBOT_MAT_ACTUATOR:
		desc.albedo_tint = rg_v4(0.13f, 0.135f, 0.14f, 1.0f);
		desc.roughness = 0.45f;
		desc.metallic = 0.6f;
		desc.debug_name = "robot actuator";
		break;
	case RG_ROBOT_MAT_WEAPON:
		desc.albedo_tint = rg_v4(0.12f, 0.13f, 0.14f, 1.0f);
		desc.roughness = 0.44f;
		desc.metallic = 0.7f;
		desc.debug_name = "robot weapon";
		break;
	case RG_ROBOT_MAT_EMITTER:
		desc.albedo_tint = rg_v4(0.35f, 0.85f, 0.95f, 1.0f);
		desc.roughness = 0.2f;
		desc.metallic = 0.0f;
		desc.emissive = 3.0f;
		desc.debug_name = "robot emitter";
		break;
	case RG_ROBOT_MAT_TRIM:
		desc.albedo_tint = rg_v4(squad_tint.x, squad_tint.y, squad_tint.z, 1.0f);
		desc.roughness = 0.5f;
		desc.metallic = 0.25f;
		desc.debug_name = "robot trim";
		break;
	case RG_ROBOT_MAT_GLASS:
		desc.albedo_tint = rg_v4(0.05f, 0.09f, 0.1f, 1.0f);
		desc.roughness = 0.08f;
		desc.metallic = 0.1f;
		desc.emissive = 0.2f;
		desc.debug_name = "robot glass";
		break;
	default:
		desc.debug_name = "robot";
		break;
	}
	return desc;
}

/* Index of this part's mesh among the distinct meshes, so the sort's last key is a
   dense ordinal rather than a masked asset id. */
static uint16_t mesh_ordinal_of(const rg_robot_mesh *mesh, uint32_t part)
{
	rg_asset_id id = mesh->parts[part];
	uint16_t ordinal = 0;
	uint32_t i;

	for (i = 0; i < part; ++i) {
		uint32_t j;
		bool seen = false;

		for (j = 0; j < i; ++j) {
			if (mesh->parts[j] == id) {
				seen = true;
				break;
			}
		}
		if (!seen) {
			ordinal++;
		}
	}
	return ordinal;
}

static uint32_t sort_key(const rg_robot_draw_item *item)
{
	uint32_t near_pass = (item->flags & RG_PART_FLAG_FIRST_PERSON) ? 0u : 1u;

	/* Material inside pass, then bone, then the mesh's own index in the build: a
	   limb's parts share a material range, so consecutive draws reuse the same
	   pipeline and the same uniform block. */
	return (near_pass << 30) | ((uint32_t)item->material << 22) | ((uint32_t)item->bone << 12) |
	       (uint32_t)item->mesh_ordinal;
}

void rg_robot_draw_list_build(const rg_robot_body *body, const rg_robot_mesh *mesh,
			      const rg_transform world[RG_BONE_COUNT],
			      rg_robot_draw_list *out_list)
{
	uint32_t i;

	if (body == NULL || mesh == NULL || world == NULL || out_list == NULL) {
		return;
	}
	memset(out_list, 0, sizeof(*out_list));

	for (i = 0; i < body->count && i < RG_ROBOT_MAX_PARTS; ++i) {
		const rg_robot_part *part = &body->parts[i];
		rg_robot_draw_item item;
		rg_transform local;
		uint32_t insert;
		uint32_t key;

		if (part->bone >= RG_BONE_COUNT) {
			continue;
		}
		memset(&item, 0, sizeof(item));
		item.mesh = i < mesh->count ? mesh->parts[i] : RG_ASSET_NONE;
		item.mesh_ordinal = i < mesh->count ? mesh_ordinal_of(mesh, i) : 0u;
		item.mesh_ordinal = mesh_ordinal_of(mesh, i);
		item.material = (uint8_t)part->material;
		item.flags = part->flags;
		item.bone = part->bone;

		local.position = part->offset;
		local.rotation = part->rotation;
		local.scale = part_scale(part);
		item.xform = rg_transform_mul(world[part->bone], local);

		/* Insertion sort by key: the count is a few hundred at most and a stable
		   order keeps successive frames identical, so capture diffs are meaningful. */
		key = sort_key(&item);
		insert = out_list->count;
		while (insert > 0 && sort_key(&out_list->items[insert - 1]) > key) {
			out_list->items[insert] = out_list->items[insert - 1];
			insert--;
		}
		out_list->items[insert] = item;
		out_list->count++;
	}

	out_list->first_person_count = 0;
	for (i = 0; i < out_list->count; ++i) {
		if ((out_list->items[i].flags & RG_PART_FLAG_FIRST_PERSON) != 0) {
			out_list->first_person_count++;
		}
	}
}

rg_mat4 rg_robot_draw_item_matrix(const rg_robot_draw_item *item)
{
	if (item == NULL) {
		return rg_mat4_identity();
	}
	return rg_transform_matrix(item->xform);
}

rg_vec3 rg_robot_draw_item_position(const rg_robot_draw_item *item)
{
	if (item == NULL) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return item->xform.position;
}
