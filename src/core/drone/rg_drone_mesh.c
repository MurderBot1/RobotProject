#include "rg_drone_mesh.h"

#include <math.h>
#include <string.h>

#include "asset/rg_asset.h"
#include "mem/rg_mem.h"

/* One primitive is generated at a time into this scratch arena and then transformed
   into the output buffers. The largest single part is a 20-segment cylinder at a few
   hundred vertices, so this is generous, and it is a local buffer rather than a heap
   allocation because the airframe is rebuilt whenever a rotor turns. */
#define RG_DRONE_MESH_SCRATCH_BYTES 65536u

#define RG_DRONE_MESH_CYLINDER_SEGMENTS 20u
#define RG_DRONE_MESH_SPHERE_SEGMENTS 16u
#define RG_DRONE_MESH_SPHERE_RINGS 10u
#define RG_DRONE_MESH_CAPSULE_SEGMENTS 16u
#define RG_DRONE_MESH_CAPSULE_RINGS 6u

typedef struct {
	rg_drone_mesh *out;
	rg_vertex *vertices;
	uint32_t vertex_capacity;
	uint32_t *indices;
	uint32_t index_capacity;
	uint32_t vertex_count;
	uint32_t index_count;
	uint32_t slot_first_vertex;
	uint32_t slot_first_index;
	bool failed;
} rg_mesh_writer;

static rg_vec4 normalise_tangent(rg_vec3 v, float handedness)
{
	float length = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);

	if (length < 1e-6f) {
		return rg_v4(1.0f, 0.0f, 0.0f, handedness);
	}
	return rg_v4(v.x / length, v.y / length, v.z / length, handedness);
}

static float positive(float value, float fallback)
{
	return value > 1e-5f ? value : fallback;
}

static rg_vec3 safe_scale(rg_vec3 scale)
{
	return rg_v3(fabsf(scale.x) > 1e-5f ? fabsf(scale.x) : 1.0f,
		     fabsf(scale.y) > 1e-5f ? fabsf(scale.y) : 1.0f,
		     fabsf(scale.z) > 1e-5f ? fabsf(scale.z) : 1.0f);
}

static rg_primitive_desc primitive_for(const rg_drone_part *part)
{
	rg_primitive_desc desc;

	memset(&desc, 0, sizeof(desc));
	switch (part->kind) {
	case RG_DRONE_PART_BOX:
		/* A bevelled unit box, scaled to the part's extents by the part transform, so
		   every panel edge catches a highlight instead of ending in a hairline. */
		desc.kind = RG_PRIMITIVE_BEVEL_BOX;
		desc.radius = 0.5f;
		desc.height = 1.0f;
		break;
	case RG_DRONE_PART_CYLINDER:
		desc.kind = RG_PRIMITIVE_CYLINDER;
		desc.segments = RG_DRONE_MESH_CYLINDER_SEGMENTS;
		desc.radius = positive(part->radius, part->size.x * 0.5f);
		desc.height = positive(part->height, part->size.y);
		break;
	case RG_DRONE_PART_CONE:
		desc.kind = RG_PRIMITIVE_CONE;
		desc.segments = RG_DRONE_MESH_CYLINDER_SEGMENTS;
		desc.radius = positive(part->radius, part->size.x * 0.5f);
		desc.height = positive(part->height, part->size.y);
		break;
	case RG_DRONE_PART_SPHERE:
		desc.kind = RG_PRIMITIVE_UV_SPHERE;
		desc.segments = RG_DRONE_MESH_SPHERE_SEGMENTS;
		desc.rings = RG_DRONE_MESH_SPHERE_RINGS;
		desc.radius = positive(part->radius, part->size.x * 0.5f);
		break;
	case RG_DRONE_PART_CAPSULE:
		desc.kind = RG_PRIMITIVE_CAPSULE;
		desc.segments = RG_DRONE_MESH_CAPSULE_SEGMENTS;
		desc.rings = RG_DRONE_MESH_CAPSULE_RINGS;
		desc.radius = positive(part->radius, part->size.x * 0.5f);
		desc.height = positive(part->height, part->size.y);
		break;
	default:
		desc.kind = RG_PRIMITIVE_BEVEL_BOX;
		desc.radius = 0.5f;
		desc.height = 1.0f;
		break;
	}
	return desc;
}

static rg_vec3 part_extents(const rg_drone_part *part)
{
	switch (part->kind) {
	case RG_DRONE_PART_BOX:
		return rg_v3(positive(part->size.x, 0.01f), positive(part->size.y, 0.01f),
			     positive(part->size.z, 0.01f));
	default:
		return rg_v3(1.0f, 1.0f, 1.0f);
	}
}

/* Rotates the vertex set of one rotor-driven part about the rotor hub, so blades
   sweep and nothing else moves. Alternating the sense by rotor parity gives the
   counter-rotating pairs a quad actually has. */
static void spin_about_hub(rg_vec3 *position, rg_vec3 *normal, rg_vec3 *tangent, rg_vec3 hub,
			   float radians)
{
	float cosine = cosf(radians);
	float sine = sinf(radians);
	rg_vec3 local;
	rg_vec3 turned;

	local = rg_v3_sub(*position, hub);
	turned.x = local.x * cosine + local.z * sine;
	turned.y = local.y;
	turned.z = -local.x * sine + local.z * cosine;
	*position = rg_v3_add(hub, turned);

	turned.x = normal->x * cosine + normal->z * sine;
	turned.y = normal->y;
	turned.z = -normal->x * sine + normal->z * cosine;
	*normal = turned;

	turned.x = tangent->x * cosine + tangent->z * sine;
	turned.y = tangent->y;
	turned.z = -tangent->x * sine + tangent->z * cosine;
	*tangent = turned;
}

static void append_part(rg_mesh_writer *writer, const rg_mesh_data *data,
			const rg_drone_part *part, rg_vec3 hub, float spin)
{
	uint32_t base = writer->vertex_count;
	uint32_t index;
	rg_transform transform = part->transform;
	rg_vec3 extents = part_extents(part);
	rg_vec3 scale = safe_scale(transform.scale);
	rg_mat4 matrix;

	if (writer->failed) {
		return;
	}
	if (writer->vertex_count + data->vertex_count > writer->vertex_capacity ||
	    writer->index_count + data->index_count > writer->index_capacity) {
		writer->failed = true;
		return;
	}

	transform.scale = rg_v3(scale.x * extents.x, scale.y * extents.y, scale.z * extents.z);
	scale = safe_scale(transform.scale);
	matrix = rg_mat4_from_transform(transform);

	for (index = 0; index < data->vertex_count; ++index) {
		const rg_vertex *source = &data->vertices[index];
		rg_vertex *vertex = &writer->vertices[writer->vertex_count + index];
		rg_vec3 normal = rg_v3(source->normal.x, source->normal.y, source->normal.z);
		rg_vec3 tangent = rg_v3(source->tangent.x, source->tangent.y, source->tangent.z);

		/* A non-uniform scale needs the inverse-transpose on normals, which for an
		   axis-aligned scale is a division before the rotation. */
		normal = rg_quat_rotate_vec3(transform.rotation,
					     rg_v3(normal.x / scale.x, normal.y / scale.y,
						   normal.z / scale.z));
		tangent = rg_quat_rotate_vec3(transform.rotation,
					      rg_v3(tangent.x / scale.x, tangent.y / scale.y,
						    tangent.z / scale.z));

		vertex->position = rg_mat4_transform_point(matrix, source->position);
		vertex->normal = rg_v3_normalize(normal);
		vertex->uv = source->uv;
		vertex->tangent = normalise_tangent(tangent, source->tangent.w);

		if (spin != 0.0f) {
			rg_vec3 position = vertex->position;
			rg_vec3 turned_normal = vertex->normal;
			rg_vec3 turned_tangent = rg_v3(vertex->tangent.x, vertex->tangent.y,
						       vertex->tangent.z);

			spin_about_hub(&position, &turned_normal, &turned_tangent, hub, spin);
			vertex->position = position;
			vertex->normal = turned_normal;
			vertex->tangent =
				rg_v4(turned_tangent.x, turned_tangent.y, turned_tangent.z,
					vertex->tangent.w);
		}
	}

	for (index = 0; index < data->index_count; ++index) {
		writer->indices[writer->index_count + index] =
			data->indices[index] + base - writer->slot_first_vertex;
	}

	writer->vertex_count += data->vertex_count;
	writer->index_count += data->index_count;
}

static void compute_bounds(rg_drone_mesh *out, const rg_vertex *vertices, uint32_t count)
{
	uint32_t index;
	float extent;

	memset(&out->bounds, 0, sizeof(out->bounds));
	if (count == 0u) {
		return;
	}

	out->bounds.min = vertices[0].position;
	out->bounds.max = vertices[0].position;
	for (index = 1u; index < count; ++index) {
		out->bounds.min = rg_v3_min(out->bounds.min, vertices[index].position);
		out->bounds.max = rg_v3_max(out->bounds.max, vertices[index].position);
	}

	out->bounds.center = rg_v3_scale(rg_v3_add(out->bounds.min, out->bounds.max), 0.5f);
	extent = rg_v3_length(rg_v3_sub(out->bounds.max, out->bounds.center));
	out->bounds.radius = extent;
}

bool rg_drone_mesh_build(const rg_drone *drone, rg_drone_mesh *out, rg_vertex *vertices,
			 uint32_t vertex_capacity, uint32_t *indices, uint32_t index_capacity)
{
	rg_drone_geometry geometry;
	rg_mesh_writer writer;
	rg_arena arena;
	uint8_t scratch[RG_DRONE_MESH_SCRATCH_BYTES];
	uint32_t material;

	if (!drone || !out || !vertices || !indices) {
		return false;
	}

	memset(out, 0, sizeof(*out));
	memset(&writer, 0, sizeof(writer));
	writer.out = out;
	writer.vertices = vertices;
	writer.vertex_capacity = vertex_capacity;
	writer.indices = indices;
	writer.index_capacity = index_capacity;

	rg_drone_geometry_build(drone, &geometry);
	rg_arena_init(&arena, scratch, sizeof(scratch), "drone_mesh");

	/* Slots outer, parts inner: each material's triangles land contiguously, which is
	   what lets the caller draw one mesh per material with no index rewriting. */
	for (material = 0; material < RG_DRONE_MATERIAL_COUNT; ++material) {
		writer.slot_first_vertex = writer.vertex_count;
		writer.slot_first_index = writer.index_count;

		for (int part_index = 0; part_index < geometry.count; ++part_index) {
			const rg_drone_part *part = &geometry.parts[part_index];
			rg_primitive_desc desc;
			rg_mesh_data data;
			float spin = 0.0f;
			rg_vec3 hub = rg_v3(0.0f, 0.0f, 0.0f);

			if (part->material != material) {
				continue;
			}

			desc = primitive_for(part);
			rg_arena_reset(&arena);
			memset(&data, 0, sizeof(data));
			if (!rg_mesh_generate_primitive(&desc, &data, &arena)) {
				continue;
			}
			if (data.vertex_count == 0u || data.index_count == 0u) {
				continue;
			}

			if (part->rotor >= 0 && part->rotor < RG_DRONE_ROTOR_COUNT) {
				hub = geometry.rotor_hubs[part->rotor];
				spin = drone->state.rotor_angle[part->rotor];
				if ((part->rotor & 1) != 0) {
					spin = -spin;
				}
			}

			append_part(&writer, &data, part, hub, spin);
			if (writer.failed) {
				break;
			}
		}

		out->slots[material].first_vertex = writer.slot_first_vertex;
		out->slots[material].vertex_count = writer.vertex_count - writer.slot_first_vertex;
		out->slots[material].first_index = writer.slot_first_index;
		out->slots[material].index_count = writer.index_count - writer.slot_first_index;

		/* Tangents come from the UVs of the assembled slot rather than from the
		   generator, which leaves them zeroed: deriving them here means a bevelled
		   face gets a basis orthogonal to its own normal instead of a fallback that
		   can end up parallel to it. */
		if (out->slots[material].vertex_count >= 3u &&
		    out->slots[material].index_count >= 3u) {
			rg_mesh_data slot_view;

			memset(&slot_view, 0, sizeof(slot_view));
			slot_view.vertices = &vertices[out->slots[material].first_vertex];
			slot_view.vertex_count = out->slots[material].vertex_count;
			slot_view.indices = &indices[out->slots[material].first_index];
			slot_view.index_count = out->slots[material].index_count;
			rg_mesh_generate_tangents(&slot_view);
		}

		if (writer.failed) {
			break;
		}
	}

	out->vertex_count = writer.vertex_count;
	out->index_count = writer.index_count;
	out->triangles = writer.index_count / 3u;
	out->complete = !writer.failed;
	compute_bounds(out, vertices, writer.vertex_count);

	return out->complete;
}
