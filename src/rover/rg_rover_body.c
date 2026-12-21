#include "rover/rg_rover_body.h"

#include <math.h>
#include <string.h>


#define WHEEL_RADIUS 0.52f
#define WHEEL_TYRE_MINOR 0.15f
#define WHEEL_TYRE_MAJOR (WHEEL_RADIUS - WHEEL_TYRE_MINOR)
#define WHEEL_WIDTH (WHEEL_TYRE_MINOR * 2.0f)
#define HUB_HEIGHT 0.28f
#define TRACK_HALF 1.05f
#define AXLE_FRONT (-1.80f)
#define AXLE_REAR 1.80f

static const rg_vec3 g_axle_offsets[6] = {
	{ -TRACK_HALF, HUB_HEIGHT, AXLE_FRONT }, { TRACK_HALF, HUB_HEIGHT, AXLE_FRONT },
	{ -TRACK_HALF, HUB_HEIGHT, 0.0f },	{ TRACK_HALF, HUB_HEIGHT, 0.0f },
	{ -TRACK_HALF, HUB_HEIGHT, AXLE_REAR },	{ TRACK_HALF, HUB_HEIGHT, AXLE_REAR },
};

/* The tyre lies in the XZ plane out of the generator, so every wheel part is turned
   a quarter turn about Z to put its axis on X, which is how a wheel rolls forward. */
static rg_quat wheel_rotation(void) { return rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), RG_PI * 0.5f); }

static void push(rg_rover_body *body, rg_rover_prim kind, rg_rover_material material,
		 rg_rover_node node, rg_vec3 size, rg_vec3 offset)
{
	rg_rover_part *part;

	if (!body || body->count >= RG_ROVER_MAX_PARTS) {
		return;
	}
	part = &body->parts[body->count];
	memset(part, 0, sizeof(*part));
	part->kind = kind;
	part->material = material;
	part->node = (uint8_t)node;
	part->size = size;
	part->offset = offset;
	part->rotation = rg_quat_identity();
	body->count += 1u;
	body->per_node[node] += 1u;
}

static void push_rotated(rg_rover_body *body, rg_rover_prim kind, rg_rover_material material,
			 rg_rover_node node, rg_vec3 size, rg_vec3 offset, rg_quat rotation)
{
	const uint32_t before = body ? body->count : 0u;

	push(body, kind, material, node, size, offset);
	if (body && body->count > before) {
		body->parts[before].rotation = rotation;
	}
}

static void build_chassis(rg_rover_body *body)
{
	const rg_rover_node node = RG_ROVER_NODE_CHASSIS;
	const rg_quat sideways = rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), RG_PI * 0.5f);
	const rg_quat forward_face = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), RG_PI * 0.5f);

	/* Main hull and the plates that give it a layered silhouette. */
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_HULL, node, rg_v3(2.28f, 0.62f, 3.42f),
	     rg_v3(0.0f, 0.10f, 0.0f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(2.24f, 0.08f, 3.70f),
	     rg_v3(0.0f, -0.44f, 0.0f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_HULL, node, rg_v3(1.96f, 0.14f, 2.70f),
	     rg_v3(0.0f, 0.46f, 0.02f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(1.40f, 0.06f, 0.60f),
	     rg_v3(0.0f, 0.48f, -0.95f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_TRIM, node, rg_v3(0.20f, 0.05f, 2.50f),
	     rg_v3(0.0f, 0.535f, 0.05f));

	/* Nose: a wedge and the two lamp housings. */
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_HULL, node, rg_v3(1.94f, 0.36f, 0.46f),
	     rg_v3(0.0f, 0.14f, -1.66f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(2.02f, 0.12f, 0.18f),
	     rg_v3(0.0f, -0.02f, -1.84f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_EMISSIVE, node, rg_v3(0.30f, 0.16f, 0.06f),
	     rg_v3(-0.76f, 0.22f, -1.88f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_EMISSIVE, node, rg_v3(0.30f, 0.16f, 0.06f),
	     rg_v3(0.76f, 0.22f, -1.88f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(0.36f, 0.22f, 0.10f),
	     rg_v3(-0.76f, 0.22f, -1.84f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(0.36f, 0.22f, 0.10f),
	     rg_v3(0.76f, 0.22f, -1.84f));

	/* Rear: rack, spare canister, exhaust stack. */
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(1.92f, 0.38f, 0.62f),
	     rg_v3(0.0f, 0.48f, 1.30f));
	push_rotated(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node,
		     rg_v3(0.28f, 0.92f, 0.28f), rg_v3(-0.76f, 0.70f, 1.28f), sideways);
	push(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node, rg_v3(0.14f, 0.62f, 0.14f),
	     rg_v3(0.76f, 0.80f, 1.62f));

	/* Side pods double as the fenders over the middle wheels. */
	for (int side = -1; side <= 1; side += 2) {
		const float x = 1.10f * (float)side;

		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_HULL, node, rg_v3(0.36f, 0.50f, 3.00f),
		     rg_v3(x, 0.10f, 0.0f));
		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(0.62f, 0.09f, 1.05f),
		     rg_v3(x, 0.40f, -1.80f));
		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_PANEL, node, rg_v3(0.62f, 0.09f, 1.05f),
		     rg_v3(x, 0.40f, 1.80f));
		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_TRIM, node, rg_v3(0.05f, 0.14f, 2.40f),
		     rg_v3(x + 0.19f * (float)side, 0.14f, 0.0f));
		/* Headlight bars running along the pod's outer face. */
		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_EMISSIVE, node, rg_v3(0.05f, 0.06f, 0.90f),
		     rg_v3(x + 0.20f * (float)side, 0.34f, -0.30f));
	}

	/* Mast: post, gimbal, sensor head, glass lens and a beacon. */
	push(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node, rg_v3(0.15f, 0.92f, 0.15f),
	     rg_v3(0.0f, 0.94f, -1.18f));
	push(body, RG_ROVER_PRIM_SPHERE, RG_ROVER_MAT_ACTUATOR, node, rg_v3(0.22f, 0.22f, 0.22f),
	     rg_v3(0.0f, 1.36f, -1.18f));
	push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_HULL, node, rg_v3(0.52f, 0.30f, 0.36f),
	     rg_v3(0.0f, 1.44f, -1.22f));
	push_rotated(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_GLASS, node,
		     rg_v3(0.18f, 0.08f, 0.18f), rg_v3(0.0f, 1.44f, -1.40f), forward_face);
	push(body, RG_ROVER_PRIM_SPHERE, RG_ROVER_MAT_EMISSIVE, node, rg_v3(0.11f, 0.11f, 0.11f),
	     rg_v3(0.0f, 1.62f, -1.22f));

	/* Suspension arms: one stub shaft per hub, and a piston per side. */
	for (int i = 0; i < 6; ++i) {
		const rg_vec3 hub = g_axle_offsets[i];
		const float inner_x = hub.x * 0.86f;

		push_rotated(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node,
			     rg_v3(0.12f, 0.34f, 0.12f), rg_v3(inner_x, hub.y, hub.z), sideways);
	}
}

static void build_wheel(rg_rover_body *body, rg_rover_node node)
{
	const rg_quat axis_x = wheel_rotation();

	push_rotated(body, RG_ROVER_PRIM_TORUS, RG_ROVER_MAT_TYRE, node,
		     rg_v3(WHEEL_TYRE_MAJOR * 2.0f, WHEEL_TYRE_MINOR * 2.0f, 0.0f),
		     rg_v3(0.0f, 0.0f, 0.0f), axis_x);
	push_rotated(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node,
		     rg_v3(0.56f, 0.26f, 0.56f), rg_v3(0.0f, 0.0f, 0.0f), axis_x);
	push_rotated(body, RG_ROVER_PRIM_CYLINDER, RG_ROVER_MAT_ACTUATOR, node,
		     rg_v3(0.16f, 0.34f, 0.16f), rg_v3(0.0f, 0.0f, 0.0f), axis_x);
	/* Six bolt heads around the hub, so the wheel reads as turning. */
	for (int bolt = 0; bolt < 6; ++bolt) {
		const float angle = (float)bolt * RG_TAU / 6.0f;

		push(body, RG_ROVER_PRIM_BOX, RG_ROVER_MAT_TRIM, node, rg_v3(0.05f, 0.05f, 0.05f),
		     rg_v3(0.13f, 0.19f * cosf(angle), 0.19f * sinf(angle)));
	}
}

void rg_rover_body_build(rg_rover_body *body)
{
	static const rg_rover_node wheels[6] = {
		RG_ROVER_NODE_WHEEL_FRONT_LEFT, RG_ROVER_NODE_WHEEL_FRONT_RIGHT,
		RG_ROVER_NODE_WHEEL_MID_LEFT,	RG_ROVER_NODE_WHEEL_MID_RIGHT,
		RG_ROVER_NODE_WHEEL_REAR_LEFT,	RG_ROVER_NODE_WHEEL_REAR_RIGHT,
	};

	if (!body) {
		return;
	}
	memset(body, 0, sizeof(*body));
	build_chassis(body);
	for (int i = 0; i < 6; ++i) {
		build_wheel(body, wheels[i]);
	}
}

rg_vec3 rg_rover_body_node_offset(rg_rover_node node)
{
	if (node < RG_ROVER_NODE_WHEEL_FRONT_LEFT || node >= RG_ROVER_NODE_COUNT) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return g_axle_offsets[node - RG_ROVER_NODE_WHEEL_FRONT_LEFT];
}

float rg_rover_body_wheel_radius(void) { return WHEEL_RADIUS; }

float rg_rover_body_wheel_width(void) { return WHEEL_WIDTH; }

static rg_aabb part_bounds(const rg_rover_part *part)
{
	rg_vec3 half;
	rg_vec3 centre;

	switch (part->kind) {
	case RG_ROVER_PRIM_BOX:
		half = rg_v3_scale(part->size, 0.5f);
		break;
	case RG_ROVER_PRIM_SPHERE:
		half = rg_v3_splat(part->size.x * 0.5f);
		break;
	case RG_ROVER_PRIM_CYLINDER:
	case RG_ROVER_PRIM_CONE:
	case RG_ROVER_PRIM_CAPSULE: {
		const float radius = part->size.x * 0.5f;
		const float length = part->size.y * 0.5f;
		half = rg_v3(radius, length, radius);
		break;
	}
	case RG_ROVER_PRIM_TORUS: {
		const float major = part->size.x * 0.5f;
		const float minor = part->size.y * 0.5f;
		half = rg_v3(major + minor, minor, major + minor);
		break;
	}
	default:
		half = rg_v3_splat(0.0f);
		break;
	}

	/* A rotated part is measured by its turned extents, conservatively. */
	if (!(part->rotation.w == 1.0f && part->rotation.x == 0.0f && part->rotation.y == 0.0f &&
	      part->rotation.z == 0.0f)) {
		const rg_vec3 ax = rg_quat_rotate_vec3(part->rotation, rg_v3(half.x, 0.0f, 0.0f));
		const rg_vec3 ay = rg_quat_rotate_vec3(part->rotation, rg_v3(0.0f, half.y, 0.0f));
		const rg_vec3 az = rg_quat_rotate_vec3(part->rotation, rg_v3(0.0f, 0.0f, half.z));
		half = rg_v3(fabsf(ax.x) + fabsf(ay.x) + fabsf(az.x),
			     fabsf(ax.y) + fabsf(ay.y) + fabsf(az.y),
			     fabsf(ax.z) + fabsf(ay.z) + fabsf(az.z));
	}
	centre = part->offset;
	return rg_aabb_from_center_half(centre, half);
}

rg_aabb rg_rover_body_node_bounds(const rg_rover_body *body, rg_rover_node node)
{
	rg_aabb bounds = rg_aabb_empty();
	rg_vec3 offset;

	if (!body || node >= RG_ROVER_NODE_COUNT) {
		return bounds;
	}
	offset = rg_rover_body_node_offset(node);
	for (uint32_t i = 0; i < body->count; ++i) {
		rg_aabb part;

		if (body->parts[i].node != (uint8_t)node) {
			continue;
		}
		part = part_bounds(&body->parts[i]);
		part.min = rg_v3_add(part.min, offset);
		part.max = rg_v3_add(part.max, offset);
		bounds = rg_aabb_union(bounds, part);
	}
	return bounds;
}

rg_aabb rg_rover_body_bounds(const rg_rover_body *body)
{
	rg_aabb bounds = rg_aabb_empty();

	for (rg_rover_node node = RG_ROVER_NODE_CHASSIS; node < RG_ROVER_NODE_COUNT; ++node) {
		bounds = rg_aabb_union(bounds, rg_rover_body_node_bounds(body, node));
	}
	return bounds;
}

uint32_t rg_rover_body_material_count(const rg_rover_body *body, rg_rover_material material)
{
	uint32_t count = 0;

	if (!body) {
		return 0u;
	}
	for (uint32_t i = 0; i < body->count; ++i) {
		if (body->parts[i].material == material) {
			count += 1u;
		}
	}
	return count;
}

static bool primitive_of(const rg_rover_part *part, rg_primitive_desc *desc, rg_vec3 *scale)
{
	const float radius = part->size.x * 0.5f;

	memset(desc, 0, sizeof(*desc));
	*scale = rg_v3_splat(1.0f);

	switch (part->kind) {
	case RG_ROVER_PRIM_BOX:
		/* Unit cube, scaled to the part's full extents. */
		desc->kind = RG_PRIMITIVE_CUBE;
		desc->radius = 0.5f;
		desc->height = 1.0f;
		*scale = part->size;
		break;
	case RG_ROVER_PRIM_SPHERE:
		desc->kind = RG_PRIMITIVE_UV_SPHERE;
		desc->segments = 20u;
		desc->rings = 14u;
		desc->radius = radius;
		desc->height = radius * 2.0f;
		break;
	case RG_ROVER_PRIM_CYLINDER:
		desc->kind = RG_PRIMITIVE_CYLINDER;
		desc->segments = 24u;
		desc->radius = radius;
		desc->height = part->size.y;
		break;
	case RG_ROVER_PRIM_CONE:
		desc->kind = RG_PRIMITIVE_CONE;
		desc->segments = 24u;
		desc->radius = radius;
		desc->height = part->size.y;
		break;
	case RG_ROVER_PRIM_CAPSULE:
		desc->kind = RG_PRIMITIVE_CAPSULE;
		desc->segments = 20u;
		desc->rings = 6u;
		desc->radius = radius;
		desc->height = part->size.y;
		break;
	case RG_ROVER_PRIM_TORUS:
		desc->kind = RG_PRIMITIVE_TORUS;
		desc->segments = 32u;
		desc->rings = 16u;
		desc->radius = part->size.x * 0.5f;
		desc->height = part->size.y * 0.5f;
		break;
	default:
		return false;
	}
	return true;
}

static void place_vertex(const rg_rover_part *part, const rg_vec3 scale, const rg_vertex *src,
			 rg_vertex *dst)
{
	const rg_vec3 scaled = rg_v3(src->position.x * scale.x, src->position.y * scale.y,
				     src->position.z * scale.z);
	const rg_vec3 normal =
		rg_quat_rotate_vec3(part->rotation,
				    rg_v3(src->normal.x / (scale.x != 0.0f ? scale.x : 1.0f),
					  src->normal.y / (scale.y != 0.0f ? scale.y : 1.0f),
					  src->normal.z / (scale.z != 0.0f ? scale.z : 1.0f)));
	const rg_vec3 tangent = rg_quat_rotate_vec3(part->rotation, rg_v3(src->tangent.x, src->tangent.y,
									 src->tangent.z));

	dst->position = rg_v3_add(rg_quat_rotate_vec3(part->rotation, scaled), part->offset);
	dst->normal = rg_v3_normalize(normal);
	dst->uv = src->uv;
	dst->tangent = rg_v4(tangent.x, tangent.y, tangent.z, src->tangent.w);
}

bool rg_rover_body_node_mesh(const rg_rover_body *body, rg_rover_node node,
			     rg_mesh_data *out_data, rg_arena *arena, rg_arena *scratch)
{
	return rg_rover_body_node_mesh_material(body, node, 0xffffffffu, out_data, arena, scratch);
}

static bool wants(const rg_rover_body *body, uint32_t index, uint32_t material_mask)
{
	return (material_mask & RG_ROVER_MAT_BIT(body->parts[index].material)) != 0u;
}

bool rg_rover_body_node_mesh_material(const rg_rover_body *body, rg_rover_node node,
				      uint32_t material_mask, rg_mesh_data *out_data,
				      rg_arena *arena, rg_arena *scratch)
{
	rg_mesh_data scratch_mesh;
	uint32_t vertex_total = 0;
	uint32_t index_total = 0;
	uint32_t vertex_cursor = 0;
	uint32_t index_cursor = 0;
	rg_vec3 node_offset;

	if (!body || !out_data || !arena || !scratch || node >= RG_ROVER_NODE_COUNT) {
		return false;
	}
	memset(out_data, 0, sizeof(*out_data));
	if (body->per_node[node] == 0u) {
		return false;
	}

	/* First pass: measure, so the output is exactly as large as the geometry. */
	for (uint32_t i = 0; i < body->count; ++i) {
		rg_primitive_desc desc;
		rg_vec3 scale;

		if (body->parts[i].node != (uint8_t)node || !wants(body, i, material_mask)) {
			continue;
		}
		if (!primitive_of(&body->parts[i], &desc, &scale)) {
			return false;
		}
		rg_arena_reset(scratch);
		if (!rg_mesh_generate_primitive(&desc, &scratch_mesh, scratch)) {
			return false;
		}
		vertex_total += scratch_mesh.vertex_count;
		index_total += scratch_mesh.index_count;
	}

	if (vertex_total == 0u || index_total == 0u) {
		return false;
	}

	out_data->vertices = rg_arena_alloc(arena, sizeof(rg_vertex) * vertex_total, 16);
	out_data->indices = rg_arena_alloc(arena, sizeof(uint32_t) * index_total, 4);
	if (!out_data->vertices || !out_data->indices) {
		memset(out_data, 0, sizeof(*out_data));
		return false;
	}

	node_offset = rg_rover_body_node_offset(node);
	for (uint32_t i = 0; i < body->count; ++i) {
		rg_primitive_desc desc;
		rg_rover_part part;
		rg_vec3 scale;

		if (body->parts[i].node != (uint8_t)node || !wants(body, i, material_mask)) {
			continue;
		}
		part = body->parts[i];
		part.offset = rg_v3_add(part.offset, node_offset);
		if (!primitive_of(&part, &desc, &scale)) {
			return false;
		}
		rg_arena_reset(scratch);
		if (!rg_mesh_generate_primitive(&desc, &scratch_mesh, scratch)) {
			return false;
		}
		for (uint32_t v = 0; v < scratch_mesh.vertex_count; ++v) {
			place_vertex(&part, scale, &scratch_mesh.vertices[v],
				     &out_data->vertices[vertex_cursor + v]);
		}
		for (uint32_t k = 0; k < scratch_mesh.index_count; ++k) {
			out_data->indices[index_cursor + k] = scratch_mesh.indices[k] + vertex_cursor;
		}
		vertex_cursor += scratch_mesh.vertex_count;
		index_cursor += scratch_mesh.index_count;
	}

	out_data->vertex_count = vertex_cursor;
	out_data->index_count = index_cursor;
	rg_mesh_generate_tangents(out_data);

	{
		rg_aabb bounds = rg_aabb_empty();

		for (uint32_t v = 0; v < out_data->vertex_count; ++v) {
			bounds = rg_aabb_expand_point(bounds, out_data->vertices[v].position);
		}
		out_data->bounds.min = bounds.min;
		out_data->bounds.max = bounds.max;
		out_data->bounds.center = rg_v3_scale(rg_v3_add(bounds.min, bounds.max), 0.5f);
		out_data->bounds.radius = rg_v3_length(rg_v3_sub(bounds.max, out_data->bounds.center));
	}
	return true;
}
