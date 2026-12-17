#include <math.h>
#include <string.h>

#include "harness.h"
#include "tests.h"

#include "drone/rg_drone.h"
#include "drone/rg_drone_mesh.h"

/* The airframe's triangles, built headless: no device, no window. These tests check
 * that the part list becomes drawable geometry that the renderer can take nine
 * materials from, not that it looks good. */

static rg_vertex mesh_vertices[RG_DRONE_MESH_MAX_VERTICES];
static uint32_t mesh_indices[RG_DRONE_MESH_MAX_INDICES];
static rg_vertex mesh_vertex_reference[RG_DRONE_MESH_MAX_VERTICES];

static void mesh_drone(rg_drone *drone, rg_drone_module_mask modules, float rotor_angle)
{
	rg_drone_config config = rg_drone_config_default();
	int index;

	memset(drone, 0, sizeof(*drone));
	rg_drone_init(drone, &config, rg_v3(0.0f, 30.0f, 0.0f), 0.6f);
	rg_drone_set_modules(drone, modules);
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		drone->state.rotor_angle[index] = rotor_angle;
		drone->state.rotor[index] = 0.6f;
	}
}

static bool build(rg_drone *drone, rg_drone_mesh *mesh)
{
	return rg_drone_mesh_build(drone, mesh, mesh_vertices, RG_DRONE_MESH_MAX_VERTICES,
				   mesh_indices, RG_DRONE_MESH_MAX_INDICES);
}

void test_drone_mesh_builds_every_material_slot(void)
{
	rg_drone_module_mask states[4];
	uint32_t material;

	states[0] = RG_DRONE_MODULE_NONE;
	states[1] = RG_DRONE_MODULE_SCANNER;
	states[2] = RG_DRONE_MODULE_TURRET;
	states[3] = RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET;

	for (uint32_t state = 0; state < 4u; ++state) {
		rg_drone drone;
		rg_drone_mesh mesh;

		mesh_drone(&drone, states[state], 0.9f);
		RG_CHECK(build(&drone, &mesh));
		RG_CHECK(mesh.complete);
		RG_CHECK_INT(mesh.triangles, mesh.index_count / 3u);
		RG_CHECK(mesh.triangles > 400u);
		RG_CHECK(mesh.vertex_count < RG_DRONE_MESH_MAX_VERTICES);
		RG_CHECK(mesh.index_count < RG_DRONE_MESH_MAX_INDICES);

		/* Slots appear with the parts that need them - the emissive indicator only
		   exists on the scanner's antenna - but a slot never has indices without
		   vertices, and the shell, structure, rotors and rubber are always there. */
		for (material = 0; material < RG_DRONE_MATERIAL_COUNT; ++material) {
			const rg_drone_mesh_slot *slot = &mesh.slots[material];

			RG_CHECK_INT(slot->index_count % 3u, 0u);
			RG_CHECK((slot->vertex_count > 0u) == (slot->index_count > 0u));
			if (material == RG_DRONE_MATERIAL_HULL || material == RG_DRONE_MATERIAL_PAINT ||
			    material == RG_DRONE_MATERIAL_ARM || material == RG_DRONE_MATERIAL_ALLOY ||
			    material == RG_DRONE_MATERIAL_ROTOR || material == RG_DRONE_MATERIAL_RUBBER) {
				RG_CHECK(slot->vertex_count > 0u);
			}
		}

		if (state == 3u) {
			for (material = 0; material < RG_DRONE_MATERIAL_COUNT; ++material) {
				RG_CHECK(mesh.slots[material].vertex_count > 0u);
			}
		}

		/* A 0.62 m machine plus its blades: the bounding sphere spans the corners. */
		RG_CHECK(mesh.bounds.radius > 0.25f);
		RG_CHECK(mesh.bounds.radius < 1.0f);
		RG_CHECK(mesh.bounds.max.y > mesh.bounds.min.y);
	}
}

void test_drone_mesh_slots_are_contiguous_and_indices_are_local(void)
{
	rg_drone drone;
	rg_drone_mesh mesh;
	uint32_t expected_vertex = 0u;
	uint32_t expected_index = 0u;
	uint32_t material;

	mesh_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET, 1.7f);
	RG_CHECK(build(&drone, &mesh));

	for (material = 0; material < RG_DRONE_MATERIAL_COUNT; ++material) {
		const rg_drone_mesh_slot *slot = &mesh.slots[material];

		RG_CHECK_INT(slot->first_vertex, expected_vertex);
		RG_CHECK_INT(slot->first_index, expected_index);
		expected_vertex += slot->vertex_count;
		expected_index += slot->index_count;

		for (uint32_t index = 0; index < slot->index_count; ++index) {
			RG_CHECK(mesh_indices[slot->first_index + index] < slot->vertex_count);
		}
	}

	RG_CHECK_INT(expected_vertex, mesh.vertex_count);
	RG_CHECK_INT(expected_index, mesh.index_count);
}

void test_drone_mesh_normals_and_tangents_are_usable(void)
{
	rg_drone drone;
	rg_drone_mesh mesh;
	uint32_t index;

	mesh_drone(&drone, RG_DRONE_MODULE_NONE, 0.4f);
	RG_CHECK(build(&drone, &mesh));

	for (index = 0; index < mesh.vertex_count; ++index) {
		const rg_vertex *vertex = &mesh_vertices[index];
		float normal_length =
			sqrtf(vertex->normal.x * vertex->normal.x +
			      vertex->normal.y * vertex->normal.y +
			      vertex->normal.z * vertex->normal.z);
		float tangent_length =
			sqrtf(vertex->tangent.x * vertex->tangent.x +
			      vertex->tangent.y * vertex->tangent.y +
			      vertex->tangent.z * vertex->tangent.z);

		RG_CHECK(fabsf(normal_length - 1.0f) < 2e-3f);
		RG_CHECK(fabsf(tangent_length - 1.0f) < 2e-3f);
		RG_CHECK(fabsf(fabsf(vertex->tangent.w) - 1.0f) < 1e-3f);
		/* Normals and tangents must not collapse onto each other, or the shader's
		   bitangent is degenerate. */
		RG_CHECK(fabsf(vertex->normal.x * vertex->tangent.x +
			       vertex->normal.y * vertex->tangent.y +
			       vertex->normal.z * vertex->tangent.z) < 0.99f);
	}
}

void test_drone_mesh_rotor_spin_moves_only_the_blades(void)
{
	rg_drone drone;
	rg_drone_mesh still;
	rg_drone_mesh turned;
	const rg_drone_mesh_slot *hull;
	const rg_drone_mesh_slot *rotor;
	bool rotor_moved = false;

	mesh_drone(&drone, RG_DRONE_MODULE_NONE, 0.0f);
	RG_CHECK(build(&drone, &still));
	memcpy(mesh_vertex_reference, mesh_vertices, sizeof(mesh_vertex_reference));

	drone.state.rotor_angle[0] = 0.8f;
	drone.state.rotor_angle[1] = 0.8f;
	RG_CHECK(build(&drone, &turned));

	hull = &still.slots[RG_DRONE_MATERIAL_HULL];
	rotor = &still.slots[RG_DRONE_MATERIAL_ROTOR];
	RG_CHECK_INT(hull->vertex_count, turned.slots[RG_DRONE_MATERIAL_HULL].vertex_count);
	RG_CHECK_INT(rotor->vertex_count, turned.slots[RG_DRONE_MATERIAL_ROTOR].vertex_count);

	/* The shell is static geometry: spinning the rotors cannot move a hull vertex. */
	RG_CHECK(memcmp(&mesh_vertex_reference[hull->first_vertex],
			&mesh_vertices[hull->first_vertex],
			sizeof(rg_vertex) * hull->vertex_count) == 0);

	for (uint32_t index = 0; index < rotor->vertex_count; ++index) {
		const rg_vertex *before = &mesh_vertex_reference[rotor->first_vertex + index];
		const rg_vertex *after = &mesh_vertices[rotor->first_vertex + index];

		if (rg_v3_length(rg_v3_sub(before->position, after->position)) > 1e-4f) {
			rotor_moved = true;
			break;
		}
	}
	RG_CHECK(rotor_moved);
}

void test_drone_mesh_grows_with_the_modules(void)
{
	rg_drone drone;
	rg_drone_mesh none;
	rg_drone_mesh scanner;
	rg_drone_mesh turret;
	rg_drone_mesh both;

	mesh_drone(&drone, RG_DRONE_MODULE_NONE, 0.0f);
	RG_CHECK(build(&drone, &none));
	mesh_drone(&drone, RG_DRONE_MODULE_SCANNER, 0.0f);
	RG_CHECK(build(&drone, &scanner));
	mesh_drone(&drone, RG_DRONE_MODULE_TURRET, 0.0f);
	RG_CHECK(build(&drone, &turret));
	mesh_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET, 0.0f);
	RG_CHECK(build(&drone, &both));

	RG_CHECK(scanner.triangles > none.triangles);
	RG_CHECK(turret.triangles > none.triangles);
	RG_CHECK(both.triangles > scanner.triangles);
	RG_CHECK(both.triangles > turret.triangles);
	RG_CHECK_INT(both.triangles, scanner.triangles + turret.triangles - none.triangles);
}

void test_drone_mesh_is_deterministic_and_reports_a_short_buffer(void)
{
	rg_drone drone;
	rg_drone_mesh first;
	rg_drone_mesh second;
	rg_drone_mesh small;

	mesh_drone(&drone, RG_DRONE_MODULE_SCANNER, 2.1f);
	RG_CHECK(build(&drone, &first));
	memcpy(mesh_vertex_reference, mesh_vertices, sizeof(mesh_vertex_reference));
	RG_CHECK(build(&drone, &second));
	RG_CHECK_INT(first.vertex_count, second.vertex_count);
	RG_CHECK(memcmp(mesh_vertex_reference, mesh_vertices,
			sizeof(rg_vertex) * first.vertex_count) == 0);

	/* The triangles must occupy the same body-space box the part list declares, or the
	   transform pipeline has distorted the model. Blades at zero phase, so the part
	   boxes are exact. */
	{
		rg_drone still;
		rg_drone_geometry geometry;
		rg_drone_mesh built;

		mesh_drone(&still, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET, 0.0f);
		RG_CHECK(build(&still, &built));
		rg_drone_geometry_build(&still, &geometry);
		/* The geometry's own box encloses each rotor as a swept disc, so the triangles
		   sit inside it rather than filling it: containment is the invariant, and a
		   triangle outside that box would mean the transform pipeline moved something
		   the part list does not account for. */
		for (int axis = 0; axis < 3; ++axis) {
			float lo = axis == 0 ? built.bounds.min.x
					     : (axis == 1 ? built.bounds.min.y : built.bounds.min.z);
			float hi = axis == 0 ? built.bounds.max.x
					     : (axis == 1 ? built.bounds.max.y : built.bounds.max.z);
			float g_lo = axis == 0 ? geometry.bounds.min.x
					       : (axis == 1 ? geometry.bounds.min.y
							    : geometry.bounds.min.z);
			float g_hi = axis == 0 ? geometry.bounds.max.x
					       : (axis == 1 ? geometry.bounds.max.y
							    : geometry.bounds.max.z);

			RG_CHECK(lo > g_lo - 0.02f);
			RG_CHECK(hi < g_hi + 0.02f);
		}
	}

	/* A buffer too small for the airframe is refused, not silently truncated. */
	RG_CHECK(!rg_drone_mesh_build(&drone, &small, mesh_vertices, 64u, mesh_indices, 128u));
	RG_CHECK(!small.complete);
}
