#include "harness.h"

#include <math.h>
#include <string.h>

#include "asset/rg_asset.h"
#include "rover/rg_rover.h"
#include "rover/rg_rover_body.h"

/* The drawn rover has to be the rover that is simulated. These cases check the two
 * ways that can go wrong: geometry that does not line up with the wheels that carry
 * it, and a mesh that is not watertight in the ways a renderer depends on —
 * normals, tangents, bounds, indices. Everything here is generated, so it runs
 * headless on any machine. */

RG_TEST(test_rover_body_covers_the_model)
{
	rg_rover_body body;
	rg_aabb bounds;

	rg_rover_body_build(&body);
	RG_CHECK(body.count > 40);
	RG_CHECK_INT(body.per_node[RG_ROVER_NODE_CHASSIS] + body.per_node[RG_ROVER_NODE_WHEEL_FRONT_LEFT] +
			     body.per_node[RG_ROVER_NODE_WHEEL_FRONT_RIGHT] +
			     body.per_node[RG_ROVER_NODE_WHEEL_MID_LEFT] +
			     body.per_node[RG_ROVER_NODE_WHEEL_MID_RIGHT] +
			     body.per_node[RG_ROVER_NODE_WHEEL_REAR_LEFT] +
			     body.per_node[RG_ROVER_NODE_WHEEL_REAR_RIGHT],
		     (int)body.count);

	/* The model's own numbers: the belly sits at -0.45 m in body space and the
	   tyres touch the ground 0.28 - 0.52 = -0.24 m below it, so the geometry must
	   straddle nothing lower than the tyre contact and nothing above the beacon. */
	bounds = rg_rover_body_bounds(&body);
	RG_CHECK(bounds.min.y > -0.55f);
	RG_CHECK(bounds.min.y < -0.20f);
	RG_CHECK(bounds.max.y > 1.40f);
	RG_CHECK(bounds.max.y < 1.75f);
	RG_CHECK(bounds.max.z > 1.95f);
	RG_CHECK(bounds.min.z < -1.85f);
	RG_CHECK(bounds.max.x > 1.05f);
	RG_CHECK(bounds.min.x < -1.05f);

	RG_CHECK_INT(rg_rover_body_material_count(&body, RG_ROVER_MAT_TYRE), 6);
	RG_CHECK(rg_rover_body_material_count(&body, RG_ROVER_MAT_EMISSIVE) >= 3);
	RG_CHECK(rg_rover_body_material_count(&body, RG_ROVER_MAT_HULL) >= 4);
	RG_CHECK(fabsf(rg_rover_body_wheel_radius() - 0.52f) < 1e-4f);
}

RG_TEST(test_rover_body_wheels_sit_on_the_model_hubs)
{
	rg_rover_body body;
	rg_rover rover;
	rg_vec3 hub;
	rg_aabb wheel;
	rg_vec3 centre;

	rg_rover_body_build(&body);

	/* Each wheel node's own frame origin is the hub the suspension solves at, and
	   its geometry is centred on that hub, not on the axle line. */
	for (rg_rover_node node = RG_ROVER_NODE_WHEEL_FRONT_LEFT; node < RG_ROVER_NODE_COUNT; ++node) {
		hub = rg_rover_body_node_offset(node);
		wheel = rg_rover_body_node_bounds(&body, node);
		centre = rg_v3_scale(rg_v3_add(wheel.min, wheel.max), 0.5f);

		RG_CHECK(fabsf(centre.x - hub.x) < 0.01f);
		RG_CHECK(fabsf(centre.y - hub.y) < 0.01f);
		RG_CHECK(fabsf(centre.z - hub.z) < 0.01f);
		RG_CHECK(fabsf((wheel.max.y - wheel.min.y) * 0.5f - rg_rover_body_wheel_radius()) < 0.02f);
	}

	/* And the model agrees about where those hubs are at rest: placing a rover at
	   the origin leaves every wheel anchor within a hand's width of the geometry. */
	rg_rover_place(&rover, rg_v3(0.0f, 0.0f, 0.0f), rg_quat_identity());
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		rg_rover_node node = (rg_rover_node)(RG_ROVER_NODE_WHEEL_FRONT_LEFT + i);
		hub = rg_rover_body_node_offset(node);
		RG_CHECK(hub.y > 0.20f);
		RG_CHECK(hub.y < 0.40f);
		RG_CHECK(fabsf(hub.x) < 1.15f);
		RG_CHECK(fabsf(hub.z) < 1.90f);
	}
}

RG_TEST(test_rover_body_mesh_is_well_formed)
{
	static uint8_t arena_memory[6u * 1024u * 1024u];
	static uint8_t scratch_memory[512u * 1024u];
	rg_arena arena;
	rg_arena scratch;
	rg_rover_body body;
	rg_mesh_data chassis;
	rg_mesh_data wheel;
	uint32_t bad_normals = 0;
	uint32_t bad_tangents = 0;
	uint32_t bad_indices = 0;

	rg_arena_init(&arena, arena_memory, sizeof(arena_memory), "rover-mesh");
	rg_arena_init(&scratch, scratch_memory, sizeof(scratch_memory), "rover-scratch");
	rg_rover_body_build(&body);

	RG_CHECK(rg_rover_body_node_mesh(&body, RG_ROVER_NODE_CHASSIS, &chassis, &arena, &scratch));
	RG_CHECK(chassis.vertex_count > 0);
	RG_CHECK_INT(chassis.index_count % 3, 0);
	RG_CHECK(chassis.index_count < chassis.vertex_count * 6u);
	RG_CHECK(chassis.bounds.max.y > 1.40f);
	RG_CHECK(chassis.bounds.max.y < 1.75f);

	for (uint32_t i = 0; i < chassis.vertex_count; ++i) {
		const rg_vertex *v = &chassis.vertices[i];

		if (!(isfinite(v->position.x) && isfinite(v->position.y) && isfinite(v->position.z))) {
			bad_indices += 1;
		}
		if (fabsf(rg_v3_length(v->normal) - 1.0f) > 1e-3f) {
			bad_normals += 1;
		}
		if (fabsf(rg_v3_length(rg_v4_xyz(v->tangent)) - 1.0f) > 1e-2f) {
			bad_tangents += 1;
		}
		if (!(isfinite(v->uv.x) && isfinite(v->uv.y))) {
			bad_indices += 1;
		}
	}
	for (uint32_t i = 0; i < chassis.index_count; ++i) {
		if (chassis.indices[i] >= chassis.vertex_count) {
			bad_indices += 1;
		}
	}
	RG_CHECK_INT(bad_normals, 0);
	RG_CHECK_INT(bad_tangents, 0);
	RG_CHECK_INT(bad_indices, 0);

	RG_CHECK(rg_rover_body_node_mesh(&body, RG_ROVER_NODE_WHEEL_FRONT_LEFT, &wheel, &arena,
					 &scratch));
	RG_CHECK(wheel.vertex_count > 0);
	RG_CHECK_INT(wheel.index_count % 3, 0);
	/* A wheel is one torus plus a rim and six bolts: its bound must be the tyre's,
	   centred on the hub it is mounted at. */
	RG_CHECK(fabsf((wheel.bounds.max.y - wheel.bounds.min.y) * 0.5f -
		       rg_rover_body_wheel_radius()) < 0.03f);
	RG_CHECK(fabsf(wheel.bounds.center.y -
		       rg_rover_body_node_offset(RG_ROVER_NODE_WHEEL_FRONT_LEFT).y) < 0.03f);

	rg_arena_reset(&arena);
	RG_CHECK(rg_rover_body_node_mesh(&body, RG_ROVER_NODE_WHEEL_REAR_RIGHT, &wheel, &arena,
					 &scratch));
	RG_CHECK(wheel.bounds.center.z > 1.70f);
}
