#include "harness.h"

#include <math.h>
#include <string.h>

#include "asset/rg_asset.h"
#include "rover/rg_rover_phys.h"

/* The binding's whole purpose is that the rover's probes and the rest of the game
 * see one world. These cases drive the model through a real rg_phys_world over the
 * procedural terrain height field and check what only matters when the two layers
 * are wired together: the wheels find the ground the physics layer knows about, the
 * chassis is a body other things can hit but the rover's own rays pass through, and
 * driving still does not sink or fly. */

static rg_terrain_params test_terrain(uint32_t seed)
{
	rg_terrain_params params;

	memset(&params, 0, sizeof(params));
	params.seed = seed;
	params.amplitude = 7.5f;
	params.frequency = 0.0035f;
	params.octaves = 5;
	params.ridged_mix = 0.35f;
	params.warp = 0.6f;
	params.base_height = 0.0f;
	return params;
}

static bool terrain_at(void *user, float x, float z, float *out_height, rg_vec3 *out_normal)
{
	const rg_terrain_params *params = user;

	if (!params) {
		return false;
	}
	if (out_height) {
		*out_height = rg_terrain_height(params, x, z);
	}
	if (out_normal) {
		*out_normal = rg_terrain_normal(params, x, z);
	}
	return true;
}

static bool make_world(rg_phys_world **world, rg_terrain_params *params)
{
	rg_phys_config config;

	memset(&config, 0, sizeof(config));
	config.max_bodies = 64;
	config.cell_size = 8;
	config.hash_size = 4096;
	config.gravity = rg_v3(0.0f, -9.81f, 0.0f);
	if (!rg_phys_world_create(world, &config)) {
		return false;
	}
	rg_phys_set_terrain(*world, terrain_at, params);
	return true;
}

RG_TEST(test_rover_phys_binds_and_probes_the_terrain)
{
	rg_terrain_params params = test_terrain(1234u);
	rg_phys_world *world = NULL;
	rg_rover_phys bridge;
	rg_rover_hit hit;
	rg_vec3 start;

	RG_CHECK(make_world(&world, &params));
	start = rg_v3(40.0f, 0.0f, -60.0f);
	start.y = rg_terrain_height(&params, start.x, start.z) + 2.0f;

	RG_CHECK(rg_rover_phys_bind(&bridge, world, start, rg_quat_identity()));
	RG_CHECK(bridge.body != RG_BODY_NONE);
	RG_CHECK(bridge.query.raycast != NULL);
	RG_CHECK_INT(rg_phys_body_count(world), 1);

	RG_CHECK(bridge.query.raycast(bridge.query.user, rg_v3(start.x, start.y, start.z),
				      rg_v3(0.0f, -1.0f, 0.0f), 6.0f, &hit));
	RG_CHECK(hit.hit);
	RG_CHECK(fabsf(hit.point.y - rg_terrain_height(&params, start.x, start.z)) < 0.05f);
	RG_CHECK(hit.normal.y > 0.0f);
	RG_CHECK(hit.distance > 1.0f);
	RG_CHECK(hit.distance < 3.0f);
	RG_CHECK_INT(hit.ground.surface, rg_rover_ground_default(hit.point, hit.normal).surface);

	rg_rover_phys_unbind(&bridge);
	RG_CHECK_INT(bridge.body, RG_BODY_NONE);
	RG_CHECK_INT(rg_phys_body_count(world), 0);
	rg_phys_world_destroy(world);
}

RG_TEST(test_rover_phys_probe_skips_its_own_chassis)
{
	rg_terrain_params params = test_terrain(99u);
	rg_phys_world *world = NULL;
	rg_rover_phys bridge;
	rg_phys_hit raw;
	rg_rover_hit hit;
	rg_vec3 start;
	rg_ray down;

	RG_CHECK(make_world(&world, &params));
	start = rg_v3(-25.0f, 0.0f, 15.0f);
	start.y = rg_terrain_height(&params, start.x, start.z) + 1.2f;
	RG_CHECK(rg_rover_phys_bind(&bridge, world, start, rg_quat_identity()));

	/* The chassis is a body for everyone else: a ray from well above the rover
	   stops at the box rather than reaching the ground. */
	down.origin = rg_v3(start.x, start.y + 6.0f, start.z);
	down.direction = rg_v3(0.0f, -1.0f, 0.0f);
	RG_CHECK(rg_phys_raycast(world, down, 30.0f, 0xffffffffu, &raw));
	RG_CHECK(raw.body == bridge.body);

	/* The rover's own wheel ray starts inside that box and has to reach the ground
	   underneath it, which is why the probe mask exists. */
	RG_CHECK(bridge.query.raycast(bridge.query.user, down.origin, down.direction, 30.0f, &hit));
	RG_CHECK(hit.hit);
	RG_CHECK(hit.point.y < start.y);
	RG_CHECK(raw.distance < 6.5f);

	rg_rover_phys_unbind(&bridge);
	rg_phys_world_destroy(world);
}

RG_TEST(test_rover_phys_sync_publishes_the_pose)
{
	rg_terrain_params params = test_terrain(7u);
	rg_phys_world *world = NULL;
	rg_rover_phys bridge;
	rg_phys_body_state state;
	rg_rover rover;
	rg_vec3 placed;

	RG_CHECK(make_world(&world, &params));
	placed = rg_v3(10.0f, rg_terrain_height(&params, 10.0f, 10.0f) + 1.0f, 10.0f);
	RG_CHECK(rg_rover_phys_bind(&bridge, world, placed, rg_quat_identity()));

	rg_rover_place(&rover, rg_v3(30.0f, rg_terrain_height(&params, 30.0f, 30.0f) + 1.5f, 30.0f),
		       rg_quat_identity());
	rg_rover_phys_sync(&bridge, &rover);

	RG_CHECK(rg_phys_state(world, bridge.body, &state));
	RG_CHECK(fabsf(state.position.x - rover.position.x) < 0.01f);
	RG_CHECK(fabsf(state.position.z - rover.position.z) < 0.01f);
	RG_CHECK(fabsf(state.position.y - (rover.position.y + RG_ROVER_PHYS_CENTER_Y)) < 0.01f);

	rg_rover_phys_unbind(&bridge);
	rg_phys_world_destroy(world);
}

RG_TEST(test_rover_phys_drives_across_the_terrain)
{
	rg_terrain_params params = test_terrain(2024u);
	rg_phys_world *world = NULL;
	rg_rover_phys bridge;
	rg_rover rover;
	rg_rover_controls controls;
	rg_vec3 start;
	rg_vec3 travelled;
	float floor_clearance = 1e9f;
	float ceiling_clearance = -1e9f;
	int airborne_ticks = 0;

	RG_CHECK(make_world(&world, &params));

	start = rg_v3(0.0f, 0.0f, 0.0f);
	start.y = rg_terrain_height(&params, 0.0f, 0.0f) + 1.0f;
	rg_rover_place(&rover, start, rg_quat_identity());
	RG_CHECK(rg_rover_phys_bind(&bridge, world, rover.position, rover.orientation));

	memset(&controls, 0, sizeof(controls));
	controls.throttle = 1.0f;

	for (int tick = 0; tick < 600; ++tick) {
		const float clearance =
			rover.position.y - rg_terrain_height(&params, rover.position.x,
							    rover.position.z);

		rg_rover_step(&rover, &bridge.query, &controls, 1.0f / 60.0f);
		rg_rover_phys_sync(&bridge, &rover);
		RG_CHECK(isfinite(rover.position.x) && isfinite(rover.position.y) &&
			 isfinite(rover.position.z));

		if (clearance < floor_clearance) {
			floor_clearance = clearance;
		}
		if (clearance > ceiling_clearance) {
			ceiling_clearance = clearance;
		}
		if (rover.grounded_wheels == 0) {
			airborne_ticks += 1;
		}
	}

	travelled = rg_v3_sub(rover.position, start);

	/* It moved under its own power, it stayed on the map, it never sank through
	   the surface and it never launched off a crest. */
	RG_CHECK(rg_v3_length(travelled) > 20.0f);
	RG_CHECK(floor_clearance > -0.60f);
	RG_CHECK(ceiling_clearance < 1.60f);
	RG_CHECK(airborne_ticks < 30);
	printf("     rover drove %.1f m, clearance %.2f..%.2f m, %d airborne ticks\n",
	       rg_v3_length(travelled), floor_clearance, ceiling_clearance, airborne_ticks);

	rg_rover_phys_unbind(&bridge);
	rg_phys_world_destroy(world);
}
