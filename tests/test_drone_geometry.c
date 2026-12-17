#include <math.h>
#include <string.h>

#include "harness.h"
#include "tests.h"

#include "drone/rg_drone.h"

/* Nothing on a rotor may sit further out than the swept disc the geometry builder
   uses for its bounds, or the parts and the cull record disagree. */
#define RG_DRONE_BLADE_REACH_LIMIT 0.20f

#define RG_NEAR(a, b) RG_CHECK(fabsf((a) - (b)) < 1e-4f)

static void make_drone(rg_drone *drone, rg_drone_module_mask modules)
{
	rg_drone_config config = rg_drone_config_default();

	rg_drone_init(drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	rg_drone_set_modules(drone, modules);
}

static void set_rotors(rg_drone *drone, float fl, float fr, float rl, float rr)
{
	drone->state.rotor[0] = fl;
	drone->state.rotor[1] = fr;
	drone->state.rotor[2] = rl;
	drone->state.rotor[3] = rr;
}

static int part_count_with_camera(const rg_drone_geometry *geometry, int camera)
{
	int count = 0;
	int index;

	for (index = 0; index < geometry->count; ++index) {
		if ((int)geometry->parts[index].camera_index == camera) {
			count++;
		}
	}
	return count;
}

static int part_count_requiring(const rg_drone_geometry *geometry, rg_drone_module_mask module)
{
	int count = 0;
	int index;

	for (index = 0; index < geometry->count; ++index) {
		if ((geometry->parts[index].requires & module) == module) {
			count++;
		}
	}
	return count;
}

/* Every part is emitted with its primitive centred on the transform's position, so
   the centre is the one point the bounds must contain for the drawn machine to be
   inside them. */
static void check_centres_inside(const rg_drone_geometry *geometry)
{
	int index;

	for (index = 0; index < geometry->count; ++index) {
		RG_CHECK(rg_aabb_contains_point(geometry->bounds,
						geometry->parts[index].transform.position));
	}
}

RG_TEST(test_drone_geometry_module_states)
{
	rg_drone drone;
	rg_drone_geometry bare;
	rg_drone_geometry with_scanner;
	rg_drone_geometry with_turret;
	rg_drone_geometry with_both;
	rg_drone_geometry again;
	int index;

	make_drone(&drone, RG_DRONE_MODULE_NONE);
	rg_drone_geometry_build(&drone, &bare);
	make_drone(&drone, RG_DRONE_MODULE_SCANNER);
	rg_drone_geometry_build(&drone, &with_scanner);
	make_drone(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_geometry_build(&drone, &with_turret);
	make_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	rg_drone_geometry_build(&drone, &with_both);

	/* The airframe alone is a shell, arms, props, gear, cameras and lamps; the
	   modules only add to it. */
	RG_CHECK_INT(bare.count > 0, 1);
	RG_CHECK_INT(with_scanner.count > bare.count, 1);
	RG_CHECK_INT(with_turret.count > bare.count, 1);
	RG_CHECK_INT(with_both.count > with_scanner.count, 1);
	RG_CHECK_INT(with_both.count > with_turret.count, 1);
	RG_CHECK_INT(with_both.count <= RG_DRONE_MAX_PARTS, 1);

	/* Each slot contributes its own parts and nothing else, so the two modules do
	   not double count. */
	RG_CHECK_INT(with_both.count - bare.count,
		     (with_scanner.count - bare.count) + (with_turret.count - bare.count));
	RG_CHECK_INT(part_count_requiring(&with_scanner, RG_DRONE_MODULE_SCANNER) > 0, 1);
	RG_CHECK_INT(part_count_requiring(&with_scanner, RG_DRONE_MODULE_TURRET), 0);
	RG_CHECK_INT(part_count_requiring(&with_turret, RG_DRONE_MODULE_TURRET) > 0, 1);
	RG_CHECK_INT(part_count_requiring(&with_turret, RG_DRONE_MODULE_SCANNER), 0);

	/* A bare airframe has no module hardware: no gated parts, and the hard points
	   that describe that hardware report the origin. */
	for (index = 0; index < bare.count; ++index) {
		RG_CHECK_INT(bare.parts[index].requires, RG_DRONE_MODULE_NONE);
	}
	RG_CHECK_INT(part_count_requiring(&with_both, RG_DRONE_MODULE_SCANNER) +
			     part_count_requiring(&with_both, RG_DRONE_MODULE_TURRET) ==
		     with_both.count - bare.count,
	     1);
	RG_NEAR(bare.muzzle.x, 0.0f);
	RG_NEAR(bare.muzzle.y, 0.0f);
	RG_NEAR(bare.muzzle.z, 0.0f);
	RG_NEAR(bare.scanner_lens.x, 0.0f);
	RG_NEAR(bare.scanner_lens.y, 0.0f);
	RG_NEAR(bare.scanner_lens.z, 0.0f);

	/* The props and hull exist in every state, so the count of camera hardware is
	   module independent: all four feeds are always fitted. */
	RG_CHECK_INT(part_count_with_camera(&bare, (int)RG_DRONE_CAMERA_FORWARD) > 0, 1);
	RG_CHECK_INT(part_count_with_camera(&bare, (int)RG_DRONE_CAMERA_BACK) > 0, 1);
	RG_CHECK_INT(part_count_with_camera(&bare, (int)RG_DRONE_CAMERA_LEFT) > 0, 1);
	RG_CHECK_INT(part_count_with_camera(&bare, (int)RG_DRONE_CAMERA_RIGHT) > 0, 1);

	check_centres_inside(&bare);
	check_centres_inside(&with_scanner);
	check_centres_inside(&with_turret);
	check_centres_inside(&with_both);

	/* The scanner stands on the hull's top plate and the turret hangs under it, so
	   the scanner raises the box and nothing lowers it; the turret fits inside the
	   skid envelope the bare drone already sets. */
	RG_CHECK(with_scanner.bounds.max.y > bare.bounds.max.y);
	RG_CHECK(with_both.bounds.max.y > bare.bounds.max.y);
	RG_CHECK(with_turret.bounds.min.y <= bare.bounds.min.y + 1e-4f);
	RG_CHECK(with_scanner.bounds.min.x <= bare.bounds.min.x + 1e-4f);
	RG_CHECK(with_scanner.bounds.max.x >= bare.bounds.max.x - 1e-4f);
	RG_CHECK(with_both.bounds.min.z <= bare.bounds.min.z + 1e-4f);
	RG_CHECK(with_both.bounds.max.z >= bare.bounds.max.z - 1e-4f);

	/* Same input, same part list, byte for byte. */
	make_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	rg_drone_geometry_build(&drone, &again);
	RG_CHECK(memcmp(&again, &with_both, sizeof(again)) == 0);
}

RG_TEST(test_drone_geometry_reports_hardpoints)
{
	rg_drone drone;
	rg_drone_geometry with_both;
	rg_drone_geometry bare;
	rg_drone_config config = rg_drone_config_default();
	int index;

	make_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	rg_drone_geometry_build(&drone, &with_both);

	/* Hubs on the configured square: front-left, front-right, rear-left,
	   rear-right with front along -Z. */
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		float right = (index & 1) ? 1.0f : -1.0f;
		float front = index < 2 ? -1.0f : 1.0f;

		RG_NEAR(with_both.rotor_hubs[index].x, right * config.rotor_arm);
		RG_NEAR(with_both.rotor_hubs[index].y, config.rotor_height);
		RG_NEAR(with_both.rotor_hubs[index].z, front * config.rotor_arm);
		RG_CHECK_INT(with_both.rotor_hubs[index].y > 0.0f, 1);
	}
	RG_NEAR(with_both.rotor_hubs[0].x, -with_both.rotor_hubs[1].x);
	RG_NEAR(with_both.rotor_hubs[0].z, with_both.rotor_hubs[1].z);
	RG_NEAR(with_both.rotor_hubs[0].x, with_both.rotor_hubs[2].x);
	RG_NEAR(with_both.rotor_hubs[0].z, -with_both.rotor_hubs[2].z);
	RG_NEAR(with_both.rotor_hubs[3].x, -with_both.rotor_hubs[0].x);
	RG_NEAR(with_both.rotor_hubs[3].z, -with_both.rotor_hubs[0].z);

	/* Hard points the adapters fire and scan from. The exact offsets are the part
	   list's business; what must hold is that the muzzle is forward of and below the
	   yoke, the lens is ahead of the drum's centre, and both are on the centreline. */
	RG_NEAR(with_both.muzzle.x, config.turret_mount.x);
	RG_NEAR(with_both.muzzle.y, config.turret_mount.y);
	RG_CHECK(with_both.muzzle.z < config.turret_mount.z - 0.25f);
	RG_NEAR(with_both.scanner_lens.x, config.scanner_mount.x);
	RG_NEAR(with_both.scanner_lens.y, config.scanner_mount.y);
	RG_CHECK(with_both.scanner_lens.z < config.scanner_mount.z - 0.05f);

	/* And the drawn hard points agree with the ones the modules fire and scan from,
	   which is the invariant that stops a ray starting inside the drone's own hull. */
	{
		rg_vec3 fired;
		rg_vec3 scanned;

		RG_CHECK(rg_drone_turret_muzzle(&drone, &fired, NULL));
		drone.state.orientation = rg_quat_identity();
		RG_CHECK(rg_drone_turret_muzzle(&drone, &fired, NULL));
		RG_CHECK(rg_v3_distance(fired, with_both.muzzle) < 0.02f);
		RG_CHECK(rg_drone_scanner_lens(&drone, &scanned, NULL));
		RG_CHECK(rg_v3_distance(scanned, with_both.scanner_lens) < 0.02f);
	}
	RG_CHECK(rg_aabb_contains_point(with_both.bounds, with_both.muzzle));
	RG_CHECK(rg_aabb_contains_point(with_both.bounds, with_both.scanner_lens));

	/* Without the module the hard point is meaningless, so it reports the origin
	   and the part list carries nothing at all for it. */
	make_drone(&drone, RG_DRONE_MODULE_NONE);
	rg_drone_geometry_build(&drone, &bare);
	RG_NEAR(bare.muzzle.x, 0.0f);
	RG_NEAR(bare.muzzle.y, 0.0f);
	RG_NEAR(bare.muzzle.z, 0.0f);
	RG_NEAR(bare.scanner_lens.x, 0.0f);
	RG_NEAR(bare.scanner_lens.y, 0.0f);
	RG_NEAR(bare.scanner_lens.z, 0.0f);

	/* Four feeds, four directions: each lens sits on its mount's boresight, and no
	   two boresights point the same way. */
	for (index = 0; index < RG_DRONE_CAMERA_COUNT; ++index) {
		rg_vec3 offset = rg_v3_sub(with_both.camera_lens[index], rg_drone_camera_mount[index]);
		rg_vec3 direction = rg_v3_normalize(offset);
		int other;

		RG_CHECK(rg_v3_length(offset) > 0.01f);
		RG_NEAR(rg_v3_dot(direction, rg_drone_camera_boresight[index]), 1.0f);
		RG_CHECK(part_count_with_camera(&with_both, index) >= 2);

		for (other = index + 1; other < RG_DRONE_CAMERA_COUNT; ++other) {
			RG_CHECK(rg_v3_dot(rg_drone_camera_boresight[index],
					   rg_drone_camera_boresight[other]) < 0.5f);
		}
	}

	/* A lens quad rings the mount, 0.028 m out: half the pod plus half the disc. */
	RG_NEAR(rg_v3_distance(with_both.camera_lens[0], rg_drone_camera_mount[0]), 0.028f);

	/* Every rotor-tagged part belongs to its own hub: same material, above the motor
	   bell, and inside the blade disc so the renderer's spin turns it about the hub
	   axis without flinging it away from the rotor. A blade is three pieces now - an
	   inboard section, a tapered outboard one and the root shank - and there are two
	   blades per hub, so six parts per rotor and none of them elsewhere. */
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		int blades = 0;
		int part;

		for (part = 0; part < with_both.count; ++part) {
			const rg_drone_part *blade = &with_both.parts[part];
			rg_vec3 offset;

			if ((int)blade->rotor != index) {
				continue;
			}
			blades++;
			RG_CHECK_INT(blade->material, RG_DRONE_MATERIAL_ROTOR);

			offset = rg_v3_sub(blade->transform.position, with_both.rotor_hubs[index]);
			RG_CHECK(offset.y > 0.0f);
			RG_CHECK(sqrtf(offset.x * offset.x + offset.z * offset.z) <
				 RG_DRONE_BLADE_REACH_LIMIT);
		}
		/* Per hub: two blades, each a root shank plus an inboard span section and
		   two outboard ones that taper, thin and wash out toward the tip. The
		   count is part accounting, not the bar: what has to hold is that every
		   part is rotor material, sits above its hub and stays inside the reach
		   limit, which the checks above already assert. */
		RG_CHECK_INT(blades, 8);
	}
	for (index = 0; index < with_both.count; ++index) {
		int rotor = (int)with_both.parts[index].rotor;

		RG_CHECK_INT(rotor < RG_DRONE_ROTOR_COUNT, 1);
		RG_CHECK_INT(rotor >= -1, 1);
	}
}

RG_TEST(test_drone_audio_rises_with_throttle)
{
	rg_drone drone;
	rg_drone_audio idle;
	rg_drone_audio full;
	rg_drone_audio even;
	rg_drone_audio uneven;
	rg_drone_input input;
	int step;

	make_drone(&drone, RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);

	set_rotors(&drone, 0.0f, 0.0f, 0.0f, 0.0f);
	rg_drone_audio_params(&drone, &idle);
	set_rotors(&drone, 1.0f, 1.0f, 1.0f, 1.0f);
	rg_drone_audio_params(&drone, &full);

	RG_NEAR(idle.fundamental, 40.0f);
	RG_NEAR(full.fundamental, 220.0f);
	RG_NEAR(idle.amplitude, 0.15f);
	RG_NEAR(full.amplitude, 1.0f);
	RG_NEAR(idle.rotor_mean, 0.0f);
	RG_NEAR(full.rotor_mean, 1.0f);
	RG_CHECK(full.fundamental > idle.fundamental);
	RG_CHECK(full.amplitude > idle.amplitude);
	RG_CHECK(full.rotor_mean > idle.rotor_mean);

	/* Four rotors at one speed are a clean tone: nothing beats, so no roughness. */
	set_rotors(&drone, 0.5f, 0.5f, 0.5f, 0.5f);
	rg_drone_audio_params(&drone, &even);
	RG_NEAR(even.roughness, 0.0f);
	RG_NEAR(even.rotor_mean, 0.5f);
	RG_NEAR(even.fundamental, 130.0f);

	/* Differential throttles are what a quad sounds like when it is working, so the
	   spread between the loudest and quietest rotor is the roughness. */
	set_rotors(&drone, 0.2f, 0.4f, 0.6f, 0.8f);
	rg_drone_audio_params(&drone, &uneven);
	RG_CHECK(uneven.roughness > 0.0f);
	RG_NEAR(uneven.roughness, 0.6f);
	RG_NEAR(uneven.rotor_mean, 0.5f);

	/* Position and velocity are the state's, for the mixer's attenuation and
	   doppler. */
	drone.state.position = rg_v3(12.0f, -3.5f, 40.0f);
	drone.state.velocity = rg_v3(-4.0f, 1.5f, 2.0f);
	rg_drone_audio_params(&drone, &uneven);
	RG_NEAR(uneven.position.x, 12.0f);
	RG_NEAR(uneven.position.y, -3.5f);
	RG_NEAR(uneven.position.z, 40.0f);
	RG_NEAR(uneven.velocity.x, -4.0f);
	RG_NEAR(uneven.velocity.y, 1.5f);
	RG_NEAR(uneven.velocity.z, 2.0f);

	/* And the parameters follow the flight model rather than only the raw state: a
	   minute of throttle spins the rotors up and the voice with them. */
	make_drone(&drone, RG_DRONE_MODULE_NONE);
	input = rg_drone_input_hover(&drone);
	input.collective = 1.0f;
	for (step = 0; step < 60; ++step) {
		rg_drone_step(&drone, &input, 1.0f / 60.0f);
	}
	rg_drone_audio_params(&drone, &full);
	RG_CHECK(full.rotor_mean > 0.5f);
	RG_CHECK(full.fundamental > 40.0f);
}
