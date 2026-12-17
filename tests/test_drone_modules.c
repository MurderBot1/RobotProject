#include "harness.h"

#include <math.h>

#include "drone/rg_drone.h"

#define STEP (1.0f / 60.0f)

static void fly(rg_drone *drone, rg_drone_input input, float seconds)
{
	int steps = (int)(seconds / STEP + 0.5f);

	for (int i = 0; i < steps; ++i) {
		rg_drone_step(drone, &input, STEP);
	}
}

/* A wall between the scanner and everything else. */
static bool blocked_view(void *user, rg_vec3 from, rg_vec3 to)
{
	(void)user;
	(void)from;
	(void)to;
	return true;
}

/* Drives the sweep to the requested angle, then scans. A sweep at sweep_rate covers
   at most half a fan per second, so a second of flight reaches any bearing. */
static int scan_at_bearing(rg_drone *drone, rg_drone_candidate *candidates, int count)
{
	int steps = (int)(2.0f / STEP);
	int found = 0;

	for (int i = 0; i < steps; ++i) {
		rg_drone_step(drone, NULL, STEP);
		found = rg_drone_scan(drone, candidates, count, NULL, NULL);
		if (found > 0) {
			return found;
		}
	}
	return found;
}

void test_drone_module_states_are_four(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();

	rg_drone_init(&drone, &config, rg_v3(0.0f, 30.0f, 0.0f), 0.0f);

	rg_drone_set_modules(&drone, RG_DRONE_MODULE_NONE);
	RG_CHECK(!drone.scanner.present);
	RG_CHECK(!drone.turret.present);
	RG_CHECK(!rg_drone_has_module(&drone, RG_DRONE_MODULE_SCANNER));

	rg_drone_set_modules(&drone, RG_DRONE_MODULE_SCANNER);
	RG_CHECK(drone.scanner.present);
	RG_CHECK(!drone.turret.present);
	RG_CHECK(rg_drone_has_module(&drone, RG_DRONE_MODULE_SCANNER));

	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	RG_CHECK(!drone.scanner.present);
	RG_CHECK(drone.turret.present);
	RG_CHECK(drone.turret.ammo > 0.0f);

	rg_drone_set_modules(&drone, RG_DRONE_MODULE_BOTH);
	RG_CHECK(drone.scanner.present);
	RG_CHECK(drone.turret.present);

	/* Removing a module takes its function with it, so a stale contact list cannot
	   keep painting the HUD. */
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_NONE);
	RG_CHECK_INT(drone.scanner.contact_count, 0);
	RG_CHECK(!drone.turret.has_target);
}

void test_drone_scanner_sweeps_and_reports(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_candidate candidates[2];
	float first_sweep;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_SCANNER);

	first_sweep = drone.scanner.sweep_angle;
	rg_drone_step(&drone, NULL, STEP);
	rg_drone_step(&drone, NULL, STEP);
	RG_CHECK(drone.scanner.sweep_angle != first_sweep);
	RG_CHECK(fabsf(drone.scanner.sweep_angle) <= config.scanner_half_angle + 1e-4f);

	/* Straight ahead, 30 m out and slightly below: dead centre of the fan. */
	candidates[0].id = 7u;
	candidates[0].position = rg_v3(0.0f, 15.0f, -30.0f);
	candidates[0].radius = 0.4f;
	candidates[0].hostile = false;

	RG_CHECK_INT(scan_at_bearing(&drone, candidates, 1), 1);
	RG_CHECK_INT(drone.scanner.contacts[0].id, 7u);
	RG_CHECK(drone.scanner.contacts[0].range > 29.0f);
	RG_CHECK(drone.scanner.contacts[0].range < 31.0f);
	RG_CHECK(fabsf(drone.scanner.contacts[0].bearing) < 0.1f);

	/* Behind the drone it must not see it, however long the fan sweeps. */
	candidates[0].position = rg_v3(0.0f, 15.0f, 30.0f);
	RG_CHECK_INT(scan_at_bearing(&drone, candidates, 1), 0);
	RG_CHECK_INT(drone.scanner.contact_count, 0);
}

void test_drone_scanner_respects_range_and_occlusion(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_candidate candidates[1];
	bool blocked = true;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_SCANNER);

	candidates[0].id = 1u;
	candidates[0].position = rg_v3(0.0f, 18.0f, -config.scanner_range - 20.0f);
	candidates[0].radius = 0.5f;
	candidates[0].hostile = true;
	RG_CHECK_INT(scan_at_bearing(&drone, candidates, 1), 0);

	candidates[0].position = rg_v3(0.0f, 18.0f, -40.0f);
	/* With line of sight it is seen; with the ray blocked it is not. */
	{
		int hits = 0;

		for (int i = 0; i < (int)(2.0f / STEP); ++i) {
			rg_drone_step(&drone, NULL, STEP);
			hits += rg_drone_scan(&drone, candidates, 1, NULL, NULL);
		}
		RG_CHECK(hits > 0);
	}
	{
		int hits = 0;

		for (int i = 0; i < (int)(2.0f / STEP); ++i) {
			rg_drone_step(&drone, NULL, STEP);
			hits += rg_drone_scan(&drone, candidates, 1, blocked_view, &blocked);
		}
		/* The callback ignores its user pointer and always reports blocked, which is
		   what a wall between the drone and the scientist looks like. */
		RG_CHECK(hits == 0);
	}
	RG_CHECK(rg_drone_scanner_lens(&drone, NULL, NULL));
}

void test_drone_scanner_reports_age(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_candidate candidates[1];
	float first_age = -1.0f;
	float last_age = 0.0f;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_SCANNER);

	candidates[0].id = 42u;
	candidates[0].position = rg_v3(0.0f, 20.0f, -25.0f);
	candidates[0].radius = 0.5f;
	candidates[0].hostile = false;

	for (int i = 0; i < (int)(3.0f / STEP); ++i) {
		rg_drone_step(&drone, NULL, STEP);
		if (rg_drone_scan(&drone, candidates, 1, NULL, NULL) > 0) {
			if (first_age < 0.0f) {
				first_age = drone.scanner.contacts[0].age;
				RG_CHECK(first_age < 0.1f);
			}
			last_age = drone.scanner.contacts[0].age;
		}
	}
	RG_CHECK(first_age >= 0.0f);
	RG_CHECK(last_age > 0.2f);
}

void test_drone_turret_aims_at_target(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;
	rg_vec3 target = rg_v3(35.0f, 26.0f, 0.0f);

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_turret_target(&drone, target, rg_v3(0.0f, 0.0f, 0.0f));
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 3.0f);

	/* Positive yaw turns left, so a target off the starboard bow needs negative yaw:
	   it is nearly abeam, hence close to a quarter turn. */
	RG_CHECK(drone.turret.yaw < -0.9f);
	RG_CHECK(drone.turret.yaw > -1.7f);
	RG_CHECK(drone.turret.on_target);
	RG_CHECK(fabsf(drone.turret.yaw_rate) < 0.05f);
}

void test_drone_turret_respects_arcs(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	/* Directly behind: outside the yaw arc, so the gimbal must stop at the limit
	   instead of winding round. */
	rg_drone_turret_target(&drone, rg_v3(0.0f, 20.0f, 40.0f), rg_v3(0.0f, 0.0f, 0.0f));
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 3.0f);

	RG_CHECK(fabsf(drone.turret.yaw) <= config.turret_yaw_limit + 1e-3f);
	RG_CHECK(fabsf(drone.turret.yaw) > config.turret_yaw_limit - 0.15f);
	RG_CHECK(!drone.turret.on_target);

	/* And straight up is outside the pitch arc. */
	rg_drone_turret_target(&drone, rg_v3(0.0f, 90.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f));
	fly(&drone, hover, 3.0f);
	RG_CHECK(drone.turret.pitch <= config.turret_pitch_max + 1e-3f);
	RG_CHECK(drone.turret.pitch >= config.turret_pitch_min - 1e-3f);
}

void test_drone_turret_fires_on_cadence(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;
	float ammo_before;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_turret_target(&drone, rg_v3(20.0f, 18.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f));
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 2.0f);

	ammo_before = drone.turret.ammo;
	rg_drone_turret_trigger(&drone, true);
	fly(&drone, hover, 1.0f);
	rg_drone_turret_trigger(&drone, false);
	fly(&drone, hover, 1.0f);

	{
		float expected = 1.0f / config.turret_fire_interval;

		RG_CHECK(drone.turret.shots > expected - 2.0f);
		RG_CHECK(drone.turret.shots < expected + 2.0f);
	}
	RG_CHECK(drone.turret.ammo < ammo_before);
	RG_CHECK(fabsf((ammo_before - drone.turret.ammo) - drone.turret.shots) < 1e-3f);
	RG_CHECK(drone.turret.last_shot_valid);
	RG_CHECK(rg_drone_turret_muzzle(&drone, NULL, NULL));
}

void test_drone_turret_recoil_moves_the_drone(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;
	rg_vec3 before;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_turret_target(&drone, rg_v3(0.0f, 20.0f, -20.0f), rg_v3(0.0f, 0.0f, 0.0f));
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 2.0f);

	before = drone.state.velocity;
	rg_drone_turret_trigger(&drone, true);
	fly(&drone, hover, 0.2f);
	rg_drone_turret_trigger(&drone, false);

	/* Firing throws the machine backwards; the recoil is a real impulse, not a
	   muzzle flash. */
	RG_CHECK(drone.state.velocity.z > before.z + 0.02f);
}

void test_drone_turret_requires_module(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_turret_target(&drone, rg_v3(10.0f, 20.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f));
	rg_drone_turret_trigger(&drone, true);
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 1.0f);

	RG_CHECK(!drone.turret.present);
	RG_CHECK(!rg_drone_turret_muzzle(&drone, NULL, NULL));
	RG_CHECK(drone.turret.ammo == 0.0f);
	RG_CHECK(drone.turret.shots == 0.0f);

	rg_drone_set_modules(&drone, RG_DRONE_MODULE_SCANNER);
	RG_CHECK(!rg_drone_turret_muzzle(&drone, NULL, NULL));
	RG_CHECK(rg_drone_scanner_lens(&drone, NULL, NULL));
}

void test_drone_turret_leads_a_moving_target(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;
	rg_vec3 target_velocity = rg_v3(0.0f, 0.0f, 12.0f);
	rg_vec3 target = rg_v3(-25.0f, 19.0f, 0.0f);
	rg_vec3 muzzle;
	rg_vec3 gun;
	rg_vec3 to_lead;
	rg_vec3 to_now;
	float lead_cos;
	float now_cos;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_turret_target(&drone, target, target_velocity);
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 3.0f);

	RG_CHECK(rg_drone_turret_muzzle(&drone, &muzzle, &gun));
	/* The gun must point where the target WILL be, not where it is: at 25 m and
	   850 m/s the flight time is 29 ms, so the lead is 0.35 m. Small, but it is the
	   difference between aiming at the target and aiming at the aim point. */
	{
		/* Lead by the actual flight time from the muzzle to the target, so the test
		   does not encode the barrel's length. */
		float range = rg_v3_distance(target, muzzle);
		float flight = range / config.turret_muzzle_speed;

		to_lead = rg_v3_normalize(
			rg_v3_sub(rg_v3_add(target, rg_v3_scale(target_velocity, flight)), muzzle));
	}
	to_now = rg_v3_normalize(rg_v3_sub(target, muzzle));
	lead_cos = rg_v3_dot(gun, to_lead);
	now_cos = rg_v3_dot(gun, to_now);
	RG_CHECK(lead_cos > 0.9999f);
	RG_CHECK(lead_cos >= now_cos);
	RG_CHECK(drone.turret.on_target);
}

void test_drone_turret_ammunition_runs_out(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input hover;
	float fired;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);
	rg_drone_set_modules(&drone, RG_DRONE_MODULE_TURRET);
	rg_drone_turret_target(&drone, rg_v3(0.0f, 20.0f, -30.0f), rg_v3(0.0f, 0.0f, 0.0f));
	hover = rg_drone_input_hover(&drone);
	fly(&drone, hover, 1.0f);

	drone.turret.ammo = 3.0f;
	drone.turret.shots = 0.0f;
	rg_drone_turret_trigger(&drone, true);
	fly(&drone, hover, 2.0f);
	fired = drone.turret.shots;

	RG_CHECK_INT((int)fired, 3);
	RG_CHECK(drone.turret.ammo == 0.0f);
	/* Empty and still holding the trigger: nothing more comes out. */
	fly(&drone, hover, 1.0f);
	RG_CHECK_INT((int)drone.turret.shots, 3);
	RG_CHECK(drone.turret.recoil == 0.0f);
}
