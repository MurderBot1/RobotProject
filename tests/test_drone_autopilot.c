#include "harness.h"

#include <math.h>

#include "drone/rg_drone.h"

#define STEP (1.0f / 60.0f)

/* The game only ever gives a drone the fixed tick, so the tests fly it the way
   the tick does. A NULL input is how a cockpit with nobody in it arrives. */
static void fly(rg_drone *drone, float seconds)
{
	int steps = (int)(seconds / STEP + 0.5f);

	for (int i = 0; i < steps; ++i) {
		rg_drone_step(drone, NULL, STEP);
	}
}

/* The horizontal miss, which is what the position loop owns; altitude has its own
   loop in the flight model. */
static float distance_xz(rg_vec3 a, rg_vec3 b)
{
	float dx = a.x - b.x;
	float dz = a.z - b.z;

	return sqrtf(dx * dx + dz * dz);
}

/* No test models the ground, so the last thing every case does is prove the
   machine is still flying a real trajectory rather than a NaN. */
static void check_finite(const rg_drone *drone)
{
	rg_vec3 p = drone->state.position;
	rg_vec3 v = drone->state.velocity;

	RG_CHECK(rg_isfinite_f(p.x) && rg_isfinite_f(p.y) && rg_isfinite_f(p.z));
	RG_CHECK(rg_isfinite_f(v.x) && rg_isfinite_f(v.y) && rg_isfinite_f(v.z));
}

RG_TEST(test_drone_autopilot_holds_station)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(10.0f, 60.0f, -4.0f);
	float worst = 0.0f;

	rg_drone_init(&drone, &config, anchor, 0.4f);
	rg_drone_autopilot_hold(&drone, anchor);

	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_HOLD);
	RG_CHECK(drone.autopilot.engaged);

	/* Two seconds of rotor spool-up first: a cold machine sags before the assist
	   catches it, and that is the flight model's business, not the autopilot's. */
	fly(&drone, 2.0f);
	for (int i = 0; i < 4 * 60; ++i) {
		rg_drone_step(&drone, NULL, STEP);
		if (rg_v3_distance(drone.state.position, anchor) > worst) {
			worst = rg_v3_distance(drone.state.position, anchor);
		}
	}

	RG_CHECK(worst < 0.25f);
	RG_CHECK(fabsf(drone.state.position.y - anchor.y) < 0.5f);
	RG_CHECK(rg_v3_length(drone.state.velocity) < 0.2f);
	RG_CHECK(drone.autopilot.engaged);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_converges_from_offset)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 60.0f, 0.0f);

	rg_drone_init(&drone, &config, rg_v3(anchor.x + 12.0f, anchor.y, anchor.z), 0.0f);
	rg_drone_autopilot_hold(&drone, anchor);

	/* Halfway it has to be closing, not orbiting the anchor. */
	fly(&drone, 4.0f);
	RG_CHECK(rg_v3_distance(drone.state.position, anchor) < 3.0f);

	/* The brief's capture: 12 s from 12 m, inside half a metre and below 0.3 m/s. */
	fly(&drone, 8.0f);
	RG_CHECK(rg_v3_distance(drone.state.position, anchor) < 0.5f);
	RG_CHECK(rg_v3_length(drone.state.velocity) < 0.3f);
	RG_CHECK(fabsf(drone.state.position.y - anchor.y) < 0.5f);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_hold_is_stable_in_wind)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 60.0f, 0.0f);
	float first_half = 0.0f;
	float second_half = 0.0f;

	rg_drone_init(&drone, &config, anchor, 0.0f);
	rg_drone_set_wind(&drone, rg_v3(9.0f, 0.0f, 0.0f));
	rg_drone_autopilot_hold(&drone, anchor);

	for (int i = 0; i < 10 * 60; ++i) {
		float error;

		rg_drone_step(&drone, NULL, STEP);
		error = distance_xz(drone.state.position, anchor);
		if (i < 5 * 60) {
			if (error > first_half) {
				first_half = error;
			}
		} else if (error > second_half) {
			second_half = error;
		}
	}

	RG_CHECK(first_half < 1.0f);
	RG_CHECK(second_half < 1.0f);
	/* The second half of the hold is quieter than the first: the loop is settling
	   into the wind, not hunting it. */
	RG_CHECK(second_half < first_half);
	RG_CHECK(rg_v3_distance(drone.state.position, anchor) < 0.5f);

	/* With heading 0 the wind is to the right of the nose, so holding station means
	   the right side is up and the thrust is leaning into it. */
	RG_CHECK(drone.input.roll > 0.1f);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_orbit_stays_on_the_circle)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 30.0f, 0.0f);
	float previous;
	float turned = 0.0f;
	float worst_radius = 0.0f;
	float worst_height = 0.0f;

	rg_drone_init(&drone, &config, rg_v3(12.0f, 38.0f, 0.0f), 0.0f);
	rg_drone_autopilot_orbit(&drone, anchor, 12.0f, 8.0f, 0.22f);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_ORBIT);

	previous = atan2f(drone.state.position.z - anchor.z, drone.state.position.x - anchor.x);
	for (int i = 0; i < 20 * 60; ++i) {
		float angle;
		float step;
		float dx;
		float dz;

		rg_drone_step(&drone, NULL, STEP);
		angle = atan2f(drone.state.position.z - anchor.z, drone.state.position.x - anchor.x);
		step = angle - previous;
		if (step > RG_PI) {
			step -= RG_TAU;
		}
		if (step < -RG_PI) {
			step += RG_TAU;
		}
		turned += step;
		previous = angle;

		dx = drone.state.position.x - anchor.x;
		dz = drone.state.position.z - anchor.z;
		if (i > 5 * 60) {
			if (fabsf(sqrtf(dx * dx + dz * dz) - 12.0f) > worst_radius) {
				worst_radius = fabsf(sqrtf(dx * dx + dz * dz) - 12.0f);
			}
			if (fabsf(drone.state.position.y - 38.0f) > worst_height) {
				worst_height = fabsf(drone.state.position.y - 38.0f);
			}
		}
	}

	RG_CHECK(worst_radius < 2.0f);
	RG_CHECK(worst_height < 1.0f);
	/* A lap takes 2 pi / 0.22 = 28.6 s, so 20 s is well over a radian and a half of
	   progress in either direction. */
	RG_CHECK(fabsf(turned) > 1.5f);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_ORBIT);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_follow_tracks_a_mover)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 target = rg_v3(0.0f, 30.0f, 0.0f);
	rg_vec3 velocity = rg_v3(0.0f, 0.0f, -4.0f);
	rg_vec3 offset = rg_v3(5.0f, 3.0f, 5.0f);
	float worst = 0.0f;

	rg_drone_init(&drone, &config, rg_v3(20.0f, 30.0f, 20.0f), 0.0f);

	/* The game re-issues the target every tick as it moves, which is also the test
	   that a repeated setter is a retarget and not a reset. */
	for (int i = 0; i < 20 * 60; ++i) {
		float error;

		target = rg_v3_add(target, rg_v3_scale(velocity, STEP));
		rg_drone_autopilot_follow(&drone, target, velocity, offset);
		rg_drone_step(&drone, NULL, STEP);

		if (i > 10 * 60) {
			error = rg_v3_distance(drone.state.position, rg_v3_add(target, offset));
			if (error > worst) {
				worst = error;
			}
		}
	}

	RG_CHECK(worst < 1.5f);
	RG_CHECK(rg_v3_distance(drone.state.position, rg_v3_add(target, offset)) < 1.5f);
	/* Tracking, not trailing: the drone is moving with the target. */
	RG_CHECK(fabsf(drone.state.velocity.z - velocity.z) < 1.0f);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_FOLLOW);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_return_switches_to_hold)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 home = rg_v3(0.0f, 40.0f, 0.0f);
	int switched = 0;
	float arrival = 0.0f;

	rg_drone_init(&drone, &config, rg_v3(35.0f, 40.0f, -20.0f), 0.5f);
	rg_drone_autopilot_set_home(&drone, home);
	rg_drone_autopilot_return(&drone);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_RETURN);

	for (int i = 0; i < 45 * 60 && !switched; ++i) {
		rg_drone_step(&drone, NULL, STEP);
		if (rg_drone_autopilot_mode_of(&drone) == RG_DRONE_AUTOPILOT_HOLD) {
			switched = 1;
			arrival = rg_v3_distance(drone.state.position, home);
		}
	}

	RG_CHECK(switched);
	/* It arrives before it starts station-keeping, so the handover is a capture and
	   not a turn back. */
	RG_CHECK(arrival < 1.5f);

	/* And the HOLD it became finishes the job: the leftover speed of the approach
	   is flown out and the machine settles on home. */
	fly(&drone, 8.0f);
	RG_CHECK(rg_v3_distance(drone.state.position, home) < 1.5f);
	RG_CHECK(rg_v3_length(drone.state.velocity) < 0.3f);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_HOLD);
	check_finite(&drone);
}

RG_TEST(test_drone_autopilot_yields_to_the_player)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 60.0f, 0.0f);
	rg_drone_input stick;

	rg_drone_init(&drone, &config, anchor, 0.0f);
	rg_drone_autopilot_hold(&drone, anchor);
	fly(&drone, 2.0f);
	RG_CHECK(drone.autopilot.engaged);

	/* A stick inside the dead zone is a hand resting on the pad, not a takeover. */
	stick = rg_drone_input_hover(&drone);
	stick.roll = 0.05f;
	rg_drone_step(&drone, &stick, STEP);
	RG_CHECK(drone.autopilot.engaged);

	/* Out of the dead zone the player owns the machine from the very next step, and
	   gets exactly the stick they asked for. */
	stick.roll = 0.6f;
	rg_drone_step(&drone, &stick, STEP);
	RG_CHECK(!drone.autopilot.engaged);
	RG_CHECK(drone.input.roll == 0.6f);
	RG_CHECK(drone.autopilot.quiet_time < STEP);

	/* Holding the stick keeps it: a second of flying is not a resume. */
	for (int i = 0; i < 60; ++i) {
		rg_drone_step(&drone, &stick, STEP);
	}
	RG_CHECK(!drone.autopilot.engaged);

	/* Quiet sticks do not hand it back, however long the player leaves them:
	   drones.md section 4 says a takeover holds until the player asks for autonomy
	   again, because a nudge must not resume the autopilot mid-manoeuvre. */
	for (int i = 0; i < 240; ++i) {
		rg_drone_step(&drone, NULL, STEP);
	}
	RG_CHECK(!drone.autopilot.engaged);
	RG_CHECK_INT(rg_drone_autopilot_mode_of(&drone), RG_DRONE_AUTOPILOT_HOLD);

	/* Asking for it again does re-engage it. */
	rg_drone_autopilot_hold(&drone, drone.state.position);
	rg_drone_step(&drone, NULL, STEP);
	RG_CHECK(drone.autopilot.engaged);
	check_finite(&drone);
}

void test_drone_autopilot_holds_in_a_gusting_wind(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 40.0f, 0.0f);
	float worst = 0.0f;

	rg_drone_init(&drone, &config, anchor, 0.0f);
	rg_drone_autopilot_hold(&drone, anchor);

	for (int i = 0; i < (int)(40.0f / STEP); ++i) {
		float phase = (float)i * STEP;
		float gust = 12.0f + 6.0f * sinf(phase * 1.7f);

		rg_drone_set_wind(&drone, rg_v3(gust, 0.0f, 0.4f * gust * sinf(phase * 0.6f)));
		rg_drone_step(&drone, NULL, STEP);
		if (i > (int)(8.0f / STEP)) {
			float error = rg_v3_distance(drone.state.position, anchor);

			if (error > worst) {
				worst = error;
			}
		}
	}

	/* Bounded, not exact: a gusting crosswind is fought by leaning, and the bound is
	   what matters. A diverging integrator would break this. */
	RG_CHECK(worst < 3.0f);
	RG_CHECK(rg_isfinite_f(drone.state.position.x));
	RG_CHECK(rg_isfinite_f(drone.state.position.z));
}

void test_drone_autopilot_orbit_from_inside_the_circle(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 anchor = rg_v3(0.0f, 30.0f, 0.0f);
	float worst = 0.0f;

	rg_drone_init(&drone, &config, rg_v3(4.0f, 22.0f, 0.0f), 0.0f);
	rg_drone_autopilot_orbit(&drone, anchor, 12.0f, 8.0f, 0.3f);

	for (int i = 0; i < (int)(40.0f / STEP); ++i) {
		rg_drone_step(&drone, NULL, STEP);
		if (i > (int)(20.0f / STEP)) {
			float dx = drone.state.position.x - anchor.x;
			float dz = drone.state.position.z - anchor.z;
			float radius = sqrtf(dx * dx + dz * dz);

			if (fabsf(radius - 12.0f) > worst) {
				worst = fabsf(radius - 12.0f);
			}
		}
	}

	RG_CHECK(worst < 3.0f);
	RG_CHECK(fabsf(drone.state.position.y - (anchor.y + 8.0f)) < 2.0f);
}
