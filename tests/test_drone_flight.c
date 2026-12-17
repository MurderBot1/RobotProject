#include "harness.h"

#include <math.h>

#include "drone/rg_drone.h"

#define STEP (1.0f / 60.0f)

static float drone_abs(float value)
{
	return value < 0.0f ? -value : value;
}

static void fly(rg_drone *drone, rg_drone_input input, float seconds)
{
	int steps = (int)(seconds / STEP + 0.5f);

	for (int i = 0; i < steps; ++i) {
		rg_drone_step(drone, &input, STEP);
	}
}

/* Neutral stick, which is the altitude-hold loop. */
static rg_drone_input trimmed_hover(const rg_drone *drone)
{
	return rg_drone_input_hover(drone);
}

/* Thrust-only stick: the exact throttle that balances weight, with no altitude
   loop. This is the raw machine, and it is what proves the model has mass. */
static rg_drone_input raw_trim(const rg_drone *drone)
{
	rg_drone_input input = rg_drone_input_hover(drone);

	input.collective = rg_drone_hover_throttle(drone);
	input.altitude_assist = false;
	return input;
}

void test_drone_hover_holds_altitude(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	float start;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 50.0f, 0.0f), 0.0f);

	/* Spool up first: the rotors lag, so a hover throttle applied from cold sinks. */
	fly(&drone, trimmed_hover(&drone), 2.0f);
	start = drone.state.position.y;

	fly(&drone, trimmed_hover(&drone), 6.0f);

	RG_CHECK(fabsf(drone.state.position.y - start) < 0.35f);
	RG_CHECK(fabsf(drone.state.velocity.y) < 0.12f);
	RG_CHECK(fabsf(drone.state.velocity.x) < 0.05f);
	RG_CHECK(fabsf(drone.state.velocity.z) < 0.05f);
	RG_CHECK(rg_isfinite_f(drone.state.position.y));
}

void test_drone_climbs_and_descends(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input up;
	rg_drone_input down;
	float climb_from;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 50.0f, 0.0f), 0.0f);
	fly(&drone, raw_trim(&drone), 2.0f);
	climb_from = drone.state.climb_rate;
	up = raw_trim(&drone);

	up.collective = 1.0f;
	fly(&drone, up, 2.0f);
	/* Full collective on a hull-only machine is 2.8 g of thrust, so the climb rate
	   settles where drag cancels the surplus: well above 3 m/s. */
	RG_CHECK(drone.state.climb_rate > 3.0f);
	RG_CHECK(drone.state.climb_rate > climb_from);
	RG_CHECK(drone.state.position.y > 52.0f);

	down = up;
	down.collective = 0.0f;
	fly(&drone, down, 2.0f);
	RG_CHECK(drone.state.climb_rate < -3.0f);
	RG_CHECK(rg_isfinite_f(drone.state.position.y));
}

void test_drone_tilt_translates(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	float z_start;
	float y_start;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 60.0f, 0.0f), 0.0f);
	fly(&drone, trimmed_hover(&drone), 2.0f);
	z_start = drone.state.position.z;
	y_start = drone.state.position.y;

	/* Holding altitude, a tilt spends thrust on translation, so the machine crosses
	   the ground without descending. */
	input = trimmed_hover(&drone);
	input.pitch = 1.0f;
	fly(&drone, input, 2.0f);
	RG_CHECK(fabsf(drone.state.position.z - z_start) > 3.0f);
	RG_CHECK(fabsf(drone.state.velocity.z) > 3.0f);
	RG_CHECK(fabsf(drone.state.position.y - y_start) < 1.0f);

	/* The same tilt with the altitude loop off is a trade: the thrust that used to
	   hold the machine up is now pulling it forward, so it sinks. This is the
	   difference between a camera with a velocity and a machine with mass. */
	rg_drone_init(&drone, &config, rg_v3(0.0f, 60.0f, 0.0f), 0.0f);
	fly(&drone, raw_trim(&drone), 2.0f);
	y_start = drone.state.position.y;
	input = raw_trim(&drone);
	input.pitch = 1.0f;
	fly(&drone, input, 2.0f);
	RG_CHECK(drone.state.position.y < y_start - 1.0f);
}

void test_drone_modules_change_mass_and_handling(void)
{
	rg_drone bare;
	rg_drone scanner;
	rg_drone turret;
	rg_drone both;
	rg_drone_config config = rg_drone_config_default();
	rg_vec3 inertia_bare;
	rg_vec3 inertia_both;

	rg_drone_init(&bare, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	rg_drone_init(&scanner, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	rg_drone_init(&turret, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	rg_drone_init(&both, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);

	rg_drone_set_modules(&scanner, RG_DRONE_MODULE_SCANNER);
	rg_drone_set_modules(&turret, RG_DRONE_MODULE_TURRET);
	rg_drone_set_modules(&both, RG_DRONE_MODULE_BOTH);

	RG_CHECK(rg_drone_mass(&bare) < rg_drone_mass(&scanner));
	RG_CHECK(rg_drone_mass(&scanner) < rg_drone_mass(&turret));
	RG_CHECK(rg_drone_mass(&turret) < rg_drone_mass(&both));
	RG_CHECK(rg_drone_hover_throttle(&bare) < rg_drone_hover_throttle(&scanner));
	RG_CHECK(rg_drone_hover_throttle(&turret) < rg_drone_hover_throttle(&both));

	inertia_bare = rg_drone_inertia(&bare);
	inertia_both = rg_drone_inertia(&both);
	/* Modules sit above and below the centreline, so pitch and roll inertia grow and
	   yaw inertia does not. */
	RG_CHECK(inertia_both.x > inertia_bare.x);
	RG_CHECK(inertia_both.z > inertia_bare.z);
	RG_CHECK(fabsf(inertia_both.y - inertia_bare.y) < 1e-6f);

	/* And the difference is felt: the same stick rolls the heavy machine less far in
	   the same time, because the tilt torque is unchanged and the inertia is not. */
	{
		rg_drone_input input = trimmed_hover(&bare);
		rg_drone_input heavy = trimmed_hover(&both);

		input.pitch = 1.0f;
		heavy.pitch = 1.0f;
		fly(&bare, input, 0.2f);
		fly(&both, heavy, 0.2f);
		RG_CHECK(drone_abs(bare.state.angular_velocity.x) >
			 drone_abs(both.state.angular_velocity.x) * 1.05f);
	}
}

void test_drone_yaw_follows_the_stick(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	float heading_from;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 40.0f, 0.0f), 0.0f);
	fly(&drone, trimmed_hover(&drone), 2.0f);
	heading_from = drone.state.heading;

	input = trimmed_hover(&drone);
	input.yaw = 1.0f;
	fly(&drone, input, 1.0f);

	/* The stick is a rate demand: a second of full left yaw is about yaw_rate_max. */
	RG_CHECK(drone.state.heading > heading_from + 0.5f * config.yaw_rate_max);
	RG_CHECK(drone.state.heading < heading_from + 1.5f * config.yaw_rate_max);
	RG_CHECK(fabsf(drone.state.angular_velocity.y) > 0.6f);

	/* Returning the stick to neutral holds the new heading instead of unwinding it. */
	input.yaw = 0.0f;
	fly(&drone, input, 1.0f);
	RG_CHECK(fabsf(drone.state.heading - drone.state.heading_target) < 0.15f);
}

void test_drone_wind_changes_ground_speed(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	float upwind;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 80.0f, 0.0f), 0.0f);
	rg_drone_set_wind(&drone, rg_v3(0.0f, 0.0f, 12.0f));
	fly(&drone, trimmed_hover(&drone), 4.0f);

	/* The machine is blown downwind at first; holding hover throttle cannot resist it
	   because it has not leaned into the wind. */
	RG_CHECK(drone.state.position.z > 1.0f);

	/* Now lean into it and the ground speed settles well below the wind speed. */
	input = trimmed_hover(&drone);
	input.pitch = -0.9f;
	fly(&drone, input, 8.0f);
	upwind = drone.state.velocity.z;
	RG_CHECK(upwind < 10.0f);

	/* The same lean the other way makes more ground speed than the wind alone. */
	input.pitch = 0.9f;
	fly(&drone, input, 8.0f);
	RG_CHECK(drone.state.velocity.z > upwind + 1.0f);
}

void test_drone_freefall_is_finite(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input idle = rg_drone_input_hover(&drone);

	rg_drone_init(&drone, &config, rg_v3(0.0f, 400.0f, 0.0f), 0.0f);
	idle.collective = 0.0f;
	idle.altitude_assist = false;

	fly(&drone, idle, 20.0f);

	/* Vertical drag is what stops a dead drone from accelerating forever. */
	RG_CHECK(drone.state.velocity.y < -1.0f);
	RG_CHECK(drone.state.velocity.y > -40.0f);
	RG_CHECK(rg_isfinite_f(drone.state.velocity.y));
}

void test_drone_replay_is_deterministic(void)
{
	rg_drone first;
	rg_drone second;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;

	rg_drone_init(&first, &config, rg_v3(3.0f, 40.0f, -7.0f), 0.4f);
	rg_drone_init(&second, &config, rg_v3(3.0f, 40.0f, -7.0f), 0.4f);
	rg_drone_set_modules(&first, RG_DRONE_MODULE_BOTH);
	rg_drone_set_modules(&second, RG_DRONE_MODULE_BOTH);
	rg_drone_set_wind(&first, rg_v3(4.0f, 0.0f, -2.0f));
	rg_drone_set_wind(&second, rg_v3(4.0f, 0.0f, -2.0f));

	input = trimmed_hover(&first);
	input.pitch = 0.3f;
	input.roll = -0.2f;
	input.yaw = 0.4f;

	fly(&first, input, 5.0f);
	fly(&second, input, 5.0f);

	RG_CHECK_INT(first.state.position.x == second.state.position.x, 1);
	RG_CHECK_INT(first.state.position.y == second.state.position.y, 1);
	RG_CHECK_INT(first.state.position.z == second.state.position.z, 1);
	RG_CHECK_INT(first.state.orientation.w == second.state.orientation.w, 1);
	RG_CHECK_INT(first.state.rotor[2] == second.state.rotor[2], 1);
	RG_CHECK_INT(first.state.angular_velocity.z == second.state.angular_velocity.z, 1);
}

void test_drone_input_gate_and_trim(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input quiet = rg_drone_input_hover(&drone);
	rg_drone_input loud = quiet;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 20.0f, 0.0f), 0.0f);

	RG_CHECK(!rg_drone_input_is_active(NULL));
	RG_CHECK(!rg_drone_input_is_active(&quiet));
	loud.roll = 0.4f;
	RG_CHECK(rg_drone_input_is_active(&loud));

	/* The hover trim is exactly the throttle that balances weight. */
	RG_CHECK(fabsf(rg_drone_hover_throttle(&drone) *
			       (float)RG_DRONE_ROTOR_COUNT * config.rotor_max_thrust -
		       rg_drone_mass(&drone) * RG_DRONE_GRAVITY) < 1e-3f);
	RG_CHECK(rg_drone_hover_throttle(&drone) > 0.2f);
	RG_CHECK(rg_drone_hover_throttle(&drone) < 0.8f);
}

void test_drone_stick_response_is_heading_independent(void)
{
	/* The body-frame angular velocity must compose on the right of the attitude, or a
	   pitch command turns into a roll once the airframe is not facing north. Every
	   heading has to drop the nose for the same stick. */
	const float headings[4] = {0.0f, RG_HALF_PI, RG_PI, -RG_HALF_PI};
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();

	for (int i = 0; i < 4; ++i) {
		rg_drone_input input;
		rg_vec3 forward;

		rg_drone_init(&drone, &config, rg_v3(0.0f, 60.0f, 0.0f), headings[i]);
		fly(&drone, trimmed_hover(&drone), 1.0f);

		input = trimmed_hover(&drone);
		input.pitch = -1.0f; /* nose down */
		fly(&drone, input, 0.5f);

		forward = rg_quat_forward(drone.state.orientation);
		RG_CHECK(forward.y < -0.05f);
		/* And the machine must not have rolled on the way there. */
		RG_CHECK(fabsf(rg_v3_dot(rg_quat_right(drone.state.orientation), rg_v3(0.0f, 1.0f, 0.0f))) <
			 0.15f);
	}
}

void test_drone_tilt_is_limited(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	rg_vec3 up;
	float tilt;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 80.0f, 0.0f), 0.0f);
	fly(&drone, trimmed_hover(&drone), 1.0f);

	/* The stick saturates well before the machine does: a full roll must settle on
	   the airframe's tilt limit, not keep winding. */
	input = trimmed_hover(&drone);
	input.roll = 1.0f;
	fly(&drone, input, 3.0f);

	up = rg_quat_up(drone.state.orientation);
	tilt = acosf(up.y < -1.0f ? -1.0f : (up.y > 1.0f ? 1.0f : up.y));
	RG_CHECK(tilt > config.tilt_max * 0.85f);
	RG_CHECK(tilt < config.tilt_max * 1.15f);
}

void test_drone_top_speed_is_bounded(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;
	float speed;

	rg_drone_init(&drone, &config, rg_v3(0.0f, 300.0f, 0.0f), 0.0f);
	input = trimmed_hover(&drone);
	input.pitch = -1.0f;
	input.collective = 1.0f;
	input.altitude_assist = false;
	fly(&drone, input, 25.0f);

	speed = rg_v3_length(drone.state.velocity);
	/* Drag is what bounds it: without the quadratic term this would run away. A
	   plausible cinematic quadrotor tops out between 10 and 40 m/s. */
	RG_CHECK(speed > 10.0f);
	RG_CHECK(speed < 40.0f);
	RG_CHECK(rg_isfinite_f(speed));
}

void test_drone_state_is_fully_deterministic(void)
{
	rg_drone first;
	rg_drone second;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_input input;

	rg_drone_init(&first, &config, rg_v3(-4.0f, 55.0f, 9.0f), -1.1f);
	rg_drone_init(&second, &config, rg_v3(-4.0f, 55.0f, 9.0f), -1.1f);
	rg_drone_set_modules(&first, RG_DRONE_MODULE_BOTH);
	rg_drone_set_modules(&second, RG_DRONE_MODULE_BOTH);
	rg_drone_set_wind(&first, rg_v3(-3.0f, 0.4f, 5.0f));
	rg_drone_set_wind(&second, rg_v3(-3.0f, 0.4f, 5.0f));
	rg_drone_turret_target(&first, rg_v3(20.0f, 50.0f, 0.0f), rg_v3(-2.0f, 0.0f, 1.0f));
	rg_drone_turret_target(&second, rg_v3(20.0f, 50.0f, 0.0f), rg_v3(-2.0f, 0.0f, 1.0f));
	rg_drone_turret_trigger(&first, true);
	rg_drone_turret_trigger(&second, true);

	input = trimmed_hover(&first);
	input.yaw = -0.5f;
	input.roll = 0.3f;

	fly(&first, input, 4.0f);
	fly(&second, input, 4.0f);

	/* Every field, padding included: memcmp is only meaningful because both objects
	   were zero-initialised by rg_drone_init before anything was set. */
	RG_CHECK(memcmp(&first.state, &second.state, sizeof first.state) == 0);
	RG_CHECK(memcmp(&first.scanner, &second.scanner, sizeof first.scanner) == 0);
	RG_CHECK(memcmp(&first.turret, &second.turret, sizeof first.turret) == 0);
	RG_CHECK(memcmp(&first.autopilot, &second.autopilot, sizeof first.autopilot) == 0);
	RG_CHECK(memcmp(&first.cameras, &second.cameras, sizeof first.cameras) == 0);
}
