#include "harness.h"

#include <math.h>

#include "rg_rover.h"

#include "rover_fixture.h"

/* The driving layer: the controllers between the driver and the wheels, and the
 * model's behaviour when the world hands it nonsense. Each of these exists because
 * a mutation test showed the physics cases alone would not notice it being broken. */

#define RG_ROVER_TEST_BUMP_START 0.34f

RG_TEST(test_rover_bump_stop_arrests_a_hard_landing)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f + 3.0f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	float deepest = 0.0f;
	int bottomed = 0;
	for (int tick = 0; tick < 480; ++tick) {
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);
		for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
			if (rover.wheels[i].compression > deepest) {
				deepest = rover.wheels[i].compression;
			}
		}
		if (rover.bump_impact > 0.0f) {
			bottomed++;
		}
	}

	/* Three metres of drop has to reach the stop and be arrested by it rather than
	   pass through it: the stop is armed past 0.34 m and the travel limit is 0.40. */
	RG_CHECK(deepest > RG_ROVER_TEST_BUMP_START);
	RG_CHECK(deepest < 0.401f);
	RG_CHECK(bottomed > 0);
	RG_CHECK(fabsf(rover.position.y - 0.75f) < 0.03f);
}

RG_TEST(test_rover_steering_turns_the_way_it_is_asked)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	const float start_x = rover.position.x;
	controls.throttle = 0.5f;
	controls.steer = 1.0f;
	step_ticks(&rover, &adapter, controls, 180);

	/* Forward is -Z and right is +X, so a right-hand steer moves the rover towards
	   +X and yaws about +Y negatively. The rear axle steers the other way. */
	RG_CHECK(rover.position.x > start_x + 0.5f);
	RG_CHECK(rover.angular_velocity.y < -0.02f);
	RG_CHECK(rover.wheels[0].steer_angle > 0.3f);
	RG_CHECK(rover.wheels[4].steer_angle < 0.0f);
}

RG_TEST(test_rover_crab_steering_moves_sideways)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	controls.throttle = 0.25f;
	controls.steer = 1.0f;
	controls.crab = true;
	step_ticks(&rover, &adapter, controls, 150);

	/* Rear axle steers with the front, so the body slides rather than turns: lateral
	   travel with almost no change of heading. */
	RG_CHECK(rover.position.x > 0.4f);
	RG_CHECK(fabsf(rover.angular_velocity.y) < 0.18f);
	RG_CHECK(rover.wheels[4].steer_angle > 0.0f);
}

RG_TEST(test_rover_reverses)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	controls.throttle = -1.0f;
	step_ticks(&rover, &adapter, controls, 180);

	RG_CHECK(rover.position.z > 3.0f);
	RG_CHECK(rover.wheels[0].spin < -1.0f);
}

RG_TEST(test_rover_handbrake_locks_the_rear_axle)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	controls.throttle = 0.8f;
	step_ticks(&rover, &adapter, controls, 180);

	controls.throttle = 0.2f;
	controls.handbrake = true;
	step_ticks(&rover, &adapter, controls, 60);

	RG_CHECK(fabsf(rover.wheels[4].spin) < 0.2f);
	RG_CHECK(fabsf(rover.wheels[5].spin) < 0.2f);
	RG_CHECK(fabsf(rover.wheels[0].spin) > 1.0f);
}

RG_TEST(test_rover_traction_control_bounds_slip)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_DUST };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 1.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);

	/* Full throttle on the loosest surface: the controller has to keep the wheels
	   working near the peak of the curve, not spinning at thirty times past it. */
	float worst = 0.0f;
	for (int tick = 0; tick < 240; ++tick) {
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);
		for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
			const float slip = fabsf(rover.wheels[i].slip_ratio) / 0.24f;
			if (slip > worst) {
				worst = slip;
			}
		}
	}
	RG_CHECK(worst < 3.0f);
	RG_CHECK(rover.speed > 3.0f);
}

typedef struct {
	bool poison;
} hostile_world;

static bool hostile_raycast(void *user, rg_vec3 origin, rg_vec3 direction, float max_distance,
			    rg_rover_hit *out)
{
	const hostile_world *hostile = user;
	(void)origin;
	(void)direction;
	(void)max_distance;
	memset(out, 0, sizeof(*out));
	if (hostile->poison) {
		out->hit = true;
		out->distance = 1.0f;
		out->point = rg_v3(0.0f / 0.0f, 0.0f, 0.0f);
		out->normal = rg_v3(0.0f, 0.0f / 0.0f, 0.0f);
		out->ground.surface = RG_SURFACE_ROCK;
		return true;
	}
	return false;
}

RG_TEST(test_rover_survives_a_hostile_world)
{
	hostile_world hostile = { true };
	rg_rover_world adapter;
	adapter.user = &hostile;
	adapter.raycast = hostile_raycast;

	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	rg_rover_controls controls = { 1.0f, 0.0f, 0.5f, false, false };
	step_ticks(&rover, &adapter, controls, 60);

	/* A world that reports NaNs must be rejected, not absorbed: a solver that takes
	   a NaN keeps it for ever, because every comparison against it is false. */
	RG_CHECK(rg_isfinite_f(rover.position.x) && rg_isfinite_f(rover.position.y) &&
		 rg_isfinite_f(rover.position.z));
	RG_CHECK(rg_isfinite_f(rover.velocity.x) && rg_isfinite_f(rover.velocity.y) &&
		 rg_isfinite_f(rover.velocity.z));
	RG_CHECK(rg_isfinite_f(rover.angular_velocity.x) && rg_isfinite_f(rover.angular_velocity.y));
	RG_CHECK(rg_isfinite_f(rover.wheels[0].spin));
	RG_CHECK_INT(rover.grounded_wheels, 0);

	/* Non-finite driver input reads as neutral, never as full lock. */
	rg_rover_controls bad = { 0.0f / 0.0f, 0.0f, 0.0f / 0.0f, false, false };
	step_ticks(&rover, &adapter, bad, 30);
	RG_CHECK(rg_isfinite_f(rover.velocity.x));
	RG_CHECK(fabsf(rover.steer_angle) < 0.05f);
}

RG_TEST(test_rover_recovers_from_under_the_surface)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;

	/* Spawned two metres inside the ground. Every wheel probe looks down, so nothing
	   else can ever find the surface: one ray upwards does. */
	rg_rover_place(&rover, rg_v3(0.0f, -2.0f, 0.0f), rg_quat_identity());
	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);

	RG_CHECK(rover.position.y > 0.3f);
	RG_CHECK(rover.position.y < 2.0f);
	RG_CHECK(rover.grounded_wheels > 0);
}
