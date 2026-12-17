#include <math.h>
#include <string.h>

#include "harness.h"
#include "tests.h"

#include "drone/rg_drone.h"
#include "phys/rg_phys.h"

/* The drone evaluates its own forces every step, but the lift and drag laws belong
 * to the physics foundation. These tests pin the equivalence: if either side changes
 * its convention, the airframe's handling changes with it and this fails. */

#define RG_DRONE_PHYS_TOL 1e-4f

static rg_drone phys_drone_at(float heading)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(3.0f, 40.0f, -7.0f), heading);
	return drone;
}

static float phys_thrust_total(const rg_drone *drone)
{
	float total = 0.0f;
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		total += drone->state.rotor[index] * drone->config.rotor_max_thrust;
	}
	return total;
}

void test_drone_lift_is_the_physics_thrust_force(void)
{
	rg_drone drone = phys_drone_at(0.7f);
	rg_drone_forces forces;
	rg_vec3 expected;
	rg_vec3 error;
	int index;

	/* No air velocity, so the force is lift alone. */
	drone.state.velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone.state.wind = rg_v3(0.0f, 0.0f, 0.0f);
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		drone.state.rotor[index] = 0.6f + 0.1f * (float)index;
	}

	rg_drone_forces_eval(&drone, NULL, &forces);
	expected = rg_phys_thrust_force(drone.state.orientation, phys_thrust_total(&drone));
	error = rg_v3_sub(forces.force_world, expected);

	RG_CHECK(rg_v3_length(expected) > 10.0f);
	RG_CHECK(rg_v3_length(error) < RG_DRONE_PHYS_TOL);

	/* Lift follows the airframe, not the world: tilt it and the vector tilts. */
	{
		rg_drone tilted = phys_drone_at(1.9f);

		tilted.state.velocity = rg_v3(0.0f, 0.0f, 0.0f);
		tilted.state.wind = rg_v3(0.0f, 0.0f, 0.0f);
		for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
			tilted.state.rotor[index] = 0.8f;
		}
		rg_drone_forces_eval(&tilted, NULL, &forces);
		expected = rg_phys_thrust_force(tilted.state.orientation,
						phys_thrust_total(&tilted));
		error = rg_v3_sub(forces.force_world, expected);
		RG_CHECK(rg_v3_length(error) < RG_DRONE_PHYS_TOL);
	}
}

void test_drone_drag_is_the_physics_drag_force_per_axis(void)
{
	rg_drone drone = phys_drone_at(-2.3f);
	rg_drone_forces forces;
	rg_vec3 local;
	rg_vec3 local_force;
	rg_vec3 expected;
	rg_vec3 error;
	int index;

	/* Rotors stopped and no wind: the whole force is drag against air velocity. */
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		drone.state.rotor[index] = 0.0f;
	}
	drone.state.wind = rg_v3(0.0f, 0.0f, 0.0f);
	drone.state.velocity = rg_v3(11.0f, -3.0f, 6.0f);

	rg_drone_forces_eval(&drone, NULL, &forces);

	local = rg_quat_rotate_vec3(rg_quat_conjugate(drone.state.orientation),
				    drone.state.velocity);
	local_force = rg_v3(rg_phys_drag_force(local, drone.config.drag_coefficient,
					      drone.config.drag_area_horizontal).x,
			    rg_phys_drag_force(local, drone.config.drag_coefficient,
					      drone.config.drag_area_vertical).y,
			    rg_phys_drag_force(local, drone.config.drag_coefficient,
					      drone.config.drag_area_horizontal).z);
	expected = rg_quat_rotate_vec3(drone.state.orientation, local_force);
	error = rg_v3_sub(forces.force_world, expected);

	RG_CHECK(rg_v3_length(expected) > 1.0f);
	RG_CHECK(rg_v3_length(error) < RG_DRONE_PHYS_TOL);

	/* Quadratic in speed, and opposite to the air velocity. */
	{
		rg_vec3 slow = forces.force_world;
		rg_vec3 fast;

		drone.state.velocity = rg_v3(22.0f, -6.0f, 12.0f);
		rg_drone_forces_eval(&drone, NULL, &forces);
		fast = forces.force_world;

		RG_CHECK(rg_v3_length(fast) > 3.5f * rg_v3_length(slow));
		RG_CHECK(rg_v3_length(fast) < 4.5f * rg_v3_length(slow));
		RG_CHECK(rg_v3_dot(fast, drone.state.velocity) < 0.0f);
	}

	/* Wind is the air the drone flies through: still air and a matching tailwind
	   produce the same force. */
	{
		rg_vec3 calm;

		drone.state.velocity = rg_v3(9.0f, 2.0f, 0.0f);
		rg_drone_forces_eval(&drone, NULL, &forces);
		calm = forces.force_world;

		drone.state.wind = drone.state.velocity;
		rg_drone_forces_eval(&drone, NULL, &forces);
		RG_CHECK(rg_v3_length(forces.force_world) < RG_DRONE_PHYS_TOL);
		RG_CHECK(rg_v3_length(calm) > 1.0f);
	}
}
