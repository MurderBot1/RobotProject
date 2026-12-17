#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rover.h"

/* Every test drives the model against an analytic height field: a plane that can
   be tilted and, optionally, rippled. No device, no window, no physics world â€” the
   rover's only contact with the world is the raycast callback, which is exactly
   what makes the driving behaviour provable headless. */

typedef struct {
	float slope;
	float amplitude;
	float frequency;
	rg_surface surface;
} test_world;

#define TEST_TICK (1.0f / 60.0f)
#define TEST_GRAVITY 9.81f

static float test_height(const test_world *world, float x, float z)
{
	float height = -tanf(world->slope) * z;
	if (world->amplitude > 0.0f) {
		height += world->amplitude * sinf(x * world->frequency) *
			  cosf(z * world->frequency * 0.8f);
	}
	return height;
}

static rg_vec3 test_normal(const test_world *world, float x, float z)
{
	const float e = 0.05f;
	const float dx = (test_height(world, x + e, z) - test_height(world, x - e, z)) / (2.0f * e);
	const float dz = (test_height(world, x, z + e) - test_height(world, x, z - e)) / (2.0f * e);
	return rg_v3_normalize(rg_v3(-dx, 1.0f, -dz));
}

static bool test_raycast(void *user, rg_vec3 origin, rg_vec3 direction, float max_distance,
			 rg_rover_hit *out)
{
	const test_world *world = user;
	memset(out, 0, sizeof(*out));

	const int steps = 80;
	float previous_t = 0.0f;
	float previous_gap = origin.y - test_height(world, origin.x, origin.z);

	for (int i = 1; i <= steps; ++i) {
		const float t = max_distance * (float)i / (float)steps;
		const rg_vec3 point = rg_v3_add(origin, rg_v3_scale(direction, t));
		const float gap = point.y - test_height(world, point.x, point.z);
		if (previous_gap > 0.0f && gap <= 0.0f) {
			float lo = previous_t;
			float hi = t;
			for (int k = 0; k < 12; ++k) {
				const float mid = 0.5f * (lo + hi);
				const rg_vec3 p = rg_v3_add(origin, rg_v3_scale(direction, mid));
				if (p.y - test_height(world, p.x, p.z) > 0.0f) {
					lo = mid;
				} else {
					hi = mid;
				}
			}
			out->hit = true;
			out->distance = hi;
			out->point = rg_v3_add(origin, rg_v3_scale(direction, hi));
			out->normal = test_normal(world, out->point.x, out->point.z);
			out->ground.surface = world->surface;
			return true;
		}
		previous_t = t;
		previous_gap = gap;
	}
	return false;
}

static rg_rover_world make_world(test_world *world)
{
	rg_rover_world adapter;
	adapter.user = world;
	adapter.raycast = test_raycast;
	return adapter;
}

static float slope_pitch(float slope)
{
	/* The field rises toward -Z, which is the rover's forward direction. */
	return slope;
}

static void step_ticks(rg_rover *rover, const rg_rover_world *world, rg_rover_controls controls,
		       int ticks)
{
	for (int i = 0; i < ticks; ++i) {
		rg_rover_step(rover, world, &controls, TEST_TICK);
	}
}

static float wheel_load_sum(const rg_rover *rover, int first, int last)
{
	float total = 0.0f;
	for (int i = first; i <= last; ++i) {
		total += rover->wheels[i].normal_load;
	}
	return total;
}

RG_TEST(test_rover_rests_without_jitter)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);

	float largest_step = 0.0f;
	rg_vec3 previous = rover.position;
	for (int i = 0; i < 30; ++i) {
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);
		const float delta = rg_v3_distance(previous, rover.position);
		if (delta > largest_step) {
			largest_step = delta;
		}
		previous = rover.position;
	}

	RG_CHECK_INT(rover.grounded_wheels, RG_ROVER_WHEEL_COUNT);
	RG_CHECK(largest_step < 0.001f);
	RG_CHECK(fabsf(rover.speed) < 0.01f);
}

RG_TEST(test_rover_ride_height_matches_static_load)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 240);

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		RG_CHECK(fabsf(rover.wheels[i].compression - 0.11f) < 0.006f);
		RG_CHECK(fabsf(rover.wheels[i].contact_point.y) < 0.01f);
	}

	const float total = wheel_load_sum(&rover, 0, RG_ROVER_WHEEL_COUNT - 1);
	const float weight = 1400.0f * TEST_GRAVITY;
	RG_CHECK(fabsf(total - weight) < weight * 0.001f);
	RG_CHECK(fabsf(rover.position.y - 0.75f) < 0.01f);
}

RG_TEST(test_rover_friction_curve_peaks_and_decays)
{
	RG_CHECK(rg_rover_friction_ratio(0.0f) == 0.0f);
	RG_CHECK(fabsf(rg_rover_friction_ratio(1.0f) - 1.0f) < 1e-6f);

	float previous = -1.0f;
	for (int i = 0; i <= 10; ++i) {
		const float s = 0.1f * (float)i;
		const float ratio = rg_rover_friction_ratio(s);
		RG_CHECK(ratio >= previous - 1e-6f);
		previous = ratio;
	}
	/* A wheel that has lost grip keeps about 59% of its peak force, not none. */
	RG_CHECK(fabsf(rg_rover_friction_ratio(1000.0f) - 0.5887f) < 1e-3f);
	RG_CHECK(rg_rover_friction_ratio(8.0f) < rg_rover_friction_ratio(3.0f));
	RG_CHECK(rg_rover_friction_ratio(3.0f) > 0.8f);
	RG_CHECK(rg_rover_friction_ratio(-2.0f) == 0.0f);
}

RG_TEST(test_rover_surface_ordering_and_slope)
{
	const float reference_load = 2300.0f;
	const float on_rock = rg_rover_surface_mu(RG_SURFACE_ROCK, 0.0f, reference_load);
	const float on_scree = rg_rover_surface_mu(RG_SURFACE_SCREE, 0.0f, reference_load);
	const float on_dust = rg_rover_surface_mu(RG_SURFACE_DUST, 0.0f, reference_load);

	RG_CHECK(on_rock > on_scree);
	RG_CHECK(on_scree > on_dust);
	RG_CHECK(fabsf(on_rock - 0.95f) < 0.02f);

	/* A slope costs traction on loose ground and costs nothing on rock. */
	const float slope = 30.0f * RG_DEG_TO_RAD;
	RG_CHECK(rg_rover_surface_mu(RG_SURFACE_ROCK, slope, reference_load) > on_rock * 0.99f);
	RG_CHECK(rg_rover_surface_mu(RG_SURFACE_DUST, slope, reference_load) < on_dust * 0.6f);

	/* A heavier wheel does not grip proportionally harder. */
	RG_CHECK(rg_rover_surface_mu(RG_SURFACE_ROCK, 0.0f, 4600.0f) < on_rock);
}

RG_TEST(test_rover_combined_force_respects_friction_circle)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_SCREE };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 60);

	int violations = 0;
	for (int tick = 0; tick < 240; ++tick) {
		controls.throttle = (tick % 120 < 60) ? 1.0f : -1.0f;
		controls.steer = sinf((float)tick * 0.05f);
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);
		for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
			const rg_rover_wheel *wheel = &rover.wheels[i];
			if (!wheel->grounded) {
				continue;
			}
			const float magnitude = sqrtf(wheel->longitudinal_force * wheel->longitudinal_force +
						      wheel->lateral_force * wheel->lateral_force);
			const float budget = wheel->surface_mu * wheel->normal_load;
			if (magnitude > budget * 1.005f + 1e-3f) {
				violations++;
			}
			if (wheel->friction_usage > 1.0f + 1e-4f) {
				violations++;
			}
		}
	}
	RG_CHECK_INT(violations, 0);
}

RG_TEST(test_rover_climbs_rock_slope)
{
	test_world world = { 20.0f * RG_DEG_TO_RAD, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f),
		       rg_quat_yaw_pitch_roll(0.0f, slope_pitch(world.slope), 0.0f));

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	const float start_height = rover.position.y;
	const float start_z = rover.position.z;
	RG_CHECK(fabsf(rover.speed) < 0.05f);

	controls.throttle = 1.0f;
	step_ticks(&rover, &adapter, controls, 300);

	RG_CHECK(rover.position.y > start_height + 2.0f);
	RG_CHECK(rover.position.z < start_z - 6.0f);
	RG_CHECK_INT(rover.grounded_wheels, RG_ROVER_WHEEL_COUNT);
}

RG_TEST(test_rover_stalls_on_dust_slope)
{
	test_world world = { 30.0f * RG_DEG_TO_RAD, 0.0f, 1.0f, RG_SURFACE_DUST };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f),
		       rg_quat_yaw_pitch_roll(0.0f, slope_pitch(world.slope), 0.0f));

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	const float start_height = rover.position.y;

	controls.throttle = 1.0f;
	step_ticks(&rover, &adapter, controls, 300);

	RG_CHECK(rover.position.y < start_height + 1.0f);
}

RG_TEST(test_rover_shifts_load_on_a_slope)
{
	test_world world = { 15.0f * RG_DEG_TO_RAD, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f),
		       rg_quat_yaw_pitch_roll(0.0f, slope_pitch(world.slope), 0.0f));

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 240);

	/* Parked nose-up, the ground forces about the centre of mass must balance the
	   component of weight along the slope. This is weight transfer with no
	   transient in it, so it holds tightly. */
	float moment = 0.0f;
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const float z = (i < 2) ? -1.8f : (i < 4 ? 0.0f : 1.8f);
		moment += z * rover.wheels[i].normal_load;
	}
	/* Nose up, weight moves to the rear axle — the same reason a car squats when it
	   climbs. The ground forces must cancel the component of weight along the slope. */
	const float expected = 0.75f * 1400.0f * TEST_GRAVITY * sinf(world.slope);

	RG_CHECK(fabsf(rover.speed) < 0.05f);
	RG_CHECK(fabsf(moment - expected) < fabsf(expected) * 0.05f);
	RG_CHECK(wheel_load_sum(&rover, 4, 5) > wheel_load_sum(&rover, 0, 1) * 1.15f);
}

RG_TEST(test_rover_transfers_weight_under_braking)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);
	const float front_static = wheel_load_sum(&rover, 0, 1);
	const float rear_static = wheel_load_sum(&rover, 4, 5);

	controls.throttle = 0.8f;
	step_ticks(&rover, &adapter, controls, 180);
	controls.throttle = 0.0f;
	controls.brake = 0.5f;

	const float speed_before = rover.velocity.z;
	for (int i = 0; i < 20; ++i) {
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);
	}
	const float deceleration = (rover.velocity.z - speed_before) / (20.0f * TEST_TICK);

	RG_CHECK(deceleration > 2.0f);
	RG_CHECK(wheel_load_sum(&rover, 0, 1) > front_static * 1.10f);
	RG_CHECK(wheel_load_sum(&rover, 4, 5) < rear_static * 0.90f);
	RG_CHECK(rover.wheels[0].slip_ratio < 0.0f);
}

RG_TEST(test_rover_does_not_sink_or_fly)
{
	test_world world = { 0.0f, 0.22f, 0.7f, RG_SURFACE_SCREE };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, test_height(&world, 0.0f, 0.0f) + 0.75f, 0.0f),
		       rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 120);

	float lowest = 1000.0f;
	float highest = -1000.0f;
	int contact_ticks = 0;
	for (int tick = 0; tick < 600; ++tick) {
		controls.throttle = 0.7f;
		controls.steer = sinf((float)tick * 0.02f) * 0.6f;
		rg_rover_step(&rover, &adapter, &controls, TEST_TICK);

		const float ground = test_height(&world, rover.position.x, rover.position.z);
		const float clearance = rover.position.y - ground;
		if (clearance < lowest) {
			lowest = clearance;
		}
		if (clearance > highest) {
			highest = clearance;
		}
		contact_ticks += rover.grounded_wheels;
	}

	RG_CHECK(lowest > 0.35f);
	RG_CHECK(highest < 1.60f);
	RG_CHECK(contact_ticks > 600 * 4);
	RG_CHECK(rover.position.y == rover.position.y);
}

RG_TEST(test_rover_absorbs_a_drop)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f + 1.2f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	float deepest = 0.0f;
	int bottomed = 0;
	for (int tick = 0; tick < 360; ++tick) {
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

	RG_CHECK(deepest < 0.401f);
	RG_CHECK(bottomed < 30);
	RG_CHECK(fabsf(rover.position.y - 0.75f) < 0.03f);
	RG_CHECK(rover.position.y < 0.75f + 1.2f);
	RG_CHECK_INT(rover.grounded_wheels, RG_ROVER_WHEEL_COUNT);
}

RG_TEST(test_rover_spins_a_wheel_in_the_air)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 4.0f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 1.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 20);

	RG_CHECK_INT(rover.grounded_wheels, 0);
	RG_CHECK(rover.wheels[0].spin > 8.0f);
	RG_CHECK(rover.wheels[0].hub_point.y > 3.0f);

	step_ticks(&rover, &adapter, controls, 120);
	RG_CHECK(rover.grounded_wheels > 0);
	RG_CHECK(rover.speed > 1.0f);
}

RG_TEST(test_rover_is_deterministic)
{
	test_world world = { 0.10f, 0.12f, 0.9f, RG_SURFACE_SCREE };
	rg_rover_world adapter = make_world(&world);

	rg_rover first;
	rg_rover_place(&first, rg_v3(0.0f, 0.90f, 0.0f), rg_quat_identity());
	rg_rover second = first;

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	for (int tick = 0; tick < 600; ++tick) {
		controls.throttle = 0.6f;
		controls.steer = sinf((float)tick * 0.03f);
		controls.brake = (tick % 200 > 150) ? 0.4f : 0.0f;
		rg_rover_step(&first, &adapter, &controls, TEST_TICK);
		rg_rover_step(&second, &adapter, &controls, TEST_TICK);
	}

	RG_CHECK(memcmp(&first.position, &second.position, sizeof(rg_vec3)) == 0);
	RG_CHECK(memcmp(&first.orientation, &second.orientation, sizeof(rg_quat)) == 0);
	RG_CHECK(memcmp(&first.velocity, &second.velocity, sizeof(rg_vec3)) == 0);
	RG_CHECK(memcmp(first.wheels, second.wheels, sizeof(first.wheels)) == 0);
	RG_CHECK(first.position.y == first.position.y);
}

RG_TEST(test_rover_cameras)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());

	rg_rover_controls controls = { 0.0f, 0.0f, 0.0f, false, false };
	step_ticks(&rover, &adapter, controls, 60);

	rg_vec3 driver_position;
	rg_quat driver_orientation;
	rg_rover_camera_pose(&rover, RG_ROVER_CAMERA_DRIVER, &driver_position, &driver_orientation);
	RG_CHECK(fabsf(driver_position.y - (rover.position.y + 0.91f)) < 0.001f);
	RG_CHECK(driver_position.x > 0.5f);
	const rg_vec3 driver_forward = rg_quat_forward(driver_orientation);
	RG_CHECK(driver_forward.z < -0.99f);

	rg_vec3 chase_position;
	rg_quat chase_orientation;
	rg_rover_camera_pose(&rover, RG_ROVER_CAMERA_CHASE, &chase_position, &chase_orientation);
	const rg_vec3 to_chase = rg_v3_sub(chase_position, rover.position);
	const rg_vec3 body_forward = rg_quat_forward(rover.orientation);
	RG_CHECK(rg_v3_dot(to_chase, body_forward) < -3.0f);
	RG_CHECK(chase_position.y > rover.position.y + 1.5f);
	RG_CHECK(rg_quat_forward(chase_orientation).y < -0.1f);

	rg_rover_chase chase;
	memset(&chase, 0, sizeof(chase));
	rg_rover_chase_update(&chase, &rover, &adapter, TEST_TICK);
	rg_vec3 smoothed;
	rg_quat smoothed_orientation;
	rg_rover_chase_pose(&chase, &smoothed, &smoothed_orientation);
	RG_CHECK(rg_v3_distance(smoothed, chase_position) < 0.05f);

	rg_vec3 mid;
	rg_quat mid_orientation;
	rg_rover_state_lerp(&rover, 0.5f, &mid, &mid_orientation);
	RG_CHECK(mid.y > rover.previous_position.y - 1e-4f);
	RG_CHECK(mid.y < rover.position.y + 1e-4f);
	RG_CHECK(fabsf(rg_quat_dot(mid_orientation, mid_orientation) - 1.0f) < 1e-4f);
}
