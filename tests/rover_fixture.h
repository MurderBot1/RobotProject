#ifndef RG_ROVER_FIXTURE_H
#define RG_ROVER_FIXTURE_H

/* Shared fixture for the rover tests: an analytic height field the model can probe,
   so every case runs with no physics layer, no device and no window.
 *
 * A plane that can be tilted (it rises toward -Z, which is the rover's forward
 * direction) and optionally rippled. Everything is a pure function of position, so
 * two runs of the same case are identical. */

#include <math.h>
#include <string.h>

#include "rg_rover.h"

#define TEST_TICK (1.0f / 60.0f)
#define TEST_GRAVITY 9.81f

typedef struct {
	float slope;
	float amplitude;
	float frequency;
	rg_surface surface;
} test_world;

static inline float test_height(const test_world *world, float x, float z)
{
	float height = -tanf(world->slope) * z;
	if (world->amplitude > 0.0f) {
		height += world->amplitude * sinf(x * world->frequency) *
			  cosf(z * world->frequency * 0.8f);
	}
	return height;
}

static inline rg_vec3 test_normal(const test_world *world, float x, float z)
{
	const float e = 0.05f;
	const float dx = (test_height(world, x + e, z) - test_height(world, x - e, z)) / (2.0f * e);
	const float dz = (test_height(world, x, z + e) - test_height(world, x, z - e)) / (2.0f * e);
	return rg_v3_normalize(rg_v3(-dx, 1.0f, -dz));
}

static inline bool test_raycast(void *user, rg_vec3 origin, rg_vec3 direction, float max_distance,
			 rg_rover_hit *out)
{
	const test_world *world = user;
	memset(out, 0, sizeof(*out));

	float previous_t = 0.0f;
	float previous_gap = origin.y - test_height(world, origin.x, origin.z);

	for (int i = 1; i <= 80; ++i) {
		const float t = max_distance * (float)i / 80.0f;
		const rg_vec3 point = rg_v3_add(origin, rg_v3_scale(direction, t));
		const float gap = point.y - test_height(world, point.x, point.z);
		if ((previous_gap > 0.0f && gap <= 0.0f) || (previous_gap < 0.0f && gap >= 0.0f)) {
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

static inline rg_rover_world make_world(test_world *world)
{
	rg_rover_world adapter;
	adapter.user = world;
	adapter.raycast = test_raycast;
	return adapter;
}

/* The field rises toward -Z, so aligning the body to the slope is a nose-up pitch. */
static inline float slope_pitch(float slope) { return slope; }

static inline void step_ticks(rg_rover *rover, const rg_rover_world *world, rg_rover_controls controls,
		       int ticks)
{
	for (int i = 0; i < ticks; ++i) {
		rg_rover_step(rover, world, &controls, TEST_TICK);
	}
}

static inline float wheel_load_sum(const rg_rover *rover, int first, int last)
{
	float total = 0.0f;
	for (int i = first; i <= last; ++i) {
		total += rover->wheels[i].normal_load;
	}
	return total;
}

#endif
