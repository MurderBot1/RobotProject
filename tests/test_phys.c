#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_phys.h"
#include "tests.h"

/* Physics tests. Every assertion is a pinned number: a landing time from a
 * known drop, the exact height a capsule ends up at on a step, a force from a
 * spring law. Headless, no device, no window. */

#define PHYS_DT (1.0f / 120.0f)
#define PHYS_CHARACTER_DT (1.0f / 60.0f)
#define PHYS_GRAVITY 9.81f

typedef struct {
	float slope_tan; /* surface height = x * slope_tan */
	float height;
} phys_terrain;

static bool terrain_flat(void *user, float x, float z, float *out_height, rg_vec3 *out_normal)
{
	(void)user;
	(void)x;
	(void)z;

	if (out_height) {
		*out_height = 0.0f;
	}
	if (out_normal) {
		*out_normal = rg_v3(0.0f, 1.0f, 0.0f);
	}
	return true;
}

static bool terrain_sloped(void *user, float x, float z, float *out_height, rg_vec3 *out_normal)
{
	const phys_terrain *terrain = (const phys_terrain *)user;
	float length;

	(void)z;
	if (out_height) {
		*out_height = terrain->height + x * terrain->slope_tan;
	}
	if (out_normal) {
		length = sqrtf(1.0f + terrain->slope_tan * terrain->slope_tan);
		*out_normal =
			rg_v3(-terrain->slope_tan / length, 1.0f / length, 0.0f);
	}
	return true;
}

static rg_phys_world *phys_world_new(rg_phys_terrain_fn terrain, void *user)
{
	rg_phys_config config;
	rg_phys_world *world = NULL;

	memset(&config, 0, sizeof(config));
	config.max_bodies = 64;
	config.cell_size = 8;
	config.hash_size = 256;
	config.gravity = rg_v3(0.0f, -PHYS_GRAVITY, 0.0f);

	if (!rg_phys_world_create(&world, &config)) {
		return NULL;
	}
	rg_phys_set_terrain(world, terrain, user);
	return world;
}

static rg_phys_body_desc sphere_desc(rg_vec3 position, float radius, float mass)
{
	rg_phys_body_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.shape.kind = RG_SHAPE_SPHERE;
	desc.shape.radius = radius;
	desc.position = position;
	desc.rotation = rg_quat_identity();
	desc.mass = mass;
	desc.friction = 0.8f;
	desc.restitution = 0.0f;
	desc.use_gravity = true;
	desc.layer = 1u;
	desc.collides_with = 0xffffffffu;
	return desc;
}

static rg_phys_body_desc box_desc(rg_vec3 position, rg_vec3 half_extents, float mass)
{
	rg_phys_body_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.shape.kind = RG_SHAPE_BOX;
	desc.shape.radius = half_extents.x;
	desc.shape.half_extents = half_extents;
	desc.position = position;
	desc.rotation = rg_quat_identity();
	desc.mass = mass;
	desc.friction = 0.8f;
	desc.use_gravity = true;
	desc.layer = 1u;
	desc.collides_with = 0xffffffffu;
	return desc;
}

RG_TEST(test_phys_body_step)
{
	rg_phys_world *world = phys_world_new(terrain_flat, NULL);
	rg_phys_body_desc desc = sphere_desc(rg_v3(0.0f, 10.0f, 0.0f), 0.5f, 1.0f);
	rg_phys_body_state state;
	rg_body body;
	float landing = -1.0f;
	float expected_landing;
	float elapsed = 0.0f;
	rg_vec3 resting;
	int frame;

	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}

	body = rg_phys_add(world, &desc);
	RG_CHECK(body != RG_BODY_NONE);
	RG_CHECK_INT(rg_phys_body_count(world), 1);
	RG_CHECK(rg_phys_alive(world, body));

	memset(&state, 0, sizeof(state));
	for (frame = 0; frame < 600; frame++) {
		rg_phys_step(world, PHYS_DT);
		elapsed += PHYS_DT;
		RG_CHECK(rg_phys_state(world, body, &state));
		if (landing < 0.0f && state.grounded) {
			landing = elapsed;
		}
		if (landing > 0.0f && elapsed > landing + 1.0f) {
			break;
		}
	}

	/* Free fall from 10 m to a 0.5 m radius: sqrt(2 * 9.5 / g). */
	expected_landing = sqrtf(2.0f * 9.5f / PHYS_GRAVITY);
	RG_CHECK(landing > 0.0f);
	RG_CHECK(fabsf(landing - expected_landing) < 0.06f);
	RG_CHECK(state.grounded);
	RG_CHECK(fabsf(state.position.y - 0.5f) < 0.02f);
	RG_CHECK(fabsf(state.position.x) < 1e-4f);

	resting = state.position;
	for (frame = 0; frame < 120; frame++) {
		rg_phys_step(world, PHYS_DT);
	}
	RG_CHECK(rg_phys_state(world, body, &state));
	RG_CHECK(rg_v3_distance(resting, state.position) < 1e-3f);
	RG_CHECK(state.grounded);

	rg_phys_remove(world, body);
	RG_CHECK_INT(rg_phys_body_count(world), 0);
	RG_CHECK(!rg_phys_alive(world, body));
	rg_phys_world_destroy(world);

	/* A platform wider than the broadphase cell cap still holds a body up: the
	 * grid drops cells once a body spans more than a handful, and silently
	 * dropping the pair sent the sphere through the platform. */
	{
		rg_phys_world *wide = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc platform;
		rg_phys_body_desc ball;
		rg_body held;

		RG_CHECK(wide != NULL);
		if (wide) {
			/* 40 m across, top at 5 m, added before the sphere so its index is
			 * lower: that is the order the old neighbour rule skipped. */
			platform = box_desc(rg_v3(0.0f, 3.0f, 0.0f), rg_v3(20.0f, 2.0f, 20.0f), 0.0f);
			RG_CHECK(rg_phys_add(wide, &platform) != RG_BODY_NONE);
			ball = sphere_desc(rg_v3(0.0f, 12.0f, 0.0f), 0.5f, 1.0f);
			held = rg_phys_add(wide, &ball);
			RG_CHECK(held != RG_BODY_NONE);

			for (frame = 0; frame < 300; frame++) {
				rg_phys_step(wide, PHYS_DT);
			}
			RG_CHECK(rg_phys_state(wide, held, &state));
			RG_CHECK(fabsf(state.position.y - 5.5f) < 0.05f);
			RG_CHECK(state.grounded);
			rg_phys_world_destroy(wide);
		}
	}

	/* A static built through a sleeping body wakes it and pushes it out, rather
	 * than leaving it asleep underneath the terrain. */
	{
		rg_phys_world *buried = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc ball = sphere_desc(rg_v3(0.0f, 0.5f, 0.0f), 0.5f, 1.0f);
		rg_phys_body_desc block;
		rg_body sleeper;

		RG_CHECK(buried != NULL);
		if (buried) {
			sleeper = rg_phys_add(buried, &ball);
			RG_CHECK(sleeper != RG_BODY_NONE);
			for (frame = 0; frame < 120; frame++) {
				rg_phys_step(buried, PHYS_DT);
			}
			RG_CHECK(rg_phys_state(buried, sleeper, &state));
			RG_CHECK(state.sleeping);

			block = box_desc(rg_v3(0.0f, 0.6f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f), 0.0f);
			RG_CHECK(rg_phys_add(buried, &block) != RG_BODY_NONE);
			for (frame = 0; frame < 240; frame++) {
				rg_phys_step(buried, PHYS_DT);
			}
			RG_CHECK(rg_phys_state(buried, sleeper, &state));
			/* Out of the block (sideways or on top), never under the ground. */
			RG_CHECK(state.position.y > 0.4f);
			RG_CHECK(fabsf(state.position.x) > 0.99f || state.position.y > 1.6f);
			rg_phys_world_destroy(buried);
		}
	}

	/* A body riding a rising kinematic platform is carried up, not squeezed out
	 * through the platform's bottom face. */
	{
		rg_phys_world *lift = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc platform;
		rg_phys_body_desc ball = sphere_desc(rg_v3(0.0f, 0.5f, 0.0f), 0.5f, 1.0f);
		rg_body rider;

		RG_CHECK(lift != NULL);
		if (lift) {
			platform = box_desc(rg_v3(0.0f, -1.0f, 0.0f), rg_v3(2.0f, 1.0f, 2.0f), 0.0f);
			platform.kinematic = true;
			platform.velocity = rg_v3(0.0f, 10.0f, 0.0f);
			RG_CHECK(rg_phys_add(lift, &platform) != RG_BODY_NONE);
			rider = rg_phys_add(lift, &ball);
			RG_CHECK(rider != RG_BODY_NONE);

			/* One long step: the platform jumps two metres, far enough that the
			 * sphere's centre ends up inside it. */
			rg_phys_step(lift, 0.2f);
			RG_CHECK(rg_phys_state(lift, rider, &state));
			RG_CHECK(state.position.y > 1.5f);
			rg_phys_world_destroy(lift);
		}
	}

	/* Friction is per pair, not per contact: eight box corners on a 15 degree
	 * slope with mu 0.2 must still slide downhill (tan 15 > 0.2). */
	{
		phys_terrain slope;
		rg_phys_world *sloped;
		rg_phys_body_desc slab;
		rg_body slider;
		rg_vec3 start;

		slope.slope_tan = tanf(15.0f * RG_DEG_TO_RAD);
		slope.height = 0.0f;
		sloped = phys_world_new(terrain_sloped, &slope);
		RG_CHECK(sloped != NULL);
		if (sloped) {
			slab = box_desc(rg_v3(0.0f, 0.6f, 0.0f), rg_v3(0.5f, 0.5f, 0.5f), 1.0f);
			slab.friction = 0.2f;
			slider = rg_phys_add(sloped, &slab);
			RG_CHECK(slider != RG_BODY_NONE);
			for (frame = 0; frame < 30; frame++) {
				rg_phys_step(sloped, PHYS_DT);
			}
			/* Start it moving so the sleeping rule cannot hide the answer. */
			RG_CHECK(rg_phys_set_velocity(sloped, slider, rg_v3(-0.5f, 0.0f, 0.0f)));
			RG_CHECK(rg_phys_state(sloped, slider, &state));
			start = state.position;
			for (frame = 0; frame < 120; frame++) {
				rg_phys_step(sloped, PHYS_DT);
			}
			RG_CHECK(rg_phys_state(sloped, slider, &state));
			printf("DBG slide d=%.3f vx=%.3f vy=%.3f y=%.3f\n",
			       rg_v3_distance(start, state.position), state.velocity.x,
			       state.velocity.y, state.position.y);
			RG_CHECK(rg_v3_distance(start, state.position) > 0.3f);
			RG_CHECK(state.velocity.x < -0.6f);
			rg_phys_world_destroy(sloped);
		}
	}

	/* Damping is a per-frame law: a body fast enough to force several sub-steps
	 * must damp once, not once per sub-step, or its damping would depend on how
	 * fast its neighbours are moving. */
	{
		rg_phys_world *damped = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc fast = sphere_desc(rg_v3(0.0f, 50.0f, 0.0f), 0.5f, 1.0f);
		rg_body slider;

		RG_CHECK(damped != NULL);
		if (damped) {
			fast.use_gravity = false;
			fast.linear_damping = 60.0f;
			fast.velocity = rg_v3(100.0f, 0.0f, 0.0f);
			slider = rg_phys_add(damped, &fast);
			RG_CHECK(slider != RG_BODY_NONE);
			/* 100 m/s at 60 Hz is eight sub-steps of travel. */
			rg_phys_step(damped, PHYS_CHARACTER_DT);
			RG_CHECK(rg_phys_state(damped, slider, &state));
			/* v' = v / (1 + damping * dt) = 50. */
			RG_CHECK(fabsf(state.velocity.x - 50.0f) < 2.0f);
			rg_phys_world_destroy(damped);
		}
	}

	/* A slot recycled past 65 535 times still hands out usable handles: the
	 * generation has to wrap inside the 16 bits the handle gives it. */
	{
		rg_phys_world *churn = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc recycled = sphere_desc(rg_v3(0.0f, 0.5f, 0.0f), 0.5f, 0.0f);
		rg_body first = RG_BODY_NONE;
		int cycle;

		RG_CHECK(churn != NULL);
		if (churn) {
			for (cycle = 0; cycle < 65538; cycle++) {
				rg_body handle = rg_phys_add(churn, &recycled);
				bool removable;

				if (cycle == 0) {
					first = handle;
				}
				rg_phys_remove(churn, handle);
				removable = !rg_phys_alive(churn, handle);
				/* Every handle handed out must be removable again: a generation
				 * that spills out of its 16 bits produces a zombie nobody can
				 * delete, and the pool silently drains. */
				if (!removable) {
					RG_CHECK(removable);
					break;
				}
			}
			/* A generation that spills out of its 16 bits leaves a body that
			 * nobody can delete: the pool keeps it alive forever. */
			RG_CHECK_INT(rg_phys_body_count(churn), 0);
			{
				rg_body fresh = rg_phys_add(churn, &recycled);

				RG_CHECK(rg_phys_alive(churn, fresh));
				RG_CHECK(rg_phys_state(churn, fresh, &state));
				RG_CHECK(!rg_phys_alive(churn, first));
				rg_phys_remove(churn, fresh);
				RG_CHECK(!rg_phys_alive(churn, fresh));
			}
			rg_phys_world_destroy(churn);
		}
	}

	/* Two identical runs must agree bit for bit. */
	{
		rg_vec3 first = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 second = rg_v3(0.0f, 0.0f, 0.0f);
		int run;

		for (run = 0; run < 2; run++) {
			rg_phys_world *repeat = phys_world_new(terrain_flat, NULL);
			rg_body repeated;
			rg_phys_body_desc again = sphere_desc(rg_v3(1.0f, 7.0f, -2.0f), 0.4f, 2.0f);

			RG_CHECK(repeat != NULL);
			if (!repeat) {
				continue;
			}
			repeated = rg_phys_add(repeat, &again);
			for (frame = 0; frame < 40; frame++) {
				rg_phys_step(repeat, PHYS_DT);
			}
			rg_phys_state(repeat, repeated, &state);
			if (run == 0) {
				first = state.position;
			} else {
				second = state.position;
			}
			rg_phys_world_destroy(repeat);
		}
		RG_CHECK(memcmp(&first, &second, sizeof(first)) == 0);
	}
}

RG_TEST(test_phys_raycast)
{
	phys_terrain slope;
	rg_phys_world *world;
	rg_phys_hit hit;
	rg_ray ray;
	rg_sphere probe;
	rg_body found[8];
	uint32_t count;
	rg_phys_body_desc desc;
	rg_body box;

	slope.slope_tan = 0.0f;
	slope.height = 2.0f;
	world = phys_world_new(terrain_sloped, &slope);
	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}

	/* Straight down onto the heightfield. */
	ray.origin = rg_v3(0.0f, 10.0f, 0.0f);
	ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
	memset(&hit, 0, sizeof(hit));
	RG_CHECK(rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));
	RG_CHECK(hit.hit);
	RG_CHECK(fabsf(hit.distance - 8.0f) < 1e-3f);
	RG_CHECK(fabsf(hit.point.y - 2.0f) < 1e-3f);
	RG_CHECK(hit.normal.y > 0.99f);
	RG_CHECK_INT(hit.body, RG_BODY_NONE);

	/* Ground probe is the same query from the feet. */
	RG_CHECK(rg_phys_ground_probe(world, rg_v3(0.0f, 5.0f, 0.0f), 100.0f, &hit));
	RG_CHECK(fabsf(hit.point.y - 2.0f) < 1e-3f);

	/* Missing the ground entirely. */
	ray.origin = rg_v3(0.0f, 10.0f, 0.0f);
	ray.direction = rg_v3(0.0f, 1.0f, 0.0f);
	RG_CHECK(!rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));

	/* A box in the way is closer than the ground. */
	desc = box_desc(rg_v3(0.0f, 4.0f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f), 0.0f);
	box = rg_phys_add(world, &desc);
	RG_CHECK(box != RG_BODY_NONE);
	ray.origin = rg_v3(0.0f, 10.0f, 0.0f);
	ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
	RG_CHECK(rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));
	RG_CHECK(fabsf(hit.distance - 5.0f) < 1e-3f);
	RG_CHECK(hit.normal.y > 0.99f);
	RG_CHECK_INT(hit.body, box);

	/* Sphere overlap finds the box and nothing else. */
	probe = rg_sphere_at(rg_v3(0.0f, 4.0f, 0.0f), 0.5f);
	count = rg_phys_overlap_sphere(world, probe, 0xffffffffu, found, 8);
	RG_CHECK_INT(count, 1);
	RG_CHECK_INT(found[0], box);
	probe = rg_sphere_at(rg_v3(10.0f, 4.0f, 0.0f), 0.5f);
	RG_CHECK_INT(rg_phys_overlap_sphere(world, probe, 0xffffffffu, found, 8), 0);

	/* Layer masks filter bodies out. */
	probe = rg_sphere_at(rg_v3(0.0f, 4.0f, 0.0f), 0.5f);
	RG_CHECK_INT(rg_phys_overlap_sphere(world, probe, 1u << 3, found, 8), 0);

	rg_phys_world_destroy(world);

	/* Capsule and sphere shapes answer raycasts too. */
	slope.height = 0.0f;
	world = phys_world_new(terrain_flat, NULL);
	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}
	{
		rg_phys_body_desc capsule_desc = sphere_desc(rg_v3(0.0f, 3.0f, 0.0f), 0.4f, 0.0f);
		rg_body capsule;

		capsule_desc.shape.kind = RG_SHAPE_CAPSULE;
		capsule_desc.shape.height = 2.0f;
		capsule = rg_phys_add(world, &capsule_desc);
		RG_CHECK(capsule != RG_BODY_NONE);

		ray.origin = rg_v3(0.0f, 10.0f, 0.0f);
		ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
		RG_CHECK(rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));
		/* Capsule top: centre + half segment + radius. */
		RG_CHECK(fabsf(hit.point.y - 4.0f) < 1e-3f);
		rg_phys_remove(world, capsule);
	}
	{
		rg_phys_body_desc ball = sphere_desc(rg_v3(0.0f, 3.0f, 0.0f), 0.6f, 0.0f);
		rg_body ball_body = rg_phys_add(world, &ball);

		RG_CHECK(ball_body != RG_BODY_NONE);
		ray.origin = rg_v3(0.0f, 10.0f, 0.0f);
		ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
		RG_CHECK(rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));
		RG_CHECK(fabsf(hit.point.y - 3.6f) < 1e-3f);
		RG_CHECK(hit.normal.y > 0.99f);

		/* A ray that passes beside the sphere hits the ground instead. */
		ray.origin = rg_v3(1.5f, 10.0f, 0.0f);
		RG_CHECK(rg_phys_raycast(world, ray, 100.0f, 0xffffffffu, &hit));
		RG_CHECK(fabsf(hit.point.y) < 1e-3f);
	}
	rg_phys_world_destroy(world);

	/* Overlap reports what it wrote, so a caller can iterate the whole array. */
	{
		rg_phys_world *crowd = phys_world_new(terrain_flat, NULL);
		rg_body crowd_bodies[5];
		rg_body crowd_hits[8];
		rg_sphere crowd_probe;
		uint32_t index;

		RG_CHECK(crowd != NULL);
		if (crowd) {
			for (index = 0; index < 5; index++) {
				rg_phys_body_desc ball =
					sphere_desc(rg_v3(0.1f * (float)index, 5.0f, 0.0f), 0.5f, 0.0f);

				crowd_bodies[index] = rg_phys_add(crowd, &ball);
				RG_CHECK(crowd_bodies[index] != RG_BODY_NONE);
			}
			crowd_probe = rg_sphere_at(rg_v3(0.0f, 5.0f, 0.0f), 1.5f);
			RG_CHECK_INT(rg_phys_overlap_sphere(crowd, crowd_probe, 0xffffffffu, crowd_hits, 8), 5);
			/* With room for two, the count is two, not the true five. */
			RG_CHECK_INT(rg_phys_overlap_sphere(crowd, crowd_probe, 0xffffffffu, crowd_hits, 2), 2);
			rg_phys_world_destroy(crowd);
		}
	}

	/* A ray fired from inside a box hits that box immediately, facing out. */
	{
		rg_phys_world *inside = phys_world_new(terrain_flat, NULL);
		rg_phys_body_desc block;
		rg_phys_hit inside_hit;
		rg_ray inside_ray;

		RG_CHECK(inside != NULL);
		if (inside) {
			block = box_desc(rg_v3(0.0f, 5.0f, 0.0f), rg_v3(2.0f, 2.0f, 2.0f), 0.0f);
			RG_CHECK(rg_phys_add(inside, &block) != RG_BODY_NONE);
			inside_ray.origin = rg_v3(0.3f, 6.0f, 0.0f);
			inside_ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
			RG_CHECK(rg_phys_raycast(inside, inside_ray, 50.0f, 0xffffffffu, &inside_hit));
			RG_CHECK(inside_hit.distance < 1e-4f);
			RG_CHECK(inside_hit.normal.y > 0.9f);
			rg_phys_world_destroy(inside);
		}
	}
}

RG_TEST(test_phys_character)
{
	rg_phys_character character;
	rg_vec3 position;
	rg_vec3 step;
	rg_phys_world *world;
	rg_phys_body_desc desc;
	rg_body obstacle;
	int frame;

	/* --- a 0.3 m step is climbed --- */
	world = phys_world_new(terrain_flat, NULL);
	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}
	desc = box_desc(rg_v3(1.0f, 0.15f, 0.0f), rg_v3(0.5f, 0.15f, 2.0f), 0.0f);
	obstacle = rg_phys_add(world, &desc);
	RG_CHECK(obstacle != RG_BODY_NONE);

	position = rg_v3(-0.6f, 0.9f, 0.0f);
	rg_phys_character_init(&character, position, 0.35f, 1.8f);
	/* Walk 1.2 m, enough to be well onto the 1 m deep ledge. */
	step = rg_v3(0.02f, 0.0f, 0.0f);
	for (frame = 0; frame < 60; frame++) {
		rg_phys_character_move(world, &character, step, PHYS_CHARACTER_DT);
		rg_phys_character_snap_ground(world, &character, 0.35f);
	}
	RG_CHECK(character.grounded);
	RG_CHECK(character.shape.a.y > 0.5f);
	RG_CHECK(fabsf(character.shape.a.y - (0.3f + 0.35f)) < 0.05f);
	RG_CHECK(character.shape.a.x > 0.5f);
	rg_phys_world_destroy(world);

	/* --- a 1 m wall is not climbed --- */
	world = phys_world_new(terrain_flat, NULL);
	RG_CHECK(world != NULL);
	if (!world) {
		return;
	}
	desc = box_desc(rg_v3(1.0f, 0.5f, 0.0f), rg_v3(0.5f, 0.5f, 2.0f), 0.0f);
	obstacle = rg_phys_add(world, &desc);
	RG_CHECK(obstacle != RG_BODY_NONE);

	rg_phys_character_init(&character, rg_v3(-0.6f, 0.9f, 0.0f), 0.35f, 1.8f);
	for (frame = 0; frame < 120; frame++) {
		rg_phys_character_move(world, &character, step, PHYS_CHARACTER_DT);
		rg_phys_character_snap_ground(world, &character, 0.35f);
	}
	RG_CHECK(character.grounded);
	RG_CHECK(fabsf(character.shape.a.y - 0.35f) < 0.05f);
	RG_CHECK(character.shape.a.x < 1.0f - 0.5f - 0.3f);
	rg_phys_world_destroy(world);

	/* --- a 30 degree slope holds, a 60 degree slope does not --- */
	{
		phys_terrain shallow;
		phys_terrain steep;
		rg_vec3 rest;

		shallow.slope_tan = tanf(30.0f * RG_DEG_TO_RAD);
		shallow.height = 0.0f;
		world = phys_world_new(terrain_sloped, &shallow);
		RG_CHECK(world != NULL);
		if (world) {
			rg_phys_character_init(&character, rg_v3(0.0f, 0.9f, 0.0f), 0.35f, 1.8f);
			for (frame = 0; frame < 30; frame++) {
				rg_phys_character_move(world, &character, rg_v3(0.0f, 0.0f, 0.0f),
						       PHYS_CHARACTER_DT);
				rg_phys_character_snap_ground(world, &character, 0.35f);
			}
			RG_CHECK(character.grounded);
			rest = character.shape.a;
			for (frame = 0; frame < 60; frame++) {
				rg_phys_character_move(world, &character, rg_v3(0.0f, 0.0f, 0.0f),
						       PHYS_CHARACTER_DT);
			}
			RG_CHECK(rg_v3_distance(rest, character.shape.a) < 0.05f);
			rg_phys_world_destroy(world);
		}

		steep.slope_tan = tanf(60.0f * RG_DEG_TO_RAD);
		steep.height = 0.0f;
		world = phys_world_new(terrain_sloped, &steep);
		RG_CHECK(world != NULL);
		if (world) {
			float start_y;

			rg_phys_character_init(&character, rg_v3(0.0f, 0.9f, 0.0f), 0.35f, 1.8f);
			for (frame = 0; frame < 30; frame++) {
				rg_phys_character_move(world, &character, rg_v3(0.0f, 0.0f, 0.0f),
						       PHYS_CHARACTER_DT);
				rg_phys_character_snap_ground(world, &character, 0.35f);
			}
			start_y = character.shape.a.y;
			for (frame = 0; frame < 60; frame++) {
				rg_phys_character_move(world, &character, rg_v3(0.0f, 0.0f, 0.0f),
						       PHYS_CHARACTER_DT);
			}
			RG_CHECK(!character.grounded);
			RG_CHECK(character.shape.a.y < start_y - 0.5f);
			rg_phys_world_destroy(world);
		}
	}

	/* --- moving characters shove dynamic bodies --- */
	{
		rg_phys_body_desc body_desc = sphere_desc(rg_v3(0.2f, 0.3f, 0.0f), 0.3f, 70.0f);
		rg_phys_body_state state;

		world = phys_world_new(terrain_flat, NULL);
		RG_CHECK(world != NULL);
		if (world) {
			rg_body scientist = rg_phys_add(world, &body_desc);

			RG_CHECK(scientist != RG_BODY_NONE);
			rg_phys_character_init(&character, rg_v3(-0.6f, 0.9f, 0.0f), 0.35f, 1.8f);
			for (frame = 0; frame < 60; frame++) {
				rg_phys_character_move(world, &character, step, PHYS_CHARACTER_DT);
				rg_phys_step(world, PHYS_CHARACTER_DT);
			}
			RG_CHECK(rg_phys_state(world, scientist, &state));
			RG_CHECK(state.position.x > 0.3f);
			rg_phys_world_destroy(world);
		}
	}
}

RG_TEST(test_phys_suspension)
{
	rg_phys_hit hit;
	rg_phys_world *world;
	rg_vec3 force;
	rg_vec3 drag;

	/* At rest length the spring is unloaded. */
	RG_CHECK(fabsf(rg_phys_suspension_force(0.5f, 0.5f, 4000.0f, 200.0f, 0.0f, 500.0f)) <
		 1e-4f);
	/* Extended past rest length: still nothing, the wheel is in the air. */
	RG_CHECK(fabsf(rg_phys_suspension_force(0.5f, 0.7f, 4000.0f, 200.0f, 0.0f, 500.0f)) <
		 1e-4f);
	/* Half compression is stiffness times compression. */
	RG_CHECK(fabsf(rg_phys_suspension_force(0.5f, 0.25f, 4000.0f, 0.0f, 0.0f, 500.0f) -
		       1000.0f) < 1e-3f);
	/* Damper adds force while compressing and removes it while rebounding. */
	RG_CHECK(fabsf(rg_phys_suspension_force(0.5f, 0.25f, 4000.0f, 200.0f, -1.0f, 500.0f) -
		       1200.0f) < 1e-3f);
	RG_CHECK(fabsf(rg_phys_suspension_force(0.5f, 0.25f, 4000.0f, 200.0f, 1.0f, 500.0f) -
		       800.0f) < 1e-3f);
	/* A rebound fast enough to pull goes slack instead of pulling. */
	RG_CHECK(rg_phys_suspension_force(0.5f, 0.25f, 4000.0f, 8000.0f, 1.0f, 500.0f) == 0.0f);

	/* Thrust points along the body's up axis. */
	force = rg_phys_thrust_force(rg_quat_identity(), 25.0f);
	RG_CHECK(fabsf(force.y - 25.0f) < 1e-4f);
	force = rg_phys_thrust_force(rg_quat_yaw_pitch_roll(RG_HALF_PI, 0.0f, 0.0f), 10.0f);
	RG_CHECK(fabsf(force.y - 10.0f) < 1e-4f);
	/* Nose down 90 degrees: local up becomes world +Z. */
	force = rg_phys_thrust_force(rg_quat_yaw_pitch_roll(0.0f, RG_HALF_PI, 0.0f), 10.0f);
	RG_CHECK(fabsf(force.z - 10.0f) < 1e-3f);

	/* Drag opposes motion with the square of speed. */
	drag = rg_phys_drag_force(rg_v3(10.0f, 0.0f, 0.0f), 1.0f, 1.0f);
	RG_CHECK(fabsf(drag.x + 61.25f) < 0.01f);
	RG_CHECK(fabsf(drag.y) < 1e-6f && fabsf(drag.z) < 1e-6f);
	drag = rg_phys_drag_force(rg_v3(0.0f, 0.0f, 0.0f), 1.0f, 1.0f);
	RG_CHECK(fabsf(drag.x) + fabsf(drag.y) + fabsf(drag.z) < 1e-6f);

	/* The wheel probe reports the ground within the rest length. */
	world = phys_world_new(terrain_flat, NULL);
	RG_CHECK(world != NULL);
	if (world) {
		memset(&hit, 0, sizeof(hit));
		RG_CHECK(rg_phys_wheel_probe(world, rg_v3(0.0f, 0.45f, 0.0f),
					     rg_v3(0.0f, -1.0f, 0.0f), 0.5f, 0.2f, &hit));
		RG_CHECK(fabsf(hit.distance - 0.45f) < 1e-3f);
		RG_CHECK(fabsf(hit.point.y) < 1e-3f);
		/* A wheel too high above the ground finds nothing. */
		RG_CHECK(!rg_phys_wheel_probe(world, rg_v3(0.0f, 3.0f, 0.0f),
					      rg_v3(0.0f, -1.0f, 0.0f), 0.5f, 0.2f, &hit));
		rg_phys_world_destroy(world);
	}
}
