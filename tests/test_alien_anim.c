#include <math.h>
#include <string.h>

#include "harness.h"
#include "rg_alien.h"

static float flat_height(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return 0.0f;
}

static rg_vec3 flat_normal(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return rg_v3(0.0f, 1.0f, 0.0f);
}

static float slope_height(void *user, float x, float z)
{
	(void)user;
	(void)x;
	return z * 0.18f;
}

static rg_vec3 slope_normal(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return rg_v3_normalize(rg_v3(0.0f, 1.0f, -0.18f));
}

static rg_alien_ground flat_ground(void)
{
	rg_alien_ground ground;

	ground.height = flat_height;
	ground.normal = flat_normal;
	ground.user = NULL;
	return ground;
}

static rg_alien_ground slope_ground(void)
{
	rg_alien_ground ground;

	ground.height = slope_height;
	ground.normal = slope_normal;
	ground.user = NULL;
	return ground;
}

static rg_transform origin_root(void)
{
	rg_transform root;

	root.position = rg_v3(0.0f, 0.0f, 0.0f);
	root.rotation = rg_quat_identity();
	root.scale = rg_v3(1.0f, 1.0f, 1.0f);
	return root;
}

/* Feet must be on the ground while they bear weight, over a whole gait cycle. */
static void check_feet_reach_ground(const rg_alien_ground *ground, uint32_t species, float speed)
{
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	uint32_t planted[RG_ALIEN_MAX_LIMBS];
	uint32_t on_ground[RG_ALIEN_MAX_LIMBS];
	uint32_t limbs = 0;
	uint32_t frames = 90;

	memset(planted, 0, sizeof(planted));
	memset(on_ground, 0, sizeof(on_ground));
	rg_alien_genome_make(species, 8081u, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 5u, &anim);
	anim.gait_phase = 0.31f;

	for (uint32_t frame = 0; frame < frames; frame++) {
		rg_alien_pose pose;

		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, speed, 0.0f);
		rg_alien_pose_solve(&genome, &skeleton, &anim, ground, origin_root(), &pose);
		for (uint32_t limb = 0; limb < skeleton.limb_count; limb++) {
			if (skeleton.wing_limb[0] == limb || skeleton.wing_limb[1] == limb) {
				continue;
			}
			RG_CHECK(rg_isfinite_f(pose.foot_local[limb].x));
			RG_CHECK(rg_isfinite_f(pose.foot_local[limb].y));
			RG_CHECK(rg_isfinite_f(pose.foot_local[limb].z));
			if (pose.foot_planted[limb]) {
				planted[limb]++;
				if (fabsf(pose.foot_local[limb].y) < 0.10f) {
					on_ground[limb]++;
				}
			}
		}
	}
	for (uint32_t limb = 0; limb < skeleton.limb_count; limb++) {
		if (skeleton.wing_limb[0] == limb || skeleton.wing_limb[1] == limb) {
			continue;
		}
		limbs++;
		/* Every foot takes its turn on the ground during a cycle... */
		RG_CHECK(planted[limb] > frames / 10u);
		/* ...and a planted foot is actually touching it. */
		RG_CHECK(on_ground[limb] == planted[limb]);
	}
	RG_CHECK(limbs > 0);
}

RG_TEST(test_alien_gait_advances_with_distance)
{
	rg_alien_genome genome;
	rg_alien_anim anim;
	float previous = 0.0f;
	uint32_t wraps = 0;

	rg_alien_genome_make(RG_ALIEN_SPECIES_SWARMER, 3u, &genome);
	rg_alien_anim_init(&genome, 3u, &anim);
	previous = anim.gait_phase;

	for (uint32_t tick = 0; tick < 600; tick++) {
		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, 6.0f, 0.1f);
		RG_CHECK(anim.gait_phase >= 0.0f && anim.gait_phase < 1.0f);
		if (anim.gait_phase < previous) {
			wraps++;
		}
		previous = anim.gait_phase;
	}
	RG_CHECK(wraps >= 8u);

	/* A stationary creature does not step. */
	{
		float still = anim.gait_phase;

		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, 0.0f, 0.0f);
		RG_CHECK(fabsf(anim.gait_phase - still) < 1e-6f);
	}
}

RG_TEST(test_alien_feet_stand_on_the_ground)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_ground ground = flat_ground();

		if (species == RG_ALIEN_SPECIES_SERPENT || species == RG_ALIEN_SPECIES_WINGED) {
			continue; /* no weight-bearing limbs beyond wings */
		}
		check_feet_reach_ground(&ground, species, 3.5f);
	}
}

RG_TEST(test_alien_feet_follow_a_slope)
{
	rg_alien_ground ground = slope_ground();
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	uint32_t matches = 0;
	uint32_t planted = 0;

	rg_alien_genome_make(RG_ALIEN_SPECIES_STALKER, 4242u, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 9u, &anim);

	for (uint32_t frame = 0; frame < 90; frame++) {
		rg_alien_pose pose;
		rg_transform root = origin_root();

		root.position.z = 3.0f;
		root.position.y = slope_height(NULL, 0.0f, 3.0f);
		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, 4.0f, 0.0f);
		rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, root, &pose);

		for (uint32_t limb = 0; limb < skeleton.limb_count; limb++) {
			rg_vec3 foot = pose.foot_local[limb];
			float expected;

			if (!pose.foot_planted[limb]) {
				continue;
			}
			planted++;
			expected = slope_height(NULL, foot.x, 3.0f + foot.z) - root.position.y;
			if (fabsf(foot.y - expected) < 0.12f) {
				matches++;
			}
		}
	}
	/* On a slope the standing feet stay on the surface instead of at one flat
	 * height: most planted-foot samples land on the terrain. */
	RG_CHECK(planted > 10u);
	RG_CHECK(matches * 4u >= planted * 3u);
}

RG_TEST(test_alien_pose_is_stable_over_ten_thousand_ticks)
{
	rg_alien_ground ground = flat_ground();
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	uint32_t bad = 0;

	rg_alien_genome_make(RG_ALIEN_SPECIES_BURROWER, 15u, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 15u, &anim);

	for (uint32_t tick = 0; tick < 10000; tick++) {
		rg_alien_pose pose;
		float speed = 2.0f + 2.0f * sinf((float)tick * 0.01f);

		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, speed, 0.4f);
		if ((tick % 97u) != 0) {
			continue;
		}
		rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, origin_root(), &pose);
		for (uint32_t joint = 0; joint < skeleton.joint_count; joint++) {
			const rg_quat *q = &pose.rotation[joint];
			float length_sq = q->x * q->x + q->y * q->y + q->z * q->z + q->w * q->w;

			if (!rg_isfinite_f(length_sq) || fabsf(length_sq - 1.0f) > 0.01f) {
				bad++;
			}
		}
	}
	RG_CHECK_INT(bad, 0);
}

RG_TEST(test_alien_hit_reaction_decays)
{
	rg_alien_genome genome;
	rg_alien_anim anim;
	rg_alien_skeleton skeleton;
	rg_alien_pose rest;
	rg_alien_pose hit;
	rg_alien_pose recovered;
	rg_alien_ground ground = flat_ground();
	float hit_difference;
	float recovered_difference;

	rg_alien_genome_make(RG_ALIEN_SPECIES_STALKER, 61u, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 61u, &anim);
	rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, origin_root(), &rest);

	rg_alien_anim_react(&genome, &anim, rg_v3(1.0f, 0.0f, 0.0f), 1.0f);
	RG_CHECK(anim.reaction > 0.9f);
	rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, origin_root(), &hit);
	RG_CHECK(memcmp(&hit, &rest, sizeof(hit)) != 0);

	for (uint32_t tick = 0; tick < 90; tick++) {
		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, 0.0f, 0.0f);
	}
	RG_CHECK(anim.reaction < 0.01f);
	rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, origin_root(), &recovered);

	hit_difference = fabsf(hit.rotation[skeleton.head_joint].y -
			       rest.rotation[skeleton.head_joint].y) +
			 fabsf(hit.root_offset.y - rest.root_offset.y);
	recovered_difference = fabsf(recovered.rotation[skeleton.head_joint].y -
				     rest.rotation[skeleton.head_joint].y);
	RG_CHECK(hit_difference >= recovered_difference);
	RG_CHECK(recovered_difference < 0.02f);
}
