#include "harness.h"

#include <math.h>
#include <string.h>

#include "tests.h"

#include "rg_math.h"
#include "rg_weapons.h"

/* The weapons module runs at the architecture's fixed step. Every test advances
   the same 1/60 s the game does. */
#define STEP (1.0f / 60.0f)
#define NEAR(a, b) RG_CHECK(fabsf((a) - (b)) < 1e-4f)
#define NEAR_TOL(a, b, tol) RG_CHECK(fabsf((a) - (b)) <= (tol))

/* Reticle flash windows, the documented contract of rg_hit_feedback. */
#define HIT_FLASH_TIME 0.45f
#define KILL_FLASH_TIME 1.2f

#define MAX_TRACKED_SHOTS 64
#define CONE_SHOTS 10000

/* A world that either always misses or always hits at a fixed distance along
   the ray, and records what it was asked. */
typedef struct {
	float hit_distance; /* <= 0 misses */
	int casts;
	rg_vec3 origin;
	rg_vec3 direction;
	float max_distance;
	uint32_t surface_seen;
} fake_world;

static bool fake_cast(void *user, rg_ray ray, float max_distance, rg_vec3 *out_point,
		      rg_vec3 *out_normal, uint32_t *out_surface, float *out_distance)
{
	fake_world *world = (fake_world *)user;

	world->casts++;
	world->origin = ray.origin;
	world->direction = ray.direction;
	world->max_distance = max_distance;
	if (!(world->hit_distance > 0.0f) || world->hit_distance > max_distance) {
		return false;
	}
	*out_point = rg_v3_add(ray.origin, rg_v3_scale(ray.direction, world->hit_distance));
	*out_normal = rg_v3(0.0f, 1.0f, 0.0f);
	*out_surface = 42u;
	*out_distance = world->hit_distance;
	return true;
}

static rg_weapon_ray_world make_world(fake_world *fake, float hit_distance)
{
	rg_weapon_ray_world world;

	fake->hit_distance = hit_distance;
	fake->casts = 0;
	fake->origin = rg_v3(0.0f, 0.0f, 0.0f);
	fake->direction = rg_v3(0.0f, 0.0f, 0.0f);
	fake->max_distance = 0.0f;
	fake->surface_seen = 0u;
	world.cast = fake_cast;
	world.user = fake;
	return world;
}

static void prepare(rg_weapons *weapons, rg_vec3 muzzle)
{
	int i;

	rg_weapons_init(weapons);
	for (i = 0; i < (int)RG_WEAPON_COUNT; i++) {
		rg_weapons_set_muzzle(weapons, (rg_weapon_id)i, muzzle, rg_quat_identity());
	}
}

static float angle_between(rg_vec3 a, rg_vec3 b)
{
	float d = rg_v3_dot(rg_v3_normalize(a), rg_v3_normalize(b));

	return acosf(rg_clamp_f(d, -1.0f, 1.0f));
}

RG_TEST(test_weapons_table_contract)
{
	const rg_weapon_def *table = rg_weapon_table();
	int i;

	RG_CHECK(table != NULL);
	RG_CHECK_STR(table[RG_WEAPON_ARC_L].name, "arc");
	RG_CHECK_STR(table[RG_WEAPON_PULSE_R].name, "pulse");
	RG_CHECK_STR(table[RG_WEAPON_CANNON_BACK].name, "cannon");

	NEAR(table[RG_WEAPON_ARC_L].fire_interval, 1.0f / 6.0f);
	NEAR(table[RG_WEAPON_PULSE_R].fire_interval, 1.0f / 3.0f);
	NEAR(table[RG_WEAPON_CANNON_BACK].fire_interval, 1.6f);
	NEAR(table[RG_WEAPON_CANNON_BACK].deploy_time, 0.45f);
	NEAR(table[RG_WEAPON_CANNON_BACK].charge_time, 0.55f);
	NEAR(table[RG_WEAPON_CANNON_BACK].cycle_time, 0.7f);

	for (i = 0; i < (int)RG_WEAPON_COUNT; i++) {
		const rg_weapon_def *def = &table[i];

		RG_CHECK(def->fire_interval > 0.0f);
		RG_CHECK(def->range > 0.0f);
		RG_CHECK(def->damage > 0.0f);
		RG_CHECK(def->spread_max >= def->spread_base);
		RG_CHECK(def->spread_base > 0.0f);
		RG_CHECK(def->heat_limit > 0.0f);
		RG_CHECK(def->heat_per_shot <= def->heat_limit);
		RG_CHECK(def->falloff_end >= def->falloff_start);
		RG_CHECK(def->falloff_start <= def->range);
		RG_CHECK(def->min_damage_fraction > 0.0f && def->min_damage_fraction <= 1.0f);
		RG_CHECK(def->camera_recovery > 0.0f && def->camera_recovery <= 1.0f);
		/* The hands keep moving after the camera has settled. */
		RG_CHECK(def->recoil_pitch >= 2.0f * def->camera_pitch);
		RG_CHECK(def->recoil_yaw >= 2.0f * def->camera_yaw);
	}

	/* The cannon is one shot from cold: a second shot does not fit in the limit. */
	RG_CHECK(table[RG_WEAPON_CANNON_BACK].heat_per_shot * 2.0f >
		 table[RG_WEAPON_CANNON_BACK].heat_limit);
	/* The cannon has no falloff at all. */
	NEAR(table[RG_WEAPON_CANNON_BACK].min_damage_fraction, 1.0f);
	/* Only the cannon deploys and charges. */
	RG_CHECK(table[RG_WEAPON_ARC_L].deploy_time == 0.0f);
	RG_CHECK(table[RG_WEAPON_PULSE_R].deploy_time == 0.0f);
	RG_CHECK(table[RG_WEAPON_PULSE_R].energy_capacity > 0.0f);
	RG_CHECK(table[RG_WEAPON_PULSE_R].energy_per_shot > 0.0f);
	/* Three different cadences, not three damage numbers. */
	RG_CHECK(table[RG_WEAPON_ARC_L].fire_interval < table[RG_WEAPON_PULSE_R].fire_interval);
	RG_CHECK(table[RG_WEAPON_PULSE_R].fire_interval < table[RG_WEAPON_CANNON_BACK].fire_interval);
}

RG_TEST(test_weapons_arc_cadence_exact)
{
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t count;
	int shot_ticks[MAX_TRACKED_SHOTS];
	int shot_total = 0;
	int tick;

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	for (tick = 0; tick < 300; tick++) {
		uint32_t i;

		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &count);
		for (i = 0; i < count; i++) {
			RG_CHECK_INT(shots[i].weapon, RG_WEAPON_ARC_L);
			if (shot_total < MAX_TRACKED_SHOTS) {
				shot_ticks[shot_total] = tick;
			}
			shot_total++;
		}
	}
	/* Six shots a second for five seconds, with no drift. */
	RG_CHECK_INT(shot_total, 30);
	RG_CHECK_INT(weapons.shots_fired[RG_WEAPON_ARC_L], 30u);
	for (tick = 1; tick < 30; tick++) {
		RG_CHECK_INT(shot_ticks[tick] - shot_ticks[tick - 1], 10);
	}
	RG_CHECK_INT(shot_ticks[29], 290);

	/* The pulse rifle runs three a second on the same machine. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	shot_total = 0;
	for (tick = 0; tick < 300; tick++) {
		uint32_t i;

		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &count);
		for (i = 0; i < count; i++) {
			if (shot_total < MAX_TRACKED_SHOTS) {
				shot_ticks[shot_total] = tick;
			}
			shot_total++;
		}
	}
	RG_CHECK_INT(shot_total, 15);
	RG_CHECK_INT(shot_ticks[1] - shot_ticks[0], 20);
	RG_CHECK_INT(shot_ticks[14], 280);
}

RG_TEST(test_weapons_overheat_lockout)
{
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t count;
	int tick;
	int shots_seen = 0;
	int lock_ticks = 0;
	int resumed_after_lock = 0;
	int resume_tick = -1;
	int previous_overheated = 0;

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	for (tick = 0; tick < 600; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &count);
		RG_CHECK(count <= 1u);
		shots_seen += (int)count;
		if (weapons.weapons[RG_WEAPON_ARC_L].overheated) {
			lock_ticks++;
			/* Nothing fires while the weapon is over its heat limit. */
			RG_CHECK_INT(count, 0);
		} else if (previous_overheated) {
			/* The held trigger resumes on the tick the lock clears, once. */
			RG_CHECK_INT(count, 1);
			resumed_after_lock++;
			if (resume_tick < 0) {
				resume_tick = tick;
			}
		}
		if (!weapons.weapons[RG_WEAPON_ARC_L].overheated &&
		    weapons.weapons[RG_WEAPON_ARC_L].heat >
			    rg_weapon_table()[RG_WEAPON_ARC_L].heat_limit) {
			RG_CHECK(0);
		}
		previous_overheated = weapons.weapons[RG_WEAPON_ARC_L].overheated;
	}
	/* Ten seconds of held trigger overheats, clears, fires again: a burst weapon,
	   not an infinite stream. */
	RG_CHECK(lock_ticks > 10);
	RG_CHECK(resumed_after_lock >= 1);
	RG_CHECK(shots_seen < 60);
	RG_CHECK(shots_seen > 30);
	/* No catch-up burst: the shot after a resume waits a full interval again. */
	RG_CHECK(resume_tick >= 0);
	if (resume_tick >= 0) {
		int next = -1;
		int shot_at_resume = weapons.shots_fired[RG_WEAPON_ARC_L];

		prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
		for (tick = 0; tick <= resume_tick + 40; tick++) {
			rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L,
					rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
			if (tick > resume_tick && count > 0 && next < 0) {
				next = tick;
			}
		}
		RG_CHECK(shot_at_resume > 0);
		RG_CHECK_INT(next - resume_tick, 10);
	}
}

RG_TEST(test_weapons_energy_gate)
{
	rg_weapons weapons;
	fake_world fake;
	rg_weapon_ray_world world = make_world(&fake, 0.0f);
	rg_shot shots[4];
	uint32_t count;
	int tick;
	int first_shot = -1;
	const rg_weapon_def *def = rg_weapon_table();
	int i;

	/* With an empty cell the rifle cannot fire until the cell has recharged. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	weapons.weapons[RG_WEAPON_PULSE_R].energy = 0.0f;
	for (tick = 0; tick < 60 && first_shot < 0; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R,
				rg_v3(0.0f, 0.0f, -1.0f), &world, shots, 4, &count);
		if (count > 0) {
			first_shot = tick;
		}
	}
	/* 6 energy at 22 a second: about 0.27 s, never before the cell holds a shot. */
	RG_CHECK(first_shot >= 15);
	RG_CHECK(first_shot <= 20);
	NEAR_TOL(weapons.weapons[RG_WEAPON_PULSE_R].energy,
		 (float)(first_shot + 1) * def[RG_WEAPON_PULSE_R].energy_regen * STEP -
			 def[RG_WEAPON_PULSE_R].energy_per_shot,
		 1e-3f);

	/* A shot from a full cell costs exactly one shot's worth. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	RG_CHECK_INT(count, 1);
	NEAR(weapons.weapons[RG_WEAPON_PULSE_R].energy, 24.0f);
	NEAR(rg_weapons_energy_fraction(&weapons, RG_WEAPON_PULSE_R), 0.8f);
	/* Weapons with no cell report a full bar, not an empty one. */
	NEAR(rg_weapons_energy_fraction(&weapons, RG_WEAPON_ARC_L), 1.0f);
	NEAR(rg_weapons_energy_fraction(&weapons, RG_WEAPON_CANNON_BACK), 1.0f);

	/* The trigger held through an energy starvation does not burst afterwards. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	weapons.weapons[RG_WEAPON_PULSE_R].energy = 0.0f;
	for (i = 0; i < 3; i++) {
		weapons.weapons[RG_WEAPON_PULSE_R].energy = 0.0f;
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R,
				rg_v3(0.0f, 0.0f, -1.0f), &world, shots, 4, &count);
		RG_CHECK_INT(count, 0);
	}
}

RG_TEST(test_weapons_cannon_deploy_charge_cycle)
{
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t count;
	int tick;
	int shot_ticks[8];
	int shot_total = 0;
	int deployed_before_first_shot = 0;
	float heat_after_shot = 0.0f;

	prepare(&weapons, rg_v3(0.2f, 1.4f, 0.0f));
	for (tick = 0; tick < 400; tick++) {
		if (tick == 200) {
			/* Half way through, let go: the barrel stows. */
			rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4,
					&count);
			deployed_before_first_shot = weapons.weapons[RG_WEAPON_CANNON_BACK].deploy >
						     0.5f;
			continue;
		}
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
		if (count > 0) {
			/* A shot only ever leaves a fully deployed, fully charged barrel. */
			RG_CHECK(weapons.weapons[RG_WEAPON_CANNON_BACK].deploy >= 1.0f);
			heat_after_shot = weapons.weapons[RG_WEAPON_CANNON_BACK].heat;
			if (shot_total < 8) {
				shot_ticks[shot_total] = tick;
			}
			shot_total++;
		}
		if (tick < 40) {
			/* Deploying blocks charging, so nothing fires in the fold-out. */
			RG_CHECK(count == 0);
		}
	}
	RG_CHECK(deployed_before_first_shot);
	/* Unfold and charge: 0.45 s + 0.55 s lands on tick 58 of 60. */
	RG_CHECK(shot_ticks[0] >= 55 && shot_ticks[0] <= 62);
	RG_CHECK(shot_total >= 2);
	/* Then it must vent before it can fire again: a hard 2.2 s cycle. */
	RG_CHECK(shot_ticks[1] - shot_ticks[0] >= 120);
	RG_CHECK(shot_ticks[1] - shot_ticks[0] <= 145);
	/* The shot itself leaves the barrel over its limit: it has to vent. */
	RG_CHECK(heat_after_shot >
		 rg_weapon_table()[RG_WEAPON_CANNON_BACK].heat_limit - 0.05f);

	/* Releasing the trigger stows the barrel. */
	prepare(&weapons, rg_v3(0.2f, 1.4f, 0.0f));
	for (tick = 0; tick < 20; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
	}
	RG_CHECK(rg_weapons_deploy_fraction(&weapons) > 0.5f);
	RG_CHECK(rg_weapons_deploy_fraction(&weapons) < 1.0f);
	for (tick = 0; tick < 30; tick++) {
		rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4,
				&count);
	}
	NEAR(rg_weapons_deploy_fraction(&weapons), 0.0f);
	RG_CHECK_INT(weapons.shots_fired[RG_WEAPON_CANNON_BACK], 0u);

	/* Releasing mid-charge throws the charge away: the trigger has to build it
	 * again from zero after the barrel has folded out again. */
	prepare(&weapons, rg_v3(0.2f, 1.4f, 0.0f));
	for (tick = 0; tick < 45; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
	}
	RG_CHECK(weapons.weapons[RG_WEAPON_CANNON_BACK].charge > 0.05f);
	RG_CHECK_INT(count, 0);
	rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
	NEAR(weapons.weapons[RG_WEAPON_CANNON_BACK].charge, 0.0f);
}

RG_TEST(test_weapons_spread_cone_bounds)
{
	rg_weapons weapons;
	fake_world fake;
	rg_weapon_ray_world world = make_world(&fake, 0.0f);
	rg_shot shots[4];
	uint32_t count;
	int tick;
	int sampled = 0;
	float widest = 0.0f;
	float widest_cone = 0.0f;
	float max_cone = 0.0f;
	const rg_weapon_def *def = rg_weapon_table();

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	for (tick = 0; tick < 100000 && sampled < CONE_SHOTS; tick++) {
		float cone;

		/* Keep the trigger clear of the heat limit so the sampling itself is what
		   is being measured. */
		weapons.weapons[RG_WEAPON_ARC_L].heat = 0.0f;
		cone = rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L);
		if (cone > max_cone) {
			max_cone = cone;
		}
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				&world, shots, 4, &count);
		for (uint32_t i = 0; i < count; i++) {
			float angle = angle_between(shots[i].direction, rg_v3(0.0f, 0.0f, -1.0f));

			RG_CHECK(angle <= cone + 1e-5f);
			RG_CHECK(angle <= def[RG_WEAPON_ARC_L].spread_max + 1e-5f);
			RG_CHECK(fabsf(rg_v3_length(shots[i].direction) - 1.0f) < 1e-4f);
			if (angle > widest) {
				widest = angle;
				widest_cone = cone;
			}
			sampled++;
		}
	}
	RG_CHECK_INT(sampled, CONE_SHOTS);
	/* The samples fill the cone rather than sitting on the axis: the widest of ten
	   thousand shots is close to the cone it was fired from. */
	RG_CHECK(widest > 0.9f * widest_cone);
	RG_CHECK(max_cone >= def[RG_WEAPON_ARC_L].spread_max - 1e-5f);
	/* And the cone really was varied, not a single fixed value. */
	RG_CHECK(max_cone > def[RG_WEAPON_ARC_L].spread_base * 2.0f);
}

RG_TEST(test_weapons_spread_blooms_and_settles)
{
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t count;
	int tick;
	const rg_weapon_def *def = rg_weapon_table();

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	NEAR(rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L), def[RG_WEAPON_ARC_L].spread_base);
	/* Two seconds of held fire widens the cone most of the way to its cap. */
	for (tick = 0; tick < 120; tick++) {
		weapons.weapons[RG_WEAPON_ARC_L].heat = 0.0f;
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &count);
	}
	RG_CHECK(rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L) >
		 def[RG_WEAPON_ARC_L].spread_base + 0.03f);
	RG_CHECK(rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L) <=
		 def[RG_WEAPON_ARC_L].spread_max);
	/* Releasing for two seconds returns it exactly to base. */
	for (tick = 0; tick < 120; tick++) {
		rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
	}
	NEAR(rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L), def[RG_WEAPON_ARC_L].spread_base);

	/* The same for the rifle, whose cone is much tighter. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	for (tick = 0; tick < 180; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &count);
	}
	RG_CHECK(rg_weapons_current_spread(&weapons, RG_WEAPON_PULSE_R) >
		 def[RG_WEAPON_PULSE_R].spread_base * 1.5f);
	RG_CHECK(rg_weapons_current_spread(&weapons, RG_WEAPON_PULSE_R) <=
		 def[RG_WEAPON_PULSE_R].spread_max);
	for (tick = 0; tick < 120; tick++) {
		rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
	}
	NEAR(rg_weapons_current_spread(&weapons, RG_WEAPON_PULSE_R), def[RG_WEAPON_PULSE_R].spread_base);
}

RG_TEST(test_weapons_damage_falloff)
{
	rg_weapons weapons;
	fake_world fake;
	rg_weapon_ray_world world;
	rg_shot shots[4];
	uint32_t count;
	const rg_weapon_def *def = rg_weapon_table();
	float previous = 0.0f;
	float distance;

	/* Arc emitter: full damage to 6 m, a quarter at 12 m and beyond. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 6.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	RG_CHECK_INT(count, 1);
	NEAR(shots[0].damage, 34.0f);
	RG_CHECK_INT(shots[0].surface, 42);
	NEAR(shots[0].distance, 6.0f);

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 12.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	RG_CHECK_INT(count, 1);
	NEAR(shots[0].damage, 8.5f);

	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 9.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	NEAR(shots[0].damage, 34.0f * (1.0f - 0.75f * 0.5f));

	/* Monotonic non-increasing across the whole window, endpoints included. */
	previous = 1e9f;
	for (distance = 0.5f; distance <= 14.0f; distance += 0.25f) {
		prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
		world = make_world(&fake, distance);
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				&world, shots, 4, &count);
		RG_CHECK_INT(count, 1);
		RG_CHECK(shots[0].hit);
		RG_CHECK(shots[0].damage <= previous + 1e-4f);
		RG_CHECK(shots[0].damage >= 8.5f - 1e-4f);
		RG_CHECK(shots[0].damage <= 34.0f + 1e-4f);
		previous = shots[0].damage;
	}

	/* A hit past the weapon's range is not a hit at all. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 40.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	RG_CHECK_INT(count, 1);
	RG_CHECK(!shots[0].hit);
	NEAR(shots[0].damage, 0.0f);
	/* The provider is asked for no more than the weapon's range. */
	NEAR(fake.max_distance, def[RG_WEAPON_ARC_L].range);

	/* Rifle: half damage at the end of its window. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 28.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	NEAR(shots[0].damage, 22.0f);
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 55.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	NEAR(shots[0].damage, 11.0f);
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 41.5f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, rg_v3(0.0f, 0.0f, -1.0f), &world,
			shots, 4, &count);
	NEAR(shots[0].damage, 16.5f);

	/* Cannon: 320 at any distance inside its range. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	world = make_world(&fake, 150.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK, rg_v3(0.0f, 0.0f, -1.0f),
			NULL, shots, 4, &count);
	for (int i = 0; i < 60; i++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), &world, shots, 4, &count);
		if (count > 0) {
			NEAR(shots[0].damage, 320.0f);
			break;
		}
	}
}

RG_TEST(test_weapons_hitscan_provider)
{
	rg_weapons weapons;
	fake_world fake;
	rg_weapon_ray_world world;
	rg_shot shots[4];
	uint32_t count;
	rg_vec3 muzzle = rg_v3(0.35f, 1.2f, -0.6f);
	rg_vec3 aim = rg_v3(0.0f, 0.0f, -1.0f);

	/* A hit reports the provider's point, distance and surface. */
	prepare(&weapons, muzzle);
	world = make_world(&fake, 9.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, aim, &world, shots, 4, &count);
	RG_CHECK_INT(count, 1);
	RG_CHECK_INT(fake.casts, 1);
	RG_CHECK(shots[0].hit);
	NEAR(shots[0].origin.x, muzzle.x);
	NEAR(shots[0].origin.y, muzzle.y);
	NEAR(shots[0].origin.z, muzzle.z);
	NEAR(shots[0].distance, 9.0f);
	RG_CHECK_INT(shots[0].surface, 42);
	NEAR(shots[0].normal.y, 1.0f);
	/* The point is the one the provider produced: distance along the ray. */
	NEAR(rg_v3_distance(shots[0].point,
			    rg_v3_add(muzzle, rg_v3_scale(shots[0].direction, 9.0f))),
	     0.0f);
	/* And the direction is inside the cone of the aim. */
	RG_CHECK(angle_between(shots[0].direction, aim) <=
		 rg_weapon_table()[RG_WEAPON_ARC_L].spread_base + 1e-5f);
	NEAR(rg_v3_length(shots[0].direction), 1.0f);

	/* A miss reports no hit and no damage, and still reaches the provider. */
	prepare(&weapons, muzzle);
	world = make_world(&fake, 0.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, aim, &world, shots, 4, &count);
	RG_CHECK_INT(count, 1);
	RG_CHECK_INT(fake.casts, 1);
	RG_CHECK(!shots[0].hit);
	NEAR(shots[0].damage, 0.0f);
	RG_CHECK_INT(shots[0].surface, 0);

	/* No world at all is a miss, not a crash. */
	prepare(&weapons, muzzle);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, aim, NULL, shots, 4, &count);
	RG_CHECK_INT(count, 1);
	RG_CHECK(!shots[0].hit);
	NEAR(shots[0].damage, 0.0f);

	/* The origin is the muzzle the caller set for each weapon separately. */
	rg_weapons_init(&weapons);
	rg_weapons_set_muzzle(&weapons, RG_WEAPON_PULSE_R, rg_v3(0.0f, 2.0f, 0.0f),
			      rg_quat_identity());
	world = make_world(&fake, 3.0f);
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_PULSE_R, aim, &world, shots, 4, &count);
	RG_CHECK_INT(count, 1);
	NEAR(shots[0].origin.y, 2.0f);
}

RG_TEST(test_weapons_recoil_spring)
{
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t count;
	int tick;
	const rg_weapon_def *def = rg_weapon_table();
	int id;

	for (id = 0; id < (int)RG_WEAPON_COUNT; id++) {
		float peak = 0.0f;
		float total = 0.0f;
		float first_delta;
		float previous = 0.0f;
		int fired = 0;

		prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
		for (tick = 0; tick < 400 && fired == 0; tick++) {
			rg_weapons_step(&weapons, STEP, 1u << id, rg_v3(0.0f, 0.0f, -1.0f), NULL,
					shots, 4, &count);
			fired = (int)count;
		}
		RG_CHECK_INT(fired, 1);
		first_delta = rg_weapons_take_kick(&weapons).pitch;
		total = first_delta;
		peak = fabsf(total);
		for (tick = 0; tick < 119; tick++) {
			float delta = rg_weapons_take_kick(&weapons).pitch;

			previous = total;
			total += delta;
			if (fabsf(total) > peak) {
				peak = fabsf(total);
			}
		}
		/* A shot's view kick peaks at the weapon's camera kick: the springy part and
		   the residue the aim keeps add up to exactly one kick. */
		NEAR_TOL(peak, def[id].camera_pitch, 0.1f * def[id].camera_pitch);
		/* What springs back and what stays: two seconds later the aim has moved by
		   the residue the recovery fraction says it keeps. */
		NEAR_TOL(total, def[id].camera_pitch * (1.0f - def[id].camera_recovery),
			 0.1f * def[id].camera_pitch);
		/* The kick arrives over several ticks rather than as one step. */
		RG_CHECK(fabsf(first_delta) < peak);
		RG_CHECK(previous != 0.0f);
	}

	/* A continuous burst walks the view up: the aim ends higher than it started. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	{
		float burst_peak = 0.0f;

		for (tick = 0; tick < 60; tick++) {
			rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L,
					rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
			(void)rg_weapons_take_kick(&weapons);
			if (fabsf(weapons.recoil_pitch) > burst_peak) {
				burst_peak = fabsf(weapons.recoil_pitch);
			}
		}
		/* Six shots in a second climb higher than one shot's peak. */
		RG_CHECK(burst_peak >
			 def[RG_WEAPON_ARC_L].camera_pitch * def[RG_WEAPON_ARC_L].camera_recovery);
	}
	for (tick = 0; tick < 180; tick++) {
		rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &count);
		(void)rg_weapons_take_kick(&weapons);
	}
	RG_CHECK(fabsf(weapons.recoil_pitch) < 1e-4f);
	RG_CHECK(fabsf(weapons.recoil_yaw) < 1e-4f);
}

RG_TEST(test_weapons_hit_feedback)
{
	rg_hit_feedback feedback;
	int tick;

	memset(&feedback, 0, sizeof feedback);
	feedback.hit_time = -1.0f;
	feedback.kill_time = -1.0f;
	for (tick = 0; tick < 10; tick++) {
		rg_hit_feedback_update(&feedback, STEP);
	}
	NEAR(feedback.hit_time, -1.0f);
	NEAR(feedback.kill_time, -1.0f);

	rg_hit_feedback_note_hit(&feedback, rg_v3(1.0f, 2.0f, 3.0f));
	NEAR(feedback.hit_time, 0.0f);
	NEAR(feedback.hit_point.y, 2.0f);
	for (tick = 0; tick < 6; tick++) {
		rg_hit_feedback_update(&feedback, STEP);
	}
	NEAR(feedback.hit_time, 6.0f * STEP);
	RG_CHECK(feedback.hit_time >= 0.0f);
	/* Past its window the mark clears rather than running forever. */
	for (tick = 0; tick < 40; tick++) {
		rg_hit_feedback_update(&feedback, STEP);
	}
	RG_CHECK(feedback.hit_time < 0.0f);
	RG_CHECK(HIT_FLASH_TIME < 40.0f * STEP);

	/* A kill owns the reticle and clears any live hit flash. */
	rg_hit_feedback_note_hit(&feedback, rg_v3(0.0f, 0.0f, 0.0f));
	rg_hit_feedback_note_kill(&feedback);
	NEAR(feedback.kill_time, 0.0f);
	RG_CHECK(feedback.hit_time < 0.0f);
	for (tick = 0; tick < 30; tick++) {
		rg_hit_feedback_update(&feedback, STEP);
	}
	NEAR(feedback.kill_time, 30.0f * STEP);
	RG_CHECK(feedback.kill_time < KILL_FLASH_TIME);
	for (tick = 0; tick < 60; tick++) {
		rg_hit_feedback_update(&feedback, STEP);
	}
	RG_CHECK(feedback.kill_time < 0.0f);

	/* Non-positive steps and a null pointer are ignored, not UB. */
	rg_hit_feedback_update(&feedback, -1.0f);
	rg_hit_feedback_update(NULL, STEP);
	rg_hit_feedback_note_hit(NULL, rg_v3(0.0f, 0.0f, 0.0f));
	rg_hit_feedback_note_kill(NULL);
	RG_CHECK(feedback.kill_time < 0.0f);
}

RG_TEST(test_weapons_determinism)
{
	rg_weapons a;
	rg_weapons b;
	rg_weapons c;
	rg_shot shots_a[4];
	rg_shot shots_b[4];
	rg_shot shots_c[4];
	uint32_t count_a;
	uint32_t count_b;
	uint32_t count_c;
	int tick;
	int different = 0;

	prepare(&a, rg_v3(0.3f, 1.3f, 0.0f));
	prepare(&b, rg_v3(0.3f, 1.3f, 0.0f));
	prepare(&c, rg_v3(0.3f, 1.3f, 0.0f));
	c.rng = 0x1234567u;

	for (tick = 0; tick < 900; tick++) {
		uint32_t mask = 0u;
		rg_vec3 aim = rg_v3(sinf((float)tick * 0.05f) * 0.4f, 0.1f, -1.0f);
		uint32_t i;

		if ((tick / 7) % 2 == 0) {
			mask |= 1u << RG_WEAPON_ARC_L;
		}
		if ((tick / 11) % 3 != 0) {
			mask |= 1u << RG_WEAPON_PULSE_R;
		}
		if (tick > 120 && (tick / 97) % 2 == 0) {
			mask |= 1u << RG_WEAPON_CANNON_BACK;
		}
		rg_weapons_step(&a, STEP, mask, aim, NULL, shots_a, 4, &count_a);
		rg_weapons_step(&b, STEP, mask, aim, NULL, shots_b, 4, &count_b);
		rg_weapons_step(&c, STEP, mask, aim, NULL, shots_c, 4, &count_c);
		RG_CHECK_INT(count_a, count_b);
		RG_CHECK_INT(count_a, count_c);
		for (i = 0; i < count_a; i++) {
			RG_CHECK(memcmp(&shots_a[i].direction, &shots_b[i].direction,
					sizeof(rg_vec3)) == 0);
			RG_CHECK(shots_a[i].weapon == shots_b[i].weapon);
			RG_CHECK(shots_a[i].damage == shots_b[i].damage);
			if (memcmp(&shots_a[i].direction, &shots_c[i].direction,
				   sizeof(rg_vec3)) != 0) {
				different++;
			}
		}
		(void)rg_weapons_take_kick(&a);
		(void)rg_weapons_take_kick(&b);
		(void)rg_weapons_take_kick(&c);
	}
	RG_CHECK(a.shots_fired[RG_WEAPON_ARC_L] > 20u);
	RG_CHECK(a.shots_fired[RG_WEAPON_CANNON_BACK] >= 2u);
	for (tick = 0; tick < (int)RG_WEAPON_COUNT; tick++) {
		RG_CHECK_INT(a.shots_fired[tick], b.shots_fired[tick]);
		RG_CHECK(a.weapons[tick].heat == b.weapons[tick].heat);
		RG_CHECK(a.weapons[tick].energy == b.weapons[tick].energy);
		RG_CHECK(a.weapons[tick].bloom == b.weapons[tick].bloom);
		RG_CHECK(a.weapons[tick].cooldown == b.weapons[tick].cooldown);
		RG_CHECK(a.weapons[tick].charge == b.weapons[tick].charge);
		RG_CHECK(a.weapons[tick].deploy == b.weapons[tick].deploy);
		RG_CHECK(a.weapons[tick].overheated == b.weapons[tick].overheated);
	}
	RG_CHECK(a.rng == b.rng);
	RG_CHECK(a.time == b.time);
	RG_CHECK(a.recoil_pitch == b.recoil_pitch);
	RG_CHECK(a.recoil_yaw == b.recoil_yaw);
	/* A different seed really is a different shot pattern. */
	RG_CHECK(different > 10);
}

RG_TEST(test_weapons_edge_cases)
{
	rg_weapons weapons;
	rg_shot shots[2];
	uint32_t count = 123u;
	int tick;
	const rg_weapon_def *def = rg_weapon_table();

	/* A zero-capacity output buffer drops the report but not the shot. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), NULL,
			shots, 0, &count);
	RG_CHECK_INT(count, 0);
	RG_CHECK_INT(weapons.shots_fired[RG_WEAPON_ARC_L], 1u);

	/* A non-positive or non-finite step changes nothing. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	weapons.weapons[RG_WEAPON_ARC_L].heat = 0.5f;
	rg_weapons_step(&weapons, 0.0f, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), NULL,
			shots, 2, &count);
	RG_CHECK_INT(count, 0);
	NEAR(weapons.weapons[RG_WEAPON_ARC_L].heat, 0.5f);
	NEAR(weapons.time, 0.0f);
	rg_weapons_step(&weapons, -STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f), NULL,
			shots, 2, &count);
	RG_CHECK_INT(weapons.shots_fired[RG_WEAPON_ARC_L], 0u);

	/* A degenerate aim still produces a usable direction. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, 0.0f), NULL,
			shots, 2, &count);
	RG_CHECK_INT(count, 1);
	RG_CHECK(rg_isfinite_f(shots[0].direction.x));
	RG_CHECK(rg_isfinite_f(shots[0].direction.y));
	RG_CHECK(rg_isfinite_f(shots[0].direction.z));
	NEAR(rg_v3_length(shots[0].direction), 1.0f);

	/* The cone never exceeds the table's cap however long the trigger is held. */
	prepare(&weapons, rg_v3(0.0f, 1.0f, 0.0f));
	for (tick = 0; tick < 600; tick++) {
		weapons.weapons[RG_WEAPON_ARC_L].bloom = 1.0f;
		rg_weapons_step(&weapons, STEP, 0u, rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 2, &count);
	}
	NEAR(rg_weapons_current_spread(&weapons, RG_WEAPON_ARC_L), def[RG_WEAPON_ARC_L].spread_max);
	RG_CHECK(!rg_weapons_ready(&weapons, RG_WEAPON_CANNON_BACK));
	RG_CHECK(rg_weapons_ready(&weapons, RG_WEAPON_ARC_L));
	NEAR(rg_weapons_heat_fraction(&weapons, RG_WEAPON_ARC_L), 0.0f);

	/* Out-of-range weapon ids are refused rather than read out of bounds. */
	RG_CHECK(!rg_weapons_ready(&weapons, (rg_weapon_id)RG_WEAPON_COUNT));
	NEAR(rg_weapons_current_spread(&weapons, (rg_weapon_id)RG_WEAPON_COUNT), 0.0f);
	rg_weapons_set_muzzle(&weapons, (rg_weapon_id)RG_WEAPON_COUNT, rg_v3(9.0f, 9.0f, 9.0f),
			      rg_quat_identity());

	/* A cannon that is cooling is not ready, and the HUD fractions track it. */
	prepare(&weapons, rg_v3(0.2f, 1.4f, 0.0f));
	for (tick = 0; tick < 200; tick++) {
		rg_weapons_step(&weapons, STEP, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 2, &count);
	}
	RG_CHECK(!rg_weapons_ready(&weapons, RG_WEAPON_CANNON_BACK));
	RG_CHECK(rg_weapons_heat_fraction(&weapons, RG_WEAPON_CANNON_BACK) > 0.0f);
	RG_CHECK(rg_weapons_heat_fraction(&weapons, RG_WEAPON_CANNON_BACK) <= 1.0f);
	NEAR(rg_weapons_deploy_fraction(&weapons), 1.0f);
}
