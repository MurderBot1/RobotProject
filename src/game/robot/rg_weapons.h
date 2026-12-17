#ifndef RG_GAME_ROBOT_WEAPONS_H
#define RG_GAME_ROBOT_WEAPONS_H

/* The robot's three built-in weapons: left-hand arc emitter, right-hand pulse
 * rifle, and the shoulder-fired linear cannon on its back.
 *
 * Contract
 *  - Fixed 1/60 s step. `rg_weapons_step` is the only thing that mutates trigger
 *    state, cooldowns, heat, energy, charge, deploy and spread bloom; it never
 *    allocates and never touches a device, a scene or a body.
 *  - The world is injected as a ray provider. Tests pass a fake world; the game
 *    passes a physics raycast. Weapons never reach into physics directly.
 *  - Spread uses a plain xorshift seeded at init and advanced once per shot, so a
 *    given input stream produces the same shot pattern every run and the tests
 *    can assert the cone bound over ten thousand shots.
 *  - Muzzles come from the rig's sockets, pushed in with `rg_weapons_set_muzzle`
 *    before each step. Weapons own no transform of their own.
 *  - Recoil comes out as a per-tick delta the camera adds to its own aim, so the
 *    camera controller keeps ownership of where the player is looking.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"

typedef enum {
	RG_WEAPON_ARC_L = 0,
	RG_WEAPON_PULSE_R = 1,
	RG_WEAPON_CANNON_BACK = 2,
	RG_WEAPON_COUNT = 3,
} rg_weapon_id;

typedef struct {
	const char *name;
	float fire_interval; /* s between shots */
	float deploy_time;   /* s to unfold before charging; 0 for hand weapons */
	float charge_time;   /* s of trigger held before the first shot */
	float cycle_time;    /* extra lockout after a shot */
	float heat_per_shot;
	float heat_vent_rate; /* units/s */
	float heat_limit;
	float energy_per_shot;
	float energy_regen; /* units/s */
	float energy_capacity;
	float spread_base;      /* radians */
	float spread_bloom;     /* added per shot */
	float spread_decay;     /* radians/s */
	float spread_max;
	float damage;
	float falloff_start; /* metres */
	float falloff_end;
	float min_damage_fraction;
	float range;
	float recoil_pitch;  /* radians added to the arm rig per shot */
	float recoil_yaw;
	float camera_pitch;  /* radians added to the camera aim per shot */
	float camera_yaw;
	/* Fraction of the camera kick that springs back. The rest stays in the aim,
	   so 0.92 means a shot leaves 8% of its kick behind and a burst walks up. */
	float camera_recovery;
	float camera_recover_rate; /* 1/s */
	float sound_pitch;         /* synth pitch multiplier, for the audio adapter */
} rg_weapon_def;

typedef struct {
	float cooldown;
	float heat;
	float energy;
	float bloom;
	float charge;
	float deploy;
	bool trigger_held;
	bool deploy_requested;
	bool overheated;
	rg_vec3 muzzle;
	rg_quat rotation;
} rg_weapon_state;

typedef struct {
	rg_weapon_state weapons[RG_WEAPON_COUNT];
	/* View recoil the camera has not consumed: pitch/yaw offsets in radians and
	   the spring state that pulls them back. */
	float recoil_pitch;
	float recoil_yaw;
	float recoil_velocity_pitch;
	float recoil_velocity_yaw;
	/* The part of the kick that never comes back: that residue is what makes a
	   burst walk the view up instead of settling exactly where it started. It is
	   handed to the camera once, on the tick after the shot. */
	float drift_pitch;
	float drift_yaw;
	/* Monotonic counters, for HUD and tests. */
	uint32_t shots_fired[RG_WEAPON_COUNT];
	uint32_t rng;
	float time;
} rg_weapons;

/* Injectable world. `cast` returns false for a miss; on a hit it reports the
   point, the surface normal, a surface id (material/team) and the distance. */
typedef struct {
	bool (*cast)(void *user, rg_ray ray, float max_distance, rg_vec3 *out_point,
		     rg_vec3 *out_normal, uint32_t *out_surface, float *out_distance);
	void *user;
} rg_weapon_ray_world;

typedef struct {
	rg_weapon_id weapon;
	rg_vec3 origin;
	rg_vec3 direction;
	bool hit;
	rg_vec3 point;
	rg_vec3 normal;
	uint32_t surface;
	float distance;
	float damage;
} rg_shot;

typedef struct {
	float pitch;
	float yaw;
} rg_weapon_kick;

/* Weapon names, indexed by rg_weapon_id. */
const rg_weapon_def *rg_weapon_table(void);

void rg_weapons_init(rg_weapons *weapons);

/* Muzzle transform for this tick, from the rig socket. */
void rg_weapons_set_muzzle(rg_weapons *weapons, rg_weapon_id id, rg_vec3 origin,
			   rg_quat rotation);

/* Trigger bits are RG_WEAPON_ARC_L | 1 << id. Holding the cannon trigger starts
 * the deploy; releasing it stows the barrel. */
void rg_weapons_step(rg_weapons *weapons, float dt, uint32_t trigger_mask, rg_vec3 aim_direction,
		     const rg_weapon_ray_world *world, rg_shot *out_shots, uint32_t max_shots,
		     uint32_t *out_shot_count);

/* Per-tick change to the camera aim caused by recoil. The caller adds it to its
   own pitch/yaw; the recovery inside pulls back toward the pre-fire aim. */
rg_weapon_kick rg_weapons_take_kick(rg_weapons *weapons);

/* 0..1 readouts for the HUD. */
float rg_weapons_heat_fraction(const rg_weapons *weapons, rg_weapon_id id);
float rg_weapons_energy_fraction(const rg_weapons *weapons, rg_weapon_id id);
float rg_weapons_deploy_fraction(const rg_weapons *weapons);
bool rg_weapons_ready(const rg_weapons *weapons, rg_weapon_id id);

/* Spread cone actually in use right now, radians: base plus bloom. The HUD's
   crosshair gap reads this so the reticle tells the truth. */
float rg_weapons_current_spread(const rg_weapons *weapons, rg_weapon_id id);

/* Hit feedback for the reticle: decays after each hit, and a kill flashes
   longer than a hit. */
typedef struct {
	float hit_time;   /* seconds since the last hit, or < 0 for none */
	float kill_time;  /* seconds since the last kill, or < 0 for none */
	rg_vec3 hit_point;
} rg_hit_feedback;

/* A zeroed struct must not read as a live hit, so initialise through this. */
void rg_hit_feedback_reset(rg_hit_feedback *feedback);
void rg_hit_feedback_update(rg_hit_feedback *feedback, float dt);
void rg_hit_feedback_note_hit(rg_hit_feedback *feedback, rg_vec3 point);
void rg_hit_feedback_note_kill(rg_hit_feedback *feedback);

#endif
