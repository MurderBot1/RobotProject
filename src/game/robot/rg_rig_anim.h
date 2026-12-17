#ifndef RG_GAME_ROBOT_RIG_ANIM_H
#define RG_GAME_ROBOT_RIG_ANIM_H

/* Procedural animation for the robot: no clip data, no keyframes, no baking.
 *
 * Two animators share one solver:
 *  - the world rig, which is what other views, shadows and reflections see;
 *  - the first-person presentation rig, which is arms only and runs on the
 *    camera's own sway/recoil so the hands keep moving after the camera stops.
 *
 * Contract
 *  - Simulation runs at a fixed 1/60 s step. `rg_rig_anim_update` advances state
 *    and `rg_rig_anim_pose` is pure: same state plus same input yields the same
 *    pose, so the renderer can interpolate between two ticks.
 *  - Gait phase advances with distance travelled, never with wall time, so feet
 *    do not skate when speed changes.
 *  - The ground is a callback, so terrain streaming and the tests feed the same
 *    animator. A null callback means a flat plane at y = 0.
 *  - No allocation, no logging, no device access. Threaded by the caller.
 */

#include <stdbool.h>

#include "rg_math.h"
#include "rg_rig.h"
#include "rg_weapons.h"

/* Distance the robot covers per full gait cycle, metres. Phase 0..1 over one
   cycle; the pose reads phase directly. */
#define RG_RIG_GAIT_STRIDE 1.25f
#define RG_RIG_WALK_SPEED 2.4f
#define RG_RIG_RUN_SPEED 6.2f

typedef struct {
	float (*height)(void *user, float x, float z);
	void *user;
} rg_rig_ground;

typedef struct {
	/* Capsule bottom (the point between the feet) in world space. */
	rg_vec3 position;
	/* Facing yaw, radians, 0 = -Z. */
	float yaw;
	/* World planar velocity, m/s. */
	float velocity_x;
	float velocity_z;
	/* 0 = stand, 1 = fully crouched. */
	float crouch;
	/* Where the head should look, world space, unit length. */
	rg_vec3 aim_forward;
	/* Per-weapon recoil impulse this tick, 0..1 per shot, consumed by the arms. */
	float recoil[3];
	/* Back cannon deploy fraction, 0 stowed .. 1 over the shoulder. */
	float cannon_deploy;
	/* False while airborne: the legs then tuck instead of planting. */
	bool grounded;
	/* Vertical velocity, used for the landing compression. */
	float velocity_y;
} rg_rig_anim_input;

typedef struct {
	float time;
	float gait_phase;
	float speed;
	/* Stride used for the current speed; the phase advances one cycle per stride
	   of travel, so the planted foot is stationary in the world at any speed. */
	float stride;
	/* Smoothed values the pose reads so a step never snaps. */
	float lean;
	float crouch_smoothed;
	float bob;
	float landing;
	float airtime;
	/* Fastest descent seen while airborne, used for the landing compression. */
	float fall_speed;
	float yaw_rate;
	rg_vec3 foot_l;
	rg_vec3 foot_r;
	bool foot_planted_l;
	bool foot_planted_r;
	bool grounded_previous;
	float step_energy; /* 0..1, drives servo sound gain */
	/* Smoothed per-weapon arm recoil, radians, so a shot kicks the hands for a
	   few frames after the impulse. */
	float arm_recoil[3];
	float fp_phase; /* first-person presentation bob phase */
} rg_rig_anim_state;

void rg_rig_anim_reset(rg_rig_anim_state *state);

/* Advances the animator one fixed step. `in.recoil` is an impulse, not a level:
   the caller passes the same value once. */
void rg_rig_anim_update(rg_rig *rig, rg_rig_anim_state *state, const rg_rig_anim_input *in,
			float dt);

/* Fills a full-body pose for the given state. Applies spine/head aim, the gait,
   foot IK against `ground`, and clamps to joint limits. */
void rg_rig_anim_pose(const rg_rig *rig, const rg_rig_anim_state *state,
		      const rg_rig_anim_input *in, const rg_rig_ground *ground,
		      rg_pose *out_pose);

/* First-person presentation rig. */
typedef struct {
	float sway_x;
	float sway_y;
	float bob;
	/* Vertical camera offset from crouch and landing, metres. */
	float eye_offset;
	float pitch_kick;
	float yaw_kick;
	float kick_velocity_pitch;
	float kick_velocity_yaw;
	/* The arm spring lags the camera spring on purpose: softer and slower, so the
	   hands are still moving when the view has settled. */
	float arm_kick_pitch;
	float arm_kick_yaw;
	float arm_velocity_pitch;
	float arm_velocity_yaw;
	/* 0..1: how far the arms have settled back to rest. */
	float settle;
	float phase;
} rg_rig_fp_state;

typedef struct {
	/* Mouse/stick look delta this tick, radians. */
	float look_yaw;
	float look_pitch;
	/* Planar speed, m/s, and whether the robot is moving. */
	float speed;
	float speed_ratio; /* 0..1 of run speed */
	bool grounded;
	float crouch;
	float aim_pitch; /* radians, + is up */
	/* Weapon the hands are presenting: 0 arc, 1 pulse, 2 cannon. */
	int weapon;
	/* Recoil impulse this tick, radians of intended kick, written by weapons. */
	float kick_pitch;
	float kick_yaw;
	float cannon_deploy;
} rg_rig_fp_input;

void rg_rig_fp_reset(rg_rig_fp_state *state);

/* Advances sway, bob and the two recoil springs (camera and arms, different
   stiffness). Fixed step. */
void rg_rig_fp_update(rg_rig_fp_state *state, const rg_rig_fp_input *in, float dt);

/* Local-space camera offset the renderer adds to the head position, and the
   rotation kick to add to the camera orientation. Both are already smoothed. */
void rg_rig_fp_camera(const rg_rig_fp_state *state, rg_vec3 *out_offset, float *out_pitch,
		      float *out_yaw);

/* Arm-only pose for the presentation pass, in camera space: the animation places
 * the hands relative to the eye, so the rig's root is the camera and the legs
 * are left at rest. */
void rg_rig_fp_pose(const rg_rig *rig, const rg_rig_fp_state *state, const rg_rig_fp_input *in,
		    rg_pose *out_pose);

#endif
