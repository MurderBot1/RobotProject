#ifndef RG_SCI_ANIM_H
#define RG_SCI_ANIM_H

/* Procedural animation for the scientists: idle, walk, run, working at a station,
 * flinch on a hit, and a collapse on death. No clip data, no keyframes, no baking:
 * a pose is a function of state, solved every tick.
 *
 * Contract
 *  - Fixed 1/60 s step, exactly like every other simulation system. `update`
 *    advances state; `pose` is pure in that state, so the render path can
 *    interpolate between the previous and current tick.
 *  - Gait phase advances with distance travelled, never with wall time, so a foot
 *    does not skate when a person slows down or stops.
 *  - Feet are placed by two-bone IK onto world targets sampled from the ground
 *    callback, so a scientist walks a slope, a step and flat terrain through the
 *    same code path.
 *  - Personal rhythm comes from the genome: two scientists idle out of phase, walk
 *    at different cadences and have different tells, so a group never looks like
 *    one animation played eight times.
 *  - Hit is layered additively over whatever the person was doing; death takes
 *    over the whole body from the current pose, so a collision never snaps.
 *  - No allocation, no logging, no device access.
 *
 * Threading: state is owned by the world's update; poses may be evaluated per
 * person on any thread afterwards.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_sci_appearance.h"
#include "rg_sci_identity.h"
#include "rg_skeleton.h"

typedef enum {
	RG_SCI_ANIM_IDLE = 0,
	RG_SCI_ANIM_WALK = 1,
	RG_SCI_ANIM_RUN = 2,
	RG_SCI_ANIM_WORK = 3,
	RG_SCI_ANIM_HIT = 4,
	RG_SCI_ANIM_DEATH = 5,
	RG_SCI_ANIM_COUNT = 6
} rg_sci_anim_mode;

/* How a person stands when they are not doing anything. Chosen once from the
 * genome and held: the stance is what a group of eight reads as eight people
 * standing, rather than one A-pose repeated. */
typedef enum {
	RG_SCI_STANCE_RELAXED = 0,	 /* arms down, personal elbow flex and shoulder roll */
	RG_SCI_STANCE_HAND_ON_HIP = 1,	 /* one hand on the crest, elbow flared back */
	RG_SCI_STANCE_ARMS_FOLDED = 2,	 /* forearms crossed, hands under the opposite biceps */
	RG_SCI_STANCE_HOLDING_INSTRUMENT = 3, /* one hand up in front, closed round a tool */
	RG_SCI_STANCE_HANDS_BEHIND_BACK = 4,  /* clasped behind the pelvis, chest open */
	RG_SCI_STANCE_COUNT = 5
} rg_sci_stance;

/* Ground height under a world point. A null callback means a flat plane at y = 0. */
typedef struct {
	float (*height)(void *user, float x, float z);
	void *user;
} rg_sci_ground;

typedef struct {
	rg_vec3 position;  /* between the feet, world space */
	float yaw;	   /* facing, radians; 0 faces -Z */
	float velocity;	   /* planar speed, m/s, always >= 0 */
	rg_vec3 look_at;   /* world point the head tracks; equals position when ignored */
	bool tracking;	   /* false leaves the head on the body's own forward */
	bool grounded;
	uint32_t wanted;   /* rg_sci_anim_mode the world wants; HIT/DEATH override it */
	uint32_t work_style; /* role-derived station loop */
	/* Severity and direction of the last hit, consumed by rg_sci_anim_hit. */
	float death_roll; /* -1..1, which side the body falls towards */
} rg_sci_anim_input;

typedef struct {
	uint32_t mode;
	float mode_time; /* seconds in the current mode */
	float time;	 /* seconds since reset, for the slow cycles */
	float phase;	 /* gait phase 0..1 */
	float speed;	 /* smoothed planar speed */

	float yaw;	    /* smoothed facing */
	float yaw_rate;
	rg_vec3 position;   /* smoothed root position */
	float lean;	    /* forward lean, radians */
	float crouch;	    /* knee bend, 0..1 */
	float bob;
	float stagger;	    /* side-step impulse from a hit, decays */

	rg_vec3 foot_l, foot_r;	     /* current foot targets */
	rg_vec3 foot_prev_l, foot_prev_r; /* last planted positions */
	bool planted_l, planted_r;
	float foot_lift_l, foot_lift_r;

	float hit_time;	   /* seconds since the last hit */
	float hit_severity; /* 0..1 */
	rg_vec3 hit_dir;	   /* world-space direction the impact came from */

	float death_time;   /* 0..1 progress through the collapse */
	rg_vec3 fall_dir;   /* world-space horizontal direction the body falls */
	float death_settle; /* extra sag once down */

	float breath_phase;
	float scan_phase;
	float sway_phase;
	float tell_phase;
	uint32_t tell;	    /* which idle behaviour this person has */
	float work_phase;
	float head_yaw, head_pitch; /* smoothed head aim, for look-at and saccades */
	float arm_swing;
	float work_lean;

	/* Personal stand, decoded once from the genome and held for life. It is part
	 * of the state rather than of the pose so an idle reads the same at any time:
	 * the stance is who they are, not something they do once every few seconds. */
	uint32_t stance;	/* rg_sci_stance */
	uint32_t stance_side;	/* which hand the stance uses: 0 left, 1 right */
	float stance_bias;	/* 0..1, shapes the stance: how high the hand, how tight */
	float stance_width;	/* lateral half-step of the feet, metres */
	float elbow_flex;	/* 0..1: how folded a hanging arm is */
	float shoulder_roll;	/* -1..1: extra, asymmetric clavicle roll */
} rg_sci_anim_state;

/* Seeds the personal phases, idle tell and cadence from the genome: two people
 * never start in phase. */
void rg_sci_anim_reset(rg_sci_anim_state *state, const rg_sci_genome *genome);

/* Applies a hit. `world_direction` points from the impact towards the person, i.e.
 * the direction the body is pushed. `severity` is 0..1; above 0.75 the person is
 * knocked into the death state instead of flinching. */
void rg_sci_anim_hit(rg_sci_anim_state *state, rg_vec3 world_direction, float severity);

/* Advances one fixed step. */
void rg_sci_anim_update(rg_sci_anim_state *state, const rg_sci_anim_input *in, float dt);

/* Fills a full-body pose for the current state: gait, station loop, flinch and
 * collapse, clamped to joint limits. `appearance` supplies posture and build, and
 * `ground` may be NULL for flat ground. */
void rg_sci_anim_pose(const rg_skeleton *skeleton, const rg_sci_appearance *appearance,
		      const rg_sci_anim_state *state, const rg_sci_anim_input *in,
		      const rg_sci_ground *ground, rg_pose *out_pose);

bool rg_sci_anim_is_dead(const rg_sci_anim_state *state);

#endif
