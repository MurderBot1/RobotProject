#ifndef RG_ROVER_H
#define RG_ROVER_H

/* Rover vehicle model: a six-wheel rigid body on six independently sprung wheel
   hubs, with a combined-slip tyre model. See docs/design/rovers.md for the numbers
   and for why they are what they are.
 *
 * THREADING: one rover is owned and stepped by one thread — the main thread, in the
 * fixed-step tick. Nothing here is atomic and nothing here may be called from a job.
 *
 * ALLOCATION: none, ever. An `rg_rover` is a value the caller embeds; `rg_rover_step`
 * allocates nothing and is safe to call every tick forever.
 *
 * DEVICE-FREE: the model talks to the world only through `rg_rover_world`, a
 * raycast callback. Physics supplies it in the game (`rg_phys_raycast` against the
 * same heightfield the renderer draws); a test supplies an analytic surface. That
 * is the whole reason the driving behaviour is provable without a GPU.
 *
 * UNITS: metres, seconds, kilograms, radians. World space is +Y up and -Z forward,
 * as `rg_math.h` fixes it; body space shares those axes with the origin at the
 * centre of mass.
 *
 * DETERMINISM: identical state plus identical controls plus identical world
 * produce bit-identical state. There is no randomness, no time source and no
 * dependence on call order.
 */

#include <stdbool.h>

#include "math/rg_math.h"

#define RG_ROVER_WHEEL_COUNT 6
#define RG_ROVER_SUBSTEPS 4

/* Surface classes the tyre model distinguishes. The planet thread supplies the
   class at a point; the default below is a placeholder until it does. */
typedef enum {
	RG_SURFACE_ROCK = 0,
	RG_SURFACE_SCREE,
	RG_SURFACE_DUST,
	RG_SURFACE_COUNT
} rg_surface;

typedef struct {
	rg_surface surface;
} rg_rover_ground;

typedef struct {
	bool hit;
	float distance;
	rg_vec3 point;
	rg_vec3 normal;
	rg_rover_ground ground;
} rg_rover_hit;

/* World queries the model needs. Both may be NULL/absent in a test that only
   wants the suspension solver. `raycast` returns false when nothing is hit inside
   `max_distance`; it must report a unit `normal` facing the ray origin. */
typedef struct {
	void *user;
	bool (*raycast)(void *user, rg_vec3 origin, rg_vec3 direction, float max_distance,
			rg_rover_hit *out);
} rg_rover_world;

/* Driver demand. All members are -1..1 or 0..1 and are smoothed by the model where
   smoothing is physical (steering) and not where it is the driver's intent. */
typedef struct {
	float throttle;
	float brake;
	float steer;
	bool handbrake;
	bool crab;
} rg_rover_controls;

typedef struct {
	rg_vec3 anchor;
	rg_vec3 axis;
	float steer_limit;
	float steer_sense;
	bool steered;
	bool driven;
	bool rear;
} rg_rover_wheel_spec;

typedef struct {
	bool grounded;
	rg_surface surface;
	float compression;
	float compression_rate;
	float normal_load;
	float surface_mu;
	float slip_ratio;
	float slip_angle;
	float slip_speed;
	float friction_usage;
	float spin;
	float drive_torque;
	float traction_scale;
	float longitudinal_force;
	float lateral_force;
	float steer_angle;
	rg_vec3 contact_point;
	rg_vec3 contact_normal;
	rg_vec3 hub_point;
} rg_rover_wheel;

typedef struct {
	rg_vec3 position;
	rg_quat orientation;
	rg_vec3 velocity;
	/* Body space: the inertia tensor is diagonal, so spin is integrated there. */
	rg_vec3 angular_velocity;
	rg_vec3 previous_position;
	rg_quat previous_orientation;
	rg_rover_wheel wheels[RG_ROVER_WHEEL_COUNT];
	float steer_angle;
	float gravity;
	float throttle;
	float brake;
	int grounded_wheels;
	float speed;
	float slip_speed;
	float bump_impact;
	float body_pitch;
	float body_roll;
	bool primed;
} rg_rover;

typedef enum { RG_ROVER_CAMERA_DRIVER = 0, RG_ROVER_CAMERA_CHASE } rg_rover_camera;

/* Smoothed chase rig. Presentation state: never read by the simulation. */
typedef struct {
	rg_vec3 position;
	rg_vec3 target;
	float initialised;
} rg_rover_chase;

/* Places the rover and settles its suspension to the static-load compression, so a
   spawned rover does not drop onto the ground. */
void rg_rover_place(rg_rover *rover, rg_vec3 position, rg_quat orientation);

/* Advances one fixed tick. `dt` is the game's tick length (1/60 s); the model
   sub-steps internally and ignores a non-positive dt. */
void rg_rover_step(rg_rover *rover, const rg_rover_world *world,
		   const rg_rover_controls *controls, float dt);

/* Interpolated render pose for the fixed-step contract in §7 of the architecture. */
void rg_rover_state_lerp(const rg_rover *rover, float alpha, rg_vec3 *position,
			 rg_quat *orientation);

/* Camera rigs. Both drive the one RG_VIEW_ROVER view; neither allocates. */
void rg_rover_camera_pose(const rg_rover *rover, rg_rover_camera mode, rg_vec3 *position,
			  rg_quat *orientation);
void rg_rover_chase_update(rg_rover_chase *chase, const rg_rover *rover,
			   const rg_rover_world *world, float dt);
void rg_rover_chase_pose(const rg_rover_chase *chase, rg_vec3 *position,
			 rg_quat *orientation);

/* Tyre model, exposed because it is the part worth testing in isolation. */
float rg_rover_friction_ratio(float normalised_slip);
float rg_rover_surface_mu(rg_surface surface, float slope_radians, float normal_load);

/* Placeholder surface classification until the planet thread owns biomes. */
rg_rover_ground rg_rover_ground_default(rg_vec3 point, rg_vec3 normal);

#endif
