#ifndef RG_DRONE_H
#define RG_DRONE_H

/* Quadrotor drones: flight, four cameras, scanner and turret modules, autonomy.
 *
 * Contract
 * --------
 * This module is the simulation and the policy of a drone, and nothing else. It
 * owns the rigid-body state (pose, velocity, angular velocity, rotor throttle),
 * the four stabilised camera feeds, the scanner and turret module behaviour, and
 * the four autonomy modes. It does not own geometry vertices, audio voices,
 * physics bodies or views: it emits a part list, audio parameters, forces and
 * camera poses for the device-side adapters to consume.
 *
 * The state advances by a constant fixed step (1/60 s) from the game tick. Every
 * public function is deterministic in its inputs and allocation-free: a drone is a
 * plain struct the game holds in an array it sized at load, with no internal
 * pointers, no heap use and no hidden global state.
 *
 * Threading: single-threaded, from the fixed-step tick on the main thread. Not
 * reentrant. No device, no window, no clock, no I/O.
 *
 * Conventions, inherited from rg_math.h: right-handed, +Y up, a body with identity
 * rotation looks along -Z. Body-frame torque is X = pitch (positive lifts the nose),
 * Y = yaw (positive turns left), Z = roll (positive lifts the right side). Angles
 * are radians, distances metres, masses kilograms, forces newtons, time seconds.
 */

#include <stdbool.h>
#include <stdint.h>

#include "math/rg_math.h"

#define RG_DRONE_ROTOR_COUNT 4
#define RG_DRONE_CAMERA_COUNT 4
#define RG_DRONE_MAX_CONTACTS 16
#define RG_DRONE_MAX_PARTS 192
#define RG_DRONE_GRAVITY 9.80665f

/* Module presence, as a mask so the four required states are the four values. */
enum {
	RG_DRONE_MODULE_NONE = 0,
	RG_DRONE_MODULE_SCANNER = 1u << 0,
	RG_DRONE_MODULE_TURRET = 1u << 1,
	RG_DRONE_MODULE_BOTH = RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET
};

typedef uint32_t rg_drone_module_mask;

typedef struct rg_drone rg_drone;

typedef enum {
	RG_DRONE_CAMERA_FORWARD = 0,
	RG_DRONE_CAMERA_BACK = 1,
	RG_DRONE_CAMERA_LEFT = 2,
	RG_DRONE_CAMERA_RIGHT = 3,
	RG_DRONE_CAMERA_INDEX_COUNT = 4
} rg_drone_camera_id;

typedef enum {
	/* Horizon locked and pitch sprung: the default, and what makes a feed usable
	   in wind. */
	RG_DRONE_CAMERA_STABILISED = 0,
	/* Rigid to the airframe. The player's choice for a raw feel. */
	RG_DRONE_CAMERA_LOCKED = 1
} rg_drone_camera_mode;

typedef enum {
	RG_DRONE_AUTOPILOT_OFF = 0,
	/* Station-keep at the anchor point and heading. */
	RG_DRONE_AUTOPILOT_HOLD,
	/* Circle the anchor at orbit_radius, orbit_height, orbit_rate. */
	RG_DRONE_AUTOPILOT_ORBIT,
	/* Hold a trailing offset from a moving target and look at it. */
	RG_DRONE_AUTOPILOT_FOLLOW,
	/* Fly to home, then become HOLD there. */
	RG_DRONE_AUTOPILOT_RETURN
} rg_drone_autopilot_mode;

/* --- airframe --- */

typedef struct {
	float hull_mass;	   /* kg: hull, arms, avionics, battery */
	rg_vec3 hull_half_extents; /* m: the box the inertia tensor is derived from */
	float scanner_mass;	   /* kg */
	float turret_mass;	   /* kg */
	rg_vec3 scanner_mount;	   /* m, body space: a point mass above the hull */
	rg_vec3 turret_mount;	   /* m, body space: a point mass under the hull */
	float rotor_arm;	   /* m: CoM to each rotor hub, on both axes */
	float rotor_height;	   /* m: rotor plane above the CoM */
	float rotor_max_thrust;	   /* N per rotor at full throttle */
	float rotor_lag;	   /* 1/s, first-order throttle response */
	float drag_area_vertical;  /* m^2, effective area along body +Y */
	float drag_area_horizontal;/* m^2, effective area along body -Z */
	float drag_coefficient;	   /* Cd, applied to the anisotropic areas */
	float angular_damping;	   /* 1/s, rotor damping of body rates */
	float tilt_max;		   /* rad, stick-derived tilt target limit */
	float yaw_rate_max;	   /* rad/s at full stick */
	float torque_pitch;	   /* N.m of pitch authority */
	float torque_roll;	   /* N.m of roll authority */
	float torque_yaw;	   /* N.m of yaw authority */
	float att_kp;		   /* attitude error gain */
	float att_kd;		   /* body-rate damping gain */
	float altitude_kp;	   /* 1/s^2, altitude-assist climb-rate loop */
	float altitude_ki;	   /* 1/s^3 */
	float camera_fov_y;	   /* rad */
	float camera_near;	   /* m */
	float camera_far;	   /* m */
	float camera_slew;	   /* rad/s pitch slew limit */
	float camera_spring_hz;	   /* Hz, gimbal spring natural frequency */
	float camera_damping;	   /* fraction of critical, 1.0 = critical */
	float scanner_range;	   /* m */
	float scanner_sweep_rate;  /* rad/s */
	float scanner_half_angle;  /* rad, half the swept fan in azimuth */
	float scanner_beam_half;   /* rad, half the beam width in azimuth */
	float turret_yaw_limit;	   /* rad, each way from the airframe centreline */
	float turret_pitch_min;	   /* rad, relative to airframe (negative is down) */
	float turret_pitch_max;	   /* rad */
	float turret_slew_rate;	   /* rad/s, both axes */
	float turret_fire_interval;/* s between shots */
	float turret_spread;	   /* rad, cone half-angle of the shot */
	float turret_ammo;	   /* rounds at launch */
	float turret_muzzle_speed; /* m/s used for lead computation */
	float turret_recoil;	   /* N.s at the muzzle per shot */
} rg_drone_config;

/* Hull defaults: a 4.6 kg machine, 0.62 m across the arms, 1.95 g of thrust, a
   stabilised camera and a scanner/turret that both materially change handling. */
rg_drone_config rg_drone_config_default(void);

/* Total mass and the diagonal inertia tensor for the modules currently fitted.
   Both are cheap and allocation-free, so callers may use them for HUD or stats. */
float rg_drone_mass(const rg_drone *drone);
rg_vec3 rg_drone_inertia(const rg_drone *drone);
/* Throttle that balances weight, per rotor, in [0,1]. Rises with each module. */
float rg_drone_hover_throttle(const rg_drone *drone);

/* --- pilot input --- */

typedef struct {
	/* Throttle 0..1. Hover sits at rg_drone_hover_throttle(); there is no automatic
	   altitude hold unless altitude_assist is set. */
	float collective;
	/* -1..1 tilt demands. Positive roll lifts the right side, positive pitch lifts
	   the nose. */
	float roll;
	float pitch;
	/* -1..1 yaw rate demand, positive turning left. */
	float yaw;
	/* When set, `collective` is reinterpreted as a climb-rate demand in m/s in
	   [-1, 1] * 3 m/s and the altitude loop closes it. */
	bool altitude_assist;
} rg_drone_input;

/* The input that flies level and climbs or descends at zero rate: hover. */
rg_drone_input rg_drone_input_hover(const rg_drone *drone);

/* True when the stick is out of the dead zone; used for player-override. */
bool rg_drone_input_is_active(const rg_drone_input *input);

/* --- state --- */

typedef struct {
	rg_vec3 position;	/* m, world */
	rg_vec3 velocity;	/* m/s, world */
	rg_quat orientation;	/* body to world */
	rg_vec3 angular_velocity;/* rad/s, body frame */
	rg_vec3 wind;		/* m/s, world: the air the drone is flying through */
	float rotor[RG_DRONE_ROTOR_COUNT]; /* lagged throttle 0..1 */
	float rotor_angle[RG_DRONE_ROTOR_COUNT]; /* rad, accumulated blade angle */
	float collective;	/* last resolved collective, for HUD */
	float climb_rate;	/* m/s, filtered, for HUD */
	float altitude_integral;/* altitude-assist integrator state */
	float heading;		/* rad, current airframe yaw, for the yaw stick loop */
	float heading_target;	/* rad, integrated from the yaw stick */
	/* Battery charge, 1 at launch. Power is deliberately not modelled: nothing in
	   this module drains it and no behaviour reads it. It exists so a future
	   return-to-base has one field to read, and rg_drone_charge_drain is the single
	   place a drain policy would be written. */
	float charge;
} rg_drone_state;

typedef struct {
	rg_vec3 force_world;	/* N, world: thrust + drag, gravity excluded */
	rg_vec3 torque_body;	/* N.m, body */
	rg_vec3 linear_acceleration; /* m/s^2, world, gravity included */
	float rotor[RG_DRONE_ROTOR_COUNT]; /* commanded, pre-lag */
	float collective;
} rg_drone_forces;

/* --- cameras --- */

typedef struct {
	rg_vec3 position;	/* m, world */
	rg_quat orientation;	/* body to world */
	rg_vec3 mount;		/* m, body space, fixed */
	rg_vec3 boresight;	/* unit, body space, fixed */
	/* Fixed depression of the feed below the horizon, so each camera looks at a
	   different band of ground and a scout can actually see what it is scouting. */
	float pitch_bias;
	float pitch;		/* rad, gimbal pitch relative to the horizon */
	float pitch_rate;	/* rad/s, spring state */
	rg_drone_camera_mode mode;
} rg_drone_camera;

/* --- scanner --- */

/* A candidate the game offers the scanner. The scanner decides what it sees. */
typedef struct {
	uint32_t id;
	rg_vec3 position;
	float radius;	/* m, tolerance for the beam edge */
	bool hostile;
} rg_drone_candidate;

typedef struct {
	uint32_t id;
	rg_vec3 position;
	float range;	/* m */
	float bearing;	/* rad, signed relative to the drone's heading, positive left */
	float age;	/* s since first seen */
	bool hostile;
} rg_drone_contact;

/* Returns true when the segment from -> to is blocked. Optional; supply NULL for
   line of sight. Called at most once per candidate per scan. */
typedef bool (*rg_drone_occlusion_fn)(void *user, rg_vec3 from, rg_vec3 to);

typedef struct {
	float sweep_angle;	/* rad, current fan centre relative to heading */
	float sweep_phase;	/* rad, unbounded triangle-sweep phase */
	bool present;		/* scanner fitted */
	rg_drone_contact contacts[RG_DRONE_MAX_CONTACTS];
	int contact_count;
	/* Persistent (id, first sighting) table, independent of the contact rows, so a
	   contact that leaves the fan and comes back is reported as tracked rather than
	   new. Oldest entry is evicted when it fills. */
	uint32_t seen_id[RG_DRONE_MAX_CONTACTS];
	float seen_first[RG_DRONE_MAX_CONTACTS];
	int seen_count;
} rg_drone_scanner;

/* --- turret --- */

typedef struct {
	bool present;		/* turret fitted */
	bool has_target;
	rg_vec3 target;		/* world */
	rg_vec3 target_velocity;/* m/s, world: for lead */
	float yaw;		/* rad, relative to airframe, positive left */
	float pitch;		/* rad, relative to airframe, positive up */
	float yaw_rate;
	float pitch_rate;
	float cooldown;		/* s until the next shot is allowed */
	float ammo;		/* rounds remaining */
	float shots;		/* rounds fired, for tests and HUD */
	float recoil;		/* N.s pending impulse, consumed by the flight model */
	bool trigger;
	bool on_target;		/* gun line within spread of the aim point */
	rg_vec3 last_shot;	/* world direction of the most recent shot, spread applied */
	bool last_shot_valid;
} rg_drone_turret;

/* --- autonomy --- */

typedef struct {
	rg_drone_autopilot_mode mode;
	rg_vec3 anchor;		/* HOLD/ORBIT/RETURN setpoint */
	rg_vec3 home;		/* RETURN destination, set at launch */
	rg_vec3 follow_target;
	rg_vec3 follow_velocity;
	rg_vec3 follow_offset;	/* body-agnostic world offset from the target */
	float orbit_radius;
	float orbit_height;
	float orbit_rate;	/* rad/s, positive counter-clockwise seen from above */
	float orbit_phase;
	float hold_integral[3];	/* position loop integrators */
	float heading_target;
	bool engaged;		/* false while the player holds the sticks */
	float resume_delay;	/* s of quiet stick before autonomy resumes */
	float quiet_time;	/* s the sticks have been quiet */
} rg_drone_autopilot;

/* --- geometry --- */

typedef enum {
	RG_DRONE_PART_BOX = 0,
	RG_DRONE_PART_CYLINDER,
	RG_DRONE_PART_CONE,
	RG_DRONE_PART_SPHERE,
	RG_DRONE_PART_CAPSULE
} rg_drone_part_kind;

/* Material slots, so the renderer binds a different generated material to each and
   the machine does not read as one grey object: painted shell, painted accent,
   anodised structure, bare machined alloy, carbon, glass, gunmetal, rubber and an
   emissive indicator. */
enum {
	RG_DRONE_MATERIAL_HULL = 0,
	RG_DRONE_MATERIAL_PAINT = 1,
	RG_DRONE_MATERIAL_ARM = 2,
	RG_DRONE_MATERIAL_ALLOY = 3,
	RG_DRONE_MATERIAL_ROTOR = 4,
	RG_DRONE_MATERIAL_LENS = 5,
	RG_DRONE_MATERIAL_TURRET = 6,
	RG_DRONE_MATERIAL_RUBBER = 7,
	RG_DRONE_MATERIAL_GLOW = 8,
	RG_DRONE_MATERIAL_COUNT = 9
};

/* One primitive of the drone. The generator turns these into vertices; the module
   only decides what exists, where, and how it is shaded. */
typedef struct {
	rg_drone_part_kind kind;
	rg_transform transform;	/* body space */
	rg_vec3 size;		/* m: box/cylinder full extents, sphere radius in x */
	float radius;		/* m: cylinder/cone/capsule radius, cone = base radius */
	float height;		/* m: cylinder/cone/capsule height */
	uint32_t material;
	rg_drone_module_mask requires; /* part exists only when these modules are fitted */
	uint8_t camera_index;	/* 0xff = not a camera part; camera parts vanish without it */
	int8_t rotor;		/* rotor index whose throttle spins this part, -1 = static */
} rg_drone_part;

typedef struct {
	rg_drone_part parts[RG_DRONE_MAX_PARTS];
	int count;
	rg_aabb bounds;		/* body space, over the parts that exist */
	rg_vec3 rotor_hubs[RG_DRONE_ROTOR_COUNT]; /* body space */
	rg_vec3 muzzle;		/* body space, turret only */
	rg_vec3 scanner_lens;	/* body space, scanner only */
	rg_vec3 camera_lens[RG_DRONE_CAMERA_COUNT]; /* body space */
} rg_drone_geometry;

/* One per direction, in rg_drone_camera_id order. `mount` is body space and
   `boresight` is the body-space direction the gimbal settles on when the airframe
   is level, so back, left and right are unambiguous as well as forward. */
extern const rg_vec3 rg_drone_camera_boresight[RG_DRONE_CAMERA_COUNT];
extern const rg_vec3 rg_drone_camera_mount[RG_DRONE_CAMERA_COUNT];
/* Forward looks 20 degrees down, back 25, the sides 35: the four feeds then differ
   in what they are pointed at as well as which way, which is the difference between
   four cameras and four copies of one. */
extern const float rg_drone_camera_pitch_bias[RG_DRONE_CAMERA_COUNT];

/* --- the drone --- */

struct rg_drone {
	rg_drone_config config;
	rg_drone_module_mask modules;
	rg_drone_state state;
	rg_drone_camera cameras[RG_DRONE_CAMERA_COUNT];
	rg_drone_scanner scanner;
	rg_drone_turret turret;
	rg_drone_autopilot autopilot;
	rg_drone_input input;	/* last input actually flown, autopilot included */
	rg_drone_camera_id active_camera;
	uint32_t id;
	float time;		/* s since launch, for contact ages and HUD */
};

/* Places a drone at `position` heading `heading` (radians about +Y, 0 = -Z), with
   the given modules fitted. Camera and module state are rebuilt from the modules,
   so refitting a module is idempotent. */
void rg_drone_init(rg_drone *drone, const rg_drone_config *config, rg_vec3 position, float heading);
/* Fits or removes modules. Mass, inertia, geometry and module state follow on the
   next step; a removed module's state is cleared so stale contacts cannot linger. */
void rg_drone_set_modules(rg_drone *drone, rg_drone_module_mask modules);
bool rg_drone_has_module(const rg_drone *drone, rg_drone_module_mask module);

/* Advances one fixed step. `input` may be NULL, which flies the autopilot if it is
   engaged and neutral sticks otherwise. Gravity is included in the internal
   integration; a caller driving a physics body instead should call
   rg_drone_forces_eval and integrate itself. */
void rg_drone_step(rg_drone *drone, const rg_drone_input *input, float dt);

/* The forces this module wants applied for the given input, without advancing any
   state. `force_world` and `linear_acceleration` come from the rotors as they are
   NOW, not from the command, because a rotor takes time to change speed; `rotor`
   in the result is the command the lag is chasing. A caller that owns the
   integration must therefore drive the lag itself: either call rg_drone_step (the
   supported path, which does the lag, the heading target and the altitude
   integral) or set drone->state.rotor from `out->rotor` at config.rotor_lag per
   second before the next evaluation. Anything that only reads the forces will see
   a machine that never spools up. */
void rg_drone_forces_eval(const rg_drone *drone, const rg_drone_input *input, rg_drone_forces *out);

/* The only hook a power model would need. Subtracts from the charge and clamps at
   zero, and nothing in this module calls it: the game does not have a power loop,
   and adding one is a design decision, not a constant. */
void rg_drone_charge_drain(rg_drone *drone, float amount);

/* Wind the drone is flying through. Set once per frame from the world. */
void rg_drone_set_wind(rg_drone *drone, rg_vec3 wind);

/* --- cameras --- */

void rg_drone_camera_set_mode(rg_drone *drone, rg_drone_camera_id camera,
			      rg_drone_camera_mode mode);
/* The feed the player is looking through. Switching is a view switch for the game
   to follow; it never changes the flight model. */
void rg_drone_camera_activate(rg_drone *drone, rg_drone_camera_id camera);
rg_drone_camera_id rg_drone_active_camera(const rg_drone *drone);
/* View and projection for one feed. Pure. */
rg_mat4 rg_drone_camera_view(const rg_drone *drone, rg_drone_camera_id camera);
rg_mat4 rg_drone_camera_projection(const rg_drone *drone, rg_drone_camera_id camera, float aspect);
/* World-space look direction of one feed, for HUD and aiming. */
rg_vec3 rg_drone_camera_forward(const rg_drone *drone, rg_drone_camera_id camera);

/* --- scanner and turret --- */

/* Sweeps the scanner and rebuilds the contact list from the candidates the game
   offers. Returns the number of contacts found. Allocation-free; `occlude` may be
   NULL. */
int rg_drone_scan(rg_drone *drone, const rg_drone_candidate *candidates, int count,
		  rg_drone_occlusion_fn occlude, void *user);
/* Aims the turret at a world point, with optional target velocity for lead. */
void rg_drone_turret_target(rg_drone *drone, rg_vec3 position, rg_vec3 velocity);
void rg_drone_turret_clear_target(rg_drone *drone);
void rg_drone_turret_trigger(rg_drone *drone, bool firing);
/* Where a shot leaves the drone and which way it goes, both world space. False when
   no turret is fitted. */
bool rg_drone_turret_muzzle(const rg_drone *drone, rg_vec3 *out_position, rg_vec3 *out_direction);
/* Where the scanner is looking, world space. False when no scanner is fitted. */
bool rg_drone_scanner_lens(const rg_drone *drone, rg_vec3 *out_position, rg_vec3 *out_direction);

/* --- autonomy --- */

void rg_drone_autopilot_set_home(rg_drone *drone, rg_vec3 home);
void rg_drone_autopilot_hold(rg_drone *drone, rg_vec3 anchor);
void rg_drone_autopilot_orbit(rg_drone *drone, rg_vec3 anchor, float radius, float height,
			      float rate);
void rg_drone_autopilot_follow(rg_drone *drone, rg_vec3 target, rg_vec3 target_velocity,
			       rg_vec3 offset);
void rg_drone_autopilot_return(rg_drone *drone);
void rg_drone_autopilot_off(rg_drone *drone);
rg_drone_autopilot_mode rg_drone_autopilot_mode_of(const rg_drone *drone);
/* The input the autopilot would fly right now, without advancing state. */
void rg_drone_autopilot_eval(const rg_drone *drone, rg_drone_input *out);

/* --- presentation --- */

/* The part list for the modules currently fitted, at the current rotor phase.
   Deterministic and allocation-free. */
void rg_drone_geometry_build(const rg_drone *drone, rg_drone_geometry *out);

typedef struct {
	rg_vec3 position;	/* world */
	rg_vec3 velocity;	/* world, for doppler */
	float fundamental;	/* Hz, 40..220 across the rotor range */
	float amplitude;	/* 0..1 */
	float roughness;	/* 0..1: rotor differential, drives the patch's noise */
	float rotor_mean;	/* 0..1 */
} rg_drone_audio;

void rg_drone_audio_params(const rg_drone *drone, rg_drone_audio *out);

#endif
