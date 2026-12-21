#include "drone/rg_drone.h"

#include <math.h>

#include "drone/rg_drone_internal.h"
#include "phys/rg_phys.h"

/* Rotor reaction torque per newton of thrust difference. A 12-inch prop is near
   0.02 m; it only has to be plausible, because yaw authority is capped separately
   in the config. */
#define RG_DRONE_YAW_COUPLING 0.025f

/* The attitude error angle fed to the controller is clamped: past this the machine
   is already at full authority and a larger number only adds overshoot. */
#define RG_DRONE_ATT_ERROR_LIMIT 1.2f

/* How far the integrated yaw target may run ahead of the airframe. A little lead is
   what makes the yaw stop crisply on the mark; too much and the machine is saturated
   for the whole turn. */
#define RG_DRONE_HEADING_LEAD 1.0f

static float clampf(float value, float lo, float hi)
{
	return value < lo ? lo : (value > hi ? hi : value);
}

static rg_quat rotate_by_rate(rg_quat orientation, rg_vec3 omega, float dt)
{
	float speed = rg_v3_length(omega);
	rg_quat delta;

	if (speed < 1e-6f) {
		return orientation;
	}
	delta = rg_quat_axis_angle(rg_v3_scale(omega, 1.0f / speed), speed * dt);
	/* angular_velocity is body frame (the control law builds its error axis in body
	   space and integrate divides by the body inertia), so the increment composes on
	   the right. Applying it on the left would make every stick reversal depend on
	   which way the machine happens to be facing. */
	return rg_quat_normalize(rg_quat_mul(orientation, delta));
}

rg_drone_config rg_drone_config_default(void)
{
	rg_drone_config c;

	c.hull_mass = 4.6f;
	/* A 0.40 m hull with the hubs 0.34 m out on both axes: the arms have to be
	   visible outside the hull, and the rotor plane has to sit above it, or the
	   machine reads as a slab with sticks on the corners. */
	c.hull_half_extents = rg_v3(0.20f, 0.075f, 0.24f);
	c.scanner_mass = 1.1f;
	c.turret_mass = 2.4f;
	c.scanner_mount = rg_v3(0.0f, 0.135f, -0.06f);
	c.turret_mount = rg_v3(0.0f, -0.165f, 0.045f);

	/* 0.40 m out on both axes: the moment arm for the mixer, and far enough out that
	   a 0.15 m blade clears the hull corner instead of sweeping through it. */
	c.rotor_arm = 0.40f;
	/* Half the hull's height is 0.075: at 0.06 the discs were coplanar with the deck
	   and vanished from any elevated view, leaving a slab with pegs at the corners. */
	c.rotor_height = 0.125f;
	/* 128 N of thrust against 45 N of hull: 2.8 g empty, 1.6 g fully fitted, so the
	   modules are felt in the throttle as well as in the inertia. */
	c.rotor_max_thrust = 32.0f;
	c.rotor_lag = 12.0f;

	c.drag_area_vertical = 0.30f;
	c.drag_area_horizontal = 0.14f;
	c.drag_coefficient = 1.0f;
	c.angular_damping = 1.5f;

	c.tilt_max = 0.52f;
	/* 1.2 rad/s is 69 deg/s: brisk enough to whip the nose round for a camera cut,
	   slow enough that the yaw motor is not fighting the whole airframe's inertia. */
	c.yaw_rate_max = 1.2f;
	c.torque_pitch = 1.4f;
	c.torque_roll = 1.4f;
	/* Yaw inertia is the largest of the three on a flat X frame, so yaw needs the
	   most torque to hit the same rate; 1.6 N.m reaches 1.2 rad/s against the rate
	   damping with margin to spare. */
	c.torque_yaw = 1.6f;
	/* kp/Inertia is about 37 rad^2/s^2, so the attitude loop sits near 6 rad/s; the
	   damping term is sized for a damping ratio of roughly 0.85 on the empty airframe
	   and stays overdamped once a scanner and turret are fitted. */
	c.att_kp = 3.6f;
	c.att_kd = 1.05f;
	c.altitude_kp = 0.9f;
	c.altitude_ki = 0.35f;

	c.camera_fov_y = 1.0472f;
	c.camera_near = 0.05f;
	c.camera_far = 600.0f;
	c.camera_slew = 1.6f;
	c.camera_spring_hz = 2.2f;
	c.camera_damping = 0.9f;

	c.scanner_range = 90.0f;
	c.scanner_sweep_rate = 1.1f;
	c.scanner_half_angle = 1.2217f;
	c.scanner_beam_half = 0.16f;

	c.turret_yaw_limit = 2.0944f;
	c.turret_pitch_min = -1.3963f;
	c.turret_pitch_max = 0.2618f;
	c.turret_slew_rate = 2.6f;
	c.turret_fire_interval = 0.16f;
	c.turret_spread = 0.012f;
	c.turret_ammo = 240.0f;
	c.turret_muzzle_speed = 850.0f;
	c.turret_recoil = 0.35f;

	return c;
}

/* Fixed mounts, one per direction: forward rides the nose, back the tail, left and
   right the nacelles. The boresight is the body-space direction the gimbal settles
   on when the airframe is level. */
const rg_vec3 rg_drone_camera_boresight[RG_DRONE_CAMERA_COUNT] = {
	{0.0f, 0.0f, -1.0f},
	{0.0f, 0.0f, 1.0f},
	{-1.0f, 0.0f, 0.0f},
	{1.0f, 0.0f, 0.0f},
};

const rg_vec3 rg_drone_camera_mount[RG_DRONE_CAMERA_COUNT] = {
	{0.0f, 0.035f, -0.235f},
	{0.0f, 0.035f, 0.235f},
	{-0.21f, 0.035f, 0.0f},
	{0.21f, 0.035f, 0.0f},
};

const float rg_drone_camera_pitch_bias[RG_DRONE_CAMERA_COUNT] = {
	-0.3491f,
	-0.4363f,
	-0.6109f,
	-0.6109f,
};

float rg_drone_mass(const rg_drone *drone)
{
	float mass = drone->config.hull_mass;

	if (drone->modules & RG_DRONE_MODULE_SCANNER) {
		mass += drone->config.scanner_mass;
	}
	if (drone->modules & RG_DRONE_MODULE_TURRET) {
		mass += drone->config.turret_mass;
	}
	return mass;
}

rg_vec3 rg_drone_inertia(const rg_drone *drone)
{
	const rg_drone_config *c = &drone->config;
	float hx = c->hull_half_extents.x;
	float hy = c->hull_half_extents.y;
	float hz = c->hull_half_extents.z;

	/* Solid box about its centre, then each module as a point mass at its mount. The
	   modules sit on the centreline, so their vertical offset raises pitch and roll
	   inertia without touching yaw. */
	float ixx = c->hull_mass / 3.0f * (hy * hy + hz * hz);
	float iyy = c->hull_mass / 3.0f * (hx * hx + hz * hz);
	float izz = c->hull_mass / 3.0f * (hx * hx + hy * hy);

	if (drone->modules & RG_DRONE_MODULE_SCANNER) {
		float m = c->scanner_mass * c->scanner_mount.y * c->scanner_mount.y;
		ixx += m;
		izz += m;
	}
	if (drone->modules & RG_DRONE_MODULE_TURRET) {
		float m = c->turret_mass * c->turret_mount.y * c->turret_mount.y;
		ixx += m;
		izz += m;
	}

	return rg_v3(ixx < 1e-4f ? 1e-4f : ixx, iyy < 1e-4f ? 1e-4f : iyy,
		     izz < 1e-4f ? 1e-4f : izz);
}

float rg_drone_hover_throttle(const rg_drone *drone)
{
	float max_thrust = (float)RG_DRONE_ROTOR_COUNT * drone->config.rotor_max_thrust;

	if (max_thrust <= 0.0f) {
		return 0.0f;
	}
	return clampf(rg_drone_mass(drone) * RG_DRONE_GRAVITY / max_thrust, 0.0f, 1.0f);
}

rg_drone_input rg_drone_input_hover(const rg_drone *drone)
{
	rg_drone_input input;

	(void)drone;
	/* Neutral stick for a machine with an altitude-hold loop: the collective field is
	   a climb-rate demand and zero means hold this height. A thrust-only hover is
	   still available by clearing altitude_assist and passing the trim, which is what
	   the freefall and tilt tests do. */
	input.collective = 0.0f;
	input.roll = 0.0f;
	input.pitch = 0.0f;
	input.yaw = 0.0f;
	input.altitude_assist = true;
	return input;
}

bool rg_drone_input_is_active(const rg_drone_input *input)
{
	/* 12% of stick travel: past the jitter of a worn pad, well inside intent. */
	const float dead = 0.12f;

	if (!input) {
		return false;
	}
	if (input->roll > dead || input->roll < -dead) {
		return true;
	}
	if (input->pitch > dead || input->pitch < -dead) {
		return true;
	}
	if (input->yaw > dead || input->yaw < -dead) {
		return true;
	}
	/* The collective counts too, measured from what this input means: a climb-rate
	   demand of zero under altitude assist, or the hover trim on a raw throttle. A
	   player holding hover is not steering, and an autopilot must not be cancelled
	   by an idle stick. */
	if (input->altitude_assist) {
		return input->collective > 0.2f || input->collective < -0.2f;
	}
	return false;
}

float rg_drone_heading_of(rg_quat orientation)
{
	rg_vec3 forward = rg_quat_forward(orientation);
	return atan2f(-forward.x, -forward.z);
}

void rg_drone_charge_drain(rg_drone *drone, float amount)
{
	if (!drone || !(amount > 0.0f)) {
		return;
	}
	drone->state.charge -= amount;
	if (drone->state.charge < 0.0f) {
		drone->state.charge = 0.0f;
	}
}

void rg_drone_set_wind(rg_drone *drone, rg_vec3 wind)
{
	drone->state.wind = wind;
}

void rg_drone_set_modules(rg_drone *drone, rg_drone_module_mask modules)
{
	rg_drone_module_mask mask = modules & (RG_DRONE_MODULE_SCANNER | RG_DRONE_MODULE_TURRET);
	rg_drone_module_mask gained = mask & ~drone->modules;

	drone->modules = mask;
	drone->scanner.present = (mask & RG_DRONE_MODULE_SCANNER) != 0;
	drone->turret.present = (mask & RG_DRONE_MODULE_TURRET) != 0;

	if (!drone->scanner.present) {
		drone->scanner.contact_count = 0;
		drone->scanner.sweep_angle = 0.0f;
		drone->scanner.sweep_phase = 0.0f;
		drone->scanner.seen_count = 0;
	}

	if (gained & RG_DRONE_MODULE_TURRET) {
		drone->turret.ammo = drone->config.turret_ammo;
		drone->turret.shots = 0.0f;
		drone->turret.cooldown = 0.0f;
	}

	if (!drone->turret.present) {
		drone->turret.has_target = false;
		drone->turret.trigger = false;
		drone->turret.on_target = false;
		drone->turret.recoil = 0.0f;
		drone->turret.yaw = 0.0f;
		drone->turret.pitch = 0.0f;
		drone->turret.yaw_rate = 0.0f;
		drone->turret.pitch_rate = 0.0f;
		drone->turret.last_shot = rg_v3(0.0f, 0.0f, 0.0f);
		drone->turret.last_shot_valid = false;
	}
}

bool rg_drone_has_module(const rg_drone *drone, rg_drone_module_mask module)
{
	return (drone->modules & module) == module;
}

void rg_drone_init(rg_drone *drone, const rg_drone_config *config, rg_vec3 position,
		   float heading)
{
	int i;

	if (!drone) {
		return;
	}

	/* Zero the whole object first: every field below is then either set explicitly or
	   deliberately left at a defined zero, struct padding included, which is what
	   makes a replay comparable field for field. */
	*drone = (rg_drone){0};

	drone->config = config ? *config : rg_drone_config_default();
	drone->modules = RG_DRONE_MODULE_NONE;
	drone->id = 0;
	drone->time = 0.0f;
	drone->active_camera = RG_DRONE_CAMERA_FORWARD;
	drone->input = (rg_drone_input){0.0f, 0.0f, 0.0f, 0.0f, false};

	drone->state.position = position;
	drone->state.velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone->state.orientation = rg_quat_yaw_pitch_roll(heading, 0.0f, 0.0f);
	drone->state.angular_velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone->state.wind = rg_v3(0.0f, 0.0f, 0.0f);
	drone->state.collective = 0.0f;
	drone->state.climb_rate = 0.0f;
	drone->state.altitude_integral = 0.0f;
	drone->state.heading = heading;
	drone->state.heading_target = heading;
	drone->state.charge = 1.0f;
	for (i = 0; i < RG_DRONE_ROTOR_COUNT; ++i) {
		drone->state.rotor[i] = 0.0f;
		drone->state.rotor_angle[i] = 0.0f;
	}

	drone->scanner.sweep_angle = 0.0f;
	drone->scanner.sweep_phase = 0.0f;
	drone->scanner.present = false;
	drone->scanner.contact_count = 0;
	drone->scanner.seen_count = 0;

	drone->turret.present = false;
	drone->turret.has_target = false;
	drone->turret.target = rg_v3(0.0f, 0.0f, 0.0f);
	drone->turret.target_velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone->turret.yaw = 0.0f;
	drone->turret.pitch = 0.0f;
	drone->turret.yaw_rate = 0.0f;
	drone->turret.pitch_rate = 0.0f;
	drone->turret.cooldown = 0.0f;
	drone->turret.ammo = 0.0f;
	drone->turret.shots = 0.0f;
	drone->turret.recoil = 0.0f;
	drone->turret.trigger = false;
	drone->turret.on_target = false;
	drone->turret.last_shot = rg_v3(0.0f, 0.0f, 0.0f);
	drone->turret.last_shot_valid = false;

	drone->autopilot.mode = RG_DRONE_AUTOPILOT_OFF;
	drone->autopilot.anchor = position;
	drone->autopilot.home = position;
	drone->autopilot.follow_target = position;
	drone->autopilot.follow_velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone->autopilot.follow_offset = rg_v3(0.0f, 3.0f, 0.0f);
	drone->autopilot.orbit_radius = 12.0f;
	drone->autopilot.orbit_height = 8.0f;
	drone->autopilot.orbit_rate = 0.22f;
	drone->autopilot.orbit_phase = 0.0f;
	drone->autopilot.heading_target = heading;
	drone->autopilot.engaged = false;
	drone->autopilot.resume_delay = 1.2f;
	drone->autopilot.quiet_time = 0.0f;
	for (i = 0; i < 3; ++i) {
		drone->autopilot.hold_integral[i] = 0.0f;
	}

	for (i = 0; i < RG_DRONE_CAMERA_COUNT; ++i) {
		drone->cameras[i].position = position;
		drone->cameras[i].orientation = drone->state.orientation;
		drone->cameras[i].mount = rg_drone_camera_mount[i];
		drone->cameras[i].boresight = rg_drone_camera_boresight[i];
		drone->cameras[i].pitch_bias = rg_drone_camera_pitch_bias[i];
		drone->cameras[i].pitch = 0.0f;
		drone->cameras[i].pitch_rate = 0.0f;
		drone->cameras[i].mode = RG_DRONE_CAMERA_STABILISED;
	}
}

/* Quad-X mixer, solved in closed form and saturated per rotor. Rotor order is
   front-left, front-right, rear-left, rear-right. */
static void mix(const rg_drone_config *c, float collective, rg_vec3 torque,
		float out_rotor[RG_DRONE_ROTOR_COUNT])
{
	float arm = c->rotor_arm > 1e-4f ? c->rotor_arm : 1e-4f;
	float max_thrust = c->rotor_max_thrust;
	float base = clampf(collective, 0.0f, 1.0f);
	float pitch = clampf(torque.x, -c->torque_pitch, c->torque_pitch) / arm;
	float roll = clampf(torque.z, -c->torque_roll, c->torque_roll) / arm;
	float yaw = clampf(torque.y, -c->torque_yaw, c->torque_yaw) / -RG_DRONE_YAW_COUPLING;
	float differential[RG_DRONE_ROTOR_COUNT];
	float lo = 0.0f;
	float hi = 0.0f;
	float scale = 1.0f;

	/* The differential is what the attitude demand asks for; it sums to zero across
	   the four rotors by construction, so scaling it cannot change the collective.
	   Saturation therefore costs attitude authority and never thrust: clamping each
	   rotor on its own instead would let a hard yaw at low throttle *add* lift. */
	differential[0] = (pitch - roll + yaw) * 0.25f;
	differential[1] = (pitch + roll - yaw) * 0.25f;
	differential[2] = (-pitch - roll - yaw) * 0.25f;
	differential[3] = (-pitch + roll + yaw) * 0.25f;

	for (int i = 0; i < RG_DRONE_ROTOR_COUNT; ++i) {
		/* In throttle units, so the headroom is the rotor's own travel. */
		float d = max_thrust > 0.0f ? differential[i] / max_thrust : 0.0f;

		differential[i] = d;
		if (d > hi) {
			hi = d;
		}
		if (d < lo) {
			lo = d;
		}
	}
	if (hi > 0.0f && base + hi > 1.0f) {
		scale = (1.0f - base) / hi;
	}
	if (lo < 0.0f && base + lo < 0.0f) {
		float room = base / -lo;

		if (room < scale) {
			scale = room;
		}
	}
	if (scale < 0.0f) {
		scale = 0.0f;
	}
	/* base itself may be outside [0,1] if the caller asked for it; that is the only
	   place thrust is clipped, and it is clipped by the caller's own demand. */
	base = clampf(base, 0.0f, 1.0f);

	for (int i = 0; i < RG_DRONE_ROTOR_COUNT; ++i) {
		out_rotor[i] = clampf(base + differential[i] * scale, 0.0f, 1.0f);
	}
}

void rg_drone_control(const rg_drone *drone, const rg_drone_input *input, rg_vec3 *out_torque,
		      float out_rotor[RG_DRONE_ROTOR_COUNT], float *out_collective)
{
	const rg_drone_config *c = &drone->config;
	rg_quat target;
	rg_quat error;
	rg_vec3 axis = rg_v3(0.0f, 0.0f, 0.0f);
	float angle = 0.0f;
	float collective;
	rg_vec3 torque;

	target = rg_quat_yaw_pitch_roll(drone->state.heading_target,
					clampf(input->pitch, -1.0f, 1.0f) * c->tilt_max,
					clampf(input->roll, -1.0f, 1.0f) * c->tilt_max);
	error = rg_quat_mul(rg_quat_conjugate(drone->state.orientation), target);

	/* Shortest arc: a quaternion and its negation are the same rotation. */
	if (error.w < 0.0f) {
		error.x = -error.x;
		error.y = -error.y;
		error.z = -error.z;
		error.w = -error.w;
	}

	{
		float sin_half = sqrtf(error.x * error.x + error.y * error.y + error.z * error.z);

		if (sin_half > 1e-6f) {
			angle = 2.0f * atan2f(sin_half, clampf(error.w, -1.0f, 1.0f));
			angle = clampf(angle, -RG_DRONE_ATT_ERROR_LIMIT, RG_DRONE_ATT_ERROR_LIMIT);
			axis = rg_v3(error.x / sin_half, error.y / sin_half, error.z / sin_half);
		}
	}

	torque = rg_v3(axis.x * angle * c->att_kp - drone->state.angular_velocity.x * c->att_kd,
		       axis.y * angle * c->att_kp - drone->state.angular_velocity.y * c->att_kd,
		       axis.z * angle * c->att_kp - drone->state.angular_velocity.z * c->att_kd);
	torque.x = clampf(torque.x, -c->torque_pitch, c->torque_pitch);
	torque.y = clampf(torque.y, -c->torque_yaw, c->torque_yaw);
	torque.z = clampf(torque.z, -c->torque_roll, c->torque_roll);

	if (input->altitude_assist) {
		float climb_demand = clampf(input->collective, -1.0f, 1.0f) * 3.0f;
		float error_rate = climb_demand - drone->state.climb_rate;
		collective = rg_drone_hover_throttle(drone) + c->altitude_kp * error_rate +
			     c->altitude_ki * drone->state.altitude_integral;
	} else {
		collective = input->collective;
	}

	mix(c, collective, torque, out_rotor);
	*out_torque = torque;
	if (out_collective) {
		*out_collective = clampf(collective, 0.0f, 1.0f);
	}
}

/* Quadratic drag against air velocity, anisotropic in the body frame: the hull
   presents far more area vertically than horizontally, which is why hard tilts
   cost speed. */
static rg_vec3 drag_force(const rg_drone *drone, rg_vec3 air_velocity)
{
	const rg_drone_config *c = &drone->config;
	rg_vec3 local = rg_quat_rotate_vec3(rg_quat_conjugate(drone->state.orientation),
					    air_velocity);
	rg_vec3 horizontal;
	rg_vec3 vertical;

	if (rg_v3_length(local) < 1e-4f) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}

	/* The airframe presents a different cross-section upright and flat, so the shared
	   quadratic drag is evaluated twice on the body-local air velocity and each axis
	   takes its component from the call that has its area. The law reads the body-local
	   speed either way, which is the quantity the quadratic integrates over. */
	horizontal = rg_phys_drag_force(local, c->drag_coefficient, c->drag_area_horizontal);
	vertical = rg_phys_drag_force(local, c->drag_coefficient, c->drag_area_vertical);

	return rg_quat_rotate_vec3(drone->state.orientation,
				   rg_v3(horizontal.x, vertical.y, horizontal.z));
}

void rg_drone_forces_eval(const rg_drone *drone, const rg_drone_input *input, rg_drone_forces *out)
{
	const rg_drone_config *c = &drone->config;
	rg_drone_input neutral = rg_drone_input_hover(drone);
	const rg_drone_input *fly = input ? input : &neutral;
	float thrust_total = 0.0f;
	rg_vec3 air;
	float mass;

	rg_drone_control(drone, fly, &out->torque_body, out->rotor, &out->collective);

	for (int i = 0; i < RG_DRONE_ROTOR_COUNT; ++i) {
		thrust_total += drone->state.rotor[i] * c->rotor_max_thrust;
	}

	air = rg_v3_sub(drone->state.velocity, drone->state.wind);

	out->force_world = rg_v3_add(rg_phys_thrust_force(drone->state.orientation, thrust_total),
				     drag_force(drone, air));

	mass = rg_drone_mass(drone);
	if (mass < 1e-3f) {
		mass = 1e-3f;
	}
	out->linear_acceleration =
		rg_v3_add(rg_v3_scale(out->force_world, 1.0f / mass),
			  rg_v3(0.0f, -RG_DRONE_GRAVITY, 0.0f));
}

static void integrate(rg_drone *drone, const rg_drone_forces *forces, float dt)
{
	const rg_drone_config *c = &drone->config;
	rg_vec3 inertia = rg_drone_inertia(drone);
	rg_vec3 omega = drone->state.angular_velocity;
	rg_vec3 momentum = rg_v3(inertia.x * omega.x, inertia.y * omega.y, inertia.z * omega.z);
	rg_vec3 gyroscopic = rg_v3_cross(omega, momentum);
	rg_vec3 angular;

	angular.x = (forces->torque_body.x - gyroscopic.x) / inertia.x;
	angular.y = (forces->torque_body.y - gyroscopic.y) / inertia.y;
	angular.z = (forces->torque_body.z - gyroscopic.z) / inertia.z;
	angular = rg_v3_sub(angular, rg_v3_scale(omega, c->angular_damping));

	drone->state.angular_velocity = rg_v3_add(omega, rg_v3_scale(angular, dt));
	drone->state.orientation =
		rotate_by_rate(drone->state.orientation, drone->state.angular_velocity, dt);

	drone->state.velocity =
		rg_v3_add(drone->state.velocity, rg_v3_scale(forces->linear_acceleration, dt));
	drone->state.position =
		rg_v3_add(drone->state.position, rg_v3_scale(drone->state.velocity, dt));
	drone->state.heading = rg_drone_heading_of(drone->state.orientation);
}

/* Recoil is a real impulse at the muzzle, so firing while hovering jolts the
   airframe in both translation and rotation instead of being cosmetic. */
static void apply_recoil(rg_drone *drone)
{
	float impulse = drone->turret.recoil;
	rg_vec3 direction;
	rg_vec3 muzzle;
	rg_vec3 local;
	rg_vec3 delta;
	rg_vec3 inertia;
	float mass;

	if (impulse <= 0.0f) {
		return;
	}
	drone->turret.recoil = 0.0f;

	if (!rg_drone_turret_muzzle(drone, NULL, &direction)) {
		return;
	}
	if (!rg_drone_turret_mount(drone, &muzzle)) {
		muzzle = rg_v3(0.0f, 0.0f, 0.0f);
	}

	mass = rg_drone_mass(drone);
	if (mass < 1e-3f) {
		return;
	}

	drone->state.velocity =
		rg_v3_add(drone->state.velocity, rg_v3_scale(rg_v3_neg(direction), impulse / mass));

	local = rg_quat_rotate_vec3(rg_quat_conjugate(drone->state.orientation),
				    rg_v3_neg(direction));
	inertia = rg_drone_inertia(drone);
	delta = rg_v3_cross(muzzle, rg_v3_scale(local, impulse));
	drone->state.angular_velocity =
		rg_v3_add(drone->state.angular_velocity,
			  rg_v3(delta.x / inertia.x, delta.y / inertia.y, delta.z / inertia.z));
}

void rg_drone_step(rg_drone *drone, const rg_drone_input *input, float dt)
{
	rg_drone_input flown;
	rg_drone_forces forces;
	float commanded[RG_DRONE_ROTOR_COUNT];
	rg_vec3 torque;
	float resolved = 0.0f;
	float alpha;
	int i;

	if (!drone || dt <= 0.0f) {
		return;
	}

	drone->time += dt;
	rg_drone_resolve_input(drone, input, dt, &flown);
	drone->input = flown;

	/* The yaw stick is a rate demand, so the heading target integrates here and the
	   control law only reads it. */
	drone->state.heading_target =
		drone->state.heading_target + clampf(flown.yaw, -1.0f, 1.0f) *
						     drone->config.yaw_rate_max * dt;
	drone->state.heading_target = fmodf(drone->state.heading_target + RG_PI, RG_TAU);
	if (drone->state.heading_target < 0.0f) {
		drone->state.heading_target += RG_TAU;
	}
	drone->state.heading_target -= RG_PI;
	{
		/* Keep the demand within reach of the airframe. Without this the target runs
		   away from a machine that cannot turn that fast and the controller spends the
		   whole manoeuvre saturated. */
		float error = drone->state.heading_target - drone->state.heading;

		while (error > RG_PI) {
			error -= RG_TAU;
		}
		while (error < -RG_PI) {
			error += RG_TAU;
		}
		if (error > RG_DRONE_HEADING_LEAD) {
			drone->state.heading_target = drone->state.heading + RG_DRONE_HEADING_LEAD;
		} else if (error < -RG_DRONE_HEADING_LEAD) {
			drone->state.heading_target = drone->state.heading - RG_DRONE_HEADING_LEAD;
		}
	}

	/* Altitude assist accumulates the climb-rate error. rg_drone_forces_eval only
	   reads the integral, so it stays a pure function of the state it is given. */
	if (flown.altitude_assist) {
		float climb_demand = clampf(flown.collective, -1.0f, 1.0f) * 3.0f;
		float error_rate = climb_demand - drone->state.climb_rate;
		drone->state.altitude_integral =
			clampf(drone->state.altitude_integral + error_rate * dt, -6.0f, 6.0f);
	} else {
		drone->state.altitude_integral *= 0.9f;
	}

	rg_drone_turret_update(drone, dt);
	rg_drone_scanner_update(drone, dt);

	/* Rotor lag: throttle approaches the command at rotor_lag per second, so a
	   collective step takes visible time to arrive. */
	rg_drone_control(drone, &flown, &torque, commanded, &resolved);
	alpha = clampf(drone->config.rotor_lag * dt, 0.0f, 1.0f);
	for (i = 0; i < RG_DRONE_ROTOR_COUNT; ++i) {
		drone->state.rotor[i] =
			clampf(drone->state.rotor[i] + (commanded[i] - drone->state.rotor[i]) * alpha,
			       0.0f, 1.0f);
		/* Idle drift keeps the discs turning slowly, the way a real machine never
		   fully stops; the blades are drawn from these angles. */
		drone->state.rotor_angle[i] +=
			(40.0f + 900.0f * drone->state.rotor[i]) * dt;
	}

	rg_drone_forces_eval(drone, &flown, &forces);
	drone->state.collective = resolved;

	integrate(drone, &forces, dt);
	apply_recoil(drone);

	drone->state.climb_rate +=
		(drone->state.velocity.y - drone->state.climb_rate) * clampf(10.0f * dt, 0.0f, 1.0f);
	drone->state.climb_rate = clampf(drone->state.climb_rate, -40.0f, 40.0f);

	rg_drone_cameras_update(drone, dt);
}
