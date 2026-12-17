#include "rg_rover.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/* Vehicle constants. Every number here is justified in docs/design/rovers.md; if
   one changes, the table in that document changes with it. */
#define RG_ROVER_MASS 1400.0f
#define RG_ROVER_INERTIA_X 2731.0f
#define RG_ROVER_INERTIA_Y 3141.0f
#define RG_ROVER_INERTIA_Z 934.0f
#define RG_ROVER_GRAVITY 9.81f

#define RG_ROVER_WHEEL_RADIUS 0.52f
#define RG_ROVER_WHEEL_INERTIA 9.0f
#define RG_ROVER_PROBE_REACH 1.70f

#define RG_ROVER_SUSPENSION_REST 0.62f
#define RG_ROVER_TRAVEL_LIMIT 0.40f
#define RG_ROVER_SPRING_LINEAR 17418.0f
#define RG_ROVER_SPRING_PROGRESSIVE 30825.0f
#define RG_ROVER_BUMP_START 0.34f
#define RG_ROVER_BUMP_RATE 400000.0f
#define RG_ROVER_DAMPER_BUMP 1800.0f
#define RG_ROVER_DAMPER_REBOUND 3200.0f
#define RG_ROVER_DAMPER_KNEE 0.6f
#define RG_ROVER_DAMPER_KNEE_SCALE 0.6f
#define RG_ROVER_DAMPER_RATE_LIMIT 6.0f

#define RG_ROVER_MOTOR_TORQUE 1000.0f
#define RG_ROVER_MOTOR_SPEED 32.0f
#define RG_ROVER_BRAKE_TORQUE 1400.0f
#define RG_ROVER_HANDBRAKE_TORQUE 1800.0f
#define RG_ROVER_STEER_RATE 1.5708f
#define RG_ROVER_STEER_LIMIT 0.5934f
#define RG_ROVER_CRAB_SPEED 6.0f
#define RG_ROVER_STEER_RETURN 3.1416f

#define RG_ROVER_DRAG_COEFF 1.62f
#define RG_ROVER_ROLLING 0.020f
#define RG_ROVER_SLIP_REFERENCE 0.5f
#define RG_ROVER_TRACTION_SLIP 1.1f
#define RG_ROVER_TRACTION_TAU 0.02f
#define RG_ROVER_PARKING_TORQUE 2600.0f
#define RG_ROVER_PARKING_THROTTLE 0.05f
#define RG_ROVER_CREEP_SPEED 0.5f
#define RG_ROVER_CREEP_DAMPING 20000.0f
#define RG_ROVER_MAX_ANGULAR 14.0f

#define RG_ROVER_BELLY_STIFFNESS 400000.0f
#define RG_ROVER_BELLY_DAMPING 9000.0f
#define RG_ROVER_BELLY_MAX_PENETRATION 0.25f
#define RG_ROVER_BELLY_COUNT 4

#define RG_ROVER_REFERENCE_LOAD 2300.0f
#define RG_ROVER_LOAD_EXPONENT -0.15f

#define RG_DEG(x) ((x) * 0.01745329251994329577f)

typedef struct {
	float mu_peak;
	float kappa_peak;
	float tan_alpha_peak;
	float slope_start;
	float slope_span;
	float slope_cost;
	float slope_floor;
} surface_params;

static const surface_params g_surface_params[RG_SURFACE_COUNT] = {
	/* rock: crisp breakaway, no slope penalty */
	{ 0.95f, 0.14f, 0.20f, 0.0f, 1.0f, 0.0f, 1.0f },
	/* scree: lower peak, wider peak, gives up slowly above 15 degrees */
	{ 0.75f, 0.20f, 0.18f, RG_DEG(15.0f), RG_DEG(15.0f), 0.30f, 0.35f },
	/* dust: needs more slip to bite, and gives up on slopes */
	{ 0.62f, 0.24f, 0.16f, RG_DEG(18.0f), RG_DEG(12.0f), 0.50f, 0.20f },
};

/* Front-left, front-right, mid-left, mid-right, rear-left, rear-right. The four degrees of
   camber leans each wheel out at the bottom. */
static const rg_rover_wheel_spec g_wheel_specs[RG_ROVER_WHEEL_COUNT] = {
	{ { -1.05f, 0.28f, -1.80f }, { -0.0698f, -0.9976f, 0.0f }, 0.5934f, 1.0f, true, true, false },
	{ { 1.05f, 0.28f, -1.80f }, { 0.0698f, -0.9976f, 0.0f }, 0.5934f, 1.0f, true, true, false },
	{ { -1.05f, 0.28f, 0.0f }, { -0.0698f, -0.9976f, 0.0f }, 0.0f, 0.0f, false, true, false },
	{ { 1.05f, 0.28f, 0.0f }, { 0.0698f, -0.9976f, 0.0f }, 0.0f, 0.0f, false, true, false },
	{ { -1.05f, 0.28f, 1.80f }, { -0.0698f, -0.9976f, 0.0f }, 0.3840f, -1.0f, true, true, true },
	{ { 1.05f, 0.28f, 1.80f }, { 0.0698f, -0.9976f, 0.0f }, 0.3840f, -1.0f, true, true, true },
};

static const rg_vec3 g_belly_points[RG_ROVER_BELLY_COUNT] = {
	{ -0.90f, -0.45f, -1.60f },
	{ 0.90f, -0.45f, -1.60f },
	{ -0.90f, -0.45f, 1.60f },
	{ 0.90f, -0.45f, 1.60f },
};

/* --- helpers --- */

static rg_vec3 v3_cross(rg_vec3 a, rg_vec3 b) { return rg_v3_cross(a, b); }

static float clamp_finite(float value, float lo, float hi)
{
	if (!rg_isfinite_f(value)) {
		return lo;
	}
	return rg_clamp_f(value, lo, hi);
}

/* Static load per wheel: the compression at which the spring alone carries the
   rover's weight, solved from k0?*x + k1?*x?^2 = mg/6. */
static float static_compression(float load)
{
	const float a = RG_ROVER_SPRING_PROGRESSIVE;
	const float b = RG_ROVER_SPRING_LINEAR;
	const float c = -load;
	const float discriminant = b * b - 4.0f * a * c;
	if (discriminant <= 0.0f) {
		return 0.0f;
	}
	return (-b + sqrtf(discriminant)) / (2.0f * a);
}

/* --- public: tyre model --- */

float rg_rover_friction_ratio(float normalised_slip)
{
	if (!(normalised_slip > 0.0f)) {
		return 0.0f;
	}
	/* sin(C*atan(B*s)) with C*atan(B) = pi/2 puts the peak of 1.0 exactly at
	   s = 1, and C = 1.6 leaves the slide asymptote at sin(1.6*pi/2) = 0.588, so a
	   wheel that has lost grip keeps 59% of its peak force instead of none. */
	return sinf(1.6f * atanf(1.4966058f * normalised_slip));
}

float rg_rover_surface_mu(rg_surface surface, float slope_radians, float normal_load)
{
	if (surface < 0 || surface >= RG_SURFACE_COUNT) {
		surface = RG_SURFACE_ROCK;
	}
	const surface_params *params = &g_surface_params[surface];

	float slope_factor = 1.0f;
	if (params->slope_cost > 0.0f && slope_radians > params->slope_start) {
		const float excess = (slope_radians - params->slope_start) / params->slope_span;
		slope_factor = 1.0f - params->slope_cost * excess;
		if (slope_factor < params->slope_floor) {
			slope_factor = params->slope_floor;
		}
	}

	float load_factor = 1.0f;
	if (normal_load > 0.0f) {
		const float ratio = clamp_finite(normal_load / RG_ROVER_REFERENCE_LOAD, 0.15f, 6.0f);
		load_factor = clamp_finite(powf(ratio, RG_ROVER_LOAD_EXPONENT), 0.6f, 1.4f);
	}

	return params->mu_peak * slope_factor * load_factor;
}

static uint32_t hash_position(rg_vec3 point)
{
	const int32_t cell_x = (int32_t)floorf(point.x / 24.0f);
	const int32_t cell_z = (int32_t)floorf(point.z / 24.0f);
	uint32_t h = (uint32_t)cell_x * 0x9E3779B1u ^ (uint32_t)cell_z * 0x85EBCA77u;
	h ^= h >> 15;
	h *= 0x2545F491u;
	h ^= h >> 13;
	return h;
}

rg_rover_ground rg_rover_ground_default(rg_vec3 point, rg_vec3 normal)
{
	rg_rover_ground ground;
	const float slope = acosf(clamp_finite(normal.y, -1.0f, 1.0f));
	const uint32_t h = hash_position(point) % 100u;

	if (slope > RG_DEG(34.0f)) {
		ground.surface = RG_SURFACE_SCREE;
	} else if (h < 62u) {
		ground.surface = RG_SURFACE_ROCK;
	} else if (h < 88u) {
		ground.surface = RG_SURFACE_SCREE;
	} else {
		ground.surface = RG_SURFACE_DUST;
	}
	return ground;
}

/* --- probes --- */

typedef struct {
	bool grounded;
	float compression;
	float length;
	rg_vec3 anchor;
	rg_vec3 axis;
	rg_vec3 hub;
	rg_vec3 contact;
	rg_vec3 normal;
	float slope;
	rg_surface surface;
} wheel_probe_result;

static bool probe_wheel(const rg_rover *rover, const rg_rover_world *world,
			const rg_rover_wheel_spec *spec, wheel_probe_result *out)
{
	memset(out, 0, sizeof(*out));
	if (!world || !world->raycast) {
		return false;
	}

	out->anchor = rg_v3_add(rover->position, rg_quat_rotate_vec3(rover->orientation, spec->anchor));
	out->axis = rg_quat_rotate_vec3(rover->orientation, spec->axis);
	out->normal = rg_v3(0.0f, 1.0f, 0.0f);

	rg_rover_hit hit;
	if (!world->raycast(world->user, out->anchor, out->axis, RG_ROVER_PROBE_REACH, &hit)) {
		return false;
	}
	if (!hit.hit) {
		return false;
	}
	if (!rg_isfinite_f(hit.point.x) || !rg_isfinite_f(hit.point.y) || !rg_isfinite_f(hit.point.z) ||
	    !rg_isfinite_f(hit.normal.x) || !rg_isfinite_f(hit.normal.y) ||
	    !rg_isfinite_f(hit.normal.z)) {
		return false;
	}

	/* The axis points down, so the normal-facing term is negative on any surface a
	   wheel can drive on. A near-vertical face is not a contact. Written in the
	   negative so that a NaN from the world is rejected rather than accepted: a
	   comparison against NaN is false, which would let it through the other way. */
	const rg_vec3 normal = rg_v3_normalize(hit.normal);
	const float facing = rg_v3_dot(out->axis, normal);
	if (!(facing < -0.2f)) {
		return false;
	}

	/* Distance along the axis from the anchor to where the wheel centre sits when
	   the tyre touches the surface: the tyre is a sphere of radius r at the hub, so
	   the hub must stand r clear of the surface plane along its normal. */
	const float clearance = rg_v3_dot(rg_v3_sub(out->anchor, hit.point), normal);
	const float length = (RG_ROVER_WHEEL_RADIUS - clearance) / facing;
	const float compression = RG_ROVER_SUSPENSION_REST - length;
	if (!(compression > 0.0f)) {
		return false;
	}

	out->grounded = true;
	out->length = length;
	out->compression = rg_clamp_f(compression, 0.0f, RG_ROVER_TRAVEL_LIMIT);
	out->hub = rg_v3_add(out->anchor, rg_v3_scale(out->axis, length));
	out->contact = rg_v3_sub(out->hub, rg_v3_scale(normal, RG_ROVER_WHEEL_RADIUS));
	out->normal = normal;
	out->slope = acosf(clamp_finite(out->normal.y, -1.0f, 1.0f));
	out->surface = hit.ground.surface;
	if (out->surface < 0 || out->surface >= RG_SURFACE_COUNT) {
		out->surface = RG_SURFACE_ROCK;
	}
	return true;
}

static float suspension_load(const rg_rover_wheel *wheel)
{
	const float x = wheel->compression;
	float spring = RG_ROVER_SPRING_LINEAR * x + RG_ROVER_SPRING_PROGRESSIVE * x * x;
	if (x > RG_ROVER_BUMP_START) {
		spring += RG_ROVER_BUMP_RATE * (x - RG_ROVER_BUMP_START);
	}

	const float rate = clamp_finite(wheel->compression_rate, -RG_ROVER_DAMPER_RATE_LIMIT,
					RG_ROVER_DAMPER_RATE_LIMIT);
	const float coefficient = rate >= 0.0f ? RG_ROVER_DAMPER_BUMP : RG_ROVER_DAMPER_REBOUND;
	float magnitude = fabsf(rate);
	if (magnitude > RG_ROVER_DAMPER_KNEE) {
		magnitude = RG_ROVER_DAMPER_KNEE +
			    (magnitude - RG_ROVER_DAMPER_KNEE) * RG_ROVER_DAMPER_KNEE_SCALE;
	}
	const float damper = coefficient * magnitude * (rate >= 0.0f ? 1.0f : -1.0f);
	const float load = spring + damper;
	return load > 0.0f ? load : 0.0f;
}

/* --- the step --- */

static void apply_force(rg_vec3 *force_sum, rg_vec3 *torque_sum, rg_vec3 offset, rg_vec3 force)
{
	*force_sum = rg_v3_add(*force_sum, force);
	*torque_sum = rg_v3_add(*torque_sum, v3_cross(offset, force));
}

static void update_steering(rg_rover *rover, const rg_rover_controls *controls, float dt)
{
	const float target = clamp_finite(controls->steer, -1.0f, 1.0f);
	/* Rate-limited at the wheel, not at the normalised input, so the front axle
	   slews at the 90 deg/s the design says it does. */
	const float rate = fabsf(target) > 0.01f ? RG_ROVER_STEER_RATE : RG_ROVER_STEER_RETURN;
	rover->steer_angle = rg_move_toward(rover->steer_angle, target, rate * dt / RG_ROVER_STEER_LIMIT);
	rover->steer_angle = rg_clamp_f(rover->steer_angle, -1.0f, 1.0f);
}

/* One wheel's spin state: motor torque against the road reaction, then brakes.
   Applied whether or not the wheel is loaded, so an airborne wheel spins up. */
static float integrate_wheel_spin(rg_rover_wheel *wheel, const rg_rover_wheel_spec *spec,
				  const rg_rover_controls *controls, float h,
				  float longitudinal_force, bool parking_hold, bool grounded,
				  float ground_speed)
{
	float drive = 0.0f;
	if (spec->driven) {
		const float falloff =
			rg_clamp_f(1.0f - fabsf(wheel->spin) / RG_ROVER_MOTOR_SPEED, 0.0f, 1.0f);
		drive = clamp_finite(controls->throttle, -1.0f, 1.0f) * RG_ROVER_MOTOR_TORQUE * falloff;

		/* Traction control. The motors are sized so they can always spin the tyre -
		   that is what makes the surface matter - so without a controller a
		   full-throttle start would sit at thirty times peak slip and transfer
		   almost nothing. Back the torque off smoothly as slip passes the peak.
		   The envelope is a smooth 1/(1+x^2) rather than a ramp with flat ends, and
		   it is filtered, because a bang-bang torque command chatters against the
		   wheel's own inertia and turns into a rough on-off ride. */
		{
			/* Slip for the controller, loaded or not: an unloaded wheel spinning
			   faster than the vehicle is doing nothing but building a very large slip
			   to land with, which is exactly what a real controller reins in. */
			float kappa = wheel->slip_ratio;
			if (!grounded) {
				const float surface_speed = wheel->spin * RG_ROVER_WHEEL_RADIUS;
				kappa = (fabsf(surface_speed) - ground_speed) /
					RG_ROVER_SLIP_REFERENCE *
					(surface_speed >= 0.0f ? 1.0f : -1.0f);
			}
			const float peak = g_surface_params[wheel->surface].kappa_peak;
			/* A rover standing still with its wheels off the ground is being dropped
			   or lifted, not driving, and there its wheels are free to spin up. */
			float normalised = fabsf(kappa) / peak;
			if (!grounded && ground_speed < 2.0f) {
				normalised = 0.0f;
			}
			/* Full torque up to the peak of the friction curve, then back off as
			   1/x. Halving the torque exactly at the peak, as a 1/(1+x^2) envelope
			   does, parks the wheel at about 70% of available grip and costs the
			   rover eighteen degrees of climbing. */
			const float target = normalised <= 1.0f ? 1.0f : 1.0f / normalised;
			const float blend = rg_clamp01(h / RG_ROVER_TRACTION_TAU);
			wheel->traction_scale += (target - wheel->traction_scale) * blend;
			drive *= wheel->traction_scale;
		}
	}
	wheel->drive_torque = drive;

	/* The tyre's slip response is about three orders of magnitude faster than the
	   body's, so integrating the wheel explicitly at 240 Hz oscillates: the wheel
	   hop mode sits near 1.6 kHz. Solving the wheel implicitly against the local
	   slip stiffness is unconditionally stable and costs one division. */
	const float stiffness = wheel->surface_mu * wheel->normal_load * 2.0f /
				(g_surface_params[wheel->surface].kappa_peak *
				 RG_ROVER_SLIP_REFERENCE);
	const float damping = stiffness * RG_ROVER_WHEEL_RADIUS * RG_ROVER_WHEEL_RADIUS;
	const float inertia_rate = RG_ROVER_WHEEL_INERTIA / h;
	float spin = (inertia_rate * wheel->spin + drive -
		      RG_ROVER_WHEEL_RADIUS * longitudinal_force + damping * wheel->spin) /
		     (inertia_rate + damping);

	float brake_torque = clamp_finite(controls->brake, 0.0f, 1.0f) * RG_ROVER_BRAKE_TORQUE;
	if (controls->handbrake && spec->rear) {
		brake_torque += RG_ROVER_HANDBRAKE_TORQUE;
	}
	if (parking_hold) {
		brake_torque += RG_ROVER_PARKING_TORQUE;
	}
	if (brake_torque > 0.0f) {
		const float delta = brake_torque * h / RG_ROVER_WHEEL_INERTIA;
		if (fabsf(spin) <= delta) {
			spin = 0.0f;
		} else {
			spin -= spin > 0.0f ? delta : -delta;
		}
	}
	return clamp_finite(spin, -80.0f, 80.0f);
}

static void substep(rg_rover *rover, const rg_rover_world *world,
		    const rg_rover_controls *controls, float h)
{
	const rg_quat orientation = rover->orientation;
	const float slope_limit = RG_ROVER_SLIP_REFERENCE;
	/* Auto-hold, as every electric vehicle has: a rover left on a slope with no
	   input must not roll into a ravine. Released by the throttle or the pedal. */
	/* The hold is on whenever there is no driver input. Gating it on speed as well
	   let a rover on a slope faster than the gate roll away with the wheels free,
	   which no brake does. */
	const bool parking_hold = fabsf(controls->throttle) < RG_ROVER_PARKING_THROTTLE &&
				  controls->brake < RG_ROVER_PARKING_THROTTLE;

	rg_vec3 force_sum = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 torque_sum = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 angular_world = rg_quat_rotate_vec3(orientation, rover->angular_velocity);

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		rg_rover_wheel *wheel = &rover->wheels[i];
		const rg_rover_wheel_spec *spec = &g_wheel_specs[i];
		const float previous_compression = wheel->compression;

		wheel_probe_result probe;
		const bool grounded = probe_wheel(rover, world, spec, &probe);

		wheel->grounded = grounded;
		if (!grounded) {
			/* Unloaded: the wheel hangs at full droop and keeps its own spin
			   authority, so it spins up under torque and is already turning when
			   it comes back down. */
			wheel->compression = 0.0f;
			wheel->compression_rate = rover->primed
				? clamp_finite((0.0f - previous_compression) / h,
					       -RG_ROVER_DAMPER_RATE_LIMIT, RG_ROVER_DAMPER_RATE_LIMIT)
				: 0.0f;
			wheel->normal_load = 0.0f;
			wheel->longitudinal_force = 0.0f;
			wheel->lateral_force = 0.0f;
			wheel->slip_ratio = 0.0f;
			wheel->slip_angle = 0.0f;
			wheel->slip_speed = 0.0f;
			wheel->friction_usage = 0.0f;
			const rg_vec3 anchor =
				rg_v3_add(rover->position,
					  rg_quat_rotate_vec3(orientation, spec->anchor));
			wheel->hub_point = rg_v3_add(
				anchor, rg_v3_scale(rg_quat_rotate_vec3(orientation, spec->axis),
						    RG_ROVER_SUSPENSION_REST));
			wheel->spin = integrate_wheel_spin(wheel, spec, controls, h, 0.0f, parking_hold,
							  false, rg_v3_length(rover->velocity));
			continue;
		}

		wheel->compression = probe.compression;
		wheel->compression_rate = rover->primed
			? clamp_finite((probe.compression - previous_compression) / h,
				       -RG_ROVER_DAMPER_RATE_LIMIT, RG_ROVER_DAMPER_RATE_LIMIT)
			: 0.0f;

		wheel->surface = probe.surface;
		wheel->contact_point = probe.contact;
		wheel->contact_normal = probe.normal;
		wheel->hub_point = probe.hub;

		const float load = suspension_load(wheel);
		wheel->normal_load = load;

		const float steer = spec->steered ? wheel->steer_angle : 0.0f;
		const rg_vec3 forward_local = rg_v3(sinf(steer), 0.0f, -cosf(steer));
		const rg_vec3 right_local = rg_v3(cosf(steer), 0.0f, sinf(steer));
		const rg_vec3 forward = rg_quat_rotate_vec3(orientation, forward_local);
		const rg_vec3 right = rg_quat_rotate_vec3(orientation, right_local);

		const rg_vec3 offset = rg_v3_sub(probe.contact, rover->position);
		const rg_vec3 contact_velocity =
			rg_v3_add(rover->velocity, v3_cross(angular_world, offset));

		const float vx = rg_v3_dot(contact_velocity, forward);
		const float vy = rg_v3_dot(contact_velocity, right);
		const float reference = fabsf(vx) > slope_limit ? fabsf(vx) : slope_limit;
		const float kappa = (wheel->spin * RG_ROVER_WHEEL_RADIUS - vx) / reference;
		const float alpha = atan2f(vy, fabsf(vx) > 0.25f ? fabsf(vx) : 0.25f);

		const surface_params *params = &g_surface_params[wheel->surface];
		const float mu = rg_rover_surface_mu(wheel->surface, probe.slope, load);
		wheel->surface_mu = mu;

		const float demand_long = kappa / params->kappa_peak;
		const float demand_lat = tanf(alpha) / params->tan_alpha_peak;
		const float combined = sqrtf(demand_long * demand_long + demand_lat * demand_lat);
		const float ratio = rg_rover_friction_ratio(combined);
		const float share = combined > 1e-6f ? mu * load * ratio / combined : 0.0f;

		wheel->slip_ratio = kappa;
		wheel->slip_angle = alpha;
		wheel->friction_usage = ratio;
		const float longitudinal_slip = wheel->spin * RG_ROVER_WHEEL_RADIUS - vx;
		wheel->slip_speed = sqrtf(longitudinal_slip * longitudinal_slip + vy * vy);
		/* A wheel spinning faster than the ground under it pushes the vehicle
		   forward; a wheel sliding sideways is pushed back against the slide. */
		float force_long = share * demand_long;
		float force_lat = -share * demand_lat;

		/* Below walking pace the slip curve alone is a very light spring and a
		   stationary rover rings against it. A real contact patch absorbs that with
		   hysteresis the slip curve does not model; this is that absorption. It acts
		   on the slip velocity, not the rolling velocity, so a wheel rolling at a
		   crawl feels nothing, and it fades out by half a metre per second of slip. */
		const float slip_long = wheel->spin * RG_ROVER_WHEEL_RADIUS - vx;
		const float slip_speed_local = sqrtf(slip_long * slip_long + vy * vy);
		if (slip_speed_local < RG_ROVER_CREEP_SPEED) {
			const float fade = 1.0f - slip_speed_local / RG_ROVER_CREEP_SPEED;
			force_long += slip_long * RG_ROVER_CREEP_DAMPING * fade;
			force_lat += vy * RG_ROVER_CREEP_DAMPING * fade;
			const float budget = mu * load;
			const float magnitude = sqrtf(force_long * force_long + force_lat * force_lat);
			if (magnitude > budget && magnitude > 1e-6f) {
				const float scale = budget / magnitude;
				force_long *= scale;
				force_lat *= scale;
			}
		}
		wheel->longitudinal_force = force_long;
		wheel->lateral_force = force_lat;

		const rg_vec3 tyre_force = rg_v3_add(rg_v3_scale(forward, wheel->longitudinal_force),
						     rg_v3_scale(right, wheel->lateral_force));

		rg_vec3 hub_offset = rg_v3_sub(probe.hub, rover->position);
		rg_vec3 suspension_force = rg_v3_scale(probe.normal, load);
		apply_force(&force_sum, &torque_sum, hub_offset, suspension_force);
		apply_force(&force_sum, &torque_sum, offset, tyre_force);

		if (fabsf(vx) > 0.05f) {
			const rg_vec3 rolling = rg_v3_scale(forward, -RG_ROVER_ROLLING * load *
										 (vx > 0.0f ? 1.0f : -1.0f));
			apply_force(&force_sum, &torque_sum, offset, rolling);
		}

		wheel->spin = integrate_wheel_spin(wheel, spec, controls, h,
						  wheel->longitudinal_force, parking_hold, true,
						  rg_v3_length(rover->velocity));
	}

	/* Belly: a convex crest must lift the body rather than let it sink through. */
	for (int i = 0; i < RG_ROVER_BELLY_COUNT; ++i) {
		if (!world || !world->raycast) {
			break;
		}
		const rg_vec3 point =
			rg_v3_add(rover->position, rg_quat_rotate_vec3(orientation, g_belly_points[i]));
		const rg_vec3 up = rg_quat_up(orientation);
		const rg_vec3 origin = rg_v3_add(point, up);
		const rg_vec3 down = rg_v3(0.0f, -1.0f, 0.0f);
		rg_rover_hit hit;
		if (!world->raycast(world->user, origin, down, 3.0f, &hit) || !hit.hit) {
			continue;
		}
		if (!rg_isfinite_f(hit.point.x) || !rg_isfinite_f(hit.point.y) ||
		    !rg_isfinite_f(hit.point.z) || !rg_isfinite_f(hit.normal.x) ||
		    !rg_isfinite_f(hit.normal.y) || !rg_isfinite_f(hit.normal.z)) {
			continue;
		}
		/* Positive only when the belly point is under the surface. */
		float penetration = rg_v3_dot(rg_v3_sub(hit.point, point), hit.normal);
		if (!(penetration > 0.0f)) {
			continue;
		}
		penetration = rg_clamp_f(penetration, 0.0f, RG_ROVER_BELLY_MAX_PENETRATION);
		const rg_vec3 normal = rg_v3_normalize(hit.normal);
		const rg_vec3 offset = rg_v3_sub(point, rover->position);
		const rg_vec3 point_velocity = rg_v3_add(rover->velocity, v3_cross(angular_world, offset));
		const float closing = rg_v3_dot(point_velocity, normal);
		float magnitude = penetration * RG_ROVER_BELLY_STIFFNESS - closing * RG_ROVER_BELLY_DAMPING;
		if (magnitude < 0.0f) {
			magnitude = 0.0f;
		}
		apply_force(&force_sum, &torque_sum, offset, rg_v3_scale(normal, magnitude));
	}

	/* Gravity, body drag. */
	force_sum.y -= RG_ROVER_MASS * rover->gravity;
	const float speed = rg_v3_length(rover->velocity);
	if (speed > 1e-4f) {
		const float drag = RG_ROVER_DRAG_COEFF * speed;
		apply_force(&force_sum, &torque_sum, rg_v3(0.0f, 0.0f, 0.0f),
			    rg_v3_scale(rover->velocity, -drag));
	}

	/* Integrate linear first (semi-implicit), then angular in body space. */
	rover->velocity = rg_v3_add(rover->velocity, rg_v3_scale(force_sum, h / RG_ROVER_MASS));
	rover->position = rg_v3_add(rover->position, rg_v3_scale(rover->velocity, h));

	const rg_vec3 torque_body = rg_quat_rotate_vec3(rg_quat_conjugate(orientation), torque_sum);
	rg_vec3 omega = rover->angular_velocity;
	omega.x += torque_body.x / RG_ROVER_INERTIA_X * h;
	omega.y += torque_body.y / RG_ROVER_INERTIA_Y * h;
	omega.z += torque_body.z / RG_ROVER_INERTIA_Z * h;
	omega = rg_v3(rg_clamp_f(omega.x, -RG_ROVER_MAX_ANGULAR, RG_ROVER_MAX_ANGULAR),
		      rg_clamp_f(omega.y, -RG_ROVER_MAX_ANGULAR, RG_ROVER_MAX_ANGULAR),
		      rg_clamp_f(omega.z, -RG_ROVER_MAX_ANGULAR, RG_ROVER_MAX_ANGULAR));

	const rg_quat spin = { omega.x, omega.y, omega.z, 0.0f };
	const rg_quat derivative = rg_quat_mul(orientation, spin);
	rover->orientation = rg_quat_normalize(
		(rg_quat){ orientation.x + 0.5f * h * derivative.x,
			   orientation.y + 0.5f * h * derivative.y,
			   orientation.z + 0.5f * h * derivative.z,
			   orientation.w + 0.5f * h * derivative.w });
	rover->angular_velocity = omega;

	/* Nothing downstream may inherit a NaN: a solver that reaches a non-finite state
	   stays there for ever, because every comparison against it is false. */
	rover->velocity = rg_v3(clamp_finite(rover->velocity.x, -200.0f, 200.0f),
				clamp_finite(rover->velocity.y, -200.0f, 200.0f),
				clamp_finite(rover->velocity.z, -200.0f, 200.0f));
	rover->position = rg_v3(clamp_finite(rover->position.x, -1e6f, 1e6f),
				clamp_finite(rover->position.y, -1e6f, 1e6f),
				clamp_finite(rover->position.z, -1e6f, 1e6f));
	rover->angular_velocity = rg_v3(clamp_finite(rover->angular_velocity.x, -RG_ROVER_MAX_ANGULAR,
						     RG_ROVER_MAX_ANGULAR),
					clamp_finite(rover->angular_velocity.y, -RG_ROVER_MAX_ANGULAR,
						     RG_ROVER_MAX_ANGULAR),
					clamp_finite(rover->angular_velocity.z, -RG_ROVER_MAX_ANGULAR,
						     RG_ROVER_MAX_ANGULAR));

	/* Recovery hatch: a rover that ends up under the surface (spawned late against a
	   streaming heightfield, or placed by a script) can never come back, because
	   every probe looks downwards. One ray upwards finds the surface it is inside. */
	int contacts = 0;
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		contacts += rover->wheels[i].grounded ? 1 : 0;
	}
	if (contacts == 0 && world && world->raycast) {
		const rg_vec3 origin = rg_v3_add(rover->position, rg_v3(0.0f, 0.5f, 0.0f));
		rg_rover_hit above;
		if (world->raycast(world->user, origin, rg_v3(0.0f, 1.0f, 0.0f), 12.0f, &above) &&
		    above.hit && rg_isfinite_f(above.point.y) && rg_isfinite_f(above.point.x) &&
		    rg_isfinite_f(above.point.z) && rg_isfinite_f(above.normal.x) &&
		    rg_isfinite_f(above.normal.y) && rg_isfinite_f(above.normal.z)) {
			const rg_vec3 normal = rg_v3_normalize(above.normal);
			rover->position = rg_v3_add(above.point, rg_v3_scale(normal, 0.9f));
			rover->velocity = rg_v3(0.0f, 0.0f, 0.0f);
			rover->angular_velocity = rg_v3(0.0f, 0.0f, 0.0f);
		}
	}
}

static void compute_wheel_steering(rg_rover *rover, const rg_rover_controls *controls)
{
	/* Crab is a low-speed manoeuvre: above walking pace the rear axle goes back to
	   counter-phase steering. */
	const bool crab = controls->crab && rover->speed < RG_ROVER_CRAB_SPEED;
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const rg_rover_wheel_spec *spec = &g_wheel_specs[i];
		if (!spec->steered) {
			rover->wheels[i].steer_angle = 0.0f;
			continue;
		}
		float angle = rover->steer_angle * spec->steer_limit;
		if (spec->rear) {
			angle *= crab ? -spec->steer_sense : spec->steer_sense;
		}
		rover->wheels[i].steer_angle = angle;
	}
}

void rg_rover_place(rg_rover *rover, rg_vec3 position, rg_quat orientation)
{
	if (!rover) {
		return;
	}
	memset(rover, 0, sizeof(*rover));
	rover->position = position;
	rover->previous_position = position;
	rover->orientation = rg_quat_normalize(orientation);
	rover->previous_orientation = rover->orientation;
	rover->gravity = RG_ROVER_GRAVITY;
	const float compression = static_compression(RG_ROVER_MASS * rover->gravity /
						     RG_ROVER_WHEEL_COUNT);
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		rover->wheels[i].compression = compression;
		rover->wheels[i].traction_scale = 1.0f;
		rover->wheels[i].hub_point = rg_v3_add(
			position, rg_quat_rotate_vec3(rover->orientation, g_wheel_specs[i].anchor));
	}
}

void rg_rover_step(rg_rover *rover, const rg_rover_world *world,
		   const rg_rover_controls *controls, float dt)
{
	if (!rover || !controls || !(dt > 0.0f)) {
		return;
	}
	rover->previous_position = rover->position;
	rover->previous_orientation = rover->orientation;
	/* A non-finite control is a bug upstream, and it must fail towards neutral: the
	   clamp floor would read a NaN as full reverse or full left lock. */
	rg_rover_controls safe = *controls;
	if (!rg_isfinite_f(safe.throttle)) safe.throttle = 0.0f;
	if (!rg_isfinite_f(safe.brake)) safe.brake = 0.0f;
	if (!rg_isfinite_f(safe.steer)) safe.steer = 0.0f;
	controls = &safe;
	rover->throttle = controls->throttle;
	rover->brake = controls->brake;

	update_steering(rover, controls, dt);
	compute_wheel_steering(rover, controls);

	const float h = dt / (float)RG_ROVER_SUBSTEPS;
	for (int i = 0; i < RG_ROVER_SUBSTEPS; ++i) {
		substep(rover, world, controls, h);
	}
	rover->primed = true;

	int grounded = 0;
	float slip_speed = 0.0f;
	float bump = 0.0f;
	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const rg_rover_wheel *wheel = &rover->wheels[i];
		if (wheel->grounded) {
			grounded++;
			slip_speed += wheel->slip_speed;
		}
		const float over = wheel->compression - RG_ROVER_BUMP_START;
		if (over > 0.0f) {
			const float impact = rg_clamp_f(over / 0.06f, 0.0f, 1.0f);
			bump = impact > bump ? impact : bump;
		}
	}
	rover->grounded_wheels = grounded;
	rover->slip_speed = slip_speed;
	rover->bump_impact = bump;
	rover->speed = rg_v3_length(rover->velocity);

	const rg_vec3 forward = rg_quat_forward(rover->orientation);
	const rg_vec3 right = rg_quat_right(rover->orientation);
	rover->body_pitch = asinf(clamp_finite(forward.y, -1.0f, 1.0f));
	rover->body_roll = asinf(clamp_finite(-right.y, -1.0f, 1.0f));
}

void rg_rover_state_lerp(const rg_rover *rover, float alpha, rg_vec3 *position,
			 rg_quat *orientation)
{
	if (!rover || !position || !orientation) {
		return;
	}
	const float t = rg_clamp01(alpha);
	*position = rg_v3_lerp(rover->previous_position, rover->position, t);
	*orientation = rg_quat_slerp(rover->previous_orientation, rover->orientation, t);
}

void rg_rover_camera_pose(const rg_rover *rover, rg_rover_camera mode, rg_vec3 *position,
			  rg_quat *orientation)
{
	if (!rover || !position || !orientation) {
		return;
	}
	if (mode == RG_ROVER_CAMERA_DRIVER) {
		const rg_vec3 eye_local = rg_v3(0.62f, 0.91f, -1.05f);
		*position = rg_v3_add(rover->position,
				      rg_quat_rotate_vec3(rover->orientation, eye_local));
		*orientation = rover->orientation;
		return;
	}

	const rg_vec3 eye_local = rg_v3(0.0f, 2.4f, 5.2f);
	const rg_vec3 target_local = rg_v3(0.0f, 0.8f, 0.0f);
	const rg_vec3 eye = rg_v3_add(rover->position,
				      rg_quat_rotate_vec3(rover->orientation, eye_local));
	const rg_vec3 target = rg_v3_add(rover->position,
					 rg_quat_rotate_vec3(rover->orientation, target_local));
	const rg_vec3 direction = rg_v3_normalize(rg_v3_sub(target, eye));
	*position = eye;
	*orientation = rg_quat_yaw_pitch_roll(atan2f(-direction.x, -direction.z),
					      asinf(clamp_finite(direction.y, -1.0f, 1.0f)), 0.0f);
}

void rg_rover_chase_update(rg_rover_chase *chase, const rg_rover *rover,
			   const rg_rover_world *world, float dt)
{
	if (!chase || !rover) {
		return;
	}
	rg_vec3 desired_position;
	rg_quat ignored;
	rg_rover_camera_pose(rover, RG_ROVER_CAMERA_CHASE, &desired_position, &ignored);

	const rg_vec3 pivot = rg_v3_add(rover->position,
					rg_quat_rotate_vec3(rover->orientation,
							    rg_v3(0.0f, 0.8f, 0.0f)));

	if (world && world->raycast) {
		const rg_vec3 offset = rg_v3_sub(desired_position, pivot);
		const float distance = rg_v3_length(offset);
		if (distance > 0.001f) {
			rg_rover_hit hit;
			const rg_vec3 direction = rg_v3_scale(offset, 1.0f / distance);
			if (world->raycast(world->user, pivot, direction, distance, &hit) && hit.hit) {
				const float blocked = hit.distance > 0.4f ? hit.distance - 0.4f : 0.4f;
				desired_position = rg_v3_add(pivot, rg_v3_scale(direction, blocked));
			}
		}
	}

	if (!chase->initialised) {
		chase->position = desired_position;
		chase->target = pivot;
		chase->initialised = 1.0f;
		return;
	}

	const float blend = 1.0f - expf(-dt / 0.18f);
	chase->position = rg_v3_lerp(chase->position, desired_position, blend);
	chase->target = rg_v3_lerp(chase->target, pivot, blend);
}

void rg_rover_chase_pose(const rg_rover_chase *chase, rg_vec3 *position, rg_quat *orientation)
{
	if (!chase || !position || !orientation) {
		return;
	}
	const rg_vec3 direction = rg_v3_normalize(rg_v3_sub(chase->target, chase->position));
	*position = chase->position;
	*orientation = rg_quat_yaw_pitch_roll(atan2f(-direction.x, -direction.z),
					      asinf(clamp_finite(direction.y, -1.0f, 1.0f)), 0.0f);
}
