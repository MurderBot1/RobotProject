#include "drone/rg_drone.h"

#include <math.h>

#include "drone/rg_drone_internal.h"

/* The autopilot is a virtual pilot: every mode ends up as the same rg_drone_input
   a stick would produce, so the flight model never learns who is flying. Each
   mode names a point to be at and a direction to point in; the position loop turns
   the miss into a lean, which is the only way a quadrotor goes anywhere and the
   reason an autonomous one holds station in wind. */

/* Climb rate a full altitude-assist collective buys (rg_drone_control multiplies
   the assist demand by 3), so a demand in m/s divides by the same number. */
#define RG_DRONE_AUTOPILOT_ASSIST_TRAVEL 3.0f

/* Demand that fills the stick. tilt_max is 0.52 rad, whose tangent is 0.57 g, so
   a demand worth 60% of gravity is already at the airframe's tilt limit: this is
   a normaliser, not a margin. */
#define RG_DRONE_AUTOPILOT_ACCEL_SHARE 0.6f

/* RETURN hands over to HOLD this close to home, so the capture does not first
   have to overshoot and turn round. */
#define RG_DRONE_AUTOPILOT_ARRIVAL 1.5f

/* Position error inside which the loop integrator runs. An approach from 12 m
   must not wind the loop up far enough to drive the capture past the anchor. */
#define RG_DRONE_AUTOPILOT_INTEGRATE_BAND 2.0f

/* Ceiling on the integrator, in metres times seconds: at the gain below it can
   contribute 1.5 m/s^2 of lean, which covers the drag of a 12 m/s crosswind and
   nothing more, so a bad integral cannot fly the drone away. */
#define RG_DRONE_AUTOPILOT_INTEGRAL_LIMIT 3.0f

static float clampf(float value, float lo, float hi)
{
	return value < lo ? lo : (value > hi ? hi : value);
}

/* Radians into [-pi, pi), the interval heading differences live in. */
static float wrap_pi(float angle)
{
	float wrapped = fmodf(angle + RG_PI, RG_TAU);

	if (wrapped < 0.0f) {
		wrapped += RG_TAU;
	}
	return wrapped - RG_PI;
}

/* Heading whose forward axis (-Z) points along a horizontal direction, the
   inverse of rg_drone_heading_of. */
static float heading_facing(rg_vec3 direction)
{
	return atan2f(-direction.x, -direction.z);
}

/* Where a mode wants the drone to be, how fast it wants it moving there, and
   which way it wants to be facing. Pure: no state is advanced. */
typedef struct {
	rg_vec3 position;
	rg_vec3 velocity;
	float heading;
} autopilot_goal;

static void goal_of(const rg_drone *drone, autopilot_goal *out)
{
	const rg_drone_autopilot *ap = &drone->autopilot;

	switch (ap->mode) {
	case RG_DRONE_AUTOPILOT_ORBIT: {
		float radius = ap->orbit_radius;
		float cosine = cosf(ap->orbit_phase);
		float sine = sinf(ap->orbit_phase);
		float speed = ap->orbit_rate * radius;

		out->position = rg_v3_add(ap->anchor, rg_v3(radius * cosine, ap->orbit_height,
							    radius * sine));
		out->velocity = rg_v3(-sine * speed, 0.0f, cosine * speed);
		/* Face the way round the circle. A stationary orbit has no tangent to
		   face, so it looks in at the anchor instead. */
		if (fabsf(speed) > 0.05f) {
			float side = speed > 0.0f ? 1.0f : -1.0f;

			out->heading = heading_facing(rg_v3(-sine * side, 0.0f, cosine * side));
		} else {
			out->heading = heading_facing(rg_v3_sub(ap->anchor, out->position));
		}
		break;
	}
	case RG_DRONE_AUTOPILOT_FOLLOW: {
		/* Face the point being followed, not the offset station behind it. */
		rg_vec3 to_target = rg_v3_sub(ap->follow_target, drone->state.position);

		out->position = rg_v3_add(ap->follow_target, ap->follow_offset);
		out->velocity = ap->follow_velocity;
		if (rg_v3_length_sq(to_target) > 0.25f) {
			out->heading = heading_facing(to_target);
		} else {
			out->heading = ap->heading_target;
		}
		break;
	}
	case RG_DRONE_AUTOPILOT_RETURN:
		out->position = ap->home;
		out->velocity = rg_v3(0.0f, 0.0f, 0.0f);
		out->heading = ap->heading_target;
		break;
	case RG_DRONE_AUTOPILOT_HOLD:
	default:
		out->position = ap->anchor;
		out->velocity = rg_v3(0.0f, 0.0f, 0.0f);
		out->heading = ap->heading_target;
		break;
	}
}

/* The drone tilts away from the acceleration it wants: a raised nose sends the
   thrust backwards, so each stick is the negative projection of the demand on
   that axis. */
static void tilt_for_acceleration(const rg_drone *drone, rg_vec3 accel, float *out_roll,
				  float *out_pitch)
{
	float scale = 1.0f / (RG_DRONE_GRAVITY * RG_DRONE_AUTOPILOT_ACCEL_SHARE);
	rg_vec3 forward = rg_quat_forward(drone->state.orientation);
	rg_vec3 right = rg_quat_right(drone->state.orientation);

	*out_pitch = clampf(-rg_v3_dot(accel, forward) * scale, -1.0f, 1.0f);
	*out_roll = clampf(-rg_v3_dot(accel, right) * scale, -1.0f, 1.0f);
}

/* Steps the orbit phase and the position loop integrator. Called once per tick
   from rg_drone_resolve_input, the only place that may mutate. */
static void advance_loop(rg_drone *drone, float dt)
{
	rg_drone_autopilot *ap = &drone->autopilot;
	autopilot_goal goal;

	if (ap->mode == RG_DRONE_AUTOPILOT_ORBIT) {
		/* The phase is the reference point, not the drone's own angle around the
		   anchor. A setpoint travelling at exactly orbit_rate keeps the orbit's
		   time even while the drone is still catching up to the circle, and the
		   drone still has to fly the circle itself to stay with it. Advancing it
		   here rather than in eval is what keeps eval a pure function. */
		/* A positive rate turns the way a positive yaw turns, which is
		   counter-clockwise seen from above, so the phase runs backwards through the
		   (cos, sin) circle and +x leads to -z. */
		ap->orbit_phase = wrap_pi(ap->orbit_phase - ap->orbit_rate * dt);
	}

	goal_of(drone, &goal);
	{
		float error_x = goal.position.x - drone->state.position.x;
		float error_z = goal.position.z - drone->state.position.z;

		/* Only the horizontal axes integrate: altitude already has the flight
		   model's own assist integrator behind it, and two in series hunt. */
		if (error_x * error_x + error_z * error_z <
		    RG_DRONE_AUTOPILOT_INTEGRATE_BAND * RG_DRONE_AUTOPILOT_INTEGRATE_BAND) {
			ap->hold_integral[0] = clampf(ap->hold_integral[0] + error_x * dt,
						      -RG_DRONE_AUTOPILOT_INTEGRAL_LIMIT,
						      RG_DRONE_AUTOPILOT_INTEGRAL_LIMIT);
			ap->hold_integral[2] = clampf(ap->hold_integral[2] + error_z * dt,
						      -RG_DRONE_AUTOPILOT_INTEGRAL_LIMIT,
						      RG_DRONE_AUTOPILOT_INTEGRAL_LIMIT);
		}
	}
}

void rg_drone_resolve_input(rg_drone *drone, const rg_drone_input *input, float dt,
			    rg_drone_input *out)
{
	rg_drone_autopilot *ap;

	if (!drone || !out) {
		return;
	}
	ap = &drone->autopilot;

	if (input && rg_drone_input_is_active(input)) {
		/* The player has the sticks. The loop state is dropped with the
		   engagement so the next takeover does not inherit a stale push. */
		ap->engaged = false;
		ap->quiet_time = 0.0f;
		ap->hold_integral[0] = 0.0f;
		ap->hold_integral[1] = 0.0f;
		ap->hold_integral[2] = 0.0f;
		*out = *input;
		return;
	}

	/* Quiet sticks do not hand the machine back. Once the player takes over, an
	   autonomy mode stays cancelled until they ask for it again: a nudge anywhere in
	   the flight must not silently resume the autopilot mid-manoeuvre. The timer is
	   kept for the HUD, which shows how long the pilot has had the sticks. */
	ap->quiet_time += dt > 0.0f ? dt : 0.0f;
	if (ap->mode == RG_DRONE_AUTOPILOT_OFF) {
		ap->engaged = false;
	}

	if (!ap->engaged) {
		*out = input ? *input : rg_drone_input_hover(drone);
		return;
	}

	/* Home is reached: the route becomes a station-keep on the same point. */
	if (ap->mode == RG_DRONE_AUTOPILOT_RETURN &&
	    rg_v3_distance(drone->state.position, ap->home) < RG_DRONE_AUTOPILOT_ARRIVAL) {
		rg_drone_autopilot_hold(drone, ap->home);
	}

	advance_loop(drone, dt);
	rg_drone_autopilot_eval(drone, out);
}

void rg_drone_autopilot_eval(const rg_drone *drone, rg_drone_input *out)
{
	/* Position loop: a 1 m error asks for 2.2 m/s^2, so the metre of drift a
	   9 m/s wind would cause is held to about 0.6 m before the integrator clears
	   it. With 3.0 1/s damping the pair is critically damped at 1.5 rad/s,
	   comfortably below the tilt loop's bandwidth, so the outer loop cannot pump
	   the inner one. */
	static const float kp = 2.2f;
	static const float kd = 3.0f;
	/* 0.5 per second of integrated error: the wind offset is erased in about three
	   seconds without the integral ever dominating the capture. */
	static const float ki = 0.5f;
	/* 0.9 1/s of climb demand per metre of height error: a 3.3 m miss asks for the
	   full 3 m/s of assist travel, and the nested loop runs at 0.9 rad/s against
	   an inner rate loop near 2.5 rad/s. */
	static const float altitude_gain = 0.9f;
	/* 0.6 of vertical-rate damping. The flight model's own assist loop is a
	   proportional-plus-integral on climb rate with almost no damping of its own
	   (a 0.55 rad/s mode that rings for half a minute), and this is what settles
	   it; without it a 5 m height correction overshoots by 0.7 m/s for good. */
	static const float altitude_damping = 0.6f;
	/* 1.5 1/s of yaw demand per radian of heading error, against a cap of 0.3.
	   Yaw damping alone saturates the 0.35 N.m authority at 0.54 rad/s, so 0.3 of
	   stick asks for 0.54 rad/s: the fastest the airframe can actually turn, which
	   is a 180 degree reversal in six seconds. */
	static const float heading_gain = 1.5f;
	static const float heading_limit = 0.3f;
	const float accel_limit = RG_DRONE_GRAVITY * RG_DRONE_AUTOPILOT_ACCEL_SHARE;
	autopilot_goal goal;
	rg_vec3 error_position;
	rg_vec3 error_velocity;
	rg_vec3 accel;
	float climb;
	float magnitude;

	if (!drone || !out) {
		return;
	}

	*out = rg_drone_input_hover(drone);
	if (drone->autopilot.mode == RG_DRONE_AUTOPILOT_OFF) {
		return;
	}

	goal_of(drone, &goal);
	error_position = rg_v3_sub(goal.position, drone->state.position);
	error_velocity = rg_v3_sub(goal.velocity, drone->state.velocity);

	/* The vertical channel is flown by the collective, so the tilt demand only
	   carries the horizontal share of the loop. */
	accel = rg_v3(kp * error_position.x + kd * error_velocity.x +
			      ki * drone->autopilot.hold_integral[0],
		      0.0f,
		      kp * error_position.z + kd * error_velocity.z +
			      ki * drone->autopilot.hold_integral[2]);

	/* Wind feed-forward: to hold station in a wind, the machine has to fly at an
	   airspeed equal to it, which costs exactly the drag it would feel at that speed.
	   That is the same quadratic law the flight model applies, evaluated from the
	   airframe's own numbers, so the integral is left to clean up the error instead of
	   being the only thing fighting the weather. */
	{
		const rg_drone_config *c = &drone->config;
		float mass = rg_drone_mass(drone);
		float wind_speed = rg_v3_length(drone->state.wind);

		if (mass > 1e-3f && wind_speed > 1e-3f) {
			float k = 0.5f * 1.225f * c->drag_coefficient * c->drag_area_horizontal /
				  mass;

			/* Against the wind: the drag it feels is along the wind vector, so the
			   demand that cancels it points the other way. */
			accel.x -= k * wind_speed * drone->state.wind.x;
			accel.z -= k * wind_speed * drone->state.wind.z;
		}
	}
	magnitude = rg_v3_length(accel);
	if (magnitude > accel_limit) {
		accel = rg_v3_scale(accel, accel_limit / magnitude);
	}

	tilt_for_acceleration(drone, accel, &out->roll, &out->pitch);

	/* Altitude assist reads the collective as a climb-rate demand in metres per
	   second, and the flight model adds hover throttle to it itself, so this is
	   the mode's vertical velocity fed forward plus a proportional capture of the
	   height error, damped against the rate it already has. */
	climb = goal.velocity.y + altitude_gain * error_position.y -
		altitude_damping * (drone->state.velocity.y - goal.velocity.y);
	out->collective = clampf(climb / RG_DRONE_AUTOPILOT_ASSIST_TRAVEL, -1.0f, 1.0f);
	out->altitude_assist = true;

	out->yaw = clampf(heading_gain * wrap_pi(goal.heading - drone->state.heading),
			  -heading_limit, heading_limit);
}

void rg_drone_autopilot_set_home(rg_drone *drone, rg_vec3 home)
{
	if (!drone) {
		return;
	}
	drone->autopilot.home = home;
}

/* Every mode setter shares this: a fresh mode takes the stick at once, and the
   heading it holds is the one the airframe is already flying. A setter called
   again with the mode it is already in (the game re-issuing a follow target every
   tick, say) is a retarget, not a fresh start: it keeps the loop's integrator and
   its heading, or the loop would start from zero every frame. */
static void engage(rg_drone *drone, rg_drone_autopilot_mode mode)
{
	rg_drone_autopilot *ap = &drone->autopilot;

	if (ap->mode != mode) {
		ap->heading_target = drone->state.heading;
		ap->hold_integral[0] = 0.0f;
		ap->hold_integral[1] = 0.0f;
		ap->hold_integral[2] = 0.0f;
	}
	ap->mode = mode;
	ap->engaged = true;
	ap->quiet_time = ap->resume_delay;
}

void rg_drone_autopilot_hold(rg_drone *drone, rg_vec3 anchor)
{
	if (!drone) {
		return;
	}
	engage(drone, RG_DRONE_AUTOPILOT_HOLD);
	drone->autopilot.anchor = anchor;
}

void rg_drone_autopilot_orbit(rg_drone *drone, rg_vec3 anchor, float radius, float height,
			      float rate)
{
	rg_drone_autopilot *ap;
	rg_drone_autopilot_mode previous;

	if (!drone) {
		return;
	}
	previous = drone->autopilot.mode;
	engage(drone, RG_DRONE_AUTOPILOT_ORBIT);
	ap = &drone->autopilot;
	ap->anchor = anchor;
	ap->orbit_radius = radius > 0.0f ? radius : 0.0f;
	ap->orbit_height = height;
	ap->orbit_rate = rate;
	/* Start the circle at the angle the drone already occupies, so engaging an
	   orbit where it stands does not first fly it across the anchor. Only on a
	   fresh mode, though: re-issuing the call every tick would otherwise pin the
	   phase to the drone's own angle and it would never go round. */
	if (previous != RG_DRONE_AUTOPILOT_ORBIT) {
		rg_vec3 offset = rg_v3_sub(drone->state.position, anchor);

		ap->orbit_phase = atan2f(offset.z, offset.x);
	}
}

void rg_drone_autopilot_follow(rg_drone *drone, rg_vec3 target, rg_vec3 target_velocity,
			       rg_vec3 offset)
{
	if (!drone) {
		return;
	}
	engage(drone, RG_DRONE_AUTOPILOT_FOLLOW);
	drone->autopilot.follow_target = target;
	drone->autopilot.follow_velocity = target_velocity;
	drone->autopilot.follow_offset = offset;
}

void rg_drone_autopilot_return(rg_drone *drone)
{
	if (!drone) {
		return;
	}
	engage(drone, RG_DRONE_AUTOPILOT_RETURN);
	drone->autopilot.anchor = drone->autopilot.home;
}

void rg_drone_autopilot_off(rg_drone *drone)
{
	if (!drone) {
		return;
	}
	drone->autopilot.mode = RG_DRONE_AUTOPILOT_OFF;
	drone->autopilot.engaged = false;
	drone->autopilot.quiet_time = 0.0f;
	drone->autopilot.hold_integral[0] = 0.0f;
	drone->autopilot.hold_integral[1] = 0.0f;
	drone->autopilot.hold_integral[2] = 0.0f;
}

rg_drone_autopilot_mode rg_drone_autopilot_mode_of(const rg_drone *drone)
{
	return drone ? drone->autopilot.mode : RG_DRONE_AUTOPILOT_OFF;
}
