#include "drone/rg_drone.h"

#include <math.h>

#include "drone/rg_drone_internal.h"

/* The scanner is a wide fan in azimuth and a narrow one in elevation, because it is
   looking for scientists and creatures on the ground, not in the sky. */
#define RG_DRONE_SCAN_ELEVATION 0.42f

/* The gun line is laid when it is within this many spread widths of the aim point.
   One width would chatter on and off every frame. */
#define RG_DRONE_ON_TARGET_FACTOR 3.0f

/* Barrel reach from the yoke to the muzzle, body space. It matches the geometry the
   part list builds, which is what makes the recoil lever arm right. */
#define RG_DRONE_MUZZLE_REACH 0.30f

/* How hard the gimbal chases the aim error before the rate limit. High enough to be
   snappy, low enough not to ring. */
#define RG_DRONE_SLEW_GAIN 9.0f

/* Drum front face ahead of the scanner mount, matching the part the geometry builds.
   Ranges and occlusion rays start here, so it has to be the drawn surface. */
#define RG_DRONE_SCANNER_LENS_REACH 0.09f

/* A level unit vector along a heading, in world space. */
static rg_vec3 rg_vec3_forward_scaled(float heading, float reach)
{
	return rg_v3(-sinf(heading) * reach, 0.0f, -cosf(heading) * reach);
}

static float clampf(float value, float lo, float hi)
{
	return value < lo ? lo : (value > hi ? hi : value);
}

/* Wraps to (-pi, pi]. */
static float wrap_pi(float angle)
{
	angle = fmodf(angle + RG_PI, RG_TAU);
	if (angle < 0.0f) {
		angle += RG_TAU;
	}
	return angle - RG_PI;
}

/* Deterministic 32-bit hash, used for the shot cone so a replay fires the same
   rounds in the same places. */
static uint32_t hash_u32(uint32_t value)
{
	value ^= value >> 16;
	value *= 0x7feb352du;
	value ^= value >> 15;
	value *= 0x846ca68bu;
	value ^= value >> 16;
	return value;
}

static float hash_unit(uint32_t value)
{
	return (float)(hash_u32(value) & 0xffffffu) / 16777216.0f;
}

bool rg_drone_scanner_mount(const rg_drone *drone, rg_vec3 *out)
{
	if (!drone->scanner.present) {
		return false;
	}
	if (out) {
		*out = drone->config.scanner_mount;
	}
	return true;
}

bool rg_drone_turret_mount(const rg_drone *drone, rg_vec3 *out)
{
	if (!drone->turret.present) {
		return false;
	}
	if (out) {
		*out = drone->config.turret_mount;
	}
	return true;
}

/* --- scanner --- */

void rg_drone_scanner_update(rg_drone *drone, float dt)
{
	const rg_drone_config *c = &drone->config;
	float half = c->scanner_half_angle;
	float phase;
	float quadrant;

	if (!drone->scanner.present) {
		return;
	}
	if (half <= 0.0f) {
		drone->scanner.sweep_angle = 0.0f;
		return;
	}

	/* A triangle sweep: constant rate with a hard turnaround at each edge. A sine
	   sweep would dwell at the edge, which reads as a stalled scanner. The phase is
	   kept unwrapped and the angle derived from it, because reflecting a rate-limited
	   angle in place makes it oscillate at the edge instead of turning round. */
	drone->scanner.sweep_phase += c->scanner_sweep_rate * dt;
	phase = fmodf(drone->scanner.sweep_phase, RG_TAU);
	if (phase < 0.0f) {
		phase += RG_TAU;
	}
	quadrant = phase / RG_HALF_PI;
	if (quadrant < 1.0f) {
		drone->scanner.sweep_angle = half * quadrant;
	} else if (quadrant < 3.0f) {
		drone->scanner.sweep_angle = half * (2.0f - quadrant);
	} else {
		drone->scanner.sweep_angle = half * (quadrant - 4.0f);
	}
}

bool rg_drone_scanner_lens(const rg_drone *drone, rg_vec3 *out_position, rg_vec3 *out_direction)
{
	rg_vec3 mount;
	float look;

	if (!drone->scanner.present) {
		return false;
	}

	/* The lens sits on the front face of the drum, which is what the part list draws
	   and what the beam leaves from; reporting the drum's centre would start every
	   range and every occlusion ray 9 cm inside the drone's own geometry. */
	mount = rg_quat_rotate_vec3(drone->state.orientation, drone->config.scanner_mount);
	look = wrap_pi(drone->state.heading + drone->scanner.sweep_angle);
	mount = rg_v3_add(mount, rg_vec3_forward_scaled(look, RG_DRONE_SCANNER_LENS_REACH));

	if (out_position) {
		*out_position = rg_v3_add(drone->state.position, mount);
	}
	if (out_direction) {
		/* Slightly depressed: the fan is aimed at the ground the scientists are on. */
		*out_direction = rg_quat_forward(rg_quat_yaw_pitch_roll(look, -0.12f, 0.0f));
	}
	return true;
}

int rg_drone_scan(rg_drone *drone, const rg_drone_candidate *candidates, int count,
		  rg_drone_occlusion_fn occlude, void *user)
{
	const rg_drone_config *c = &drone->config;
	rg_vec3 lens_world;
	float heading;
	int found = 0;

	if (!drone->scanner.present || !candidates || count <= 0) {
		drone->scanner.contact_count = 0;
		return 0;
	}

	if (!rg_drone_scanner_lens(drone, &lens_world, NULL)) {
		drone->scanner.contact_count = 0;
		return 0;
	}
	heading = drone->state.heading;

	for (int i = 0; i < count; ++i) {
		const rg_drone_candidate *candidate = &candidates[i];
		rg_vec3 offset = rg_v3_sub(candidate->position, lens_world);
		float range = rg_v3_length(offset);
		float bearing;
		float elevation;
		float angular_radius;
		rg_vec3 direction;
		float first_seen = -1.0f;

		if (range < 1e-3f) {
			continue;
		}
		if (range > c->scanner_range && range - candidate->radius > c->scanner_range) {
			continue;
		}

		direction = rg_v3_scale(offset, 1.0f / range);
		bearing = wrap_pi(atan2f(-direction.x, -direction.z) - heading);
		elevation = asinf(clampf(direction.y, -1.0f, 1.0f));

		if (elevation > RG_DRONE_SCAN_ELEVATION || elevation < -RG_DRONE_SCAN_ELEVATION) {
			continue;
		}

		/* Something with physical width straddles more of the fan than a point, so
		   the beam widens by the target's angular radius. */
		angular_radius = candidate->radius > 0.0f ? candidate->radius / range : 0.0f;
		if (fabsf(wrap_pi(bearing - drone->scanner.sweep_angle)) >
		    c->scanner_beam_half + angular_radius) {
			continue;
		}

		if (occlude && occlude(user, lens_world, candidate->position)) {
			continue;
		}
		if (found >= RG_DRONE_MAX_CONTACTS) {
			break;
		}

		/* The sighting table is independent of the contact rows, so a target that
		   leaves the fan and comes back keeps its age instead of being reborn. */
		for (int j = 0; j < drone->scanner.seen_count; ++j) {
			if (drone->scanner.seen_id[j] == candidate->id) {
				first_seen = drone->scanner.seen_first[j];
				break;
			}
		}
		if (first_seen < 0.0f) {
			first_seen = drone->time;
			if (drone->scanner.seen_count < RG_DRONE_MAX_CONTACTS) {
				drone->scanner.seen_id[drone->scanner.seen_count] = candidate->id;
				drone->scanner.seen_first[drone->scanner.seen_count] = drone->time;
				drone->scanner.seen_count++;
			} else {
				/* Full: forget the oldest sighting so a long patrol cannot pin the
				   table on the first sixteen things it ever saw. */
				int oldest = 0;

				for (int j = 1; j < RG_DRONE_MAX_CONTACTS; ++j) {
					if (drone->scanner.seen_first[j] <
					    drone->scanner.seen_first[oldest]) {
						oldest = j;
					}
				}
				drone->scanner.seen_id[oldest] = candidate->id;
				drone->scanner.seen_first[oldest] = drone->time;
			}
		}

		drone->scanner.contacts[found].id = candidate->id;
		drone->scanner.contacts[found].position = candidate->position;
		drone->scanner.contacts[found].range = range;
		drone->scanner.contacts[found].bearing = bearing;
		drone->scanner.contacts[found].hostile = candidate->hostile;
		drone->scanner.contacts[found].age =
			drone->time > first_seen ? drone->time - first_seen : 0.0f;
		found++;
	}

	/* Nearest first: the HUD lists in range order and callers rely on it. */
	for (int i = 1; i < found; ++i) {
		rg_drone_contact key = drone->scanner.contacts[i];
		int j = i - 1;

		while (j >= 0 && drone->scanner.contacts[j].range > key.range) {
			drone->scanner.contacts[j + 1] = drone->scanner.contacts[j];
			j--;
		}
		drone->scanner.contacts[j + 1] = key;
	}

	drone->scanner.contact_count = found;
	return found;
}

/* --- turret --- */

void rg_drone_turret_target(rg_drone *drone, rg_vec3 position, rg_vec3 velocity)
{
	if (!drone->turret.present) {
		return;
	}
	drone->turret.has_target = true;
	drone->turret.target = position;
	drone->turret.target_velocity = velocity;
}

void rg_drone_turret_clear_target(rg_drone *drone)
{
	drone->turret.has_target = false;
	drone->turret.target_velocity = rg_v3(0.0f, 0.0f, 0.0f);
	drone->turret.on_target = false;
}

void rg_drone_turret_trigger(rg_drone *drone, bool firing)
{
	drone->turret.trigger = firing && drone->turret.present;
}

/* Gun line in body space from the gimbal angles: yaw about +Y (positive left) then
   pitch about the rotated +X (positive up), applied to -Z. */
static rg_vec3 gun_direction_body(const rg_drone *drone)
{
	return rg_quat_forward(rg_quat_yaw_pitch_roll(drone->turret.yaw, drone->turret.pitch, 0.0f));
}

static rg_vec3 gimbal_body_point(const rg_drone *drone, rg_vec3 offset)
{
	return rg_v3_add(drone->config.turret_mount, offset);
}

bool rg_drone_turret_muzzle(const rg_drone *drone, rg_vec3 *out_position, rg_vec3 *out_direction)
{
	rg_vec3 direction;
	rg_vec3 point;

	if (!drone->turret.present) {
		return false;
	}

	direction = gun_direction_body(drone);
	point = gimbal_body_point(drone, rg_v3_scale(direction, RG_DRONE_MUZZLE_REACH));

	if (out_position) {
		*out_position = rg_v3_add(
			drone->state.position,
			rg_quat_rotate_vec3(drone->state.orientation, point));
	}
	if (out_direction) {
		*out_direction = rg_quat_rotate_vec3(drone->state.orientation, direction);
	}
	return true;
}

void rg_drone_turret_update(rg_drone *drone, float dt)
{
	const rg_drone_config *c = &drone->config;
	rg_drone_turret *turret = &drone->turret;

	if (!turret->present) {
		return;
	}

	if (turret->cooldown > 0.0f) {
		turret->cooldown -= dt;
		if (turret->cooldown < 0.0f) {
			turret->cooldown = 0.0f;
		}
	}

	if (turret->has_target) {
		rg_vec3 aim = turret->target;
		rg_vec3 local;
		float distance;
		float desired_pitch;
		float yaw_error;
		float pitch_error;
		float yaw_step;
		float pitch_step;
		float aim_error_yaw;
		float aim_error_pitch;
		bool reachable;

		/* Lead the target by one projectile flight time, evaluated twice so a fast
		   crossing target is not half a body short. */
		for (int iteration = 0; iteration < 2; ++iteration) {
			rg_vec3 muzzle_world;
			rg_vec3 offset;

			rg_drone_turret_muzzle(drone, &muzzle_world, NULL);
			offset = rg_v3_sub(aim, muzzle_world);
			distance = rg_v3_length(offset);
			aim = rg_v3_add(turret->target,
					rg_v3_scale(turret->target_velocity,
						    distance / (c->turret_muzzle_speed > 1.0f
								    ? c->turret_muzzle_speed
								    : 1.0f)));
		}

		{
			rg_vec3 muzzle_world;
			rg_drone_turret_muzzle(drone, &muzzle_world, NULL);
			local = rg_quat_rotate_vec3(rg_quat_conjugate(drone->state.orientation),
						    rg_v3_sub(aim, muzzle_world));
		}

		/* Yaw is solved as a shortest arc away from where the gun actually points,
		   not as a difference of two absolute angles. A target dead astern sits
		   exactly on the +/-pi seam, and diffing absolute angles there flips the
		   demand between the two ends of the arc every step, which parks the gimbal
		   at zero instead of driving it to a limit. */
		{
			rg_vec3 gun = gun_direction_body(drone);
			float gun_angle = atan2f(-gun.x, -gun.z);
			float aim_angle = atan2f(-local.x, -local.z);

			yaw_error = wrap_pi(aim_angle - gun_angle);
		}
		desired_pitch = asinf(clampf(local.y / (rg_v3_length(local) + 1e-6f), -1.0f, 1.0f));
		/* on_target is judged against the aim before the arcs clamp it, otherwise a
		   target outside the arc would report a laid gun every time the gimbal
		   bottomed out on its stop. */
		reachable = desired_pitch <= c->turret_pitch_max + 1e-4f &&
			    desired_pitch >= c->turret_pitch_min - 1e-4f &&
			    fabsf(turret->yaw + yaw_error) <= c->turret_yaw_limit + 1e-4f;
		desired_pitch = clampf(desired_pitch, c->turret_pitch_min, c->turret_pitch_max);
		pitch_error = desired_pitch - turret->pitch;
		aim_error_yaw = yaw_error;
		/* The gap that is left after the arcs and the slew, not the gap to the
		   clamped demand: those are the same number whenever the target is in arc. */
		aim_error_pitch = pitch_error;
		yaw_step = clampf(yaw_error * RG_DRONE_SLEW_GAIN, -c->turret_slew_rate,
				  c->turret_slew_rate);
		pitch_step = clampf(pitch_error * RG_DRONE_SLEW_GAIN, -c->turret_slew_rate,
				    c->turret_slew_rate);
		turret->yaw_rate = yaw_step;
		turret->pitch_rate = pitch_step;
		/* The stop is the airframe, not the demand: integrating an unclamped step
		   would walk the gun past its arc once the demand saturates. */
		turret->yaw = clampf(wrap_pi(turret->yaw + yaw_step * dt), -c->turret_yaw_limit,
				     c->turret_yaw_limit);
		turret->pitch = clampf(turret->pitch + pitch_step * dt, c->turret_pitch_min,
				       c->turret_pitch_max);

		turret->on_target = reachable &&
				    fabsf(aim_error_yaw) <
					    c->turret_spread * RG_DRONE_ON_TARGET_FACTOR &&
				    fabsf(aim_error_pitch) <
					    c->turret_spread * RG_DRONE_ON_TARGET_FACTOR;
	} else {
		turret->yaw_rate = 0.0f;
		turret->pitch_rate = 0.0f;
		/* No target: the gun parks along the airframe so the drone is not dragging a
		   barrel through the damping. */
		turret->yaw += (0.0f - turret->yaw) * clampf(RG_DRONE_SLEW_GAIN * dt, 0.0f, 1.0f);
		turret->pitch +=
			(0.0f - turret->pitch) * clampf(RG_DRONE_SLEW_GAIN * dt, 0.0f, 1.0f);
		turret->on_target = false;
	}

	if (turret->trigger && turret->cooldown <= 0.0f && turret->ammo >= 1.0f) {
		rg_vec3 direction;
		float yaw_shot;
		float pitch_shot;
		uint32_t seed;

		turret->ammo -= 1.0f;
		turret->shots += 1.0f;
		turret->cooldown = c->turret_fire_interval;
		turret->recoil += c->turret_recoil;

		/* Spread from a hash of the shot index, so a replay fires the same cone. */
		seed = hash_u32(drone->id * 2654435761u + (uint32_t)turret->shots);
		yaw_shot = turret->yaw + (hash_unit(seed) * 2.0f - 1.0f) * c->turret_spread;
		pitch_shot = turret->pitch + (hash_unit(seed ^ 0x9e3779b9u) * 2.0f - 1.0f) *
						     c->turret_spread;
		direction = rg_quat_forward(rg_quat_yaw_pitch_roll(yaw_shot, pitch_shot, 0.0f));
		turret->last_shot = rg_quat_rotate_vec3(drone->state.orientation, direction);
		turret->last_shot_valid = true;
	}
}
