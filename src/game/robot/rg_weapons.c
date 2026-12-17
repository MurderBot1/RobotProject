#include "rg_weapons.h"

#include <math.h>
#include <stddef.h>

#include "rg_math.h"

/* One fixed simulation step, as the architecture contract fixes it. */
#define RG_WEAPON_STEP (1.0f / 60.0f)
/* All three weapons settle against one view spring: per-weapon feel comes from
   the kick size and the recovery fraction, not from a different stiffness, so
   the aggregate recoil the header stores can be stepped with one rate. */
#define RG_WEAPON_VIEW_RATE 14.0f
/* A critically damped spring started from rest with impulse v0 peaks at
   v0 / (rate * e). Scaling the impulse by e therefore makes the peak of a shot
   exactly camera_pitch * camera_recovery. */
#define RG_WEAPON_VIEW_PEAK_GAIN 2.71828182845904523536f
/* Timers snap to zero within a millisecond of expiry so an interval that is an
   exact multiple of the step lands on that tick instead of one tick late. */
#define RG_WEAPON_TIMER_SNAP 0.001f
#define RG_WEAPON_GATE_EPSILON 1e-5f
#define RG_WEAPON_RNG_SEED 0x9E3779B9u
/* Reticle flash windows: the hit mark lives 0.45 s, the kill flash 1.2 s. Past
   its window a timer reads -1, which the HUD treats as "nothing to show". */
#define RG_HIT_FEEDBACK_HIT_TIME 0.45f
#define RG_HIT_FEEDBACK_KILL_TIME 1.2f

static const rg_weapon_def rg_weapon_defs[RG_WEAPON_COUNT] = {
	[RG_WEAPON_ARC_L] = {
		.name = "arc",
		.fire_interval = 1.0f / 6.0f,
		.deploy_time = 0.0f,
		.charge_time = 0.0f,
		.cycle_time = 0.0f,
		.heat_per_shot = 0.16f,
		.heat_vent_rate = 0.85f,
		.heat_limit = 1.0f,
		.energy_per_shot = 0.0f,
		.energy_regen = 0.0f,
		.energy_capacity = 0.0f,
		.spread_base = 0.024f,
		.spread_bloom = 0.010f,
		.spread_decay = 0.035f,
		.spread_max = 0.075f,
		.damage = 34.0f,
		.falloff_start = 6.0f,
		.falloff_end = 12.0f,
		.min_damage_fraction = 0.25f,
		.range = 14.0f,
		.recoil_pitch = 0.012f,
		.recoil_yaw = 0.004f,
		.camera_pitch = 0.004f,
		.camera_yaw = 0.001f,
		.camera_recovery = 0.92f,
		.camera_recover_rate = RG_WEAPON_VIEW_RATE,
		.sound_pitch = 1.0f,
	},
	[RG_WEAPON_PULSE_R] = {
		.name = "pulse",
		.fire_interval = 1.0f / 3.0f,
		.deploy_time = 0.0f,
		.charge_time = 0.0f,
		.cycle_time = 0.0f,
		.heat_per_shot = 0.05f,
		.heat_vent_rate = 0.4f,
		.heat_limit = 1.0f,
		.energy_per_shot = 6.0f,
		.energy_regen = 22.0f,
		.energy_capacity = 30.0f,
		.spread_base = 0.006f,
		.spread_bloom = 0.0035f,
		.spread_decay = 0.008f,
		.spread_max = 0.02f,
		.damage = 22.0f,
		.falloff_start = 28.0f,
		.falloff_end = 55.0f,
		.min_damage_fraction = 0.5f,
		.range = 70.0f,
		.recoil_pitch = 0.03f,
		.recoil_yaw = 0.008f,
		.camera_pitch = 0.013f,
		.camera_yaw = 0.003f,
		.camera_recovery = 0.92f,
		.camera_recover_rate = RG_WEAPON_VIEW_RATE,
		.sound_pitch = 1.0f,
	},
	[RG_WEAPON_CANNON_BACK] = {
		.name = "cannon",
		.fire_interval = 1.6f,
		.deploy_time = 0.45f,
		.charge_time = 0.55f,
		.cycle_time = 0.7f,
		.heat_per_shot = 0.55f,
		.heat_vent_rate = 0.25f,
		.heat_limit = 0.6f,
		.energy_per_shot = 0.0f,
		.energy_regen = 0.0f,
		.energy_capacity = 0.0f,
		.spread_base = 0.0007f,
		.spread_bloom = 0.002f,
		.spread_decay = 0.08f,
		.spread_max = 0.004f,
		.damage = 320.0f,
		.falloff_start = 160.0f,
		.falloff_end = 160.0f,
		.min_damage_fraction = 1.0f,
		.range = 160.0f,
		.recoil_pitch = 0.12f,
		.recoil_yaw = 0.05f,
		.camera_pitch = 0.055f,
		.camera_yaw = 0.02f,
		.camera_recovery = 0.8f,
		.camera_recover_rate = RG_WEAPON_VIEW_RATE,
		.sound_pitch = 0.5f,
	},
};

/* xorshift32, advanced once per shot. Zero is unreachable from a non-zero
   seed, and guarded anyway so the stream can never lock. */
static uint32_t rng_next(uint32_t *state)
{
	uint32_t x = *state;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	if (x == 0u) {
		x = RG_WEAPON_RNG_SEED;
	}
	*state = x;
	return x;
}

/* Uniform in [0, 1). */
static float rng_unit(uint32_t *state)
{
	return (float)(rng_next(state) >> 8) * (1.0f / 16777216.0f);
}

/* A direction inside the cone of half-angle `cone` around `axis`. The sample is
   a uniform point on the spherical cap, not in the flat disk, so the bound the
   tests assert is the true angular bound. */
static rg_vec3 spread_direction(rg_vec3 axis, float cone, uint32_t *state)
{
	rg_vec3 side;
	rg_vec3 up;
	rg_vec3 radial;
	float azimuth;
	float radius;
	float sin_radius;

	axis = rg_v3_normalize(axis);
	side = rg_v3_orthogonal(axis);
	up = rg_v3_cross(axis, side);
	azimuth = rng_unit(state) * RG_TAU;
	radius = cone * sqrtf(rng_unit(state));
	sin_radius = sinf(radius);
	radial = rg_v3_add(rg_v3_scale(side, cosf(azimuth)), rg_v3_scale(up, sinf(azimuth)));
	return rg_v3_normalize(rg_v3_add(rg_v3_scale(axis, cosf(radius)),
					 rg_v3_scale(radial, sin_radius)));
}

/* Damage at a hit distance: flat up to falloff_start, then a linear ramp to
   min_damage_fraction at falloff_end and beyond. A weapon whose falloff window
   is empty (cannon) never loses damage. */
static float falloff_damage(const rg_weapon_def *def, float distance)
{
	float span;
	float t;

	if (def->falloff_end <= def->falloff_start) {
		return def->damage;
	}
	if (distance <= def->falloff_start) {
		return def->damage;
	}
	if (distance >= def->falloff_end) {
		return def->damage * def->min_damage_fraction;
	}
	span = def->falloff_end - def->falloff_start;
	t = (distance - def->falloff_start) / span;
	return def->damage * rg_lerp_f(1.0f, def->min_damage_fraction, t);
}

/* Heat level at which an overheat lockout releases: half the limit, but never
   above the hottest level a single shot can still be taken from, so clearing the
   flag always means the weapon can actually fire again. */
static float overheat_clear_level(const rg_weapon_def *def)
{
	float half_limit = def->heat_limit * 0.5f;
	float one_shot = def->heat_limit - def->heat_per_shot;

	return rg_max_f(0.0f, rg_min_f(half_limit, one_shot));
}

static bool weapon_deployed(const rg_weapon_state *state)
{
	return state->deploy >= 1.0f - 1e-4f;
}

static bool weapon_heat_ok(const rg_weapon_state *state, const rg_weapon_def *def)
{
	return state->heat + def->heat_per_shot <= def->heat_limit + RG_WEAPON_GATE_EPSILON;
}

static bool weapon_energy_ok(const rg_weapon_state *state, const rg_weapon_def *def)
{
	return state->energy + RG_WEAPON_GATE_EPSILON >= def->energy_per_shot;
}

/* Adds the one-shot view impulse. The spring is integrated by
   `rg_weapons_take_kick`, so an impulse applied here shows up in that call's
   delta on the same tick. */
static void add_view_kick(rg_weapons *weapons, const rg_weapon_def *def, rg_weapon_id id)
{
	float gain = def->camera_recover_rate * RG_WEAPON_VIEW_PEAK_GAIN;
	/* The arc emitter walks left and right as it fires; the other two kick
	   straight back. */
	float lateral = (weapons->shots_fired[id] & 1u) != 0u ? -1.0f : 1.0f;

	float permanent = 1.0f - def->camera_recovery;

	weapons->recoil_velocity_pitch += def->camera_pitch * def->camera_recovery * gain;
	weapons->recoil_velocity_yaw += def->camera_yaw * def->camera_recovery * gain * lateral;
	/* The residue is not springy: it stays in the aim until the player pulls back,
	   which is what "long bursts still walk up" means. */
	weapons->drift_pitch += def->camera_pitch * permanent;
	weapons->drift_yaw += def->camera_yaw * permanent * lateral;
}

static void emit_shot(rg_weapons *weapons, rg_weapon_id id, const rg_weapon_def *def,
		      rg_vec3 aim_direction, const rg_weapon_ray_world *world, rg_shot *out_shots,
		      uint32_t max_shots, uint32_t *out_count)
{
	rg_weapon_state *state = &weapons->weapons[id];
	rg_shot shot;
	rg_ray ray;
	rg_vec3 point = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 normal = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t surface = 0;
	float distance = def->range;
	bool hit = false;

	shot.weapon = id;
	shot.origin = state->muzzle;
	shot.direction = spread_direction(aim_direction, rg_weapons_current_spread(weapons, id),
					  &weapons->rng);
	ray.origin = shot.origin;
	ray.direction = shot.direction;

	if (world != NULL && world->cast != NULL) {
		hit = world->cast(world->user, ray, def->range, &point, &normal, &surface, &distance);
		if (hit && (!rg_isfinite_f(distance) || distance < 0.0f || distance > def->range)) {
			hit = false;
		}
	}
	if (!hit) {
		/* A miss carries no surface data and reports the full range. */
		point = rg_v3(0.0f, 0.0f, 0.0f);
		normal = rg_v3(0.0f, 0.0f, 0.0f);
		surface = 0u;
		distance = def->range;
	}

	shot.hit = hit;
	shot.point = point;
	shot.normal = normal;
	shot.surface = surface;
	shot.distance = distance;
	shot.damage = hit ? falloff_damage(def, distance) : 0.0f;

	if (out_shots != NULL && out_count != NULL && *out_count < max_shots) {
		out_shots[*out_count] = shot;
		(*out_count)++;
	}
}

/* Runs one weapon's tick. The order is deliberate: the world advances heat,
   cooldown, energy and the overheat latch, then the trigger builds charge, then
   the shot fires at most once, so a held trigger through a lockout produces one
   shot the tick the lockout clears and never a catch-up burst. */
static void step_weapon(rg_weapons *weapons, rg_weapon_id id, float dt, bool triggered,
			rg_vec3 aim_direction, const rg_weapon_ray_world *world, rg_shot *out_shots,
			uint32_t max_shots, uint32_t *out_count)
{
	const rg_weapon_def *def = &rg_weapon_defs[id];
	rg_weapon_state *state = &weapons->weapons[id];
	bool deployed;
	bool charged;

	state->trigger_held = triggered;
	state->deploy_requested = triggered;

	if (def->deploy_time > 0.0f) {
		float rate = dt / def->deploy_time;

		if (state->deploy_requested) {
			state->deploy = rg_min_f(1.0f, state->deploy + rate);
		} else {
			state->deploy = rg_max_f(0.0f, state->deploy - rate);
		}
	} else {
		state->deploy = 1.0f;
	}

	state->heat = rg_max_f(0.0f, state->heat - def->heat_vent_rate * dt);

	if (state->cooldown > 0.0f) {
		state->cooldown -= dt;
		if (state->cooldown < RG_WEAPON_TIMER_SNAP) {
			state->cooldown = 0.0f;
		}
	}

	if (def->energy_capacity > 0.0f) {
		state->energy = rg_min_f(def->energy_capacity,
					 state->energy + def->energy_regen * dt);
	}

	if (state->overheated && state->heat <= overheat_clear_level(def)) {
		state->overheated = false;
	}

	if (state->bloom > 0.0f) {
		state->bloom = rg_max_f(0.0f, state->bloom - def->spread_decay * dt);
	}

	deployed = weapon_deployed(state);
	if (!triggered || !deployed || state->cooldown > 0.0f) {
		state->charge = 0.0f;
	} else {
		state->charge = rg_min_f(def->charge_time, state->charge + dt);
	}
	charged = state->charge + RG_WEAPON_GATE_EPSILON >= def->charge_time;

	if (!triggered || !deployed || !charged || state->cooldown > 0.0f) {
		return;
	}
	if (!weapon_energy_ok(state, def)) {
		return;
	}
	if (state->overheated || !weapon_heat_ok(state, def)) {
		state->overheated = true;
		return;
	}

	state->heat += def->heat_per_shot;
	if (def->energy_per_shot > 0.0f) {
		state->energy = rg_max_f(0.0f, state->energy - def->energy_per_shot);
	}
	/* fire_interval is the floor for the whole cadence and cycle_time the
	   mechanical kick after a shot, whichever is longer. */
	state->cooldown = rg_max_f(def->fire_interval, def->cycle_time);
	state->charge = 0.0f;
	weapons->shots_fired[id]++;
	add_view_kick(weapons, def, id);
	emit_shot(weapons, id, def, aim_direction, world, out_shots, max_shots, out_count);
	state->bloom = rg_min_f(def->spread_max - def->spread_base,
				state->bloom + def->spread_bloom);
	if (state->bloom < 0.0f) {
		state->bloom = 0.0f;
	}
}

/* One closed-form step of x'' = -2*rate*x' - rate^2*x and reports the change in
   the offset, which is what the camera adds to its aim. */
static void spring_step(float *offset, float *velocity, float rate, float dt, float *out_delta)
{
	float x = *offset;
	float v = *velocity;
	float decay = expf(-rate * dt);
	float drift = v + rate * x;
	float next = (x + drift * dt) * decay;

	*velocity = (v - rate * drift * dt) * decay;
	*offset = next;
	*out_delta = next - x;
}

const rg_weapon_def *rg_weapon_table(void)
{
	return rg_weapon_defs;
}

void rg_weapons_init(rg_weapons *weapons)
{
	int i;

	if (weapons == NULL) {
		return;
	}
	for (i = 0; i < (int)RG_WEAPON_COUNT; i++) {
		rg_weapon_state *state = &weapons->weapons[i];
		const rg_weapon_def *def = &rg_weapon_defs[i];

		state->cooldown = 0.0f;
		state->heat = 0.0f;
		state->energy = def->energy_capacity;
		state->bloom = 0.0f;
		state->charge = 0.0f;
		state->deploy = def->deploy_time > 0.0f ? 0.0f : 1.0f;
		state->trigger_held = false;
		state->deploy_requested = false;
		state->overheated = false;
		state->muzzle = rg_v3(0.0f, 0.0f, 0.0f);
		state->rotation = rg_quat_identity();
		weapons->shots_fired[i] = 0u;
	}
	weapons->recoil_pitch = 0.0f;
	weapons->recoil_yaw = 0.0f;
	weapons->recoil_velocity_pitch = 0.0f;
	weapons->recoil_velocity_yaw = 0.0f;
	weapons->drift_pitch = 0.0f;
	weapons->drift_yaw = 0.0f;
	weapons->rng = RG_WEAPON_RNG_SEED;
	weapons->time = 0.0f;
}

void rg_weapons_set_muzzle(rg_weapons *weapons, rg_weapon_id id, rg_vec3 origin, rg_quat rotation)
{
	if (weapons == NULL || (uint32_t)id >= (uint32_t)RG_WEAPON_COUNT) {
		return;
	}
	weapons->weapons[id].muzzle = origin;
	weapons->weapons[id].rotation = rotation;
}

void rg_weapons_step(rg_weapons *weapons, float dt, uint32_t trigger_mask, rg_vec3 aim_direction,
		     const rg_weapon_ray_world *world, rg_shot *out_shots, uint32_t max_shots,
		     uint32_t *out_shot_count)
{
	int i;

	if (out_shot_count != NULL) {
		*out_shot_count = 0u;
	}
	if (weapons == NULL || !rg_isfinite_f(dt) || dt <= 0.0f) {
		return;
	}
	if (rg_v3_length_sq(aim_direction) < 1e-12f) {
		/* Fall back to the muzzle orientation so a degenerate aim can never
		   produce a NaN direction. */
		aim_direction = rg_quat_forward(weapons->weapons[RG_WEAPON_ARC_L].rotation);
		if (rg_v3_length_sq(aim_direction) < 1e-12f) {
			aim_direction = rg_v3(0.0f, 0.0f, -1.0f);
		}
	} else {
		aim_direction = rg_v3_normalize(aim_direction);
	}

	for (i = 0; i < (int)RG_WEAPON_COUNT; i++) {
		bool triggered = ((trigger_mask >> (uint32_t)i) & 1u) != 0u;

		step_weapon(weapons, (rg_weapon_id)i, dt, triggered, aim_direction, world, out_shots,
			    max_shots, out_shot_count);
	}
	weapons->time += dt;
}

rg_weapon_kick rg_weapons_take_kick(rg_weapons *weapons)
{
	const float dt = RG_WEAPON_STEP;
	const float rate = RG_WEAPON_VIEW_RATE;
	rg_weapon_kick kick;
	float pitch = 0.0f;
	float yaw = 0.0f;

	if (weapons == NULL) {
		kick.pitch = 0.0f;
		kick.yaw = 0.0f;
		return kick;
	}

	/* Critically damped spring, stepped with its exact solution rather than an
	   Euler approximation, so the peak of a shot is the kick itself at every
	   step size. */
	spring_step(&weapons->recoil_pitch, &weapons->recoil_velocity_pitch, rate, dt, &pitch);
	spring_step(&weapons->recoil_yaw, &weapons->recoil_velocity_yaw, rate, dt, &yaw);

	/* The drift is a one-time aim change, so it is handed over on the tick it was
	   accumulated and never again. */
	kick.pitch = pitch + weapons->drift_pitch;
	kick.yaw = yaw + weapons->drift_yaw;
	weapons->drift_pitch = 0.0f;
	weapons->drift_yaw = 0.0f;
	return kick;
}

float rg_weapons_heat_fraction(const rg_weapons *weapons, rg_weapon_id id)
{
	const rg_weapon_def *def;
	const rg_weapon_state *state;

	if (weapons == NULL || (uint32_t)id >= (uint32_t)RG_WEAPON_COUNT) {
		return 0.0f;
	}
	def = &rg_weapon_defs[id];
	state = &weapons->weapons[id];
	if (def->heat_limit <= 0.0f) {
		return 0.0f;
	}
	return rg_clamp01(state->heat / def->heat_limit);
}

float rg_weapons_energy_fraction(const rg_weapons *weapons, rg_weapon_id id)
{
	const rg_weapon_def *def;
	const rg_weapon_state *state;

	if (weapons == NULL || (uint32_t)id >= (uint32_t)RG_WEAPON_COUNT) {
		return 0.0f;
	}
	def = &rg_weapon_defs[id];
	state = &weapons->weapons[id];
	if (def->energy_capacity <= 0.0f) {
		/* No cell: the HUD reads a full bar rather than an empty one. */
		return 1.0f;
	}
	return rg_clamp01(state->energy / def->energy_capacity);
}

float rg_weapons_deploy_fraction(const rg_weapons *weapons)
{
	int i;

	if (weapons == NULL) {
		return 0.0f;
	}
	for (i = 0; i < (int)RG_WEAPON_COUNT; i++) {
		if (rg_weapon_defs[i].deploy_time > 0.0f) {
			return rg_clamp01(weapons->weapons[i].deploy);
		}
	}
	return 0.0f;
}

/* Charging is not part of this predicate: a cannon that is deployed, cool, cold
   and charged with energy reports ready even though the trigger still has to
   build the charge before it fires. */
bool rg_weapons_ready(const rg_weapons *weapons, rg_weapon_id id)
{
	const rg_weapon_def *def;
	const rg_weapon_state *state;

	if (weapons == NULL || (uint32_t)id >= (uint32_t)RG_WEAPON_COUNT) {
		return false;
	}
	def = &rg_weapon_defs[id];
	state = &weapons->weapons[id];

	return !state->overheated && state->cooldown <= 0.0f && weapon_deployed(state) &&
	       weapon_heat_ok(state, def) && weapon_energy_ok(state, def);
}

float rg_weapons_current_spread(const rg_weapons *weapons, rg_weapon_id id)
{
	const rg_weapon_def *def;
	float spread;

	if (weapons == NULL || (uint32_t)id >= (uint32_t)RG_WEAPON_COUNT) {
		return 0.0f;
	}
	def = &rg_weapon_defs[id];
	spread = def->spread_base + weapons->weapons[id].bloom;
	return rg_clamp_f(spread, def->spread_base, rg_max_f(def->spread_base, def->spread_max));
}

void rg_hit_feedback_reset(rg_hit_feedback *feedback)
{
	if (feedback == NULL) {
		return;
	}
	feedback->hit_time = -1.0f;
	feedback->kill_time = -1.0f;
	feedback->hit_point = rg_v3(0.0f, 0.0f, 0.0f);
}

void rg_hit_feedback_update(rg_hit_feedback *feedback, float dt)
{
	if (feedback == NULL || !rg_isfinite_f(dt) || dt <= 0.0f) {
		return;
	}
	if (feedback->hit_time >= 0.0f) {
		feedback->hit_time += dt;
		if (feedback->hit_time > RG_HIT_FEEDBACK_HIT_TIME) {
			feedback->hit_time = -1.0f;
		}
	}
	if (feedback->kill_time >= 0.0f) {
		feedback->kill_time += dt;
		if (feedback->kill_time > RG_HIT_FEEDBACK_KILL_TIME) {
			feedback->kill_time = -1.0f;
		}
	}
}

void rg_hit_feedback_note_hit(rg_hit_feedback *feedback, rg_vec3 point)
{
	if (feedback == NULL) {
		return;
	}
	feedback->hit_time = 0.0f;
	feedback->hit_point = point;
}

/* A kill owns the reticle: it clears any live hit flash so the reticle runs one
   flash at a time, and it keeps the hit point where the shot landed. */
void rg_hit_feedback_note_kill(rg_hit_feedback *feedback)
{
	if (feedback == NULL) {
		return;
	}
	feedback->kill_time = 0.0f;
	feedback->hit_time = -1.0f;
}
