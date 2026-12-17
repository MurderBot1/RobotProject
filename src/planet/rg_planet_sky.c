#include "rg_planet.h"

#include <math.h>

/* Sky, sun and weather.
 *
 * The sky is the analytic Rayleigh/Mie model the renderer already draws; this file
 * owns what makes it *this planet's* sky: the scattering coefficients, the sun's
 * path over the day, the weather that thickens or clears it, and the fog and
 * exposure that follow. Everything here is cheap, pure and headless so the
 * atmosphere of a planet can be tuned and regression-tested without a GPU.
 *
 * Weather is a state machine, not a random number per frame. Each state draws its
 * duration once, when it begins, so intensity ramps in and out over real time; and
 * each state is weighted by the biome under the viewer, so an ash fall belongs to
 * a volcanic world and a snow squall to an icy one. */

typedef struct {
	float min_seconds;
	float max_seconds;
	float visibility;
	float dust;
	float precipitation;
	float lightning;
	float wind_scale;
	float cloud_boost;
	float settle; /* how much of the sky it greys out, 0..1 */
} weather_profile;

static const weather_profile weather_profiles[RG_WEATHER_KIND_COUNT] = {
	/* CLEAR  */ { 260.0f, 700.0f, 14000.0f, 0.04f, 0.0f, 0.0f, 1.0f, 0.00f, 0.0f },
	/* HAZE   */ { 120.0f, 360.0f, 3600.0f, 0.26f, 0.0f, 0.0f, 0.6f, 0.15f, 0.1f },
	/* DUST   */ { 90.0f, 300.0f, 1300.0f, 0.85f, 0.0f, 0.02f, 1.6f, 0.35f, 0.35f },
	/* STORM  */ { 60.0f, 200.0f, 380.0f, 1.0f, 0.45f, 0.30f, 2.7f, 0.80f, 0.55f },
	/* RAIN   */ { 110.0f, 340.0f, 2200.0f, 0.08f, 1.0f, 0.04f, 1.2f, 0.85f, 0.4f },
	/* ASH    */ { 140.0f, 420.0f, 900.0f, 0.95f, 0.0f, 0.06f, 1.1f, 0.70f, 0.7f },
	/* SNOW   */ { 120.0f, 380.0f, 1500.0f, 0.30f, 0.8f, 0.0f, 1.4f, 0.80f, 0.45f },
	/* FOG    */ { 150.0f, 460.0f, 400.0f, 0.12f, 0.0f, 0.0f, 0.25f, 0.30f, 0.2f },
};

static uint32_t hash3(uint32_t seed, uint32_t a, uint32_t b, uint32_t c)
{
	uint64_t key = ((uint64_t)seed << 44) ^ ((uint64_t)a << 30) ^ ((uint64_t)b << 15) ^ (uint64_t)c;

	return (uint32_t)(rg_hash_u64(key) >> 32);
}

static float unit_hash(uint32_t seed, uint32_t a, uint32_t b)
{
	return (float)(hash3(seed, a, b, 0x5Bu) >> 8) * (1.0f / 16777216.0f);
}

/* How much each weather kind suits a biome. A dust storm on an ice sheet makes no
   sense, and a snow squall in a lava field makes less. */
static float kind_affinity(rg_planet_weather_kind kind, rg_planet_biome biome)
{
	switch (kind) {
	case RG_WEATHER_DUST:
		switch (biome) {
		case RG_BIOME_DUST:
		case RG_BIOME_SALT:
			return 1.6f;
		case RG_BIOME_REGOLITH:
			return 1.0f;
		case RG_BIOME_BASALT:
			return 0.7f;
		case RG_BIOME_ICE:
			return 0.15f;
		case RG_BIOME_MOSS:
		case RG_BIOME_FUNGAL:
			return 0.3f;
		default:
			return 0.5f;
		}
	case RG_WEATHER_ASH:
		return biome == RG_BIOME_BASALT ? 2.2f : (biome == RG_BIOME_REGOLITH ? 0.5f : 0.15f);
	case RG_WEATHER_SNOW:
		return biome == RG_BIOME_ICE ? 2.4f : (biome == RG_BIOME_REGOLITH ? 0.35f : 0.05f);
	case RG_WEATHER_RAIN:
		switch (biome) {
		case RG_BIOME_FUNGAL:
			return 2.0f;
		case RG_BIOME_MOSS:
			return 1.6f;
		case RG_BIOME_ICE:
			return 0.3f;
		default:
			return 0.6f;
		}
	case RG_WEATHER_FOG:
		return biome == RG_BIOME_MOSS || biome == RG_BIOME_FUNGAL ? 1.5f : 0.5f;
	case RG_WEATHER_STORM:
		return biome == RG_BIOME_CRYSTAL ? 1.8f : 1.0f;
	case RG_WEATHER_HAZE:
		return 1.0f;
	case RG_WEATHER_CLEAR:
	default:
		return 1.0f;
	}
}

static float duration_for(const rg_planet_def *def, rg_planet_weather_kind kind, uint32_t salt)
{
	const weather_profile *profile = &weather_profiles[kind];
	float span = rg_lerp_f(profile->min_seconds, profile->max_seconds,
			       unit_hash(def->seed, salt * 7u + (uint32_t)kind, 0xABu));

	/* Weather lives on the planet's clock, not the player's: a day gets a handful
	   of storms rather than hundreds of little ones. */
	span *= (float)(def->day_length / 40000.0);
	span /= 0.6f + 0.8f * def->weather_volatility;

	return rg_max_f(span, 25.0f);
}

static rg_planet_weather_kind next_kind(const rg_planet_def *def, rg_planet_weather_kind current,
					rg_planet_biome biome, uint32_t roll)
{
	float weights[RG_WEATHER_KIND_COUNT];
	float total = 0.0f;
	float pick;
	uint32_t i;
	uint32_t chosen = RG_WEATHER_CLEAR;

	weights[RG_WEATHER_CLEAR] = 1.0f;
	weights[RG_WEATHER_HAZE] = 0.22f + 0.30f * def->dust_susceptibility;
	weights[RG_WEATHER_DUST] = (0.10f + 0.65f * def->weather_volatility * def->dust_susceptibility) *
				  kind_affinity(RG_WEATHER_DUST, biome);
	weights[RG_WEATHER_STORM] = (0.05f + 0.42f * def->weather_volatility) *
				   kind_affinity(RG_WEATHER_STORM, biome) * (0.4f + def->moisture_base);
	weights[RG_WEATHER_RAIN] = def->moisture_base * 0.55f * kind_affinity(RG_WEATHER_RAIN, biome);
	weights[RG_WEATHER_ASH] = def->archetype == RG_PLANET_ARCH_VOLCANIC
					  ? 0.45f * kind_affinity(RG_WEATHER_ASH, biome)
					  : 0.02f * kind_affinity(RG_WEATHER_ASH, biome);
	weights[RG_WEATHER_SNOW] = (1.0f - def->temperature_base) * 0.55f *
				   kind_affinity(RG_WEATHER_SNOW, biome);
	weights[RG_WEATHER_FOG] = def->moisture_base * 0.25f * kind_affinity(RG_WEATHER_FOG, biome);

	for (i = 0; i < (uint32_t)RG_WEATHER_KIND_COUNT; i++) {
		total += weights[i];
	}
	if (!(total > 0.0f)) {
		return RG_WEATHER_CLEAR;
	}

	pick = (float)(roll & 0xFFFFu) * (1.0f / 65535.0f) * total;
	for (i = 0; i < (uint32_t)RG_WEATHER_KIND_COUNT; i++) {
		if (pick < weights[i]) {
			chosen = i;
			break;
		}
		pick -= weights[i];
	}

	/* Leaving a storm for a calm and straight back again is what makes weather feel
	   twitchy, so a change is pushed one step away from the current state. */
	if (chosen == (uint32_t)current && current != RG_WEATHER_CLEAR) {
		chosen = RG_WEATHER_CLEAR;
	}

	return (rg_planet_weather_kind)chosen;
}

static rg_planet_biome dominant_biome_at(const rg_planet_def *def, rg_vec3 position)
{
	rg_planet_sample sample;

	rg_planet_sample_at(def, position.x, position.z, &sample);

	return (rg_planet_biome)sample.biome;
}

void rg_planet_weather_init(rg_planet_weather *weather, const rg_planet_def *def)
{
	float angle;

	if (!weather || !def) {
		return;
	}
	weather->kind = RG_WEATHER_CLEAR;
	weather->intensity = 0.0f;
	weather->wind_speed = def->wind_base;
	weather->wind_direction = rg_v2(1.0f, 0.0f);
	weather->visibility = weather_profiles[RG_WEATHER_CLEAR].visibility;
	weather->dust = 0.0f;
	weather->precipitation = 0.0f;
	weather->lightning = 0.0f;
	weather->elapsed = 0.0f;
	weather->duration = duration_for(def, RG_WEATHER_CLEAR, 0u);
	weather->ground_wetness = 0.0f;
	weather->local = 1.0f;

	angle = unit_hash(def->seed, 0x51u, 0x9Cu) * RG_TAU;
	weather->wind_direction = rg_v2(cosf(angle), sinf(angle));
	weather->wind_speed = def->wind_base * (0.7f + 0.6f * unit_hash(def->seed, 0x22u, 0x31u));
}

void rg_planet_weather_advance(rg_planet_weather *weather, const rg_planet_def *def, rg_vec3 position,
			       double dt, uint64_t tick)
{
	const weather_profile *profile;
	float ramp;
	float swing;
	float gust;
	float angle;

	if (!weather || !def) {
		return;
	}
	if (!(dt > 0.0)) {
		return;
	}
	if (dt > 1.0) {
		dt = 1.0;
	}
	if (!(weather->duration > 0.0f)) {
		weather->duration = duration_for(def, weather->kind, (uint32_t)(weather->elapsed * 13.0f));
	}

	weather->elapsed += (float)dt;

	if (weather->elapsed > weather->duration) {
		rg_planet_biome biome = dominant_biome_at(def, position);

		weather->kind = next_kind(def, weather->kind, biome,
					  hash3(def->seed, (uint32_t)tick, (uint32_t)(weather->elapsed * 31.0f), 0x71u));
		weather->elapsed = 0.0f;
		weather->duration = duration_for(def, weather->kind, (uint32_t)tick);
	}
	profile = &weather_profiles[(uint32_t)weather->kind % (uint32_t)RG_WEATHER_KIND_COUNT];

	/* Ramp in over the first fifth and out over the last twelfth, so a state change
	   never snaps the fog. */
	ramp = rg_smoothstep_f(0.0f, weather->duration * 0.2f, weather->elapsed);
	ramp *= 1.0f - rg_smoothstep_f(weather->duration * 0.88f, weather->duration, weather->elapsed);
	/* Calm is the absence of weather, not a style of it: a clear period must not
	   report intensity, or it thickens fog and drives dust on a blue day. */
	weather->intensity = weather->kind == RG_WEATHER_CLEAR ? 0.0f : rg_clamp01(ramp);

	weather->local = rg_planet_weather_local(def, weather, position.x, position.z);

	weather->visibility = rg_lerp_f(weather_profiles[RG_WEATHER_CLEAR].visibility, profile->visibility,
					weather->intensity);
	weather->dust = profile->dust * weather->intensity * weather->local;
	weather->precipitation = profile->precipitation * weather->intensity * weather->local;
	weather->lightning = profile->lightning * weather->intensity * weather->local;

	/* Wind swings slowly around the prevailing direction, with a gust on top. */
	swing = (unit_hash(def->seed, (uint32_t)(tick / 60u), 0x77u) * 2.0f - 1.0f) * 0.8f;
	gust = 1.0f + 0.35f * sinf((float)tick * 0.031f + swing * 2.0f);
	gust += 0.20f * sinf((float)tick * 0.17f + swing * 5.0f);
	angle = atan2f(weather->wind_direction.y, weather->wind_direction.x) + swing * 0.02f * (float)dt;
	weather->wind_direction = rg_v2(cosf(angle), sinf(angle));
	weather->wind_speed = def->wind_base * profile->wind_scale * gust *
			      (0.7f + 0.5f * weather->intensity * weather->local);

	/* Ground wetness integrates: rain soaks it, dry air and sun dry it out. */
	weather->ground_wetness += weather->precipitation * (float)dt * 0.02f;
	weather->ground_wetness -= (1.0f - weather->precipitation) * (float)dt * 0.004f;
	weather->ground_wetness = rg_clamp01(weather->ground_wetness);
}

float rg_planet_weather_local(const rg_planet_def *def, const rg_planet_weather *weather, float x,
			      float z)
{
	rg_planet_sample sample;
	float affinity = 1.0f;
	uint32_t i;

	if (!def || !weather) {
		return 0.0f;
	}
	rg_planet_sample_at(def, x, z, &sample);

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		if (sample.weights[i] <= 0.0f) {
			continue;
		}
		affinity += sample.weights[i] * (kind_affinity(weather->kind, (rg_planet_biome)i) - 1.0f);
	}
	if (weather->kind == RG_WEATHER_CLEAR) {
		return 1.0f;
	}

	return rg_clamp01(affinity * 0.85f);
}

rg_vec3 rg_planet_wind_at(const rg_planet_def *def, const rg_planet_weather *weather, rg_vec3 position)
{
	float ground;
	float height;
	float shelter;
	float turbulence;
	float angle;
	float speed;
	rg_vec2 direction;

	if (!def || !weather) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}

	ground = rg_planet_height(def, position.x, position.z);
	height = rg_max_f(position.y - ground, 0.0f);

	/* Wind shears up with height, but levels off: the meteorology matters more than
	   the boundary layer at hundred-metre scale. */
	speed = weather->wind_speed * (0.55f + 0.45f * rg_clamp01(height / 40.0f) + 0.15f * rg_clamp01(height / 400.0f));

	/* Shelter: a spot well below the ground a hundred metres around sits in a
	   hollow and feels less of it. */
	{
		float around = 0.0f;
		float worst = -1.0e9f;
		uint32_t k;

		for (k = 0; k < 8; k++) {
			float a = (float)k * (RG_TAU / 8.0f);
			float h = rg_planet_height(def, position.x + cosf(a) * 90.0f, position.z + sinf(a) * 90.0f);

			around += h;
			worst = rg_max_f(worst, h);
		}
		around /= 8.0f;
		shelter = rg_clamp01(0.55f + 0.45f * (ground - around) / 12.0f);
		shelter *= worst > ground + 45.0f ? 0.72f : 1.0f;
		speed *= shelter;
	}

	/* Turbulence: gusts a drone has to fight, deterministic in position and time. */
	turbulence = rg_noise3(position.x * 0.035f, position.y * 0.035f,
			       position.z * 0.035f + (float)weather->elapsed * 0.55f, def->seed ^ 0xA9u);
	angle = atan2f(weather->wind_direction.y, weather->wind_direction.x) + turbulence * 0.35f;
	direction = rg_v2(cosf(angle), sinf(angle));
	speed *= 0.75f + 0.5f * (turbulence * 0.5f + 0.5f);

	return rg_v3(direction.x * speed, weather->kind == RG_WEATHER_STORM ? turbulence * speed * 0.12f : 0.0f,
		     direction.y * speed);
}

float rg_planet_weather_dust_at(const rg_planet_def *def, const rg_planet_weather *weather, float x,
				float z)
{
	float load;

	if (!def || !weather) {
		return 0.0f;
	}
	load = weather->dust;
	if (weather->kind == RG_WEATHER_ASH) {
		load = weather->intensity * 0.9f;
	}

	return rg_clamp01(load * rg_planet_weather_local(def, weather, x, z));
}

/* Exposed so the mixer and the test can agree on what a strike is. */
float rg_planet_sky_thunder_chance(const rg_planet_def *def, const rg_planet_weather *weather,
				   uint64_t tick)
{
	uint32_t slot;
	float roll;

	if (!def || !weather || weather->lightning <= 0.0f) {
		return 0.0f;
	}
	slot = (uint32_t)(tick / 30u);

	/* One roll per half second, scaled by the strike rate. */
	roll = unit_hash(def->seed, slot, 0xF00Du);

	return roll < weather->lightning * 0.5f ? 1.0f : 0.0f;
}

void rg_planet_weather_audio_state(const rg_planet_def *def, const rg_planet_weather *weather,
				   rg_vec3 position, uint64_t tick, rg_planet_weather_audio *out)
{
	rg_vec3 wind;

	if (!out) {
		return;
	}
	out->wind = 0.0f;
	out->rain = 0.0f;
	out->thunder = 0.0f;
	out->rumble = 0.0f;
	out->grit = 0.0f;
	out->gust = 0.0f;
	if (!def || !weather) {
		return;
	}

	wind = rg_planet_wind_at(def, weather, position);
	out->wind = rg_clamp01(rg_v3_length(wind) / 26.0f);
	out->grit = rg_clamp01(weather->dust * 0.8f + weather->intensity * 0.2f *
							 (weather->kind == RG_WEATHER_DUST ||
							  weather->kind == RG_WEATHER_ASH));
	out->rain = rg_clamp01(weather->precipitation);
	out->rumble = rg_clamp01(weather->intensity * (weather->kind == RG_WEATHER_ASH ? 1.0f :
						       weather->kind == RG_WEATHER_STORM ? 0.35f : 0.0f));
	out->thunder = rg_planet_sky_thunder_chance(def, weather, tick);
	out->gust = 0.5f + 0.5f * sinf((float)tick * 0.11f + unit_hash(def->seed, (uint32_t)(tick / 30u), 0x31u) * RG_TAU);
}

void rg_planet_sun(const rg_planet_def *def, double planet_time, rg_vec3 *out_direction,
		   float *out_elevation, float *out_day_fraction)
{
	double day;
	double fraction;
	float hour_angle;
	float declination;
	float latitude;
	float sin_altitude;
	float cos_altitude;
	float east;
	float north;
	float altitude;
	float cos_lat;

	if (!def) {
		return;
	}
	day = def->day_length > 1.0 ? def->day_length : 1.0;
	fraction = planet_time / day;
	fraction -= floor(fraction);

	/* Midnight at 0, noon at 0.5. */
	hour_angle = (float)(fraction * RG_TAU - RG_PI);
	latitude = def->anchor_latitude;
	/* A slow seasonal drift in declination gives a long session some variety
	   without keeping a calendar. */
	declination = def->axial_tilt * sinf((float)(planet_time / (day * 12.0)) * RG_TAU);

	sin_altitude = sinf(latitude) * sinf(declination) +
		       cosf(latitude) * cosf(declination) * cosf(hour_angle);
	altitude = asinf(rg_clamp_f(sin_altitude, -1.0f, 1.0f));
	cos_altitude = cosf(altitude);
	cos_lat = cosf(latitude);

	east = -cosf(declination) * sinf(hour_angle);
	north = cos_lat > 1.0e-4f ? (sinf(declination) - sinf(latitude) * sin_altitude) / cos_lat : 0.0f;
	if (cos_altitude > 1.0e-4f) {
		float length = sqrtf(east * east + north * north);

		if (length > 1.0e-4f) {
			east *= cos_altitude / length;
			north *= cos_altitude / length;
		}
	} else {
		east = 0.0f;
		north = 0.0f;
	}

	if (out_direction) {
		*out_direction = rg_v3(east, sin_altitude, -north);
	}
	if (out_elevation) {
		*out_elevation = altitude;
	}
	if (out_day_fraction) {
		*out_day_fraction = (float)fraction;
	}
}

static float lightning_flash(const rg_planet_def *def, float lightning, uint64_t tick)
{
	float phase;

	if (!rg_planet_sky_thunder_chance(def, &(rg_planet_weather){ .lightning = lightning }, tick)) {
		return 0.0f;
	}
	phase = (float)(tick % 30u) / 30.0f;

	return (1.0f - phase) * (1.0f - phase);
}

void rg_planet_sky_evaluate(const rg_planet_def *def, const rg_planet_weather *weather,
			    double planet_time, uint64_t tick, rg_planet_sky_state *out)
{
	rg_vec3 sun_direction;
	float elevation;
	float day_fraction;
	float daylight;
	float twilight;
	rg_vec3 zenith;
	rg_vec3 horizon;
	rg_vec3 night_sky;
	const weather_profile *profile;
	float dust;
	float cloud;
	float wind_speed;
	rg_vec2 wind_direction;
	rg_vec3 settle_tint;

	if (!def || !out) {
		return;
	}

	rg_planet_sun(def, planet_time, &sun_direction, &elevation, &day_fraction);

	daylight = rg_smoothstep_f(-0.06f, 0.14f, sinf(elevation));
	twilight = rg_clamp01(1.0f - fabsf(sinf(elevation)) * 3.2f) *
		   rg_smoothstep_f(-0.22f, -0.02f, sinf(elevation));

	profile = &weather_profiles[weather ? (uint32_t)weather->kind % (uint32_t)RG_WEATHER_KIND_COUNT : 0u];
	dust = weather ? weather->dust : 0.0f;
	cloud = def->cloud_coverage + (weather ? weather->intensity * profile->cloud_boost : 0.0f);
	wind_speed = weather ? weather->wind_speed : def->wind_base;
	wind_direction = weather ? weather->wind_direction : rg_v2(1.0f, 0.0f);

	/* The sky colour is the atmosphere's own scattering, so a green-air planet
	   gets a green sky at noon and a violet one at dusk without any extra art. The
	   scale is what makes a sky: 0.30 of full white in the zenith keeps the
	   gradient readable under the tonemap. */
	zenith = rg_v3_scale(def->sky_rayleigh, 0.30f / rg_max_f(def->sky_rayleigh.y, 1.0e-7f));
	night_sky = rg_v3_scale(rg_v3(0.004f, 0.006f, 0.012f), 1.0f + def->star_brightness);
	zenith = rg_v3_lerp(night_sky, zenith, daylight);
	zenith = rg_v3_scale(zenith, 0.55f + 0.45f * daylight);

	horizon = rg_v3_lerp(def->fog_colour, def->sun_colour, 0.35f * daylight + 0.45f * twilight);
	horizon = rg_v3_add(horizon, rg_v3_scale(def->sky_mie, 4.0e5f * (twilight + 0.15f * daylight)));
	horizon = rg_v3_lerp(night_sky, horizon, rg_max_f(daylight, twilight * 0.6f));

	/* Weather tints the whole sky: ash greys it, snow lifts it, dust turns it the
	   colour of the ground it came from. */
	settle_tint = def->palette.dust;
	switch (weather ? weather->kind : RG_WEATHER_CLEAR) {
	case RG_WEATHER_ASH:
		settle_tint = rg_v3(0.055f, 0.048f, 0.046f);
		break;
	case RG_WEATHER_SNOW:
		settle_tint = rg_v3(0.55f, 0.60f, 0.68f);
		break;
	case RG_WEATHER_FOG:
		settle_tint = rg_v3_lerp(def->fog_colour, rg_v3(0.6f, 0.62f, 0.66f), 0.5f);
		break;
	default:
		break;
	}
	horizon = rg_v3_lerp(horizon, settle_tint, dust * 0.55f + (weather ? weather->intensity * profile->settle * 0.35f : 0.0f));
	zenith = rg_v3_lerp(zenith, settle_tint, dust * 0.30f + (weather ? weather->intensity * profile->settle * 0.18f : 0.0f));

	out->sun_direction = rg_v3_normalize(sun_direction);
	out->sun_intensity = def->sun_intensity * (0.25f + 0.75f * daylight) * (1.0f - 0.55f * dust) *
			     (1.0f - 0.35f * rg_clamp01(cloud)) *
			     (1.0f - 0.55f * (weather ? weather->intensity * profile->settle : 0.0f));
	out->sun_colour = rg_v3_scale(def->sun_colour, out->sun_intensity);
	out->day_fraction = day_fraction;
	out->sun_elevation = elevation;
	out->zenith_colour = zenith;
	out->horizon_colour = horizon;
	out->fog_colour = rg_v3_lerp(horizon, def->fog_colour, 0.45f);

	/* Fog: the planet's haze, thickened by weather, thinned by daylight. */
	out->fog_density = def->fog_density * (1.0f + 6.0f * dust + 1.5f * (weather ? weather->precipitation : 0.0f));
	if (weather && weather->visibility > 1.0f && weather->intensity > 0.01f) {
		float extinction = 2.4f / weather->visibility;

		out->fog_density = rg_max_f(out->fog_density, extinction * weather->intensity * weather->local);
	}
	out->fog_density *= 0.55f + 0.45f * daylight;
	out->fog_density += def->horizon_haze * 1.0e-5f * daylight;

	/* Exposure: the tonemap opens up at night and in a storm, closes in glare. */
	out->exposure = def->sky_exposure + (1.0f - daylight) * 1.6f + dust * 0.6f;

	out->star_visibility = rg_clamp01(def->star_brightness * (1.0f - daylight) * (1.0f - 0.8f * cloud) *
					  (1.0f - 0.7f * dust));
	out->cloud_coverage = rg_clamp01(cloud);
	out->cloud_colour = rg_v3_lerp(def->cloud_colour, horizon, 0.3f + 0.4f * twilight);
	out->cloud_offset = rg_v2(wind_direction.x * wind_speed * (float)planet_time,
				  wind_direction.y * wind_speed * (float)planet_time);
	out->aurora = def->aurora * (1.0f - daylight) * (1.0f - 0.5f * cloud);
	out->lightning_flash = lightning_flash(def, weather ? weather->lightning : 0.0f, tick);
	out->wetness = weather ? weather->ground_wetness : 0.0f;
}
