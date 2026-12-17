#include "rg_planet.h"

#include <math.h>

/* Sky, sun and weather.
 *
 * The sky is the analytic Rayleigh/Mie model the renderer already draws; this file
 * owns what makes it *this planet's* sky: the scattering coefficients, the sun's
 * path over the day, the weather that thickens or clears it, and the fog and
 * exposure that follow. Everything here is cheap, pure and headless so the
 * atmosphere of a planet can be tuned and regression-tested without a GPU. */

typedef struct {
	float min_seconds;
	float max_seconds;
	float visibility;
	float dust;
	float precipitation;
	float lightning;
	float wind_scale;
	float cloud_boost;
} weather_profile;

static const weather_profile weather_profiles[RG_WEATHER_KIND_COUNT] = {
	/* CLEAR */ { 150.0f, 420.0f, 14000.0f, 0.04f, 0.0f, 0.0f, 1.0f, 0.0f },
	/* HAZE  */ { 70.0f, 200.0f, 3800.0f, 0.22f, 0.0f, 0.0f, 0.7f, 0.15f },
	/* DUST  */ { 45.0f, 150.0f, 1500.0f, 0.78f, 0.0f, 0.02f, 1.5f, 0.30f },
	/* STORM */ { 25.0f, 90.0f, 420.0f, 1.0f, 0.35f, 0.22f, 2.6f, 0.70f },
	/* RAIN  */ { 60.0f, 220.0f, 2200.0f, 0.08f, 1.0f, 0.03f, 1.2f, 0.85f },
};

static uint32_t hash2(uint32_t seed, uint32_t a, uint32_t b)
{
	return (uint32_t)(rg_hash_u64(((uint64_t)seed << 40) ^ ((uint64_t)a << 20) ^ (uint64_t)b) >> 32);
}

static float unit_hash(uint32_t seed, uint32_t a, uint32_t b)
{
	return (float)(hash2(seed, a, b) >> 8) * (1.0f / 16777216.0f);
}

static rg_planet_weather_kind next_kind(const rg_planet_def *def, rg_planet_weather_kind current, uint32_t roll)
{
	float volatility = def->weather_volatility;
	float r = (float)(roll & 0xFFFFu) * (1.0f / 65535.0f);
	/* A volatile planet spends its time in the ugly weather; a placid one mostly
	   clears up. */
	float storm_weight = 0.05f + 0.25f * volatility;
	float dust_weight = 0.08f + 0.30f * volatility * def->dust_susceptibility;
	float haze_weight = 0.12f;
	float rain_weight = def->moisture_base * 0.30f;
	float total = 1.0f + storm_weight + dust_weight + haze_weight + rain_weight;
	float pick = r * total;

	if (current != RG_WEATHER_CLEAR) {
		pick = r * total * 0.7f;
	}
	if (pick < 1.0f) {
		return RG_WEATHER_CLEAR;
	}
	pick -= 1.0f;
	if (pick < haze_weight) {
		return RG_WEATHER_HAZE;
	}
	pick -= haze_weight;
	if (pick < dust_weight) {
		return RG_WEATHER_DUST;
	}
	pick -= dust_weight;
	if (pick < rain_weight) {
		return RG_WEATHER_RAIN;
	}
	return RG_WEATHER_STORM;
}

void rg_planet_weather_init(rg_planet_weather *weather, const rg_planet_def *def)
{
	uint32_t seed;

	if (!weather || !def) {
		return;
	}
	seed = def->seed;
	weather->kind = RG_WEATHER_CLEAR;
	weather->intensity = 0.0f;
	weather->wind_speed = def->wind_base;
	weather->wind_direction = rg_v2(1.0f, 0.0f);
	weather->visibility = weather_profiles[RG_WEATHER_CLEAR].visibility;
	weather->dust = 0.0f;
	weather->precipitation = 0.0f;
	weather->lightning = 0.0f;
	weather->elapsed = 0.0f;
	weather->ground_wetness = 0.0f;
	{
		float angle = unit_hash(seed, 0x51u, 0x9Cu) * RG_TAU;

		weather->wind_direction = rg_v2(cosf(angle), sinf(angle));
		weather->wind_speed = def->wind_base * (0.7f + 0.6f * unit_hash(seed, 0x22u, 0x31u));
	}
}

void rg_planet_weather_advance(rg_planet_weather *weather, const rg_planet_def *def, double dt,
			       uint64_t tick)
{
	const weather_profile *profile;
	float duration;
	float ramp;
	uint32_t salt;

	if (!weather || !def) {
		return;
	}
	if (!(dt > 0.0)) {
		return;
	}
	if (dt > 1.0) {
		dt = 1.0;
	}

	profile = &weather_profiles[weather->kind];
	weather->elapsed += (float)dt;

	/* A volatile planet burns through a weather state faster. */
	duration = rg_lerp_f(profile->min_seconds, profile->max_seconds,
			     unit_hash(def->seed, (uint32_t)(weather->elapsed * 7.0f), 0xABu));
	duration /= (0.6f + 0.8f * def->weather_volatility);

	if (weather->elapsed > duration) {
		weather->kind = next_kind(def, weather->kind, hash2(def->seed, (uint32_t)tick, (uint32_t)(weather->elapsed * 13.0f)));
		weather->elapsed = 0.0f;
		profile = &weather_profiles[weather->kind];
	}

	/* Ramp in over the first fifth and out over the last tenth, so a state change
	   never snaps the fog. */
	ramp = rg_smoothstep_f(0.0f, duration * 0.2f, weather->elapsed);
	ramp *= 1.0f - rg_smoothstep_f(duration * 0.9f, duration, weather->elapsed);
	ramp *= weather->kind == RG_WEATHER_CLEAR ? 1.0f : (0.65f + 0.35f * def->weather_volatility);
	weather->intensity = rg_clamp01(ramp);

	weather->visibility = rg_lerp_f(weather_profiles[RG_WEATHER_CLEAR].visibility,
					profile->visibility, weather->intensity);
	weather->dust = profile->dust * weather->intensity * (0.4f + 0.6f * def->dust_susceptibility);
	weather->precipitation = profile->precipitation * weather->intensity;
	weather->lightning = profile->lightning * weather->intensity;

	/* Wind: swings slowly around a per-planet prevailing direction. */
	salt = (uint32_t)(tick / 30u);
	{
		float swing = (unit_hash(def->seed, salt, 0x77u) * 2.0f - 1.0f) * 0.9f;
		float gust = 1.0f + 0.45f * sinf((float)tick * 0.013f + swing * 3.0f);
		float base_angle = atan2f(weather->wind_direction.y, weather->wind_direction.x);
		float angle = base_angle + swing * 0.25f * (float)dt;

		weather->wind_direction = rg_v2(cosf(angle), sinf(angle));
		weather->wind_speed = def->wind_base * profile->wind_scale * gust * (0.6f + 0.7f * weather->intensity);
	}

	/* Ground wetness integrates: rain soaks it, dry air and sun dry it out. */
	weather->ground_wetness += weather->precipitation * (float)dt * 0.02f;
	weather->ground_wetness -= (1.0f - weather->precipitation) * (float)dt * 0.004f;
	weather->ground_wetness = rg_clamp01(weather->ground_wetness);
}

void rg_planet_sun(const rg_planet_def *def, double planet_time, rg_vec3 *out_direction,
		   float *out_elevation, float *out_day_fraction)
{
	double day = def->day_length > 1.0 ? def->day_length : 1.0;
	double fraction = planet_time / day;
	double hours;
	float hour_angle;
	float declination;
	float latitude;
	float sin_altitude;
	float cos_altitude;
	float east;
	float north;
	float altitude;

	if (fraction < 0.0) {
		fraction -= floor(fraction);
	}
	fraction -= floor(fraction);

	/* Midnight at 0, noon at 0.5. */
	hours = fraction * RG_TAU;
	hour_angle = (float)(hours - RG_PI);
	latitude = def->anchor_latitude;
	/* A slow seasonal drift in declination gives a long session some variety
	   without a calendar. */
	declination = def->axial_tilt * sinf((float)(planet_time / (day * 12.0)) * RG_TAU);

	sin_altitude = sinf(latitude) * sinf(declination) +
		       cosf(latitude) * cosf(declination) * cosf(hour_angle);
	altitude = asinf(rg_clamp_f(sin_altitude, -1.0f, 1.0f));
	cos_altitude = cosf(altitude);

	{
		float cos_lat = cosf(latitude);

		east = -cosf(declination) * sinf(hour_angle);
		if (cos_lat > 1.0e-4f) {
			north = (sinf(declination) - sinf(latitude) * sin_altitude) / cos_lat;
		} else {
			north = 0.0f;
		}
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
	uint32_t slot;
	float roll;
	float phase;

	if (lightning <= 0.0f) {
		return 0.0f;
	}
	slot = (uint32_t)(tick / 9u);
	roll = unit_hash(def->seed, slot, 0xF00Du);
	if (roll > lightning * 0.25f) {
		return 0.0f;
	}
	phase = (float)(tick % 9u) / 9.0f;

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

	if (!def || !out) {
		return;
	}

	rg_planet_sun(def, planet_time, &sun_direction, &elevation, &day_fraction);

	daylight = rg_smoothstep_f(-0.06f, 0.14f, sinf(elevation));
	twilight = rg_clamp01(1.0f - fabsf(sinf(elevation)) * 3.2f) * rg_smoothstep_f(-0.22f, -0.02f, sinf(elevation));

	profile = &weather_profiles[weather ? weather->kind : RG_WEATHER_CLEAR];
	dust = weather ? weather->dust : 0.0f;
	cloud = def->cloud_coverage + (weather ? weather->intensity * profile->cloud_boost : 0.0f);
	wind_speed = weather ? weather->wind_speed : def->wind_base;
	wind_direction = weather ? weather->wind_direction : rg_v2(1.0f, 0.0f);

	/* The sky colour is the atmosphere's own scattering, so a green-air planet
	   gets a green sky at noon and a violet one at dusk without any extra art. */
	zenith = rg_v3_scale(def->sky_rayleigh, 1.0f / rg_max_f(def->sky_rayleigh.y, 1.0e-7f));

	night_sky = rg_v3_scale(rg_v3(0.004f, 0.006f, 0.012f), 1.0f + def->star_brightness);

	zenith = rg_v3_lerp(night_sky, zenith, daylight);
	zenith = rg_v3_scale(zenith, 0.55f + 0.45f * daylight);

	horizon = rg_v3_lerp(def->fog_colour, def->sun_colour, 0.35f * daylight + 0.45f * twilight);
	horizon = rg_v3_add(horizon, rg_v3_scale(def->sky_mie, 4.0e5f * (twilight + 0.15f * daylight)));
	horizon = rg_v3_lerp(night_sky, horizon, rg_max_f(daylight, twilight * 0.6f));
	horizon = rg_v3_lerp(horizon, def->palette.dust, dust * 0.6f);

	out->sun_direction = rg_v3_normalize(sun_direction);
	out->sun_intensity = def->sun_intensity * (0.25f + 0.75f * daylight) * (1.0f - 0.55f * dust) *
			     (1.0f - 0.35f * rg_clamp01(cloud));
	out->sun_colour = rg_v3_scale(def->sun_colour, out->sun_intensity);
	out->day_fraction = day_fraction;
	out->sun_elevation = elevation;
	out->zenith_colour = zenith;
	out->horizon_colour = horizon;
	out->fog_colour = rg_v3_lerp(horizon, def->fog_colour, 0.45f);

	/* Fog: the planet's haze, thickened by weather, thinned by altitude. */
	out->fog_density = def->fog_density * (1.0f + 6.0f * dust + 1.5f * (weather ? weather->precipitation : 0.0f));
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
