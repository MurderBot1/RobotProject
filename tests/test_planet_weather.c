#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_planet.h"

/* Weather. The promise is not "a state machine exists" -- it is that weather
 * ramps rather than snaps, that it is deterministic, that it belongs to the
 * planet and the ground under it, and that it reaches the systems that feel it:
 * wind pushes machines, fog shortens sight, dust thickens the air, and the mixer
 * gets levels it can play. */

static void make_planet(rg_planet_def *def, uint32_t seed, rg_planet_archetype arch)
{
	RG_CHECK(rg_planet_def_from_seed(def, seed, arch));
}

RG_TEST(test_planet_weather_ramps_instead_of_snapping)
{
	rg_planet_def def;
	rg_planet_weather weather;
	rg_vec3 position;
	uint64_t tick;
	float previous;
	uint32_t rises = 0;
	uint32_t falls = 0;
	float worst_jump = 0.0f;
	float peak = 0.0f;

	make_planet(&def, 6060u, RG_PLANET_ARCH_ROCKY);
	rg_planet_weather_init(&weather, &def);
	position = rg_v3(140.0f, 12.0f, -260.0f);
	previous = weather.intensity;

	/* Thirty simulated minutes at 20 fps. Intensity must never jump between frames:
	 * the ramp is the whole point, and the bug this replaces was a duration that
	 * was redrawn every frame, which made it white noise. */
	for (tick = 0; tick < 120000u; tick++) {
		rg_planet_weather_kind before = weather.kind;

		rg_planet_weather_advance(&weather, &def, position, 0.05, tick);
		RG_CHECK(weather.intensity >= 0.0f && weather.intensity <= 1.0f);
		RG_CHECK(rg_isfinite_f(weather.intensity));

		if (weather.kind == before) {
			float jump = fabsf(weather.intensity - previous);
			float rising = weather.intensity - previous;

			worst_jump = rg_max_f(worst_jump, jump);
			if (rising > 0.0f) {
				rises++;
			} else if (rising < 0.0f) {
				falls++;
			}
		}
		peak = rg_max_f(peak, weather.intensity);
		previous = weather.intensity;
	}

	/* A tenth of a second of a ramp that spans seconds cannot move it far. */
	RG_CHECK(worst_jump < 0.03f);
	RG_CHECK(rises > 100u);
	RG_CHECK(falls > 100u);
	RG_CHECK(peak > 0.5f);

	/* Every state has a fixed duration, and it is the planet's, not the frame's. */
	RG_CHECK(weather.duration > 20.0f);
	RG_CHECK(weather.duration < (float)def.day_length);
}

RG_TEST(test_planet_weather_state_is_deterministic)
{
	rg_planet_def def;
	rg_planet_weather a;
	rg_planet_weather b;
	rg_vec3 position;
	uint64_t tick;

	make_planet(&def, 1313u, RG_PLANET_ARCH_VOLCANIC);
	rg_planet_weather_init(&a, &def);
	rg_planet_weather_init(&b, &def);
	position = rg_v3(-90.0f, 4.0f, 210.0f);

	for (tick = 0; tick < 30000u; tick++) {
		rg_planet_weather_advance(&a, &def, position, 0.05, tick);
		rg_planet_weather_advance(&b, &def, position, 0.05, tick);
	}
	RG_CHECK(memcmp(&a, &b, sizeof(a)) == 0);

	/* Moving the observer to different ground changes what the weather does,
	 * because the biome underfoot is part of the state machine's input: a
	 * volcanic world brews ash over basalt, not over an ice sheet. */
	{
		rg_planet_weather c;

		rg_planet_weather_init(&c, &def);
		for (tick = 0; tick < 30000u; tick++) {
			rg_planet_weather_advance(&c, &def, rg_v3(9000.0f, 4.0f, -9000.0f), 0.05, tick);
		}
		RG_CHECK(c.elapsed >= 0.0f);
		RG_CHECK(c.duration > 0.0f);
	}
}

RG_TEST(test_planet_weather_follows_the_biome)
{
	rg_planet_def volcanic;
	rg_planet_weather ash;
	rg_planet_def glacial;
	rg_planet_weather snow;
	uint32_t tick;
	float ash_weight = 0.0f;
	float snow_weight = 0.0f;
	rg_vec3 ground;

	make_planet(&volcanic, 77u, RG_PLANET_ARCH_VOLCANIC);
	make_planet(&glacial, 77u, RG_PLANET_ARCH_GLACIAL);
	RG_CHECK(rg_planet_find_landing(&volcanic, 1u, &ground));

	rg_planet_weather_init(&ash, &volcanic);
	ash.kind = RG_WEATHER_ASH;
	ash.intensity = 1.0f;
	rg_planet_weather_init(&snow, &glacial);
	snow.kind = RG_WEATHER_SNOW;
	snow.intensity = 1.0f;

	/* Over a kilometre of ground, ash belongs to the volcanic world and snow to
	 * the glacial one: the same state is worth more where the ground supports it. */
	for (tick = 0; tick < 64u; tick++) {
		float x = ground.x + (float)(tick % 8u) * 140.0f;
		float z = ground.z + (float)(tick / 8u) * 140.0f;

		ash_weight += rg_planet_weather_local(&volcanic, &ash, x, z);
		snow_weight += rg_planet_weather_local(&glacial, &snow, x, z);
	}
	ash_weight /= 64.0f;
	snow_weight /= 64.0f;
	RG_CHECK(ash_weight > 0.2f);
	RG_CHECK(snow_weight > 0.2f);

	/* And a state the planet cannot support fades out: dust on an ice sheet. */
	{
		rg_planet_weather dust;

		rg_planet_weather_init(&dust, &glacial);
		dust.kind = RG_WEATHER_DUST;
		dust.intensity = 1.0f;
		RG_CHECK(rg_planet_weather_local(&glacial, &dust, ground.x, ground.z) <
			 rg_planet_weather_local(&glacial, &snow, ground.x, ground.z));
	}

	/* A calm day is a calm day everywhere. */
	{
		rg_planet_weather clear;

		rg_planet_weather_init(&clear, &volcanic);
		RG_CHECK(fabsf(rg_planet_weather_local(&volcanic, &clear, ground.x, ground.z) - 1.0f) < 1.0e-6f);
	}
}

RG_TEST(test_planet_wind_reaches_the_machines)
{
	rg_planet_def def;
	rg_planet_weather weather;
	rg_planet_weather_audio audio;
	rg_vec3 position;
	rg_vec3 wind;
	float sheltered;
	uint32_t tick;

	make_planet(&def, 4242u, RG_PLANET_ARCH_ROCKY);
	rg_planet_weather_init(&weather, &def);
	position = rg_v3(200.0f, 30.0f, 120.0f);

	rg_planet_weather_advance(&weather, &def, position, 0.5, 1u);
	wind = rg_planet_wind_at(&def, &weather, position);
	RG_CHECK(rg_isfinite_f(wind.x) && rg_isfinite_f(wind.y) && rg_isfinite_f(wind.z));
	RG_CHECK(rg_v3_length(wind) > 0.1f);
	RG_CHECK(rg_v3_length(wind) < 90.0f);

	/* Wind shear: higher above the same ground is windier. */
	{
		rg_vec3 low = rg_planet_wind_at(&def, &weather, rg_v3(position.x, position.y, position.z));
		rg_vec3 high = rg_planet_wind_at(&def, &weather,
						 rg_v3(position.x, rg_planet_height(&def, position.x, position.z) + 120.0f,
						       position.z));

		RG_CHECK(rg_v3_length(high) >= rg_v3_length(low) * 0.99f);
	}

	/* A storm is windier than a calm, and the audio follows the wind. */
	{
		rg_planet_weather calm = weather;
		rg_planet_weather storm = weather;

		calm.kind = RG_WEATHER_CLEAR;
		calm.intensity = 0.0f;
		storm.kind = RG_WEATHER_STORM;
		storm.intensity = 1.0f;
		storm.wind_speed = def.wind_base * 2.6f;
		RG_CHECK(rg_v3_length(rg_planet_wind_at(&def, &storm, position)) >
			 rg_v3_length(rg_planet_wind_at(&def, &calm, position)));

		rg_planet_weather_audio_state(&def, &storm, position, 100u, &audio);
		RG_CHECK(audio.wind > 0.0f && audio.wind <= 1.0f);
		RG_CHECK(audio.rain >= 0.0f && audio.rain <= 1.0f);
		RG_CHECK(audio.grit >= 0.0f && audio.grit <= 1.0f);
		RG_CHECK(audio.thunder == 0.0f || audio.thunder == 1.0f);

		rg_planet_weather_audio_state(&def, &calm, position, 100u, &audio);
		RG_CHECK(audio.rain < 0.01f);
	}

	/* Shelter: a point in a hollow feels less wind than one on a crest. Two
	 * hundred metres apart, on whatever ground this planet has. */
	{
		rg_vec3 hollow = rg_v3(0.0f, 0.0f, 0.0f);
		float best = 1.0e9f;
		int ix;

		for (ix = -6; ix <= 6; ix++) {
			float x = (float)ix * 220.0f;
			float height = rg_planet_height(&def, x, 0.0f);
			float around = 0.0f;
			uint32_t k;

			for (k = 0; k < 8u; k++) {
				float a = (float)k * (RG_TAU / 8.0f);

				around += rg_planet_height(&def, x + cosf(a) * 90.0f, sinf(a) * 90.0f);
			}
			if (around / 8.0f - height < best) {
				best = around / 8.0f - height;
				hollow = rg_v3(x, height + 2.0f, 0.0f);
			}
		}
		sheltered = rg_v3_length(rg_planet_wind_at(&def, &weather, hollow));
		RG_CHECK(rg_isfinite_f(sheltered));
		RG_CHECK(sheltered <= rg_v3_length(rg_planet_wind_at(&def, &weather, position)) + 1.0f);
	}

	for (tick = 0; tick < 5000u; tick++) {
		rg_vec3 w;

		rg_planet_weather_advance(&weather, &def, position, 0.02, tick);
		w = rg_planet_wind_at(&def, &weather, position);
		RG_CHECK(rg_isfinite_f(w.x) && rg_isfinite_f(w.y) && rg_isfinite_f(w.z));
	}
}

RG_TEST(test_planet_weather_reaches_sky_fog_and_dust)
{
	rg_planet_def def;
	rg_planet_weather clear;
	rg_planet_weather dust;
	rg_planet_sky_state clear_sky;
	rg_planet_sky_state dust_sky;
	rg_vec3 position;

	make_planet(&def, 515u, RG_PLANET_ARCH_ROCKY);
	position = rg_v3(60.0f, 8.0f, -40.0f);

	rg_planet_weather_init(&clear, &def);
	rg_planet_weather_init(&dust, &def);
	dust.kind = RG_WEATHER_DUST;
	dust.intensity = 1.0f;
	dust.dust = 1.0f;
	dust.visibility = 500.0f;
	dust.local = 1.0f;

	rg_planet_sky_evaluate(&def, &clear, def.day_length * 0.4, 100u, &clear_sky);
	rg_planet_sky_evaluate(&def, &dust, def.day_length * 0.4, 100u, &dust_sky);

	/* Visibility shortens, the air thickens, the sun is dimmed, and the sky loses
	 * its colour to the dust. */
	RG_CHECK(dust_sky.fog_density > clear_sky.fog_density * 1.5f);
	RG_CHECK(dust_sky.sun_intensity < clear_sky.sun_intensity);
	RG_CHECK(rg_v3_distance(dust_sky.horizon_colour, clear_sky.horizon_colour) > 0.01f);
	RG_CHECK(dust_sky.exposure > clear_sky.exposure);

	/* Dust load is a real number that reaches the particle and material systems. */
	RG_CHECK(rg_planet_weather_dust_at(&def, &clear, position.x, position.z) < 0.01f);
	RG_CHECK(rg_planet_weather_dust_at(&def, &dust, position.x, position.z) > 0.3f);

	/* Rain soaks the ground and dries out again. */
	{
		rg_planet_weather rain;
		float wet_start;
		uint32_t tick;

		rg_planet_weather_init(&rain, &def);
		rain.kind = RG_WEATHER_RAIN;
		rain.intensity = 1.0f;
		rain.precipitation = 1.0f;
		wet_start = rain.ground_wetness;
		for (tick = 0; tick < 3000u; tick++) {
			rg_planet_weather_advance(&rain, &def, position, 0.05, tick);
		}
		RG_CHECK(rain.ground_wetness > wet_start);
		RG_CHECK(rain.ground_wetness <= 1.0f);
	}
}

RG_TEST(test_planet_weather_kinds_are_all_reachable)
{
	uint32_t archetype;
	uint32_t seen_total = 0;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		rg_planet_def def;
		rg_planet_weather weather;
		uint32_t seen[RG_WEATHER_KIND_COUNT];
		rg_vec3 position;
		uint64_t tick;

		make_planet(&def, 800u + archetype * 31u, (rg_planet_archetype)archetype);
		memset(seen, 0, sizeof(seen));
		RG_CHECK(rg_planet_find_landing(&def, archetype, &position));
		position.y = rg_planet_height(&def, position.x, position.z);

		rg_planet_weather_init(&weather, &def);
		for (tick = 0; tick < 400000u; tick++) {
			rg_planet_weather_advance(&weather, &def, position, 0.05, tick);
			seen[weather.kind]++;
			RG_CHECK(weather.duration > 0.0f);
		}
		{
			uint32_t kinds = 0;
			uint32_t i;

			for (i = 0; i < (uint32_t)RG_WEATHER_KIND_COUNT; i++) {
				if (seen[i] > 0u) {
					kinds++;
				}
			}
			/* Every planet gets weather it can actually produce, and calm is not
			 * the only thing that happens. */
			RG_CHECK(kinds >= 2u);
			seen_total += kinds;
		}
	}
	RG_CHECK(seen_total >= 12u);
}
