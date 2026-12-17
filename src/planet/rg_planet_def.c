#include "rg_planet.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Planet definitions. An archetype fixes the character of a world; the seed
 * perturbs every number inside a designed band and drives the noise fields, so two
 * planets of the same archetype are the same kind of world and nothing else about
 * them matches. Palettes are built in HSV and converted to linear light, because a
 * hue rotation that stays in a designed saturation/value band cannot produce mud,
 * which naive channel jitter does. */

typedef struct {
	float h; /* degrees */
	float s;
	float v;
} hsv;

/* One independently seeded scalar per field. Adding a field renumbers the
 * streams after it, which changes a seed's planet: acceptable, since a planet is
 * only promised to be reproducible by the build that generated it. */
enum {
	K_RADIUS = 1,
	K_GRAVITY,
	K_DAY,
	K_TILT,
	K_HUE,
	K_SAT,
	K_VAL,
	K_CONT_FREQ,
	K_CONT_AMP,
	K_CONT_BIAS,
	K_MTN_AMP,
	K_MTN_FREQ,
	K_MTN_SHARP,
	K_TECTONIC,
	K_CANYON_DEPTH,
	K_CANYON_FREQ,
	K_CANYON_WIDTH,
	K_TERRACE_STEP,
	K_TERRACE_STRENGTH,
	K_CRATER_DENSITY,
	K_CRATER_SCALE,
	K_ROUGH_AMP,
	K_ROUGH_FREQ,
	K_ROUGH_GAIN,
	K_DUNE_STRENGTH,
	K_DUNE_WAVELENGTH,
	K_TEMP_BASE,
	K_MOIST_BASE,
	K_TEMP_VARIANCE,
	K_MOIST_VARIANCE,
	K_VEG_DENSITY,
	K_VEG_HEIGHT,
	K_RAYLEIGH,
	K_MIE,
	K_SUN_HUE,
	K_SUN_INTENSITY,
	K_SUN_RADIUS,
	K_EXPOSURE,
	K_FOG,
	K_CLOUD,
	K_WIND,
	K_VOLATILITY,
	K_SEA,
	K_AURORA,
	K_ANCHOR_LAT
};

static float unit_of(uint32_t seed, uint32_t stream)
{
	uint64_t key = ((uint64_t)seed << 32) | (uint64_t)stream;

	return (float)(rg_hash_u64(key) >> 40) * (1.0f / 16777216.0f);
}

static float ranged(uint32_t seed, uint32_t stream, float lo, float hi)
{
	return lo + (hi - lo) * unit_of(seed, stream);
}

static float jitter(uint32_t seed, uint32_t stream, float base, float fraction)
{
	return base * (1.0f + (unit_of(seed, stream) * 2.0f - 1.0f) * fraction);
}

static float srgb_to_linear(float value)
{
	if (value <= 0.0f) {
		return 0.0f;
	}
	return powf(value, 2.2f);
}

static rg_vec3 hsv_to_linear(hsv colour)
{
	float hue = fmodf(colour.h, 360.0f);
	float c = colour.v * colour.s;
	float x;
	float m;
	int sector;

	if (hue < 0.0f) {
		hue += 360.0f;
	}
	x = c * (1.0f - fabsf(fmodf(hue / 60.0f, 2.0f) - 1.0f));
	sector = (int)(hue / 60.0f) % 6;
	m = colour.v - c;

	switch (sector) {
	case 0:
		return rg_v3(srgb_to_linear(c + m), srgb_to_linear(x + m), srgb_to_linear(m));
	case 1:
		return rg_v3(srgb_to_linear(x + m), srgb_to_linear(c + m), srgb_to_linear(m));
	case 2:
		return rg_v3(srgb_to_linear(m), srgb_to_linear(c + m), srgb_to_linear(x + m));
	case 3:
		return rg_v3(srgb_to_linear(m), srgb_to_linear(x + m), srgb_to_linear(c + m));
	case 4:
		return rg_v3(srgb_to_linear(x + m), srgb_to_linear(m), srgb_to_linear(c + m));
	default:
		return rg_v3(srgb_to_linear(c + m), srgb_to_linear(m), srgb_to_linear(x + m));
	}
}

/* The designed palette of an archetype before the seed touches it. */
typedef struct {
	hsv rock_deep;
	hsv rock_light;
	hsv soil;
	hsv dust;
	hsv salt;
	hsv flora_a;
	hsv flora_b;
	hsv ice;
	hsv water_shallow;
	hsv water_deep;
	hsv foam;
	hsv emissive;
	float emissive_strength;
	/* Atmosphere: relative per-channel scattering, a hue and a strength. */
	float rayleigh_strength;
	hsv rayleigh_tint;
	hsv mie_tint;
	hsv sun_tint;
	float cloud_coverage;
	hsv cloud_tint;
	float aurora;
	float star_brightness;
} palette_table;

static const palette_table palette_tables[RG_PLANET_ARCH_COUNT] = {
	/* ROCKY: ochre desert, banded sandstone mesas, thin blue-green sky. */
	{
		{ 26.0f, 0.26f, 0.30f }, /* rock_deep */
		{ 38.0f, 0.30f, 0.60f }, /* rock_light */
		{ 30.0f, 0.36f, 0.34f }, /* soil */
		{ 34.0f, 0.46f, 0.52f }, /* dust */
		{ 46.0f, 0.12f, 0.74f }, /* salt */
		{ 92.0f, 0.22f, 0.20f }, /* flora_a */
		{ 74.0f, 0.16f, 0.28f }, /* flora_b */
		{ 202.0f, 0.06f, 0.83f }, /* ice */
		{ 186.0f, 0.38f, 0.42f }, /* water_shallow */
		{ 206.0f, 0.62f, 0.16f }, /* water_deep */
		{ 40.0f, 0.08f, 0.80f },  /* foam */
		{ 22.0f, 0.90f, 0.95f },  /* emissive */
		0.0f,
		1.0f,
		{ 208.0f, 0.55f, 1.0f }, /* rayleigh: blue-heavy */
		{ 40.0f, 0.35f, 0.9f },  /* mie: warm dust */
		{ 42.0f, 0.22f, 1.0f },  /* sun */
		0.30f,
		{ 40.0f, 0.10f, 0.92f },
		0.05f,
		0.85f,
	},
	/* VOLCANIC: near-black basalt, ember haze, lava standing as the sea. */
	{
		{ 228.0f, 0.10f, 0.13f },
		{ 20.0f, 0.26f, 0.32f },
		{ 12.0f, 0.22f, 0.20f },
		{ 16.0f, 0.38f, 0.28f },
		{ 34.0f, 0.16f, 0.56f },
		{ 300.0f, 0.30f, 0.26f },
		{ 268.0f, 0.22f, 0.34f },
		{ 200.0f, 0.05f, 0.70f },
		{ 22.0f, 0.80f, 0.42f },  /* shallow lava */
		{ 8.0f, 0.95f, 0.22f },   /* deep lava */
		{ 44.0f, 0.55f, 0.85f },  /* hot crust */
		{ 18.0f, 1.00f, 1.00f },
		3.2f,
		0.7f,
		{ 14.0f, 0.85f, 1.0f }, /* red-scattering atmosphere */
		{ 30.0f, 0.60f, 0.75f },
		{ 26.0f, 0.55f, 1.0f },
		0.62f,
		{ 20.0f, 0.45f, 0.30f },
		0.0f,
		0.15f,
	},
	/* GLACIAL: blue-white ice, cyan scattering, high albedo. */
	{
		{ 212.0f, 0.12f, 0.30f },
		{ 206.0f, 0.09f, 0.62f },
		{ 200.0f, 0.12f, 0.44f },
		{ 192.0f, 0.07f, 0.80f },
		{ 56.0f, 0.06f, 0.72f },
		{ 162.0f, 0.12f, 0.28f },
		{ 180.0f, 0.08f, 0.36f },
		{ 196.0f, 0.16f, 0.90f },
		{ 190.0f, 0.42f, 0.48f },
		{ 212.0f, 0.66f, 0.14f },
		{ 0.0f, 0.0f, 0.92f },
		{ 176.0f, 0.70f, 0.80f },
		0.4f,
		1.3f,
		{ 196.0f, 0.30f, 1.0f },
		{ 200.0f, 0.15f, 0.95f },
		{ 200.0f, 0.10f, 1.0f },
		0.36f,
		{ 200.0f, 0.06f, 0.95f },
		0.55f,
		0.25f,
	},
	/* FUNGAL: humid, spore haze, magenta and teal growths, green sky. */
	{
		{ 42.0f, 0.22f, 0.26f },
		{ 62.0f, 0.26f, 0.46f },
		{ 26.0f, 0.42f, 0.22f },
		{ 58.0f, 0.32f, 0.46f },
		{ 84.0f, 0.12f, 0.58f },
		{ 302.0f, 0.48f, 0.46f },
		{ 168.0f, 0.52f, 0.40f },
		{ 200.0f, 0.05f, 0.78f },
		{ 158.0f, 0.44f, 0.28f },
		{ 190.0f, 0.62f, 0.13f },
		{ 306.0f, 0.12f, 0.86f },
		{ 286.0f, 0.82f, 0.92f },
		1.6f,
		2.1f,
		{ 118.0f, 0.55f, 1.0f }, /* green-scattering air */
		{ 300.0f, 0.30f, 0.85f },
		{ 310.0f, 0.30f, 1.0f },
		0.58f,
		{ 282.0f, 0.22f, 0.72f },
		0.0f,
		0.40f,
	},
	/* CRYSTAL: prismatic violet dust, thin air, bright stars. */
	{
		{ 262.0f, 0.14f, 0.26f },
		{ 282.0f, 0.20f, 0.54f },
		{ 272.0f, 0.16f, 0.32f },
		{ 302.0f, 0.22f, 0.58f },
		{ 322.0f, 0.14f, 0.70f },
		{ 188.0f, 0.34f, 0.38f },
		{ 318.0f, 0.30f, 0.50f },
		{ 210.0f, 0.05f, 0.85f },
		{ 282.0f, 0.32f, 0.38f },
		{ 302.0f, 0.54f, 0.16f },
		{ 302.0f, 0.06f, 0.88f },
		{ 292.0f, 0.75f, 1.00f },
		2.6f,
		0.55f,
		{ 272.0f, 0.60f, 1.0f },
		{ 300.0f, 0.40f, 0.9f },
		{ 316.0f, 0.25f, 1.0f },
		0.18f,
		{ 300.0f, 0.15f, 0.85f },
		0.30f,
		0.95f,
	},
	/* OCEANIC: turquoise shallow seas, pale sand islands, humid haze. */
	{
		{ 32.0f, 0.20f, 0.44f },
		{ 46.0f, 0.26f, 0.66f },
		{ 36.0f, 0.30f, 0.44f },
		{ 42.0f, 0.34f, 0.70f },
		{ 0.0f, 0.05f, 0.86f },
		{ 112.0f, 0.36f, 0.32f },
		{ 96.0f, 0.24f, 0.44f },
		{ 200.0f, 0.04f, 0.88f },
		{ 172.0f, 0.52f, 0.56f },
		{ 202.0f, 0.76f, 0.18f },
		{ 0.0f, 0.0f, 0.95f },
		{ 30.0f, 0.80f, 0.90f },
		0.0f,
		1.0f,
		{ 200.0f, 0.60f, 1.0f },
		{ 30.0f, 0.30f, 0.95f },
		{ 44.0f, 0.20f, 1.0f },
		0.44f,
		{ 0.0f, 0.0f, 0.97f },
		0.0f,
		0.35f,
	},
};

/* Fills the shaping, climate and sky blocks of one archetype before jitter. */
static void apply_archetype(rg_planet_def *def)
{
	switch (def->archetype) {
	case RG_PLANET_ARCH_VOLCANIC:
		def->radius = 1.30e6f;
		def->sea_level = -120.0f;
		def->gravity = 11.2f;
		def->day_length = 42000.0;
		def->axial_tilt = 0.10f;
		def->continent_frequency = 1.0f / 1900.0f;
		def->continent_amplitude = 351.0f;
		def->continent_bias = 30.0f;
		def->mountain_amplitude = 416.0f;
		def->mountain_frequency = 1.0f / 1144.0f;
		def->mountain_sharpness = 2.6f;
		def->tectonic_scale = 1.0f / 3000.0f;
		def->canyon_depth = 56.0f;
		def->canyon_frequency = 1.0f / 300.0f;
		def->canyon_width = 0.62f;
		def->terrace_step = 6.0f;
		def->terrace_strength = 0.50f;
		def->crater_density = 0.80f;
		def->crater_scale = 420.0f;
		def->roughness_amplitude = 2.4f;
		def->roughness_frequency = 1.0f / 18.0f;
		def->roughness_gain = 0.58f;
		def->dune_strength = 0.12f;
		def->dune_wavelength = 40.0f;
		def->temperature_base = 0.74f;
		def->temperature_lapse = 0.45f;
		def->temperature_variance = 0.16f;
		def->moisture_base = 0.10f;
		def->moisture_variance = 0.16f;
		def->water_evaporation = 0.30f;
		def->vegetation_density = 0.0f;
		def->vegetation_height = 0.0f;
		def->growth_mask = 0u;
		def->weather_volatility = 0.85f;
		def->wind_base = 9.0f;
		def->dust_susceptibility = 0.55f;
		break;
	case RG_PLANET_ARCH_GLACIAL:
		def->radius = 2.60e6f;
		def->sea_level = -34.0f;
		def->gravity = 6.4f;
		def->day_length = 96000.0;
		def->axial_tilt = 0.41f;
		def->continent_frequency = 1.0f / 3000.0f;
		def->continent_amplitude = 202.5f;
		def->continent_bias = -10.0f;
		def->mountain_amplitude = 208.0f;
		def->mountain_frequency = 1.0f / 1716.0f;
		def->mountain_sharpness = 1.8f;
		def->tectonic_scale = 1.0f / 5200.0f;
		def->canyon_depth = 36.0f;
		def->canyon_frequency = 1.0f / 460.0f;
		def->canyon_width = 0.70f;
		def->terrace_step = 6.0f;
		def->terrace_strength = 0.35f;
		def->crater_density = 0.25f;
		def->crater_scale = 300.0f;
		def->roughness_amplitude = 1.1f;
		def->roughness_frequency = 1.0f / 30.0f;
		def->roughness_gain = 0.45f;
		def->dune_strength = 0.70f;
		def->dune_wavelength = 58.0f;
		def->temperature_base = 0.16f;
		def->temperature_lapse = 0.30f;
		def->temperature_variance = 0.12f;
		def->moisture_base = 0.58f;
		def->moisture_variance = 0.20f;
		def->water_evaporation = 0.10f;
		def->vegetation_density = 0.05f;
		def->vegetation_height = 0.9f;
		def->growth_mask = (1u << RG_GROWTH_TUFT) | (1u << RG_GROWTH_SHARD);
		def->weather_volatility = 0.70f;
		def->wind_base = 14.0f;
		def->dust_susceptibility = 0.65f;
		break;
	case RG_PLANET_ARCH_FUNGAL:
		def->radius = 1.60e6f;
		def->sea_level = 26.0f;
		def->gravity = 8.6f;
		def->day_length = 51000.0;
		def->axial_tilt = 0.22f;
		def->continent_frequency = 1.0f / 2600.0f;
		def->continent_amplitude = 243.0f;
		def->continent_bias = 0.0f;
		def->mountain_amplitude = 192.0f;
		def->mountain_frequency = 1.0f / 1980.0f;
		def->mountain_sharpness = 1.6f;
		def->tectonic_scale = 1.0f / 6000.0f;
		def->canyon_depth = 20.8f;
		def->canyon_frequency = 1.0f / 520.0f;
		def->canyon_width = 0.50f;
		def->terrace_step = 0.0f;
		def->terrace_strength = 0.0f;
		def->crater_density = 0.10f;
		def->crater_scale = 240.0f;
		def->roughness_amplitude = 2.2f;
		def->roughness_frequency = 1.0f / 14.0f;
		def->roughness_gain = 0.55f;
		def->dune_strength = 0.05f;
		def->dune_wavelength = 22.0f;
		def->temperature_base = 0.66f;
		def->temperature_lapse = 0.22f;
		def->temperature_variance = 0.10f;
		def->moisture_base = 0.74f;
		def->moisture_variance = 0.16f;
		def->water_evaporation = 0.60f;
		def->vegetation_density = 1.0f;
		def->vegetation_height = 7.5f;
		def->growth_mask = (1u << RG_GROWTH_STALK) | (1u << RG_GROWTH_TUFT) |
				   (1u << RG_GROWTH_SHRUB);
		def->weather_volatility = 0.55f;
		def->wind_base = 3.0f;
		def->dust_susceptibility = 0.10f;
		break;
	case RG_PLANET_ARCH_CRYSTAL:
		def->radius = 1.10e6f;
		def->sea_level = -92.0f;
		def->gravity = 4.2f;
		def->day_length = 34000.0;
		def->axial_tilt = 0.55f;
		def->continent_frequency = 1.0f / 2200.0f;
		def->continent_amplitude = 216.0f;
		def->continent_bias = 20.0f;
		def->mountain_amplitude = 240.0f;
		def->mountain_frequency = 1.0f / 1408.0f;
		def->mountain_sharpness = 2.8f;
		def->tectonic_scale = 1.0f / 3400.0f;
		def->canyon_depth = 44.0f;
		def->canyon_frequency = 1.0f / 380.0f;
		def->canyon_width = 0.40f;
		def->terrace_step = 7.0f;
		def->terrace_strength = 0.45f;
		def->crater_density = 0.55f;
		def->crater_scale = 340.0f;
		def->roughness_amplitude = 1.4f;
		def->roughness_frequency = 1.0f / 22.0f;
		def->roughness_gain = 0.50f;
		def->dune_strength = 0.25f;
		def->dune_wavelength = 30.0f;
		def->temperature_base = 0.42f;
		def->temperature_lapse = 0.34f;
		def->temperature_variance = 0.14f;
		def->moisture_base = 0.18f;
		def->moisture_variance = 0.14f;
		def->water_evaporation = 0.20f;
		def->vegetation_density = 0.28f;
		def->vegetation_height = 3.2f;
		def->growth_mask = (1u << RG_GROWTH_SHARD) | (1u << RG_GROWTH_TUFT);
		def->weather_volatility = 0.45f;
		def->wind_base = 6.0f;
		def->dust_susceptibility = 0.40f;
		break;
	case RG_PLANET_ARCH_OCEANIC:
		def->radius = 2.20e6f;
		/* Water covers most of it, not all of it: an ocean world still has to land
		   something on, and a sea at the top of the relief leaves no shore. */
		def->sea_level = 6.0f;
		def->gravity = 9.4f;
		def->day_length = 74000.0;
		def->axial_tilt = 0.18f;
		def->continent_frequency = 1.0f / 3400.0f;
		def->continent_amplitude = 216.0f;
		def->continent_bias = -18.0f;
		def->mountain_amplitude = 208.0f;
		def->mountain_frequency = 1.0f / 1804.0f;
		def->mountain_sharpness = 1.8f;
		def->tectonic_scale = 1.0f / 4200.0f;
		def->canyon_depth = 16.0f;
		def->canyon_frequency = 1.0f / 560.0f;
		def->canyon_width = 0.75f;
		def->terrace_step = 6.0f;
		def->terrace_strength = 0.30f;
		def->crater_density = 0.15f;
		def->crater_scale = 280.0f;
		def->roughness_amplitude = 1.3f;
		def->roughness_frequency = 1.0f / 26.0f;
		def->roughness_gain = 0.48f;
		def->dune_strength = 0.50f;
		def->dune_wavelength = 18.0f;
		def->temperature_base = 0.76f;
		def->temperature_lapse = 0.18f;
		def->temperature_variance = 0.08f;
		def->moisture_base = 0.66f;
		def->moisture_variance = 0.12f;
		def->water_evaporation = 0.60f;
		def->vegetation_density = 0.55f;
		def->vegetation_height = 3.5f;
		def->growth_mask = (1u << RG_GROWTH_TUFT) | (1u << RG_GROWTH_SHRUB);
		def->weather_volatility = 0.50f;
		def->wind_base = 7.0f;
		def->dust_susceptibility = 0.25f;
		break;
	case RG_PLANET_ARCH_ROCKY:
	default:
		def->radius = 1.90e6f;
		def->sea_level = -58.0f;
		def->gravity = 7.8f;
		def->day_length = 61000.0;
		def->axial_tilt = 0.36f;
		def->continent_frequency = 1.0f / 2400.0f;
		def->continent_amplitude = 283.5f;
		def->continent_bias = 10.0f;
		def->mountain_amplitude = 256.0f;
		def->mountain_frequency = 1.0f / 1540.0f;
		def->mountain_sharpness = 2.2f;
		def->tectonic_scale = 1.0f / 5200.0f;
		def->canyon_depth = 28.8f;
		def->canyon_frequency = 1.0f / 420.0f;
		def->canyon_width = 0.45f;
		def->terrace_step = 5.0f;
		def->terrace_strength = 0.50f;
		def->crater_density = 0.35f;
		def->crater_scale = 260.0f;
		def->roughness_amplitude = 1.6f;
		def->roughness_frequency = 1.0f / 24.0f;
		def->roughness_gain = 0.52f;
		def->dune_strength = 0.35f;
		def->dune_wavelength = 26.0f;
		def->temperature_base = 0.62f;
		def->temperature_lapse = 0.35f;
		def->temperature_variance = 0.14f;
		def->moisture_base = 0.24f;
		def->moisture_variance = 0.22f;
		def->water_evaporation = 0.40f;
		def->vegetation_density = 0.14f;
		def->vegetation_height = 1.1f;
		def->growth_mask = (1u << RG_GROWTH_TUFT) | (1u << RG_GROWTH_SHRUB);
		def->weather_volatility = 0.60f;
		def->wind_base = 8.0f;
		def->dust_susceptibility = 0.70f;
		break;
	}
}

/* Biome envelopes per archetype. Each is (temperature, moisture) low/high with a
 * priority; a planet only populates the biomes its climate can reach, which is
 * what stops a glacial world growing fungal stalks. */
static void apply_biomes(rg_planet_def *def)
{
	uint32_t i;

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		def->biomes[i].temperature_low = 0.0f;
		def->biomes[i].temperature_high = 1.0f;
		def->biomes[i].moisture_low = 0.0f;
		def->biomes[i].moisture_high = 1.0f;
		def->biomes[i].weight = 0.0f;
		def->biomes[i].vegetation = 0.0f;
		def->biomes[i].roughness = 0.5f;
		def->biomes[i].specular = 0.1f;
	}

	switch (def->archetype) {
	case RG_PLANET_ARCH_VOLCANIC:
		def->biomes[RG_BIOME_BASALT] = (rg_planet_biome_rule){ 0.45f, 1.0f, 0.0f, 0.35f,
								       2.0f, 0.0f, 0.85f, 0.25f };
		def->biomes[RG_BIOME_REGOLITH] = (rg_planet_biome_rule){ 0.0f, 0.85f, 0.0f, 0.45f,
									 1.0f, 0.05f, 0.70f, 0.05f };
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.30f, 1.0f, 0.30f, 0.75f,
								     0.8f, 0.0f, 0.45f, 0.20f };
		def->biomes[RG_BIOME_MOSS] = (rg_planet_biome_rule){ 0.0f, 0.42f, 0.35f, 1.0f,
								     0.6f, 0.15f, 0.55f, 0.10f };
		break;
	case RG_PLANET_ARCH_GLACIAL:
		def->biomes[RG_BIOME_ICE] = (rg_planet_biome_rule){ 0.0f, 0.55f, 0.50f, 1.0f,
								    2.4f, 0.0f, 0.30f, 0.85f };
		def->biomes[RG_BIOME_REGOLITH] = (rg_planet_biome_rule){ 0.10f, 0.80f, 0.0f, 0.50f,
									 1.0f, 0.02f, 0.80f, 0.05f };
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.15f, 0.85f, 0.0f, 0.35f,
								     0.7f, 0.0f, 0.55f, 0.35f };
		def->biomes[RG_BIOME_MOSS] = (rg_planet_biome_rule){ 0.20f, 0.65f, 0.55f, 1.0f,
								     0.5f, 0.10f, 0.60f, 0.05f };
		break;
	case RG_PLANET_ARCH_FUNGAL:
		def->biomes[RG_BIOME_FUNGAL] = (rg_planet_biome_rule){ 0.42f, 1.0f, 0.68f, 1.0f,
								       2.2f, 1.0f, 0.55f, 0.15f };
		def->biomes[RG_BIOME_MOSS] = (rg_planet_biome_rule){ 0.15f, 0.72f, 0.20f, 0.95f,
								     1.6f, 0.60f, 0.60f, 0.05f };
		def->biomes[RG_BIOME_DUST] = (rg_planet_biome_rule){ 0.25f, 0.95f, 0.0f, 0.40f,
								     1.0f, 0.05f, 0.65f, 0.05f };
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.30f, 1.0f, 0.0f, 0.22f,
								     0.6f, 0.0f, 0.45f, 0.25f };
		break;
	case RG_PLANET_ARCH_CRYSTAL:
		def->biomes[RG_BIOME_CRYSTAL] = (rg_planet_biome_rule){ 0.30f, 1.0f, 0.0f, 0.55f,
									2.0f, 0.30f, 0.25f, 0.90f };
		def->biomes[RG_BIOME_REGOLITH] = (rg_planet_biome_rule){ 0.0f, 0.65f, 0.0f, 0.40f,
									 1.2f, 0.02f, 0.75f, 0.05f };
		def->biomes[RG_BIOME_DUST] = (rg_planet_biome_rule){ 0.15f, 1.0f, 0.0f, 0.30f,
								     0.9f, 0.0f, 0.70f, 0.10f };
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.25f, 1.0f, 0.30f, 0.70f,
								     0.7f, 0.0f, 0.40f, 0.40f };
		break;
	case RG_PLANET_ARCH_OCEANIC:
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.45f, 1.0f, 0.30f, 0.72f,
								     1.6f, 0.02f, 0.50f, 0.10f };
		def->biomes[RG_BIOME_MOSS] = (rg_planet_biome_rule){ 0.40f, 1.0f, 0.74f, 1.0f,
								     2.2f, 0.90f, 0.60f, 0.05f };
		def->biomes[RG_BIOME_DUST] = (rg_planet_biome_rule){ 0.45f, 1.0f, 0.0f, 0.40f,
								     1.0f, 0.05f, 0.65f, 0.05f };
		def->biomes[RG_BIOME_REGOLITH] = (rg_planet_biome_rule){ 0.0f, 0.70f, 0.0f, 1.0f,
									 0.8f, 0.05f, 0.80f, 0.05f };
		break;
	case RG_PLANET_ARCH_ROCKY:
	default:
		def->biomes[RG_BIOME_DUST] = (rg_planet_biome_rule){ 0.50f, 1.0f, 0.0f, 0.50f,
								    2.0f, 0.05f, 0.60f, 0.02f };
		def->biomes[RG_BIOME_REGOLITH] = (rg_planet_biome_rule){ 0.0f, 0.72f, 0.0f, 0.55f,
									 1.4f, 0.04f, 0.85f, 0.05f };
		def->biomes[RG_BIOME_SALT] = (rg_planet_biome_rule){ 0.45f, 1.0f, 0.45f, 0.80f,
								     0.8f, 0.0f, 0.40f, 0.25f };
		def->biomes[RG_BIOME_MOSS] = (rg_planet_biome_rule){ 0.0f, 0.50f, 0.35f, 1.0f,
								     1.0f, 0.35f, 0.55f, 0.02f };
		break;
	}
}

static void apply_palette(rg_planet_def *def, uint32_t seed)
{
	const palette_table *table = &palette_tables[def->archetype];
	float hue_shift = (unit_of(seed, K_HUE) * 2.0f - 1.0f) * 26.0f;
	float sat_shift = 1.0f + (unit_of(seed, K_SAT) * 2.0f - 1.0f) * 0.22f;
	float val_shift = 1.0f + (unit_of(seed, K_VAL) * 2.0f - 1.0f) * 0.18f;

	hsv scratch;
#define RG_PALETTE_ENTRY(field, source)                                                          \
	do {                                                                                     \
		scratch = (source);                                                              \
		scratch.h += hue_shift;                                                          \
		def->palette.field =                                                            \
			hsv_to_linear((hsv){ scratch.h, rg_clamp01(scratch.s * sat_shift),        \
					     rg_clamp01(scratch.v * val_shift) });                 \
	} while (0)

	RG_PALETTE_ENTRY(rock_deep, table->rock_deep);
	RG_PALETTE_ENTRY(rock_light, table->rock_light);
	RG_PALETTE_ENTRY(soil, table->soil);
	RG_PALETTE_ENTRY(dust, table->dust);
	RG_PALETTE_ENTRY(salt, table->salt);
	RG_PALETTE_ENTRY(flora_a, table->flora_a);
	RG_PALETTE_ENTRY(flora_b, table->flora_b);
	RG_PALETTE_ENTRY(ice, table->ice);
	RG_PALETTE_ENTRY(water_shallow, table->water_shallow);
	RG_PALETTE_ENTRY(water_deep, table->water_deep);
	RG_PALETTE_ENTRY(foam, table->foam);
	RG_PALETTE_ENTRY(emissive, table->emissive);
#undef RG_PALETTE_ENTRY

	def->palette.emissive_strength = table->emissive_strength;

	scratch = table->rayleigh_tint;
	scratch.h += hue_shift * 0.5f;
	{
		rg_vec3 tint = hsv_to_linear(scratch);
		float strength = jitter(seed, K_RAYLEIGH, 18.0e-6f * table->rayleigh_strength, 0.25f);
		float luma = rg_max_f(rg_max_f(tint.x, tint.y), rg_max_f(tint.z, 1.0e-4f));

		/* Normalise so the strongest channel carries `strength`: the tint decides
		   hue, the strength decides how thick the air is. */
		def->sky_rayleigh = rg_v3_scale(tint, strength / luma);
	}
	scratch = table->mie_tint;
	scratch.h += hue_shift * 0.4f;
	def->sky_mie = rg_v3_scale(hsv_to_linear(scratch), jitter(seed, K_MIE, 5.0e-6f, 0.30f));

	scratch = table->sun_tint;
	def->sun_colour = hsv_to_linear(scratch);
	def->sun_intensity = jitter(seed, K_SUN_INTENSITY, 14.0f, 0.12f);
	/* A sun low and close enough to read as a disc in the sky: 0.6 to 1.8 degrees of
	   angular radius is a big alien sun, and it is what makes a shadow's edge soft
	   rather than cut with a knife. */
	def->sun_angular_radius = jitter(seed, K_SUN_RADIUS, 0.021f, 0.30f);
	def->sky_rayleigh_height = 6200.0f;
	def->sky_mie_height = 1400.0f;
	def->sky_mie_g = 0.76f;
	def->sky_ambient = ranged(seed, K_MIE, 0.35f, 0.55f);
	def->sky_exposure = jitter(seed, K_EXPOSURE, 0.0f - (1.0f - def->temperature_base) * 0.8f, 0.15f);
	def->fog_density = jitter(seed, K_FOG, 1.0f / 2600.0f, 0.35f);
	def->fog_falloff = 1.0f / 900.0f;
	def->fog_colour = rg_v3_lerp(def->palette.dust, def->palette.rock_light, 0.35f);
	def->cloud_coverage = jitter(seed, K_CLOUD, table->cloud_coverage, 0.30f);
	def->cloud_altitude = ranged(seed, K_CLOUD, 1800.0f, 4200.0f);
	def->cloud_speed = ranged(seed, K_WIND, 3.0f, 14.0f);
	def->cloud_sharpness = ranged(seed, K_CLOUD, 0.35f, 0.75f);
	def->cloud_colour = hsv_to_linear(table->cloud_tint);
	def->star_brightness = table->star_brightness;
	def->aurora = jitter(seed, K_AURORA, table->aurora, 0.35f);
	def->horizon_haze = ranged(seed, K_FOG, 0.25f, 0.60f);
	def->anchor_latitude = ranged(seed, K_ANCHOR_LAT, -0.85f, 0.85f);
}

static void jitter_planet(rg_planet_def *def, uint32_t seed)
{
	def->radius = jitter(seed, K_RADIUS, def->radius, 0.18f);
	def->gravity = jitter(seed, K_GRAVITY, def->gravity, 0.12f);
	def->day_length = (double)jitter(seed, K_DAY, (float)def->day_length, 0.30f);
	def->axial_tilt = jitter(seed, K_TILT, def->axial_tilt, 0.35f);
	def->sea_level = jitter(seed, K_SEA, def->sea_level, 0.35f);

	def->continent_frequency = jitter(seed, K_CONT_FREQ, def->continent_frequency, 0.22f);
	def->continent_amplitude = jitter(seed, K_CONT_AMP, def->continent_amplitude, 0.28f);
	def->continent_bias = jitter(seed, K_CONT_BIAS, def->continent_bias, 0.60f);
	def->mountain_amplitude = jitter(seed, K_MTN_AMP, def->mountain_amplitude, 0.25f);
	def->mountain_frequency = jitter(seed, K_MTN_FREQ, def->mountain_frequency, 0.25f);
	def->mountain_sharpness = jitter(seed, K_MTN_SHARP, def->mountain_sharpness, 0.25f);
	def->tectonic_scale = jitter(seed, K_TECTONIC, def->tectonic_scale, 0.30f);
	def->canyon_depth = jitter(seed, K_CANYON_DEPTH, def->canyon_depth, 0.40f);
	def->canyon_frequency = jitter(seed, K_CANYON_FREQ, def->canyon_frequency, 0.25f);
	def->canyon_width = rg_clamp01(jitter(seed, K_CANYON_WIDTH, def->canyon_width, 0.30f));
	def->terrace_step = jitter(seed, K_TERRACE_STEP, def->terrace_step, 0.35f);
	def->terrace_strength = rg_clamp01(jitter(seed, K_TERRACE_STRENGTH, def->terrace_strength, 0.35f));
	def->crater_density = rg_clamp01(jitter(seed, K_CRATER_DENSITY, def->crater_density, 0.40f));
	def->crater_scale = jitter(seed, K_CRATER_SCALE, def->crater_scale, 0.30f);
	def->roughness_amplitude = jitter(seed, K_ROUGH_AMP, def->roughness_amplitude, 0.30f);
	def->roughness_frequency = jitter(seed, K_ROUGH_FREQ, def->roughness_frequency, 0.20f);
	def->roughness_gain = rg_clamp01(jitter(seed, K_ROUGH_GAIN, def->roughness_gain, 0.12f));
	def->dune_strength = rg_clamp01(jitter(seed, K_DUNE_STRENGTH, def->dune_strength, 0.40f));
	def->dune_wavelength = jitter(seed, K_DUNE_WAVELENGTH, def->dune_wavelength, 0.25f);

	def->temperature_base = rg_clamp01(jitter(seed, K_TEMP_BASE, def->temperature_base, 0.10f));
	def->temperature_variance = jitter(seed, K_TEMP_VARIANCE, def->temperature_variance, 0.30f);
	def->moisture_base = rg_clamp01(jitter(seed, K_MOIST_BASE, def->moisture_base, 0.12f));
	def->moisture_variance = jitter(seed, K_MOIST_VARIANCE, def->moisture_variance, 0.30f);
	def->vegetation_density = jitter(seed, K_VEG_DENSITY, def->vegetation_density, 0.35f);
	def->vegetation_height = jitter(seed, K_VEG_HEIGHT, def->vegetation_height, 0.30f);
	def->vegetation_colour_jitter = ranged(seed, K_VEG_DENSITY, 0.05f, 0.22f);

	def->weather_volatility = rg_clamp01(jitter(seed, K_VOLATILITY, def->weather_volatility, 0.30f));
	def->wind_base = jitter(seed, K_WIND, def->wind_base, 0.35f);
}

/* Names: consonant-vowel syllables plus a catalogue number, so a planet is
 * identifiable in a log or a HUD without a name file. */
static const char *const name_heads[] = { "Kar",  "Vel",  "Mor", "Tsan", "Ith", "Ora", "Zhe",
					  "Que",  "Ash",  "Nym", "Brul", "Sev", "Tal", "Xan",
					  "Yul",  "Ghar", "Dro", "Pell", "Ombr", "Keth" };
static const char *const name_tails[] = { "is",  "ar",  "eth", "on",  "ux",  "ara",
					  "ion", "esh", "ul",  "yn",  "ova", "ith" };
static const char *const name_roman[] = { "II", "III", "IV", "V", "VI", "VII", "VIII", "IX" };

static void make_name(char *out, size_t capacity, uint32_t seed)
{
	const char *head = name_heads[rg_hash_u64(seed ^ 0x51u) % (sizeof(name_heads) / sizeof(name_heads[0]))];
	const char *tail = name_tails[rg_hash_u64(seed ^ 0xA3u) % (sizeof(name_tails) / sizeof(name_tails[0]))];
	const char *roman =
		name_roman[rg_hash_u64(seed ^ 0x7Du) % (sizeof(name_roman) / sizeof(name_roman[0]))];

	(void)snprintf(out, capacity, "%s%s %s", head, tail, roman);
}

const char *rg_planet_archetype_name(rg_planet_archetype archetype)
{
	switch (archetype) {
	case RG_PLANET_ARCH_ROCKY:
		return "rocky";
	case RG_PLANET_ARCH_VOLCANIC:
		return "volcanic";
	case RG_PLANET_ARCH_GLACIAL:
		return "glacial";
	case RG_PLANET_ARCH_FUNGAL:
		return "fungal";
	case RG_PLANET_ARCH_CRYSTAL:
		return "crystal";
	case RG_PLANET_ARCH_OCEANIC:
		return "oceanic";
	default:
		return "unknown";
	}
}

const char *rg_planet_biome_name(rg_planet_biome biome)
{
	switch (biome) {
	case RG_BIOME_REGOLITH:
		return "regolith";
	case RG_BIOME_DUST:
		return "dust";
	case RG_BIOME_SALT:
		return "salt";
	case RG_BIOME_BASALT:
		return "basalt";
	case RG_BIOME_MOSS:
		return "moss";
	case RG_BIOME_FUNGAL:
		return "fungal";
	case RG_BIOME_CRYSTAL:
		return "crystal";
	case RG_BIOME_ICE:
		return "ice";
	default:
		return "unknown";
	}
}

uint32_t rg_planet_seed_from_name(const char *name)
{
	if (!name || !name[0]) {
		return 1u;
	}
	return (uint32_t)rg_hash_bytes(name, strlen(name));
}

bool rg_planet_def_from_seed(rg_planet_def *def, uint32_t seed, rg_planet_archetype archetype)
{
	if (!def) {
		return false;
	}
	memset(def, 0, sizeof(*def));
	if ((uint32_t)archetype >= (uint32_t)RG_PLANET_ARCH_COUNT) {
		archetype = RG_PLANET_ARCH_ROCKY;
	}

	def->seed = seed;
	def->archetype = archetype;
	def->datum = 0.0f;

	apply_archetype(def);
	apply_biomes(def);
	apply_palette(def, seed);
	jitter_planet(def, seed);
	make_name(def->name, sizeof(def->name), seed);
	rg_planet_def_validate(def);

	/* One growth weight per kind: the mask decides which exist, these decide how
	   often each is chosen among those. */
	def->growth_weights[RG_GROWTH_TUFT] = 1.0f;
	def->growth_weights[RG_GROWTH_STALK] = ranged(seed, K_VEG_HEIGHT, 1.2f, 2.2f);
	def->growth_weights[RG_GROWTH_SHARD] = ranged(seed, K_VEG_DENSITY, 0.8f, 1.6f);
	def->growth_weights[RG_GROWTH_SHRUB] = ranged(seed, K_VEG_DENSITY + 7u, 0.6f, 1.4f);

	return true;
}

void rg_planet_def_validate(rg_planet_def *def)
{
	uint32_t i;

	if (!def) {
		return;
	}

	def->radius = rg_clamp_f(def->radius, 200.0e3f, 12.0e6f);
	def->day_length = (double)rg_clamp_f((float)def->day_length, 600.0f, 600000.0f);
	def->axial_tilt = rg_clamp_f(def->axial_tilt, -1.2f, 1.2f);
	def->gravity = rg_clamp_f(def->gravity, 0.5f, 30.0f);
	def->anchor_latitude = rg_clamp_f(def->anchor_latitude, -1.5f, 1.5f);
	def->sea_level = rg_clamp_f(def->sea_level, -4000.0f, 4000.0f);

	/* A frequency of zero would make a layer constant, a negative one meaningless. */
	def->continent_frequency = rg_max_f(def->continent_frequency, 1.0e-6f);
	def->mountain_frequency = rg_max_f(def->mountain_frequency, 1.0e-6f);
	def->tectonic_scale = rg_max_f(def->tectonic_scale, 1.0e-6f);
	def->canyon_frequency = rg_max_f(def->canyon_frequency, 1.0e-6f);
	def->roughness_frequency = rg_max_f(def->roughness_frequency, 1.0e-6f);
	def->dune_wavelength = rg_max_f(def->dune_wavelength, 0.5f);

	def->continent_amplitude = rg_max_f(def->continent_amplitude, 0.0f);
	def->mountain_amplitude = rg_max_f(def->mountain_amplitude, 0.0f);
	def->canyon_depth = rg_max_f(def->canyon_depth, 0.0f);
	def->terrace_step = rg_max_f(def->terrace_step, 0.0f);
	def->crater_scale = rg_max_f(def->crater_scale, 10.0f);
	def->roughness_amplitude = rg_max_f(def->roughness_amplitude, 0.0f);
	def->roughness_gain = rg_clamp_f(def->roughness_gain, 0.05f, 0.95f);
	def->terrace_strength = rg_clamp01(def->terrace_strength);
	def->crater_density = rg_clamp01(def->crater_density);
	def->dune_strength = rg_clamp01(def->dune_strength);
	def->mountain_sharpness = rg_clamp_f(def->mountain_sharpness, 0.5f, 6.0f);
	def->canyon_width = rg_clamp_f(def->canyon_width, 0.02f, 1.0f);
	def->temperature_base = rg_clamp01(def->temperature_base);
	def->temperature_variance = rg_clamp_f(def->temperature_variance, 0.0f, 0.6f);
	def->moisture_base = rg_clamp01(def->moisture_base);
	def->moisture_variance = rg_clamp_f(def->moisture_variance, 0.0f, 0.6f);
	def->vegetation_density = rg_clamp01(def->vegetation_density);
	def->vegetation_height = rg_max_f(def->vegetation_height, 0.0f);
	def->sky_rayleigh_height = rg_max_f(def->sky_rayleigh_height, 100.0f);
	def->sky_mie_height = rg_max_f(def->sky_mie_height, 100.0f);
	def->sky_mie_g = rg_clamp_f(def->sky_mie_g, 0.0f, 0.95f);
	def->fog_density = rg_max_f(def->fog_density, 0.0f);
	def->fog_falloff = rg_max_f(def->fog_falloff, 1.0e-6f);
	def->cloud_coverage = rg_clamp01(def->cloud_coverage);
	def->cloud_altitude = rg_max_f(def->cloud_altitude, 100.0f);
	def->cloud_speed = rg_max_f(def->cloud_speed, 0.0f);
	def->cloud_sharpness = rg_clamp01(def->cloud_sharpness);
	def->star_brightness = rg_clamp01(def->star_brightness);
	def->aurora = rg_clamp01(def->aurora);
	def->horizon_haze = rg_clamp01(def->horizon_haze);
	def->weather_volatility = rg_clamp01(def->weather_volatility);
	def->wind_base = rg_max_f(def->wind_base, 0.0f);
	def->dust_susceptibility = rg_clamp01(def->dust_susceptibility);
	def->sky_rayleigh.x = rg_max_f(def->sky_rayleigh.x, 0.0f);
	def->sky_rayleigh.y = rg_max_f(def->sky_rayleigh.y, 0.0f);
	def->sky_rayleigh.z = rg_max_f(def->sky_rayleigh.z, 0.0f);
	def->sky_mie.x = rg_max_f(def->sky_mie.x, 0.0f);
	def->sky_mie.y = rg_max_f(def->sky_mie.y, 0.0f);
	def->sky_mie.z = rg_max_f(def->sky_mie.z, 0.0f);
	def->growth_mask &= (1u << RG_GROWTH_KIND_COUNT) - 1u;

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		float low = rg_clamp01(def->biomes[i].temperature_low);
		float high = rg_clamp01(def->biomes[i].temperature_high);
		float m_low = rg_clamp01(def->biomes[i].moisture_low);
		float m_high = rg_clamp01(def->biomes[i].moisture_high);

		def->biomes[i].temperature_low = rg_min_f(low, high);
		def->biomes[i].temperature_high = rg_max_f(low, high);
		def->biomes[i].moisture_low = rg_min_f(m_low, m_high);
		def->biomes[i].moisture_high = rg_max_f(m_low, m_high);
		def->biomes[i].weight = rg_max_f(def->biomes[i].weight, 0.0f);
		def->biomes[i].vegetation = rg_clamp01(def->biomes[i].vegetation);
		def->biomes[i].roughness = rg_clamp01(def->biomes[i].roughness);
		def->biomes[i].specular = rg_clamp01(def->biomes[i].specular);
	}

	def->name[sizeof(def->name) - 1] = '\0';
}
