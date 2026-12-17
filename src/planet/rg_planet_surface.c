#include "rg_planet.h"

#include <math.h>

/* The planet's surface. One function, `rg_planet_sample_at`, is the entire
 * world: relief, curvature, climate, biome mix and everything the mesh builder and
 * the physics heightfield ask for. Both of those call it, which is the whole
 * reason they agree.
 *
 * Layers, coarse to fine, in the order they are summed:
 *   domain warp -> continents -> mountains -> canyons -> dunes -> craters
 *   -> terracing -> roughness -> curvature
 *
 * The budget is ~22 gradient-noise evaluations per sample. That is the cost model
 * the tests hold us to (tests/test_planet_surface.c measures it), because a chunk
 * is built from 4225 samples and the physics calls it per contact per sub-step. */

#define RG_SURFACE_EDGE 0.10f

typedef struct {
	rg_fbm_desc warp;
	rg_fbm_desc continent;
	rg_fbm_desc tectonic;
	rg_fbm_desc ridge;
	rg_fbm_desc canyon;
	rg_fbm_desc ripple;
	rg_fbm_desc rough;
	rg_fbm_desc rough_mask;
	rg_fbm_desc climate;
	rg_fbm_desc moisture;
	/* Planet constants, computed once per call rather than per sample. */
	float dune_cos;
	float dune_sin;
	float ridge_sharpness;
} layer_descs;

static float dune_angle(const rg_planet_def *def);

static rg_fbm_desc desc_make(int octaves, float frequency, float lacunarity, float gain, uint32_t seed)
{
	rg_fbm_desc desc;

	desc.octaves = octaves;
	desc.frequency = frequency;
	desc.lacunarity = lacunarity;
	desc.gain = gain;
	desc.seed = seed;

	return desc;
}

/* One desc block per sample, all derived from the planet's seed and shaping
 * parameters. Kept out of the planet definition so the definition stays the thing
 * a designer reads. */
static void layers_for(const rg_planet_def *def, layer_descs *out)
{
	uint32_t seed = def->seed;

	out->warp = desc_make(2, def->continent_frequency * 1.9f, 2.0f, 0.5f, seed ^ 0x11u);
	out->continent = desc_make(3, def->continent_frequency, 2.02f, 0.52f, seed ^ 0x23u);
	out->tectonic = desc_make(2, def->tectonic_scale, 2.11f, 0.55f, seed ^ 0x37u);
	out->ridge = desc_make(3, def->mountain_frequency, 2.05f, 0.50f, seed ^ 0x4Du);
	/* Two octaves, not three: the carve depth follows the distance to a ridge
	   crease, so a high-frequency octave turns a canyon wall into a step. */
	out->canyon = desc_make(2, def->canyon_frequency, 2.0f, 0.46f, seed ^ 0x5Fu);
	out->ripple = desc_make(2, 1.0f / (def->dune_wavelength * 2.3f), 2.0f, 0.5f, seed ^ 0x6Bu);
	out->rough = desc_make(3, def->roughness_frequency, 2.1f, def->roughness_gain, seed ^ 0x79u);
	out->rough_mask = desc_make(2, def->roughness_frequency * 0.22f, 2.0f, 0.5f, seed ^ 0x85u);
	out->climate = desc_make(2, 1.0f / 2300.0f, 2.0f, 0.5f, seed ^ 0x93u);
	out->moisture = desc_make(2, 1.0f / 1600.0f, 2.0f, 0.5f, seed ^ 0xA7u);
	out->dune_cos = cosf(dune_angle(def));
	out->dune_sin = sinf(dune_angle(def));
	out->ridge_sharpness = def->mountain_sharpness;
}

static float dune_angle(const rg_planet_def *def)
{
	return (float)(rg_hash_u64((uint64_t)def->seed ^ 0x1D2Eu) & 0xFFFu) *
	       (RG_TAU / 4096.0f);
}

static float crater_relief(const rg_planet_def *def, float x, float z)
{
	float cell;
	float cell_x;
	float cell_z;
	int32_t base_x;
	int32_t base_z;
	int32_t offset_z;
	int32_t offset_x;
	float sum = 0.0f;

	if (def->crater_density <= 0.0f) {
		return 0.0f;
	}

	cell = def->crater_scale;
	cell_x = x / cell;
	cell_z = z / cell;
	base_x = (int32_t)floorf(cell_x);
	base_z = (int32_t)floorf(cell_z);

	for (offset_z = -1; offset_z <= 1; offset_z++) {
		for (offset_x = -1; offset_x <= 1; offset_x++) {
			int32_t gx = base_x + offset_x;
			int32_t gz = base_z + offset_z;
			uint64_t hash = rg_hash_u64((((uint64_t)(uint32_t)gx << 32) ^ (uint64_t)(uint32_t)gz) ^
						    ((uint64_t)def->seed << 9));
			float gate;
			float centre_x;
			float centre_z;
			float radius;
			float depth;
			float dx;
			float dz;
			float distance_sq;
			float t;

			gate = (float)(hash & 0xFFFFu) * (1.0f / 65535.0f);
			if (gate > def->crater_density) {
				continue;
			}

			centre_x = ((float)gx + 0.18f + 0.64f * (float)((hash >> 16) & 0xFFu) * (1.0f / 255.0f)) * cell;
			centre_z = ((float)gz + 0.18f + 0.64f * (float)((hash >> 24) & 0xFFu) * (1.0f / 255.0f)) * cell;
			radius = cell * (0.30f + 0.55f * (float)((hash >> 32) & 0xFFu) * (1.0f / 255.0f));
			depth = radius * 0.22f;

			dx = x - centre_x;
			dz = z - centre_z;
			distance_sq = dx * dx + dz * dz;
			if (distance_sq > radius * radius * 1.44f) {
				continue;
			}

			t = sqrtf(distance_sq) / radius;
			if (t < 1.0f) {
				float bowl = 1.0f - t * t;

				/* Floor plus a raised rim: a crater that is only a bowl reads as a
				   dent, and the rim is what makes it read as an impact. */
				sum += -depth * bowl * bowl;
				sum += depth * 0.34f * rg_smoothstep_f(0.35f, 0.96f, t);
			} else if (t < 1.2f) {
				sum += depth * 0.34f * (1.0f - rg_smoothstep_f(1.0f, 1.2f, t));
			}
		}
	}

	return sum;
}

/* Base relief without curvature: what the surface would be if the planet were
 * flat. Split out because normals and the mesh need it several times per vertex
 * while the climate does not. */
static float base_relief(const rg_planet_def *def, const layer_descs *layers, float x, float z,
			 float *out_strata_phase)
{
	float offset_x;
	float offset_y;
	float wx;
	float wz;
	float continent;
	float land;
	float tectonic;
	float belt;
	float ridge;
	float mountains;
	float canyon_field;
	float canyon_distance;
	float carve;
	float base;
	float dune_len;
	float along;
	float dune;
	float phase;
	float rough_mask;
	float rough;
	float terraced;
	float total;

	{
		float warp_strength = def->continent_amplitude * 0.55f + 22.0f;
		rg_vec2 warp = rg_warp2(layers->warp, x, z, warp_strength);

		if (!rg_isfinite_f(warp.x) || !rg_isfinite_f(warp.y)) {
			warp = rg_v2(0.0f, 0.0f);
		}
		offset_x = warp.x;
		offset_y = warp.y;
	}
	wx = x + offset_x;
	wz = z + offset_y;

	/* Landmasses: a gentle bias toward plains, so hills are where mountains are
	   rather than everywhere. */
	continent = rg_fbm2(layers->continent, wx, wz);
	land = (continent * def->continent_amplitude) + def->continent_bias;

	/* Ranges form belts, not blankets: this mask decides where orogeny happened. */
	tectonic = rg_fbm2(layers->tectonic, wx + 3117.0f, wz - 1973.0f);
	/* A range is a belt, not a blanket: the mask is squared so orogeny is rare,
	   and most of a planet is plains and basins. A gentle mask puts mountains on
	   every square metre, which at mountain frequency is a corrugated sheet
	   rather than a landscape. */
	belt = rg_smoothstep_f(0.22f, 0.62f, tectonic);
	belt *= belt;
	ridge = rg_ridged2(layers->ridge, wx, wz);
	{
		/* Sharpness as a curve rather than a powf: r^2 for soft hills blending to
		   r^3 for knife ridges, which differs from r^sharpness by a couple of
		   percent of the field and saves a transcendental in a path the physics
		   runs per contact. */
		float r = rg_clamp01(ridge);
		float squared = r * r;
		float cubed = squared * r;
		float blend = rg_clamp01((layers->ridge_sharpness - 1.4f) * 0.55f);

		ridge = rg_lerp_f(squared, cubed, blend);
		if (layers->ridge_sharpness > 3.2f) {
			ridge *= squared;
		}
	}
	mountains = ridge * def->mountain_amplitude * belt;

	/* Canyons: carve along the crest of a second ridged field, tapered by how far
	   the ground stands above the water so a channel opens at the coast. */
	canyon_field = rg_ridged2(layers->canyon, wx + 811.0f, wz - 523.0f);
	canyon_distance = fabsf(canyon_field - 0.58f);
	/* A canyon is a channel, not a basin: carve only a narrow band either side of
	   the crest, or the whole planet becomes a mesh of cells with the ridges as
	   walls, which is what a wide carve does. */
	carve = 1.0f - rg_smoothstep_f(0.0f, def->canyon_width * 0.22f, canyon_distance);

	/* Squared: a canyon floor is rounded, and a V-shaped floor puts a corner in
	   the height field that a 0.5 m grid cannot follow. */
	carve *= carve;
	base = land + mountains;
	/* Canyons cut the plains; a canyon running along a ridge crest is a trench
	   with no catchment, and it is what turns a range into a mesh of cells. */
	canyon_distance = def->canyon_depth * carve * (1.0f - 0.75f * belt);
	if (def->sea_level > -1.0e5f) {
		float above = base - def->sea_level;
		float taper = rg_clamp01(above / 90.0f + 0.35f);

		canyon_distance *= taper;
	}
	base -= canyon_distance;

	/* Dunes: wind-aligned ripples, strongest on the open low ground near the sea
	   and on the fine-material biomes the ground palette already says are dusty. */
	dune_len = 0.0f;
	if (def->dune_strength > 0.0f) {
		float ca = layers->dune_cos;
		float sa = layers->dune_sin;
		float amplitude = def->dune_strength * (0.6f + 0.9f * def->roughness_amplitude);

		along = x * ca + z * sa;
		phase = along / def->dune_wavelength * RG_TAU;
		phase += rg_fbm2(layers->ripple, x, z) * 1.8f;
		dune = sinf(phase) * 0.5f + 0.5f;
		/* dune^1.7 as a polynomial: crest sharpening without the powf. */
		dune = dune * dune * (1.45f - 0.45f * dune);
		dune_len = amplitude * dune;
		if (def->sea_level > -1.0e5f) {
			dune_len *= rg_clamp01(1.0f - (base - def->sea_level) / 260.0f);
		}
		base += dune_len;
	}

	base += crater_relief(def, x, z);

	if (out_strata_phase) {
		float band_height = def->terrace_step > 0.01f ? def->terrace_step : 8.0f;
		float band = base / band_height;

		*out_strata_phase = band - floorf(band);
	}

	/* Terracing: benches of bedded rock, and only where the rock is bedded.
	   A planet terraced end to end is a contour map: every slope turns into
	   corduroy, which is what a broad sediment mask is for. Inside a bedded
	   province the profile holds flat for most of a band and then climbs a short
	   riser, which is the shape a sedimentary cliff actually has; outside it the
	   ground is soil over rock and stays smooth. */
	terraced = base;
	if (def->terrace_step > 0.01f && def->terrace_strength > 0.0f) {
		float bedded = rg_smoothstep_f(-0.18f, 0.34f,
					       rg_fbm2(layers->tectonic, x * 14.0f + 4211.0f,
						       z * 14.0f - 1777.0f));
		/* A ledge, not a staircase. Three things have to be true or a terraced
		   height reads as a machined topographic model: the relief a bench adds
		   must be a fraction of its step (so a slope is a slope with the odd lip
		   on it), the riser must be short (a lip, not a wave), and the bedding
		   plane must drift only gently, because a large warp smears the benches
		   into marbled contours. The fine banding a real cliff shows is the
		   material's job, not the height's. */
		float strength = def->terrace_strength * bedded * bedded * 0.20f;
		float band = base / def->terrace_step;
		float frac;
		float riser;

		if (strength > 0.002f) {
			band += rg_fbm2(layers->tectonic, x + 91.0f, z - 47.0f) * 0.35f;
			frac = band - floorf(band);
			riser = rg_smoothstep_f(0.88f, 0.97f, frac);
			terraced = (floorf(band) + riser) * def->terrace_step;
			terraced = rg_lerp_f(base, terraced, strength);
		}
	}

	/* Fine detail: four octaves that survive to a 0.5 m grid, masked so some
	   ground is dust-smooth and some is rubble. Without this the ground reads as
	   an inflated balloon up close at 1440p. */
	rough_mask = rg_fbm2(layers->rough_mask, x, z) * 0.5f + 0.5f;
	rough = rg_fbm2(layers->rough, x + 260.0f, z - 140.0f);
	rough *= def->roughness_amplitude * (0.45f + 0.55f * rg_clamp01(rough_mask));

	total = terraced + rough;

	return total;
}

static float curvature_drop_impl(const rg_planet_def *def, float x, float z)
{
	/* The obvious form, radius - sqrt(radius^2 - d^2), cancels catastrophically in
	   float and quantises the drop to 6 cm rings at a few kilometres. The
	   rationalised form has no cancellation and costs one extra multiply. */
	double radius = (double)def->radius;
	double distance_sq = (double)x * (double)x + (double)z * (double)z;
	double limit = radius * (double)RG_PLANET_CURVATURE_LIMIT;

	if (!(distance_sq < limit * limit)) {
		distance_sq = limit * limit;
	}

	return (float)(distance_sq / (radius + sqrt(radius * radius - distance_sq)));
}

float rg_planet_curvature_drop(const rg_planet_def *def, float x, float z)
{
	if (!def) {
		return 0.0f;
	}
	return curvature_drop_impl(def, x, z);
}

static float water_level_of(const rg_planet_def *def)
{
	return def->sea_level;
}

float rg_planet_water_height(const rg_planet_def *def, float x, float z)
{
	if (!def) {
		return 0.0f;
	}
	if (def->sea_level <= -1.0e5f) {
		/* A dry planet has no sheet to meet, and the header says so. */
		return -INFINITY;
	}
	return water_level_of(def) - curvature_drop_impl(def, x, z) + def->datum;
}

float rg_planet_horizon_distance(const rg_planet_def *def, float eye_height)
{
	float horizon;
	float limit;

	if (!def) {
		return 0.0f;
	}
	if (eye_height < 0.0f) {
		eye_height = 0.0f;
	}
	horizon = sqrtf(rg_max_f(2.0f * def->radius * eye_height + eye_height * eye_height, 0.0f));
	limit = def->radius * RG_PLANET_CURVATURE_LIMIT;

	return rg_min_f(horizon, limit);
}

static float soft_band(float value, float low, float high, float edge)
{
	float lower = 1.0f;
	float upper = 1.0f;

	if (low > 0.0005f) {
		lower = rg_smoothstep_f(low - edge, low + edge, value);
	}
	if (high < 0.9995f) {
		upper = 1.0f - rg_smoothstep_f(high - edge, high + edge, value);
	}

	return lower * upper;
}

void rg_planet_sample_at(const rg_planet_def *def, float x, float z, rg_planet_sample *out)
{
	layer_descs layers;
	float strata_phase = 0.0f;
	float displacement;
	float above_water;
	float water_depth;
	float temperature;
	float moisture;
	float climate_noise;
	float moisture_noise;
	float weight_sum = 0.0f;
	float vegetation = 0.0f;
	float rough_factor;
	uint32_t i;

	if (!def || !out) {
		return;
	}

	layers_for(def, &layers);
	displacement = base_relief(def, &layers, x, z, &strata_phase);

	water_depth = 0.0f;
	above_water = displacement - water_level_of(def);
	if (above_water < 0.0f) {
		water_depth = -above_water;
	}

	/* Climate. Altitude cools, standing water humidifies, and two low-frequency
	   fields keep the boundaries from looking like contour lines. */
	climate_noise = rg_fbm2(layers.climate, x, z);
	moisture_noise = rg_fbm2(layers.moisture, x + 700.0f, z - 300.0f);
	temperature = def->temperature_base - def->temperature_lapse * (rg_max_f(above_water, 0.0f) / 1000.0f);
	temperature += climate_noise * def->temperature_variance * 3.0f;
	temperature = rg_clamp01(temperature);

	moisture = def->moisture_base + moisture_noise * def->moisture_variance * 3.0f;
	{
		float shore = rg_clamp01(expf(-rg_max_f(above_water, 0.0f) / 140.0f));

		moisture += def->water_evaporation * shore * 0.35f;
	}
	moisture = rg_clamp01(moisture);

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		const rg_planet_biome_rule *rule = &def->biomes[i];
		float weight = 0.0f;

		if (rule->weight > 0.0f) {
			weight = rule->weight * soft_band(temperature, rule->temperature_low,
							  rule->temperature_high, RG_SURFACE_EDGE) *
				 soft_band(moisture, rule->moisture_low, rule->moisture_high,
						   RG_SURFACE_EDGE);
		}
		out->weights[i] = weight;
		weight_sum += weight;
	}

	if (weight_sum <= 1.0e-4f) {
		/* Outside every envelope: fall back to the closest envelope rather than
		   to an arbitrary biome, so the boundary stays continuous. */
		uint32_t best = RG_BIOME_REGOLITH;
		float best_distance = 1.0e9f;

		for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
			const rg_planet_biome_rule *rule = &def->biomes[i];
			float dt;
			float dm;
			float distance_sq;

			if (rule->weight <= 0.0f) {
				continue;
			}
			dt = temperature - rg_clamp_f(temperature, rule->temperature_low, rule->temperature_high);
			dm = moisture - rg_clamp_f(moisture, rule->moisture_low, rule->moisture_high);
			distance_sq = dt * dt + dm * dm;
			if (distance_sq < best_distance) {
				best_distance = distance_sq;
				best = i;
			}
		}
		for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
			out->weights[i] = 0.0f;
		}
		out->weights[best] = 1.0f;
		out->biome = best;
		weight_sum = 1.0f;
	} else {
		uint32_t dominant = 0;
		float dominant_weight = -1.0f;

		for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
			out->weights[i] /= weight_sum;
			if (out->weights[i] > dominant_weight) {
				dominant_weight = out->weights[i];
				dominant = i;
			}
		}
		out->biome = dominant;
	}

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		vegetation += out->weights[i] * def->biomes[i].vegetation;
	}
	vegetation *= def->vegetation_density;
	if (water_depth > 0.15f) {
		vegetation = 0.0f;
	}

	out->displacement = displacement;
	out->curvature = curvature_drop_impl(def, x, z);
	out->height = displacement - out->curvature + def->datum;
	out->water_depth = rg_max_f(water_depth - 0.0f, 0.0f);
	out->temperature = temperature;
	out->moisture = moisture;
	out->strata = strata_phase;
	out->vegetation = rg_clamp01(vegetation);

	/* Rock exposure: steep ground and high-relief ground show what is underneath
	   the loose material. */
	{
		/* Forward difference from the height already computed: three relief
		   evaluations per sample instead of five. The normal is still the normal
		   of this height field, which is what the mesh and the physics both use. */
		float eps = 0.5f;
		float grad_x = (base_relief(def, &layers, x + eps, z, NULL) - displacement) / eps;
		float grad_z = (base_relief(def, &layers, x, z + eps, NULL) - displacement) / eps;
		float slope = sqrtf(grad_x * grad_x + grad_z * grad_z);
		float normal_x = grad_x * -1.0f;
		float normal_z = grad_z * -1.0f;
		float length;

		out->slope = slope;
		normal_x -= x / rg_max_f(sqrtf(def->radius * def->radius - x * x - z * z), 1.0f);
		normal_z -= z / rg_max_f(sqrtf(def->radius * def->radius - x * x - z * z), 1.0f);
		length = sqrtf(normal_x * normal_x + 1.0f + normal_z * normal_z);
		out->normal = rg_v3(normal_x / length, 1.0f / length, normal_z / length);

		rough_factor = rg_clamp01(slope * 1.6f + 0.12f);
		out->rock = rough_factor;
		out->wetness = water_depth > 0.0f ? rg_clamp01(0.55f + water_depth * 0.45f)
						  : 0.55f * rg_clamp01(1.0f - above_water / 6.0f);
	}

	/* Vegetation thins on cliffs and where the wind scours the ground bare. */
	out->vegetation *= rg_clamp01(1.0f - out->slope * 0.85f);
	out->vegetation *= 0.35f + 0.65f * (1.0f - out->rock * 0.6f);
}

float rg_planet_height(const rg_planet_def *def, float x, float z)
{
	layer_descs layers;
	float displacement;

	if (!def) {
		return 0.0f;
	}
	layers_for(def, &layers);
	displacement = base_relief(def, &layers, x, z, NULL);

	return displacement - curvature_drop_impl(def, x, z) + def->datum;
}

rg_vec3 rg_planet_normal(const rg_planet_def *def, float x, float z)
{
	rg_planet_sample sample;

	if (!def) {
		return rg_v3(0.0f, 1.0f, 0.0f);
	}
	rg_planet_sample_at(def, x, z, &sample);

	return sample.normal;
}

/* Grid spacing of a chunk mesh at this level, and the height at a grid point. The
 * mesh builder places vertices on this world-aligned grid, so the interpolation
 * below reproduces exactly what is drawn. */
static float mesh_cell_size(uint32_t lod)
{
	float size = RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << (lod > RG_PLANET_MAX_LOD ? RG_PLANET_MAX_LOD : lod));

	return size / (float)RG_PLANET_CHUNK_QUADS;
}

float rg_planet_mesh_height(const rg_planet_def *def, uint32_t lod, float x, float z)
{
	float cell = mesh_cell_size(lod);
	float gx = x / cell;
	float gz = z / cell;
	float fx = floorf(gx);
	float fz = floorf(gz);
	float tx = gx - fx;
	float tz = gz - fz;
	float x0 = fx * cell;
	float z0 = fz * cell;
	float h00 = rg_planet_height(def, x0, z0);
	float h10 = rg_planet_height(def, x0 + cell, z0);
	float h01 = rg_planet_height(def, x0, z0 + cell);
	float h11 = rg_planet_height(def, x0 + cell, z0 + cell);

	/* The mesh splits each quad along the (0,0)-(1,1) diagonal. */
	if (tx + tz <= 1.0f) {
		return h00 + (h10 - h00) * tx + (h01 - h00) * tz;
	}
	return h11 + (h01 - h11) * (1.0f - tx) + (h10 - h11) * (1.0f - tz);
}

bool rg_planet_find_landing(const rg_planet_def *def, uint32_t salt, rg_vec3 *out_ground)
{
	layer_descs layers;
	float best_score = -1.0e9f;
	float best_x = 0.0f;
	float best_z = 0.0f;
	float best_height = 0.0f;
	int step_x;
	int step_z;
	int found = 0;

	if (!def || !out_ground) {
		return false;
	}
	layers_for(def, &layers);

	/* A jittered spiral over a 4 km square: deterministic in the salt, but not the
	   same spot on every mission. */
	for (step_z = -16; step_z <= 16; step_z++) {
		for (step_x = -16; step_x <= 16; step_x++) {
			float jitter_x = (float)(rg_hash_u64(((uint64_t)salt << 20) ^ (uint32_t)(step_x * 31 + step_z)) & 0x3FFu) /
					 1024.0f;
			float jitter_z = (float)(rg_hash_u64(((uint64_t)salt << 24) ^ (uint32_t)(step_z * 17 + step_x)) & 0x3FFu) /
					 1024.0f;
			float x = ((float)step_x + jitter_x) * 120.0f;
			float z = ((float)step_z + jitter_z) * 120.0f;
			float centre = base_relief(def, &layers, x, z, NULL);
			float above = centre - def->sea_level;
			float slope_x;
			float slope_z;
			float slope;
			float score;
			float eps = 0.6f;

			if (centre < def->sea_level + 1.5f) {
				continue;
			}

			/* The same stencil the sample reports a slope with, so a site this
			   search accepts is a site whose reported slope is gentle too. */
			slope_x = (base_relief(def, &layers, x + eps, z, NULL) - centre) / eps;
			slope_z = (base_relief(def, &layers, x, z + eps, NULL) - centre) / eps;
			slope = sqrtf(slope_x * slope_x + slope_z * slope_z);
			if (slope > 0.14f) {
				continue;
			}

			/* Flat, well above water, not on a knife-edge summit. */
			score = 1.0f / (slope + 0.02f) + rg_min_f(above, 120.0f) * 0.5f;
			if (above > 900.0f) {
				score -= (above - 900.0f) * 0.4f;
			}
			if (score > best_score) {
				best_score = score;
				best_x = x;
				best_z = z;
				best_height = centre;
				found = 1;
			}
		}
	}

	if (!found) {
		/* Nothing gentle in the search area: take the best ground above water
		   rather than refusing to start the mission. */
		for (step_z = -24; step_z <= 24 && !found; step_z++) {
			for (step_x = -24; step_x <= 24 && !found; step_x++) {
				float x = (float)step_x * 240.0f;
				float z = (float)step_z * 240.0f;
				float centre = base_relief(def, &layers, x, z, NULL);

				if (centre > def->sea_level + 0.5f) {
					best_x = x;
					best_z = z;
					best_height = centre;
					found = 1;
				}
			}
		}
	}
	if (!found) {
		return false;
	}
	out_ground->x = best_x;
	out_ground->z = best_z;
	out_ground->y = best_height - curvature_drop_impl(def, best_x, best_z) + def->datum;

	return true;
}
