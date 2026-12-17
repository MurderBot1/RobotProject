#include "rg_asset.h"

#include "../core/math/rg_noise.h"

/* Terrain shape.
 *
 * The height is a pure function of (seed, x, z), never of a chunk, so borders
 * between chunks cannot crack: two neighbours evaluating the same world
 * coordinate get the same number. Physics and the mesh generator both call this
 * entry point, so the ground the character walks on is bit-identical to the
 * ground that gets drawn.
 */

/* Slightly off 2.0 so octave lattices never align into visible grids. */
#define RG_TERRAIN_LACUNARITY 2.03f
#define RG_TERRAIN_GAIN 0.52f
/* Warp folds run at half the base frequency, which bends whole slopes. */
#define RG_TERRAIN_WARP_SCALE 0.5f
#define RG_TERRAIN_MAX_OCTAVES 10
/* Wide enough that a 0.5 m triangle cannot flip the normal, narrow enough to
 * keep ridge lines crisp. */
#define RG_TERRAIN_NORMAL_STEP 0.5f
#define RG_TERRAIN_MIN_FREQUENCY 1e-5f

static int terrain_octaves(const rg_terrain_params *params)
{
	if (params->octaves < 1) {
		return 1;
	}
	if (params->octaves > RG_TERRAIN_MAX_OCTAVES) {
		return RG_TERRAIN_MAX_OCTAVES;
	}
	return params->octaves;
}

static rg_fbm_desc terrain_fbm(const rg_terrain_params *params, float frequency)
{
	rg_fbm_desc desc;

	desc.octaves = terrain_octaves(params);
	desc.frequency = frequency;
	desc.lacunarity = RG_TERRAIN_LACUNARITY;
	desc.gain = RG_TERRAIN_GAIN;
	desc.seed = params->seed;
	return desc;
}

static float terrain_frequency(const rg_terrain_params *params)
{
	if (!(params->frequency > RG_TERRAIN_MIN_FREQUENCY)) {
		return 0.01f;
	}
	return params->frequency;
}

float rg_terrain_height(const rg_terrain_params *params, float x, float z)
{
	rg_fbm_desc desc;
	float noise_x;
	float noise_z;
	float base;
	float shaped;

	if (!params) {
		return 0.0f;
	}
	if (!rg_isfinite_f(x) || !rg_isfinite_f(z)) {
		return params->base_height;
	}

	desc = terrain_fbm(params, terrain_frequency(params));
	noise_x = x * desc.frequency;
	noise_z = z * desc.frequency;

	if (params->warp > 0.0f) {
		rg_fbm_desc warp_desc = terrain_fbm(params, desc.frequency * RG_TERRAIN_WARP_SCALE);
		rg_vec2 offset = rg_warp2(warp_desc, noise_x, noise_z, params->warp);
		noise_x += offset.x;
		noise_z += offset.y;
	}

	/* Base fBm is [-1, 1]; the ridged term is remapped from [0, 1] so the two
	 * can be mixed without a brightness step at the blend. */
	base = rg_fbm2(desc, noise_x, noise_z);
	shaped = base;
	if (params->ridged_mix > 0.0f) {
		float ridge = rg_ridged2(desc, noise_x, noise_z) * 2.0f - 1.0f;
		shaped = rg_lerp_f(base, ridge, rg_clamp01(params->ridged_mix));
	}

	return params->base_height + params->amplitude * shaped;
}

rg_vec3 rg_terrain_normal(const rg_terrain_params *params, float x, float z)
{
	const float step = RG_TERRAIN_NORMAL_STEP;
	float left;
	float right;
	float back;
	float front;
	float slope_x;
	float slope_z;

	left = rg_terrain_height(params, x - step, z);
	right = rg_terrain_height(params, x + step, z);
	back = rg_terrain_height(params, x, z - step);
	front = rg_terrain_height(params, x, z + step);

	slope_x = (right - left) / (2.0f * step);
	slope_z = (front - back) / (2.0f * step);

	return rg_v3_normalize(rg_v3(-slope_x, 1.0f, -slope_z));
}
