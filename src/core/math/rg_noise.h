#ifndef RG_CORE_NOISE_H
#define RG_CORE_NOISE_H

/* Deterministic procedural noise. This is the only source of randomness the
 * asset layer is allowed to use, so a seed plus a coordinate always produces the
 * same mesh, texture or terrain: planets are reproducible from a single number.
 *
 * Every function is pure, allocation-free, and safe to call from any thread.
 */

#include <stdint.h>

#include "rg_math.h"

/* SplitMix64 finalizer: turns any integer into a well-distributed 32-bit value. */
uint32_t rg_hash_u32(uint32_t x);
/* FNV-1a over a byte range, used for asset cache keys and shader names. */
uint64_t rg_hash_bytes(const void *data, size_t size);
uint64_t rg_hash_u64(uint64_t x);

/* Hash of a lattice point into [0, 1). */
float rg_hash_to_unit(float x, float y);
float rg_hash_to_unit3(float x, float y, float z);

/* Value noise in [0, 1), smooth (quintic) interpolation. */
float rg_noise2(float x, float y, uint32_t seed);
float rg_noise3(float x, float y, float z, uint32_t seed);
/* Smoothed gradient noise in [-1, 1]. */
float rg_gradient2(float x, float y, uint32_t seed);
float rg_gradient3(float x, float y, float z, uint32_t seed);

/* Fractal sums. lacunarity is the frequency step, gain the amplitude step. */
typedef struct {
	int octaves;
	float frequency;
	float lacunarity;
	float gain;
	uint32_t seed;
} rg_fbm_desc;

float rg_fbm2(rg_fbm_desc desc, float x, float y);
float rg_fbm3(rg_fbm_desc desc, float x, float y, float z);
/* Ridged multifractal in [0, 1]: the sharp ridges of mountains and canyon walls. */
float rg_ridged2(rg_fbm_desc desc, float x, float y);
float rg_ridged3(rg_fbm_desc desc, float x, float y, float z);
/* Billowy noise in [0, 1]: clouds and weathered rock. */
float rg_billow2(rg_fbm_desc desc, float x, float y);

/* Cellular (Worley) noise: distance to the nearest lattice feature point. */
float rg_worley2(float x, float y, uint32_t seed);
float rg_worley3(float x, float y, float z, uint32_t seed);

/* Tileable variants for textures: the lattice period keeps opposite edges seamless. */
float rg_tileable_fbm2(rg_fbm_desc desc, float x, float y, float period);

/* Domain warp: offsets a coordinate by noise before the next lookup. */
rg_vec2 rg_warp2(rg_fbm_desc desc, float x, float y, float strength);

#endif
