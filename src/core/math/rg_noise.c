#include "rg_noise.h"

#include <math.h>

/* Hash-based noise: every value is derived from (coordinate, seed) with integer
 * mixing, so there is no permutation table to initialise, no state to synchronise
 * and nothing to go wrong when two threads sample the same planet at once. */

static uint64_t rg_mix64(uint64_t z)
{
	z += 0x9E3779B97F4A7C15ull;
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return z ^ (z >> 31);
}

uint32_t rg_hash_u32(uint32_t x)
{
	return (uint32_t)(rg_mix64(x) >> 32);
}

uint64_t rg_hash_u64(uint64_t x)
{
	return rg_mix64(x);
}

uint64_t rg_hash_bytes(const void *data, size_t size)
{
	const unsigned char *bytes = (const unsigned char *)data;
	uint64_t hash = 0xCBF29CE484222325ull;
	size_t i;

	for (i = 0; i < size; i++) {
		hash ^= (uint64_t)bytes[i];
		hash *= 0x100000001B3ull;
	}
	return hash;
}

/* Lattice coordinates arrive as floats but must be integral here; anything the
   caller did to make them huge or NaN collapses to zero rather than to UB. */
static int32_t rg_lattice_index(float value)
{
	if (!(value > -2147483520.0f && value < 2147483520.0f)) {
		return 0;
	}
	return (int32_t)value;
}

static float rg_hash_to_unit_seeded(int32_t x, int32_t y, uint32_t seed)
{
	uint64_t key = ((uint64_t)(uint32_t)x << 32) | (uint32_t)y;
	uint64_t hash = rg_mix64(key ^ ((uint64_t)seed << 40));

	return (float)(hash >> 40) * (1.0f / 16777216.0f);
}

/* Three independent 64-bit products before the mix: cheap, and it decorrelates
   the axes enough that neighbouring cells never repeat a value. */
static float rg_hash_to_unit_seeded3(int32_t x, int32_t y, int32_t z, uint32_t seed)
{
	uint64_t key = (uint64_t)(uint32_t)x * 0x9E3779B97F4A7C15ull;
	uint64_t hash;

	key ^= (uint64_t)(uint32_t)y * 0xC2B2AE3D27D4EB4Full;
	key ^= (uint64_t)(uint32_t)z * 0x165667B19E3779F9ull;
	key ^= (uint64_t)seed * 0x85EBCA77C2B2AE63ull;
	hash = rg_mix64(key);
	return (float)(hash >> 40) * (1.0f / 16777216.0f);
}

float rg_hash_to_unit(float x, float y)
{
	return rg_hash_to_unit_seeded(rg_lattice_index(x), rg_lattice_index(y), 0u);
}

float rg_hash_to_unit3(float x, float y, float z)
{
	return rg_hash_to_unit_seeded3(rg_lattice_index(x), rg_lattice_index(y), rg_lattice_index(z),
				       0u);
}

/* --- lattice helpers --- */

static int32_t rg_wrap_index(int32_t index, int32_t period)
{
	if (period <= 0) {
		return index;
	}
	index %= period;
	if (index < 0) {
		index += period;
	}
	return index;
}

static float rg_fade(float t)
{
	return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

static float rg_lerp_float(float a, float b, float t)
{
	return a + (b - a) * t;
}

/* --- value noise --- */

static float rg_value2(float x, float y, uint32_t seed, int32_t period)
{
	float fx = floorf(x);
	float fy = floorf(y);
	float tx = rg_fade(x - fx);
	float ty = rg_fade(y - fy);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	int32_t x0 = rg_wrap_index(ix, period);
	int32_t x1 = rg_wrap_index(ix + 1, period);
	int32_t y0 = rg_wrap_index(iy, period);
	int32_t y1 = rg_wrap_index(iy + 1, period);
	float c00 = rg_hash_to_unit_seeded(x0, y0, seed);
	float c10 = rg_hash_to_unit_seeded(x1, y0, seed);
	float c01 = rg_hash_to_unit_seeded(x0, y1, seed);
	float c11 = rg_hash_to_unit_seeded(x1, y1, seed);

	return rg_lerp_float(rg_lerp_float(c00, c10, tx), rg_lerp_float(c01, c11, tx), ty);
}

static float rg_value3(float x, float y, float z, uint32_t seed)
{
	float fx = floorf(x);
	float fy = floorf(y);
	float fz = floorf(z);
	float tx = rg_fade(x - fx);
	float ty = rg_fade(y - fy);
	float tz = rg_fade(z - fz);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	int32_t iz = rg_lattice_index(fz);
	float c000 = rg_hash_to_unit_seeded3(ix, iy, iz, seed);
	float c100 = rg_hash_to_unit_seeded3(ix + 1, iy, iz, seed);
	float c010 = rg_hash_to_unit_seeded3(ix, iy + 1, iz, seed);
	float c110 = rg_hash_to_unit_seeded3(ix + 1, iy + 1, iz, seed);
	float c001 = rg_hash_to_unit_seeded3(ix, iy, iz + 1, seed);
	float c101 = rg_hash_to_unit_seeded3(ix + 1, iy, iz + 1, seed);
	float c011 = rg_hash_to_unit_seeded3(ix, iy + 1, iz + 1, seed);
	float c111 = rg_hash_to_unit_seeded3(ix + 1, iy + 1, iz + 1, seed);
	float lower = rg_lerp_float(rg_lerp_float(c000, c100, tx),
				    rg_lerp_float(c010, c110, tx), ty);
	float upper = rg_lerp_float(rg_lerp_float(c001, c101, tx),
				    rg_lerp_float(c011, c111, tx), ty);

	return rg_lerp_float(lower, upper, tz);
}

float rg_noise2(float x, float y, uint32_t seed)
{
	return rg_value2(x, y, seed, 0);
}

float rg_noise3(float x, float y, float z, uint32_t seed)
{
	return rg_value3(x, y, z, seed);
}

/* --- gradient noise --- */

/* Unit gradients: eight directions in 2D, the twelve cube edges in 3D. Choosing
   from a fixed set keeps the result cheap and the amplitude bound provable. */
static const float RG_GRAD2[8][2] = {
	{ 1.0f, 0.0f },	 { -1.0f, 0.0f }, { 0.0f, 1.0f },	 { 0.0f, -1.0f },
	{ 0.70710678f, 0.70710678f },	{ -0.70710678f, 0.70710678f },
	{ 0.70710678f, -0.70710678f }, { -0.70710678f, -0.70710678f }
};

static const float RG_GRAD3[12][3] = {
	{ 1.0f, 1.0f, 0.0f },  { -1.0f, 1.0f, 0.0f }, { 1.0f, -1.0f, 0.0f },
	{ -1.0f, -1.0f, 0.0f }, { 1.0f, 0.0f, 1.0f },  { -1.0f, 0.0f, 1.0f },
	{ 1.0f, 0.0f, -1.0f },  { -1.0f, 0.0f, -1.0f }, { 0.0f, 1.0f, 1.0f },
	{ 0.0f, -1.0f, 1.0f },  { 0.0f, 1.0f, -1.0f },  { 0.0f, -1.0f, -1.0f }
};

static float rg_grad2_dot(int32_t ix, int32_t iy, uint32_t seed, float dx, float dy)
{
	uint32_t hash = rg_hash_u32(((uint32_t)ix * 0x9E3779B1u) ^ ((uint32_t)iy * 0x85EBCA77u) ^
				    (seed * 0xC2B2AE3Du));
	const float *gradient = RG_GRAD2[hash & 7u];

	return gradient[0] * dx + gradient[1] * dy;
}

/* Bound of the interpolated 2D sum with unit gradients is 1/sqrt(2); the scale
   below maps it onto [-1, 1]. */
#define RG_GRAD2_SCALE 1.41421356f
/* Same idea for the cube-edge set, whose bound is sqrt(3)/2. */
#define RG_GRAD3_SCALE 1.15470054f

static float rg_gradient2_impl(float x, float y, uint32_t seed, int32_t period)
{
	float fx = floorf(x);
	float fy = floorf(y);
	float dx = x - fx;
	float dy = y - fy;
	float u = rg_fade(dx);
	float v = rg_fade(dy);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	int32_t x0 = rg_wrap_index(ix, period);
	int32_t x1 = rg_wrap_index(ix + 1, period);
	int32_t y0 = rg_wrap_index(iy, period);
	int32_t y1 = rg_wrap_index(iy + 1, period);
	float n00 = rg_grad2_dot(x0, y0, seed, dx, dy);
	float n10 = rg_grad2_dot(x1, y0, seed, dx - 1.0f, dy);
	float n01 = rg_grad2_dot(x0, y1, seed, dx, dy - 1.0f);
	float n11 = rg_grad2_dot(x1, y1, seed, dx - 1.0f, dy - 1.0f);
	float value = rg_lerp_float(rg_lerp_float(n00, n10, u), rg_lerp_float(n01, n11, u), v) *
		      RG_GRAD2_SCALE;

	if (value > 1.0f) {
		return 1.0f;
	}
	if (value < -1.0f) {
		return -1.0f;
	}
	return value;
}

static float rg_grad3_dot(int32_t ix, int32_t iy, int32_t iz, uint32_t seed, float dx, float dy,
			  float dz)
{
	uint64_t key = (uint64_t)(uint32_t)ix * 0x9E3779B97F4A7C15ull;
	uint32_t hash;
	const float *gradient;

	key ^= (uint64_t)(uint32_t)iy * 0xC2B2AE3D27D4EB4Full;
	key ^= (uint64_t)(uint32_t)iz * 0x165667B19E3779F9ull;
	key ^= (uint64_t)seed * 0x85EBCA77C2B2AE63ull;
	hash = (uint32_t)(rg_mix64(key) >> 32);
	gradient = RG_GRAD3[hash % 12u];

	return gradient[0] * dx + gradient[1] * dy + gradient[2] * dz;
}

float rg_gradient2(float x, float y, uint32_t seed)
{
	return rg_gradient2_impl(x, y, seed, 0);
}

float rg_gradient3(float x, float y, float z, uint32_t seed)
{
	float fx = floorf(x);
	float fy = floorf(y);
	float fz = floorf(z);
	float dx = x - fx;
	float dy = y - fy;
	float dz = z - fz;
	float u = rg_fade(dx);
	float v = rg_fade(dy);
	float w = rg_fade(dz);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	int32_t iz = rg_lattice_index(fz);
	float n000 = rg_grad3_dot(ix, iy, iz, seed, dx, dy, dz);
	float n100 = rg_grad3_dot(ix + 1, iy, iz, seed, dx - 1.0f, dy, dz);
	float n010 = rg_grad3_dot(ix, iy + 1, iz, seed, dx, dy - 1.0f, dz);
	float n110 = rg_grad3_dot(ix + 1, iy + 1, iz, seed, dx - 1.0f, dy - 1.0f, dz);
	float n001 = rg_grad3_dot(ix, iy, iz + 1, seed, dx, dy, dz - 1.0f);
	float n101 = rg_grad3_dot(ix + 1, iy, iz + 1, seed, dx - 1.0f, dy, dz - 1.0f);
	float n011 = rg_grad3_dot(ix, iy + 1, iz + 1, seed, dx, dy - 1.0f, dz - 1.0f);
	float n111 = rg_grad3_dot(ix + 1, iy + 1, iz + 1, seed, dx - 1.0f, dy - 1.0f, dz - 1.0f);
	float lower = rg_lerp_float(rg_lerp_float(n000, n100, u), rg_lerp_float(n010, n110, u), v);
	float upper = rg_lerp_float(rg_lerp_float(n001, n101, u), rg_lerp_float(n011, n111, u), v);
	float value = rg_lerp_float(lower, upper, w) * RG_GRAD3_SCALE;

	if (value > 1.0f) {
		return 1.0f;
	}
	if (value < -1.0f) {
		return -1.0f;
	}
	return value;
}

/* --- fractal sums --- */

static void rg_fbm_normalise(rg_fbm_desc *desc)
{
	if (desc->octaves < 1) {
		desc->octaves = 1;
	}
	if (desc->octaves > 16) {
		desc->octaves = 16;
	}
	if (desc->lacunarity <= 0.0f) {
		desc->lacunarity = 2.0f;
	}
	if (!(desc->gain > 0.0f)) {
		desc->gain = 0.5f;
	}
	if (!(desc->frequency > 0.0f)) {
		desc->frequency = 1.0f;
	}
}

float rg_fbm2(rg_fbm_desc desc, float x, float y)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	int octave;

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;

	for (octave = 0; octave < desc.octaves; octave++) {
		sum += rg_gradient2(x * frequency, y * frequency, desc.seed) * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

float rg_fbm3(rg_fbm_desc desc, float x, float y, float z)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	int octave;

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;

	for (octave = 0; octave < desc.octaves; octave++) {
		sum += rg_gradient3(x * frequency, y * frequency, z * frequency, desc.seed) * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

float rg_ridged2(rg_fbm_desc desc, float x, float y)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	int octave;

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;

	for (octave = 0; octave < desc.octaves; octave++) {
		float noise = 1.0f - fabsf(rg_gradient2(x * frequency, y * frequency, desc.seed));

		/* Squaring sharpens the ridge and flattens the valleys, which is what
		   makes mountain chains read as chains rather than as bumps. */
		sum += noise * noise * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

float rg_ridged3(rg_fbm_desc desc, float x, float y, float z)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	int octave;

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;

	for (octave = 0; octave < desc.octaves; octave++) {
		float noise =
			1.0f - fabsf(rg_gradient3(x * frequency, y * frequency, z * frequency,
						  desc.seed));

		sum += noise * noise * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

float rg_billow2(rg_fbm_desc desc, float x, float y)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	int octave;

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;

	for (octave = 0; octave < desc.octaves; octave++) {
		sum += fabsf(rg_gradient2(x * frequency, y * frequency, desc.seed)) * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

/* --- cellular noise --- */

/* Jittered feature point of a cell, in cell units. The hash is taken per axis so
   the point never lands on the cell border and the three-by-three search below
   is always enough to find the nearest one. */
static void rg_feature_point(int32_t cx, int32_t cy, uint32_t seed, float *out_x, float *out_y)
{
	*out_x = 0.1f + 0.8f * rg_hash_to_unit_seeded(cx, cy, seed ^ 0x68e31da4u);
	*out_y = 0.1f + 0.8f * rg_hash_to_unit_seeded(cx, cy, seed ^ 0xb5297a4du);
}

float rg_worley2(float x, float y, uint32_t seed)
{
	float fx = floorf(x);
	float fy = floorf(y);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	float local_x = x - fx;
	float local_y = y - fy;
	float best = 8.0f;
	int offset_y;
	int offset_x;

	for (offset_y = -1; offset_y <= 1; offset_y++) {
		for (offset_x = -1; offset_x <= 1; offset_x++) {
			float point_x;
			float point_y;
			float dx;
			float dy;
			float distance_sq;

			rg_feature_point(ix + offset_x, iy + offset_y, seed, &point_x, &point_y);
			dx = (float)offset_x + point_x - local_x;
			dy = (float)offset_y + point_y - local_y;
			distance_sq = dx * dx + dy * dy;
			if (distance_sq < best) {
				best = distance_sq;
			}
		}
	}

	return sqrtf(best);
}

float rg_worley3(float x, float y, float z, uint32_t seed)
{
	float fx = floorf(x);
	float fy = floorf(y);
	float fz = floorf(z);
	int32_t ix = rg_lattice_index(fx);
	int32_t iy = rg_lattice_index(fy);
	int32_t iz = rg_lattice_index(fz);
	float local_x = x - fx;
	float local_y = y - fy;
	float local_z = z - fz;
	float best = 12.0f;
	int offset_z;
	int offset_y;
	int offset_x;

	for (offset_z = -1; offset_z <= 1; offset_z++) {
		for (offset_y = -1; offset_y <= 1; offset_y++) {
			for (offset_x = -1; offset_x <= 1; offset_x++) {
				int32_t cell_x = ix + offset_x;
				int32_t cell_y = iy + offset_y;
				int32_t cell_z = iz + offset_z;
				float point_x =
					0.1f + 0.8f * rg_hash_to_unit_seeded3(cell_x, cell_y, cell_z,
									      seed ^ 0x68e31da4u);
				float point_y =
					0.1f + 0.8f * rg_hash_to_unit_seeded3(cell_x, cell_y, cell_z,
									      seed ^ 0xb5297a4du);
				float point_z =
					0.1f + 0.8f * rg_hash_to_unit_seeded3(cell_x, cell_y, cell_z,
									      seed ^ 0x1b56c4e9u);
				float dx = (float)offset_x + point_x - local_x;
				float dy = (float)offset_y + point_y - local_y;
				float dz = (float)offset_z + point_z - local_z;
				float distance_sq = dx * dx + dy * dy + dz * dz;

				if (distance_sq < best) {
					best = distance_sq;
				}
			}
		}
	}

	return sqrtf(best);
}

/* --- tileable and warped variants --- */

float rg_tileable_fbm2(rg_fbm_desc desc, float x, float y, float period)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	float frequency;
	float lattice_period;
	int octave;

	if (!(period >= 1.0f)) {
		return rg_fbm2(desc, x, y);
	}

	rg_fbm_normalise(&desc);
	frequency = desc.frequency;
	/* The lattice wraps every `period` cells, and a cell spans 1/frequency in
	   input space, so the seamless input-space period is period / frequency: the
	   lattice period has to carry the frequency or only frequency 1 tiles. */
	lattice_period = floorf(period + 0.5f) * (frequency > 0.0f ? frequency : 1.0f);

	for (octave = 0; octave < desc.octaves; octave++) {
		int32_t wrap = (int32_t)floorf(lattice_period + 0.5f);

		if (wrap < 1) {
			wrap = 1;
		}
		sum += rg_gradient2_impl(x * frequency, y * frequency, desc.seed, wrap) * amplitude;
		total += amplitude;
		amplitude *= desc.gain;
		frequency *= desc.lacunarity;
		lattice_period *= desc.lacunarity;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

rg_vec2 rg_warp2(rg_fbm_desc desc, float x, float y, float strength)
{
	/* Two decorrelated fields so the offset is a swirl rather than a diagonal
	   push, which is what breaks the axis-aligned look of plain fBm. */
	float offset_x = rg_fbm2(desc, x, y);
	float offset_y = rg_fbm2(desc, x + 137.31f, y - 91.77f);

	return rg_v2(offset_x * strength, offset_y * strength);
}
