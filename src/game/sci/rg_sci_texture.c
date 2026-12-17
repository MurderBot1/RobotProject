#include "rg_sci_texture.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "rg_noise.h"
#include "rg_sci_appearance.h"
#include "rg_sci_humanoid.h"

/* Every texel is a pure function of (u, v, seed, size), so the bake could be
 * split across jobs tomorrow without moving a byte, and two runs of the same
 * mission are identical by construction rather than by discipline.
 *
 * The set is authored in UV space, not pixel space: a pore is a fixed size on the
 * skin, so the field scales with the resolution and 2048 buys sharpness rather
 * than more pores. */

#define SCI_SRGB_LUT 1024
/* Three rows are neighbours for the Sobel pass, the fourth is the lookahead, so
 * a 2048 bake never needs a second full-image height buffer. */
#define SCI_ROW_COUNT 4
#define SCI_MIN_SIZE 256u
#define SCI_MAX_SIZE 2048u

/* One texel's worth of surface before encoding. Albedo is linear here; the
 * encode to sRGB happens at the write, which is the only place it is needed. */
typedef struct {
	float albedo_r;
	float albedo_g;
	float albedo_b;
	float height;
	float ao;
	float roughness;
	float metallic;
} sci_texel;

typedef struct {
	float skin_r;
	float skin_g;
	float skin_b;
	uint32_t seed;
	uint32_t size;
} sci_ctx;

typedef struct {
	sci_texel (*surface)(const sci_ctx *ctx, float u, float v);
	/* Height units per texel that give a 45 degree slope, tuned per set so a
	 * pore, a hair shaft and a brushed scratch all read at their real scale. */
	float normal_strength;
} sci_set_rule;

/* --- periodic noise ------------------------------------------------------- */

static int32_t wrap_cell(int32_t index, int32_t period)
{
	index %= period;
	return index < 0 ? index + period : index;
}

/* Lattice point to [0, 1). Mixing three products keeps neighbouring cells from
 * repeating a value along either axis. */
static float cell_unit(int32_t x, int32_t y, uint32_t seed)
{
	uint32_t hash = rg_hash_u32((uint32_t)x * 0x9E3779B1u ^ (uint32_t)y * 0x85EBCA77u ^
				    seed * 0xC2B2AE3Du);

	return (float)(hash >> 8) * (1.0f / 16777216.0f);
}

static float cell_fade(float t)
{
	return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

/* Value noise with independent lattice periods, wrapping on both axes. The
 * library's tileable fbm carries one frequency for both axes; hair strands at a
 * 60:1 stretch and brushed metal at 100:1 cannot be expressed with that, and a
 * stretched field still has to be seamless, so the anisotropic layers come from
 * this instead. */
static float noise_cells(float x, float y, int32_t cells_x, int32_t cells_y, uint32_t seed)
{
	float sx = x * (float)cells_x;
	float sy = y * (float)cells_y;
	float fx = floorf(sx);
	float fy = floorf(sy);
	float tx = cell_fade(sx - fx);
	float ty = cell_fade(sy - fy);
	int32_t ix = (int32_t)fx;
	int32_t iy = (int32_t)fy;
	int32_t x0 = wrap_cell(ix, cells_x);
	int32_t x1 = wrap_cell(ix + 1, cells_x);
	int32_t y0 = wrap_cell(iy, cells_y);
	int32_t y1 = wrap_cell(iy + 1, cells_y);
	float c00 = cell_unit(x0, y0, seed);
	float c10 = cell_unit(x1, y0, seed);
	float c01 = cell_unit(x0, y1, seed);
	float c11 = cell_unit(x1, y1, seed);
	float lower = c00 + (c10 - c00) * tx;
	float upper = c01 + (c11 - c01) * tx;

	return lower + (upper - lower) * ty;
}

static float fbm_cells(float x, float y, int32_t cells_x, int32_t cells_y, int octaves,
		       float gain, uint32_t seed)
{
	float sum = 0.0f;
	float amplitude = 1.0f;
	float total = 0.0f;
	int octave;

	for (octave = 0; octave < octaves; octave++) {
		sum += noise_cells(x, y, cells_x, cells_y, seed + (uint32_t)octave * 0x9E3779B9u) *
		       amplitude;
		total += amplitude;
		amplitude *= gain;
		cells_x *= 2;
		cells_y *= 2;
	}

	return total > 0.0f ? sum / total : 0.0f;
}

/* Isotropic, gradient-based and tileable: frequency `cells` across [0, 1] with a
 * period of one repeat, which is what rg_tileable_fbm2 needs to wrap both axes. */
static float fbm_iso(float x, float y, float cells, int octaves, uint32_t seed)
{
	rg_fbm_desc desc;

	desc.octaves = octaves;
	desc.frequency = cells;
	desc.lacunarity = 2.0f;
	desc.gain = 0.5f;
	desc.seed = seed;

	return rg_tileable_fbm2(desc, x, y, 1.0f);
}

/* Periodic cellular noise: the library's rg_worley2 hashes raw lattice cells, so
 * opposite edges pick different neighbours. Wrapping the cell index first makes
 * the field seamless. `id` is the winning cell's own random value, which is what
 * lets a pore field have some cells pitted deep and others barely at all. */
typedef struct {
	float f1;
	float id;
} worley_sample;

static void worley_tiled(float x, float y, int32_t period_x, int32_t period_y, uint32_t seed,
			 worley_sample *out)
{
	float fx = floorf(x);
	float fy = floorf(y);
	int32_t ix = (int32_t)fx;
	int32_t iy = (int32_t)fy;
	float local_x = x - fx;
	float local_y = y - fy;
	float first = 8.0f;
	float id = 0.0f;
	int offset_y;
	int offset_x;

	for (offset_y = -1; offset_y <= 1; offset_y++) {
		for (offset_x = -1; offset_x <= 1; offset_x++) {
			int32_t cx = wrap_cell(ix + offset_x, period_x);
			int32_t cy = wrap_cell(iy + offset_y, period_y);
			/* One hash per cell, sliced into the three values it has to supply:
			   nine cells times three hashes is the hottest loop in the bake. */
			uint32_t h = rg_hash_u32((uint32_t)cx * 0x9E3779B1u ^
						 (uint32_t)cy * 0x85EBCA77u ^ seed * 0xC2B2AE3Du);
			float point_x = 0.1f + 0.8f * (float)(h & 0xffu) * (1.0f / 255.0f);
			float point_y = 0.1f + 0.8f * (float)((h >> 8) & 0xffu) * (1.0f / 255.0f);
			float dx = (float)offset_x + point_x - local_x;
			float dy = (float)offset_y + point_y - local_y;
			float distance_sq = dx * dx + dy * dy;

			if (distance_sq < first) {
				first = distance_sq;
				id = (float)((h >> 16) & 0xffu) * (1.0f / 255.0f);
			}
		}
	}

	out->f1 = sqrtf(first);
	out->id = id;
}

/* 1 on the level set of a field, falling to 0 at its extremes: the shape of a
 * scratch, a wrinkle or a strand edge. */
static float contour(float value)
{
	return 1.0f - fabsf(value * 2.0f - 1.0f);
}

/* --- encoding ------------------------------------------------------------- */

static uint8_t byte_from_scaled(float scaled)
{
	if (!(scaled > 0.0f)) {
		return 0;
	}
	if (scaled >= 255.0f) {
		return 255;
	}
	return (uint8_t)(scaled + 0.5f);
}

static void build_srgb_lut(float *lut)
{
	int index;

	for (index = 0; index <= SCI_SRGB_LUT; index++) {
		float linear = (float)index * (1.0f / (float)SCI_SRGB_LUT);

		lut[index] = linear <= 0.0031308f ? linear * 12.92f
						  : 1.055f * powf(linear, 1.0f / 2.4f) - 0.055f;
	}
}

static uint8_t srgb_byte(const float *lut, float linear, float dither)
{
	float scaled = rg_clamp01(linear) * (float)SCI_SRGB_LUT;
	int index = (int)scaled;
	float fraction;
	float encoded;

	if (index >= SCI_SRGB_LUT) {
		index = SCI_SRGB_LUT - 1;
	}
	fraction = scaled - (float)index;
	encoded = lut[index] + (lut[index + 1] - lut[index]) * fraction;

	return byte_from_scaled(encoded * 255.0f + dither);
}

static int quantise_normal(float component)
{
	float scaled = 127.5f * (component + 1.0f) + 0.5f;

	if (scaled <= 0.0f) {
		return 0;
	}
	if (scaled >= 255.0f) {
		return 255;
	}
	return (int)scaled;
}

/* Encodes a unit tangent-space normal. Rounding each channel to 8 bits can leave
 * the decoded triple up to 1.7/255 off unit length, which is enough to shift the
 * highlight on a grazing face, so the strongest channel is nudged a step either
 * way until the decode is within half a step of unit length. */
static void encode_normal(float x, float y, float z, uint8_t *out)
{
	float length = sqrtf(x * x + y * y + z * z);
	int qx;
	int qy;
	int qz;
	int best_z;
	float best_error = 2.0f;
	int step;

	if (!(length > 1e-6f)) {
		out[0] = 128;
		out[1] = 128;
		out[2] = 255;
		out[3] = 255;
		return;
	}
	x /= length;
	y /= length;
	z /= length;
	if (z < 0.02f) {
		/* A tangent-space normal never points behind the surface; a pore wall
		   steep enough to flip it is a sampling artefact, not relief. */
		float renormalise = sqrtf(x * x + y * y + 0.02f * 0.02f);

		x /= renormalise;
		y /= renormalise;
		z = 0.02f / renormalise;
	}

	qx = quantise_normal(x);
	qy = quantise_normal(y);
	qz = quantise_normal(z);
	best_z = qz;

	for (step = -1; step <= 1; step++) {
		int candidate = qz + step;
		float dx;
		float dy;
		float dz;
		float error;

		if (candidate < 0 || candidate > 255) {
			continue;
		}
		dx = (float)qx / 127.5f - 1.0f;
		dy = (float)qy / 127.5f - 1.0f;
		dz = (float)candidate / 127.5f - 1.0f;
		error = fabsf(sqrtf(dx * dx + dy * dy + dz * dz) - 1.0f);
		if (error < best_error) {
			best_error = error;
			best_z = candidate;
		}
	}

	out[0] = (uint8_t)qx;
	out[1] = (uint8_t)qy;
	out[2] = (uint8_t)best_z;
	out[3] = 255;
}

/* --- skin ----------------------------------------------------------------- */

static sci_texel surface_skin(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	worley_sample large;
	worley_sample small;
	sci_texel texel;
	/* Mottling at a hand's width and coarser reads as a stain once the material
	   tint multiplies it, so the wide scales stay shallow and the mid scales
	   carry the visible variation. */
	float mottle = fbm_iso(u, v, 6.0f, 3, seed ^ 0x11u);
	float dermis = fbm_iso(u, v, 18.0f, 2, seed ^ 0x22u);
	float blood = rg_clamp01(fbm_iso(u, v, 9.0f, 2, seed ^ 0x33u) * 1.4f + 0.35f);
	float plate = fbm_iso(u, v, 5.0f, 2, seed ^ 0x44u);
	/* Tension lines: fine ridged creases, anisotropic enough to run across the
	   skin without the long horizontal contours that read as wood grain. */
	float crease = contour(fbm_cells(u, v, 64, 96, 2, 0.55f, seed ^ 0x55u));
	float grain = fbm_cells(u, v, 260, 260, 2, 0.55f, seed ^ 0x66u);
	/* Pores sit on a warped lattice: on an unwarped one the eye locks onto the
	   rows of dots immediately, even through a material tint. */
	float warp_x = fbm_iso(u, v, 3.0f, 2, seed ^ 0x77u) * 0.0035f;
	float warp_y = fbm_iso(u + 0.31f, v + 0.63f, 3.0f, 2, seed ^ 0x88u) * 0.0035f;
	float gate = rg_smoothstep_f(0.30f, 0.70f, fbm_iso(u, v, 5.0f, 2, seed ^ 0xbbu) * 0.5f + 0.5f);
	float pore;
	float rim;
	float pit;
	float tone;

	worley_tiled((u + warp_x) * 160.0f, (v + warp_y) * 160.0f, 160, 160, seed ^ 0x99u,
		     &large);
	worley_tiled((u + warp_x * 1.6f) * 320.0f, (v + warp_y * 1.6f) * 320.0f, 320, 320,
		     seed ^ 0xaau, &small);

	/* Two cell scales: a real pore field is not self-similar, it has a few wide
	   ostia among many small ones, and the mix is what stops it reading as
	   polka dots. */
	pore = rg_smoothstep_f(0.26f, 0.02f, large.f1) * (0.55f + 0.45f * large.id);
	pore = rg_max_f(pore, rg_smoothstep_f(0.22f, 0.02f, small.f1) * (0.40f + 0.40f * small.id));
	pore *= gate;
	/* The lip of a pore catches light while its mouth holds shadow; the pair is
	   what reads as a hole rather than as a dark dot printed on the skin. */
	rim = rg_smoothstep_f(0.42f, 0.26f, large.f1) * rg_smoothstep_f(0.10f, 0.22f, large.f1) *
	      pore;

	tone = 1.0f + 0.040f * mottle + 0.040f * dermis + 0.015f * grain;
	pit = 0.45f * pore + 0.05f * crease * crease;

	texel.albedo_r = ctx->skin_r * tone + 0.016f * blood * (0.5f + 0.5f * dermis);
	texel.albedo_g = ctx->skin_g * tone + 0.003f * blood;
	texel.albedo_b = ctx->skin_b * tone - 0.004f * blood;
	texel.albedo_r *= 1.0f - pit;
	texel.albedo_g *= 1.0f - pit;
	texel.albedo_b *= 1.0f - pit;
	texel.albedo_r += 0.035f * rim;
	texel.albedo_g += 0.022f * rim;
	texel.albedo_b += 0.014f * rim;

	texel.height = 0.16f * plate + 0.07f * dermis + 0.05f * grain - 0.55f * pore -
		       0.12f * crease;
	/* Pores hold shadow, so they belong in AO as well as in the normal - a normal
	   map alone leaves a pit looking painted on at close range. */
	texel.ao = rg_clamp01(1.0f - 0.42f * pore - 0.12f * crease * crease -
			      0.04f * rg_clamp01(-plate));
	/* Oily pore rims are glossier than the surrounding plate: the specular
	   breakup over the cheek is most of what separates skin from plastic. */
	texel.roughness = rg_clamp_f(
		0.54f + 0.10f * dermis + 0.06f * mottle + 0.05f * grain + 0.04f * pore - 0.05f * blood,
		0.36f, 0.84f);
	texel.metallic = 0.0f;

	return texel;
}

/* --- iris ----------------------------------------------------------------- */

static sci_texel surface_iris(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	float dx = u - 0.5f;
	float dy = v - 0.5f;
	/* 1 at the limbus, which is the inscribed circle of the square. */
	float radius = sqrtf(dx * dx + dy * dy) * 2.0f;
	float angle = atan2f(dy, dx) * 0.15915494f + 0.5f;
	worley_sample crypt_cell;
	sci_texel texel;
	/* The pupil is a circle: its edge wanders by a fraction of a percent, far
	   less than the iris fibres do, or it reads as a hole torn in paper. */
	float pupil = 0.31f + 0.008f * (fbm_cells(angle, radius, 24, 1, 2, 0.5f, seed ^ 0x11u) - 0.5f);
	float inner;
	float rim;
	float fibre;
	float bundle;
	float fine;
	float radials;
	float crypt;
	float furrow;
	float collarette;
	float limbus;
	float lum;

	/* Radial fibres, three scales deep: bundles at 120 cells, filaments at 380 and
	   the sub-filament sheen at 760. This set has the most detail per texel of any
	   in the file because the eye is the only surface the camera ever gets close
	   enough to resolve it. */
	fibre = fbm_cells(angle, radius, 380, 6, 4, 0.60f, seed ^ 0x22u);
	bundle = fbm_cells(angle, radius, 120, 3, 3, 0.55f, seed ^ 0x33u);
	fine = fbm_cells(angle, radius, 760, 12, 2, 0.55f, seed ^ 0x44u);
	radials = fbm_cells(angle, radius, 96, 1, 2, 0.50f, seed ^ 0x55u);

	worley_tiled(angle * 64.0f, radius * 6.0f, 64, 6, seed ^ 0x66u, &crypt_cell);
	/* Crypts are the pits between bundles. They fade under the limbal ring, where
	   the stroma is compressed flat, and stop short of the pupil margin. */
	crypt = rg_smoothstep_f(0.40f, 0.04f, crypt_cell.f1) *
		rg_smoothstep_f(0.34f, 0.46f, radius) * rg_smoothstep_f(0.90f, 0.74f, radius);
	furrow = rg_smoothstep_f(0.72f, 0.99f, contour(radials));
	collarette = rg_smoothstep_f(0.36f, 0.41f, radius) * rg_smoothstep_f(0.47f, 0.41f, radius);
	limbus = rg_smoothstep_f(0.78f, 0.96f, radius);
	/* The pupil is an aperture, not a painted disc: its edge is a texel and a half
	   wide at any size, so the boundary stays crisp up close. */
	inner = rg_smoothstep_f(pupil - 0.003f, pupil + 0.004f, radius);
	/* Relief ramps in over the first millimetre of stroma instead of starting at
	   full depth, which would leave a moulded lip around the pupil. */
	rim = rg_smoothstep_f(pupil, pupil + 0.02f, radius);

	/* The stroma is a light-scattering body: bundles read bright, the gaps between
	   them read dark, and the mean has to sit well below white or the eye looks
	   like a lamp rather than a lens. */
	lum = 0.10f + 0.46f * rg_clamp01((fibre - 0.22f) * 1.7f) + 0.16f * bundle +
	      0.08f * fine + 0.10f * collarette;
	lum *= 1.0f - 0.34f * crypt;
	lum *= 1.0f - 0.26f * furrow;
	lum *= 1.0f - 0.78f * limbus;
	/* The pupillary zone is denser pigment than the ciliary zone: that step at
	   the collarette is what makes an iris look like an iris. */
	lum *= 0.82f + 0.18f * rg_smoothstep_f(pupil, 0.40f, radius);
	lum = rg_lerp_f(lum, 0.010f, 1.0f - inner);
	/* Past the limbus the square holds the sclera's shadow, kept dark so mip
	   filtering never bleeds a bright corner into the iris edge. */
	lum = rg_lerp_f(lum, 0.04f, rg_smoothstep_f(0.99f, 1.01f, radius));

	/* Neutral by design: the per-person iris tint multiplies this structure, so
	   the albedo carries luminance and the tint carries hue. */
	texel.albedo_r = lum * 0.97f;
	texel.albedo_g = lum * 0.99f;
	texel.albedo_b = lum;
	texel.height = (0.34f * fibre + 0.16f * bundle + 0.08f * fine - 0.50f * crypt -
			0.18f * furrow + 0.08f * collarette) *
		       rim;
	texel.ao = rg_clamp01(1.0f - 0.32f * crypt - 0.12f * furrow - 0.14f * limbus);
	texel.roughness = rg_clamp_f(0.28f + 0.12f * fibre + 0.10f * crypt - 0.05f * collarette,
				     0.14f, 0.55f);
	texel.metallic = 0.0f;

	return texel;
}

/* --- hair ----------------------------------------------------------------- */

static sci_texel surface_hair(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	/* Two shears at different rates: one long bend across the whole clump, one at
	   the scale of a few strands. A single-rate shear reads as corrugation. */
	float bend = fbm_cells(u, v, 4, 2, 3, 0.5f, seed ^ 0x11u) - 0.5f;
	float ripple = fbm_cells(u, v, 11, 3, 2, 0.5f, seed ^ 0x12u) - 0.5f;
	float across_axis = (u + 0.035f * bend + 0.012f * ripple) * 150.0f;
	int32_t strand = (int32_t)floorf(across_axis);
	float across = across_axis - (float)strand;
	int32_t strand_id = wrap_cell(strand, 150);
	float tone_rand = cell_unit(strand_id, 3, seed ^ 0x22u);
	float depth_rand = cell_unit(strand_id, 7, seed ^ 0x33u);
	float length_noise = fbm_cells(u, v, 4, 9, 3, 0.5f, seed ^ 0x44u);
	float profile = 1.0f - fabsf(across * 2.0f - 1.0f);
	float round_ridge = sqrtf(profile);
	/* Filaments inside a clump: fine across the strand, slow along its length,
	   which is what a combed surface is once a clump is wider than a few texels. */
	float filament = fbm_cells(u, v, 450, 90, 3, 0.60f, seed ^ 0x77u);
	/* Where a clump splits, a darker gap opens between the two halves. */
	float split = rg_smoothstep_f(0.66f, 1.0f, fbm_cells(u, v, 150, 40, 2, 0.5f, seed ^ 0x55u));
	float frizz = fbm_cells(u, v, 360, 360, 2, 0.55f, seed ^ 0x66u);
	/* Bundle scale: clumps of clumps, so the strands do not run at one width all
	   the way across the scalp. */
	float bundle = fbm_cells(u, v, 55, 6, 2, 0.5f, seed ^ 0x88u);
	/* Flyaways: a few filaments that have left the comb line. They have to run with
	   the grain - a level set of an isotropic field closes into loops and reads as
	   a scratch instead of a hair. */
	float flyaway = rg_smoothstep_f(0.93f, 0.998f,
					contour(fbm_cells(u, v, 170, 8, 2, 0.5f, seed ^ 0x99u)));
	sci_texel texel;
	float depth = 0.35f * depth_rand + 0.45f * length_noise;
	float tone;

	tone = 0.36f + 0.20f * (tone_rand - 0.5f) + 0.18f * (filament - 0.5f) +
	       0.18f * (round_ridge - 0.5f) + 0.10f * (length_noise - 0.5f) +
	       0.08f * (bundle - 0.5f) + 0.06f * (frizz - 0.5f) + 0.10f * flyaway;
	tone *= 1.0f - 0.40f * split * split;
	/* Roots are the oldest, driest and least lit part of a strand. */
	tone *= 0.92f + 0.12f * length_noise;

	texel.albedo_r = rg_clamp01(tone);
	texel.albedo_g = rg_clamp01(tone * 0.985f);
	texel.albedo_b = rg_clamp01(tone * 0.99f);
	texel.height = 0.50f * depth + 0.40f * round_ridge * (1.0f - 0.5f * split) +
		       0.10f * (filament - 0.5f) + 0.05f * frizz + 0.06f * flyaway;
	texel.ao = rg_clamp01(0.50f + 0.50f * round_ridge * (0.60f + 0.40f * depth) - 0.25f * split);
	texel.roughness = rg_clamp_f(0.34f + 0.14f * tone_rand + 0.08f * frizz + 0.10f * split, 0.22f,
				     0.62f);
	texel.metallic = 0.0f;

	return texel;
}

/* --- fabric --------------------------------------------------------------- */

static sci_texel surface_fabric(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	/* 96 threads, not 64: the ripstop grid repeats every 12 and the twill every 4,
	   so the count has to be a multiple of both or the heavy threads bunch at the
	   wrap. 96 also puts a thread at about ten texels at 1024, the pitch a suit
	   reads at from a metre away. */
	const float threads = 96.0f;
	float tx = u * threads;
	float ty = v * threads;
	int32_t ix = (int32_t)floorf(tx);
	int32_t iy = (int32_t)floorf(ty);
	float fx = tx - (float)ix;
	float fy = ty - (float)iy;
	int32_t wx = wrap_cell(ix, 96);
	int32_t wy = wrap_cell(iy, 96);
	int32_t twill = wrap_cell(ix + iy, 4);
	float over = twill < 2 ? 1.0f : 0.0f;
	/* A thread crown is round to the square root of its cross-section: flat-topped
	   threads are what makes a procedural weave look like basketwork. */
	float warp_round = sqrtf(1.0f - fabsf(fx * 2.0f - 1.0f));
	float weft_round = sqrtf(1.0f - fabsf(fy * 2.0f - 1.0f));
	float warp_rand = cell_unit(wx, 0, seed ^ 0x11u);
	float weft_rand = cell_unit(0, wy, seed ^ 0x22u);
	float slub = fbm_cells(u, v, 96, 8, 2, 0.5f, seed ^ 0x33u);
	/* Staple fibre running inside the yarn: fast across the threads, slow along
	   them, so the crowns are striated rather than smooth. */
	float fibre = fbm_cells(u, v, 384, 32, 3, 0.58f, seed ^ 0x77u);
	/* Ripstop: every twelfth warp and weft is a heavier thread. That grid of
	   thicker yarn is most of what reads as a suit rather than as a napkin. */
	float rip_warp = wrap_cell(wx, 12) == 0 ? 1.18f : 1.0f;
	float rip_weft = wrap_cell(wy, 12) == 0 ? 1.18f : 1.0f;
	float warp_h = warp_round * (0.85f + 0.25f * slub) * (0.85f + 0.30f * warp_rand) * rip_warp;
	float weft_h = weft_round * (0.85f + 0.25f * slub) * (0.85f + 0.30f * weft_rand) * rip_weft;
	float height = over > 0.5f ? warp_h + 0.18f * weft_h : weft_h + 0.18f * warp_h;
	float fuzz = fbm_cells(u, v, 300, 300, 2, 0.55f, seed ^ 0x44u);
	/* Yarn irregularity at stitch scale: short dashes a few threads long, the
	   texture of a seam before anyone models the seam. */
	float stitch = fbm_cells(u, v, 160, 48, 2, 0.5f, seed ^ 0x55u);
	float soil = rg_clamp01(fbm_iso(u, v, 3.0f, 3, seed ^ 0x66u) * 0.6f + 0.3f);
	sci_texel texel;
	float tone;

	/* The weave's own shadow goes into albedo as well as into AO: cloth at close
	   range is mostly the colour step between a lit crown and the gap beside it,
	   and leaving that to the lighting reads as embossed vinyl. */
	tone = (0.66f + 0.22f * rg_clamp01(height)) * (0.92f + 0.08f * fibre) +
	       0.05f * (over > 0.5f ? warp_rand : weft_rand) - 0.07f * soil;
	tone *= 0.94f + 0.06f * stitch;
	tone *= 1.0f + 0.02f * (over > 0.5f ? rip_warp - 1.0f : rip_weft - 1.0f);

	texel.albedo_r = rg_clamp01(tone);
	texel.albedo_g = rg_clamp01(tone * 0.99f);
	texel.albedo_b = rg_clamp01(tone * 0.965f);
	texel.height = rg_clamp01(height) + 0.05f * (fibre - 0.5f) + 0.02f * fuzz;
	texel.ao = rg_clamp01(0.50f + 0.50f * rg_clamp01(height) - 0.10f * soil);
	texel.roughness = rg_clamp_f(0.78f + 0.08f * fibre - 0.05f * soil + 0.02f * stitch, 0.62f,
				     0.92f);
	texel.metallic = 0.0f;

	return texel;
}

/* --- metal ---------------------------------------------------------------- */

static sci_texel surface_metal(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	/* Brush marks run along u, so the field is 3 cells across the roll and 420
	   along it: the anisotropic stretch is the whole look. */
	float brush = fbm_cells(u, v, 3, 420, 4, 0.55f, seed ^ 0x11u);
	float brush_wide = fbm_cells(u, v, 6, 130, 3, 0.50f, seed ^ 0x22u);
	/* Scratches are thin level sets of a stretched field, in two directions: the
	   diagonal one takes (u + v, u - v), which stays seamless because both are
	   integer-lattice combinations of the wrapped axes. */
	float scratch_a = contour(fbm_cells(u, v, 2, 70, 3, 0.55f, seed ^ 0x33u));
	float scratch_b = contour(fbm_cells(u + v, u - v, 3, 28, 3, 0.55f, seed ^ 0x44u));
	float gouge = rg_smoothstep_f(0.90f, 0.995f, scratch_a);
	float scuff = rg_smoothstep_f(0.955f, 0.999f, scratch_b);
	float smudge = fbm_iso(u, v, 4.0f, 3, seed ^ 0x55u) * 0.5f + 0.5f;
	sci_texel texel;
	float tone;

	tone = 0.58f + 0.07f * (brush - 0.5f) + 0.04f * (brush_wide - 0.5f) + 0.02f * smudge;
	tone += 0.10f * gouge * gouge - 0.05f * scuff;

	texel.albedo_r = rg_clamp01(tone);
	texel.albedo_g = rg_clamp01(tone * 0.995f);
	texel.albedo_b = rg_clamp01(tone * 0.99f);
	texel.height = 0.06f * (brush - 0.5f) + 0.03f * (brush_wide - 0.5f) - 0.30f * gouge -
		       0.22f * scuff;
	texel.ao = rg_clamp01(1.0f - 0.18f * gouge - 0.12f * scuff);
	texel.roughness = rg_clamp_f(
		0.20f + 0.10f * brush + 0.08f * brush_wide + 0.22f * gouge + 0.16f * scuff +
			0.06f * smudge,
		0.10f, 0.62f);
	texel.metallic = 1.0f;

	return texel;
}

/* --- glass ---------------------------------------------------------------- */

static sci_texel surface_glass(const sci_ctx *ctx, float u, float v)
{
	uint32_t seed = ctx->seed;
	float smear = fbm_cells(u, v, 4, 160, 3, 0.5f, seed ^ 0x11u);
	float streak = contour(fbm_cells(u, v, 3, 90, 2, 0.5f, seed ^ 0x22u));
	float fine = fbm_cells(u, v, 280, 280, 2, 0.5f, seed ^ 0x33u);
	/* Fingerprints and dust: the only things that ever make a visor interesting.
	   They live in roughness, almost not at all in height. */
	float smudge = fbm_cells(u, v, 7, 7, 3, 0.5f, seed ^ 0x44u);
	float dust = rg_smoothstep_f(0.86f, 1.0f, fbm_cells(u, v, 210, 210, 2, 0.55f, seed ^ 0x55u));
	sci_texel texel;
	float tone;

	/* A visor is flat: anything with real relief in it is polishing swirl, so the
	   height here is a whisper and the shader's reflections do the rest. */
	tone = 0.90f + 0.030f * (smear - 0.5f) + 0.015f * (fine - 0.5f) - 0.040f * dust +
	       0.015f * (smudge - 0.5f);

	texel.albedo_r = rg_clamp01(tone);
	texel.albedo_g = rg_clamp01(tone * 0.995f);
	texel.albedo_b = rg_clamp01(tone);
	/* Height is only there to put a few degrees of tilt under the highlights: a
	   visor that is dead flat under a moving reflection reads as a painted quad. */
	texel.height = 0.20f * (smear - 0.5f) + 0.35f * (streak - 0.95f) + 0.04f * (fine - 0.5f);
	texel.ao = rg_clamp01(1.0f - 0.03f * dust);
	texel.roughness = rg_clamp_f(0.04f + 0.02f * smear + 0.03f * streak + 0.05f * (smudge - 0.5f) +
					     0.12f * dust,
				     0.02f, 0.22f);
	texel.metallic = 0.0f;

	return texel;
}

/* --- bake ----------------------------------------------------------------- */

static const sci_set_rule set_rules[RG_SCI_TEX_COUNT] = {
	{ surface_skin, 3.0f },	 { surface_iris, 5.0f },	  { surface_hair, 3.5f },
	{ surface_fabric, 2.4f }, { surface_metal, 1.6f }, { surface_glass, 1.5f }
};

static void emit_row(const sci_set_rule *rule, const sci_ctx *ctx, sci_texel *rows, uint32_t y,
		     uint32_t slot)
{
	sci_texel *row = rows + (size_t)slot * ctx->size;
	float v = ((float)y + 0.5f) / (float)ctx->size;
	uint32_t x;

	for (x = 0; x < ctx->size; x++) {
		row[x] = rule->surface(ctx, ((float)x + 0.5f) / (float)ctx->size, v);
	}
}

static void write_row(const sci_set_rule *rule, const sci_ctx *ctx, const sci_texel *rows,
		      uint32_t y, uint32_t above, uint32_t here, uint32_t below, uint8_t *albedo,
		      uint8_t *normal, uint8_t *orm, const float *lut)
{
	const sci_texel *row_above = rows + (size_t)above * ctx->size;
	const sci_texel *row_here = rows + (size_t)here * ctx->size;
	const sci_texel *row_below = rows + (size_t)below * ctx->size;
	uint32_t size = ctx->size;
	size_t base = (size_t)y * size;
	uint32_t x;

	for (x = 0; x < size; x++) {
		uint32_t left = x == 0u ? size - 1u : x - 1u;
		uint32_t right = x + 1u == size ? 0u : x + 1u;
		size_t index = base + x;
		const sci_texel *texel = &row_here[x];
		/* Sobel over the height field: one texel of stencil either way is enough
		   to keep the normal smooth at the detail scale each set is authored at. */
		float gradient_u = ((row_above[right].height + 2.0f * row_here[right].height +
				     row_below[right].height) -
				    (row_above[left].height + 2.0f * row_here[left].height +
				     row_below[left].height)) *
				   0.125f;
		float gradient_v = ((row_below[left].height + 2.0f * row_below[x].height +
				     row_below[right].height) -
				    (row_above[left].height + 2.0f * row_above[x].height +
				     row_above[right].height)) *
				   0.125f;
		float dither_r = (cell_unit((int32_t)x, (int32_t)y, ctx->seed ^ 0xd1u) - 0.5f) * 0.7f;
		float dither_g = (cell_unit((int32_t)x, (int32_t)y, ctx->seed ^ 0xd2u) - 0.5f) * 0.7f;
		float dither_b = (cell_unit((int32_t)x, (int32_t)y, ctx->seed ^ 0xd3u) - 0.5f) * 0.7f;

		albedo[index * 4u + 0u] = srgb_byte(lut, texel->albedo_r, dither_r);
		albedo[index * 4u + 1u] = srgb_byte(lut, texel->albedo_g, dither_g);
		albedo[index * 4u + 2u] = srgb_byte(lut, texel->albedo_b, dither_b);
		albedo[index * 4u + 3u] = 255;

		encode_normal(-gradient_u * rule->normal_strength, -gradient_v * rule->normal_strength,
			      1.0f, normal + index * 4u);

		orm[index * 4u + 0u] = byte_from_scaled(texel->ao * 255.0f);
		orm[index * 4u + 1u] = byte_from_scaled(texel->roughness * 255.0f);
		orm[index * 4u + 2u] = byte_from_scaled(texel->metallic * 255.0f);
		orm[index * 4u + 3u] = 255;
	}
}

static bool generate_set(rg_sci_texture_set *set, const sci_set_rule *rule, sci_ctx *ctx,
			 rg_arena *arena, const float *lut)
{
	size_t pixels = (size_t)ctx->size * ctx->size;
	size_t row_bytes;
	rg_arena_mark rows_mark;
	sci_texel *rows;
	uint32_t y;

	set->size = ctx->size;
	set->albedo = rg_arena_alloc(arena, pixels * 4u, RG_ARENA_DEFAULT_ALIGN);
	set->normal = rg_arena_alloc(arena, pixels * 4u, RG_ARENA_DEFAULT_ALIGN);
	set->orm = rg_arena_alloc(arena, pixels * 4u, RG_ARENA_DEFAULT_ALIGN);
	if (!set->albedo || !set->normal || !set->orm) {
		return false;
	}

	rows_mark = rg_arena_mark_save(arena);
	row_bytes = (size_t)SCI_ROW_COUNT * ctx->size * sizeof(sci_texel);
	rows = rg_arena_alloc(arena, row_bytes, RG_ARENA_DEFAULT_ALIGN);
	if (!rows) {
		return false;
	}

	/* Prime the two rows the first output needs from behind: the wrap row and row
	 * zero. From there every step writes the lookahead row and emits the row it
	 * just finished reading, so the ring never exceeds four rows. */
	emit_row(rule, ctx, rows, ctx->size - 1u, 3u);
	emit_row(rule, ctx, rows, 0u, 0u);

	for (y = 0; y < ctx->size; y++) {
		uint32_t ahead = (y + 1u) % ctx->size;

		emit_row(rule, ctx, rows, ahead, ahead % 4u);
		write_row(rule, ctx, rows, y, (y + 3u) % 4u, y % 4u, (y + 1u) % 4u, set->albedo,
			  set->normal, set->orm, lut);
	}

	rg_arena_mark_restore(arena, rows_mark);
	return true;
}

/* Skin base: the shared set has to sit in the middle of the range so the
 * per-person tint can swing it pale or deep without the pores going with it. A
 * degenerate colour from the appearance model would bake a black or a grey skin
 * sheet, so it falls back to a neutral mid tone rather than trusting the input. */
static void skin_base(sci_ctx *ctx)
{
	rg_vec3 base = rg_sci_skin_colour(0.35f, 0.45f, 0.35f);

	if (!(base.x + base.y + base.z > 0.05f) || !rg_isfinite_f(base.x) ||
	    !rg_isfinite_f(base.y) || !rg_isfinite_f(base.z)) {
		base = rg_v3(0.62f, 0.44f, 0.36f);
	}
	ctx->skin_r = rg_clamp01(base.x);
	ctx->skin_g = rg_clamp01(base.y);
	ctx->skin_b = rg_clamp01(base.z);
}

bool rg_sci_textures_generate(rg_sci_texture_set out_sets[RG_SCI_TEX_COUNT], rg_arena *arena,
			      uint32_t size, uint32_t seed)
{
	rg_arena_mark mark;
	sci_ctx ctx;
	float *lut;
	uint32_t kind;

	if (!out_sets || !arena) {
		return false;
	}
	if (size < SCI_MIN_SIZE || size > SCI_MAX_SIZE || (size & (size - 1u)) != 0u) {
		return false;
	}

	memset(out_sets, 0, sizeof(*out_sets) * RG_SCI_TEX_COUNT);
	mark = rg_arena_mark_save(arena);

	lut = rg_arena_alloc(arena, (SCI_SRGB_LUT + 1) * sizeof(float), RG_ARENA_DEFAULT_ALIGN);
	if (!lut) {
		rg_arena_mark_restore(arena, mark);
		return false;
	}
	build_srgb_lut(lut);

	ctx.size = size;
	ctx.seed = seed;
	skin_base(&ctx);

	for (kind = 0; kind < RG_SCI_TEX_COUNT; kind++) {
		/* Each set derives its own stream from the shared seed: two materials
		   must never share a noise field or the weave of the suit starts to line
		   up with the pores of the face. */
		ctx.seed = rg_hash_u32(seed ^ (kind + 1u) * 0x9E3779B1u);
		if (!generate_set(&out_sets[kind], &set_rules[kind], &ctx, arena, lut)) {
			/* Leave the arena exactly as it was found: a caller that retries
			   with a bigger arena must not inherit half a bake. */
			rg_arena_mark_restore(arena, mark);
			memset(out_sets, 0, sizeof(*out_sets) * RG_SCI_TEX_COUNT);
			return false;
		}
	}

	return true;
}

size_t rg_sci_textures_arena_bytes(uint32_t size)
{
	size_t pixels = (size_t)size * size;

	/* Three RGBA8 images plus the four-row window the Sobel pass reads them
	 * through, plus the sRGB table. One set's worth: six of these is the whole
	 * squad's budget. */
	return pixels * 4u * 3u + (size_t)SCI_ROW_COUNT * size * sizeof(sci_texel) +
	       (SCI_SRGB_LUT + 1) * sizeof(float) + RG_ARENA_ALIGN;
}

rg_sci_texture_kind rg_sci_texture_for_material(uint32_t material_kind)
{
	switch (material_kind) {
	case RG_SCI_MAT_SKIN:
		return RG_SCI_TEX_SKIN;
	case RG_SCI_MAT_EYE_WHITE:
		/* The sclera is wet and poreless: the glass set is a flat surface with
		   faint smears, which is closer than a pore field. */
		return RG_SCI_TEX_GLASS;
	case RG_SCI_MAT_IRIS:
		return RG_SCI_TEX_IRIS;
	case RG_SCI_MAT_HAIR:
		return RG_SCI_TEX_HAIR;
	case RG_SCI_MAT_SUIT:
	case RG_SCI_MAT_ACCENT:
	case RG_SCI_MAT_CLOTH:
		return RG_SCI_TEX_FABRIC;
	case RG_SCI_MAT_METAL:
	case RG_SCI_MAT_BOOT:
		return RG_SCI_TEX_METAL;
	case RG_SCI_MAT_GLASS:
		return RG_SCI_TEX_GLASS;
	default:
		/* An unknown slot is most likely a new skin-ish body part: fall back to
		   the set that carries the most signal rather than to a flat colour. */
		return RG_SCI_TEX_SKIN;
	}
}

#ifdef RG_SCI_TEXTURE_SELFTEST

#include <stdio.h>

/* Writes every channel of every set next to the executable as binary PPM so the
 * bake can be judged by eye without a GPU in the loop. */
static bool write_ppm(const char *path, const uint8_t *rgba, uint32_t size)
{
	FILE *file = fopen(path, "wb");
	uint32_t x;
	uint32_t y;

	if (!file) {
		return false;
	}
	fprintf(file, "P6\n%u %u\n255\n", size, size);
	for (y = 0; y < size; y++) {
		for (x = 0; x < size; x++) {
			fwrite(rgba + ((size_t)y * size + x) * 4u, 1, 3, file);
		}
	}
	return fclose(file) == 0;
}

int main(void)
{
	static const char *const names[RG_SCI_TEX_COUNT] = { "skin", "iris", "hair",
							     "fabric", "metal", "glass" };
	static const char *const channels[3] = { "albedo", "normal", "orm" };
	rg_arena arena;
	rg_sci_texture_set sets[RG_SCI_TEX_COUNT];
	uint32_t size = 1024;
	uint32_t kind;
	int channel;
	bool ok;

	if (!rg_arena_create(&arena, RG_MIB * 512, "selftest")) {
		return 1;
	}
	ok = rg_sci_textures_generate(sets, &arena, size, 0x51C1u);
	if (!ok) {
		rg_arena_release(&arena);
		return 1;
	}
	for (kind = 0; kind < RG_SCI_TEX_COUNT; kind++) {
		const uint8_t *images[3];
		char path[128];

		images[0] = sets[kind].albedo;
		images[1] = sets[kind].normal;
		images[2] = sets[kind].orm;
		for (channel = 0; channel < 3; channel++) {
			snprintf(path, sizeof(path), "%s_%s.ppm", names[kind], channels[channel]);
			if (!write_ppm(path, images[channel], size)) {
				ok = false;
			}
		}
	}
	rg_arena_release(&arena);
	return ok ? 0 : 1;
}

#endif
