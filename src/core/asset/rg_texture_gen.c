#include "rg_asset.h"

#include <math.h>
#include <string.h>

#include "../core/math/rg_noise.h"
#include "../core/mem/rg_mem.h"

/* Procedural textures.
 *
 * Every kind is built the same way: a scalar height field first, then colour,
 * normals and the ORM pack read from that one field. Sharing the field is what
 * keeps a normal map's bumps lined up with the albedo's strata, and it means the
 * Sobel pass needs no extra noise evaluation.
 *
 * Tiling: noise is sampled through rg_tileable_fbm2 with an integer lattice
 * period, and every anisotropic stretch is an integer multiple of that period,
 * so opposite edges match exactly. Harmonic bands use integer cycle counts for
 * the same reason.
 *
 * Colour space: color_a/color_b are display-space (sRGB) values as the artist
 * picks them. Albedo and emissive kinds are stored as RGBA8_SRGB, normals and
 * ORM as linear RGBA8. Mip filtering of sRGB data would otherwise darken every
 * level, so sRGB chains are averaged with a gamma-2 approximation (square to
 * decode, square root to encode) rather than a true piecewise curve: the error
 * is under a percent of full scale and it costs no transcendental calls per
 * texel.
 */

#define RG_TEX_DEFAULT_SIZE 2048u
#define RG_TEX_MAX_SIZE 4096u
/* Lattice cells across one UV tile at scale 1. */
#define RG_TEX_LATTICE 8.0f
#define RG_TEX_DEFAULT_OCTAVES 5
#define RG_TEX_MAX_OCTAVES 10
#define RG_TEX_DEFAULT_STRENGTH 1.0f
/* Slope-to-normal gain. The height field is unitless, so the gain converts a
 * one-texel gradient into a plausible surface angle. */
#define RG_TEX_NORMAL_GAIN 7.0f

typedef struct {
	const rg_texture_gen_desc *desc;
	rg_fbm_desc fbm;
	float period;  /* integer lattice period, in noise-space units */
	float strength;
	uint32_t seed;
} rg_tex_ctx;

static uint32_t texture_bytes_per_pixel(rg_texture_format format)
{
	switch (format) {
	case RG_TEXTURE_RGBA8:
	case RG_TEXTURE_RGBA8_SRGB:
		return 4u;
	case RG_TEXTURE_R8:
		return 1u;
	case RG_TEXTURE_RG8:
		return 2u;
	case RG_TEXTURE_RGBA16F:
		return 8u;
	default:
		return 0u;
	}
}

static bool texture_format_is_srgb(rg_texture_format format)
{
	return format == RG_TEXTURE_RGBA8_SRGB;
}

static rg_texture_format texture_format_for_kind(rg_texgen_kind kind)
{
	switch (kind) {
	case RG_TEXGEN_NORMAL:
	case RG_TEXGEN_ORM:
		return RG_TEXTURE_RGBA8;
	case RG_TEXGEN_SKY_GRADIENT:
		return RG_TEXTURE_R8;
	case RG_TEXGEN_ALBEDO:
	case RG_TEXGEN_GRASS:
	case RG_TEXGEN_SAND:
	case RG_TEXGEN_CRACKED:
	case RG_TEXGEN_GLOW:
	case RG_TEXGEN_RUST:
	case RG_TEXGEN_KIND_COUNT:
	default:
		return RG_TEXTURE_RGBA8_SRGB;
	}
}

static uint8_t texture_byte_from_unit(float value)
{
	float scaled = rg_clamp01(value) * 255.0f + 0.5f;
	return (uint8_t)scaled;
}

static uint32_t texture_mip_count_for(uint32_t width, uint32_t height)
{
	uint32_t count = 1;
	uint32_t size = width > height ? width : height;

	while (size > 1) {
		size >>= 1;
		count++;
	}
	return count;
}

static uint32_t texture_mip_dimension(uint32_t base, uint32_t level)
{
	uint32_t size;

	if (level >= 32u) {
		return 1u;
	}
	size = base >> level;
	return size ? size : 1u;
}

static rg_tex_ctx texture_context(const rg_texture_gen_desc *desc, rg_texgen_kind kind)
{
	rg_tex_ctx ctx;
	float scale = desc->scale > 0.0f ? desc->scale : 1.0f;
	float period = floorf(scale * RG_TEX_LATTICE + 0.5f);

	ctx.desc = desc;
	ctx.period = period < 1.0f ? 1.0f : period;
	ctx.strength = desc->detail_strength > 0.0f ? desc->detail_strength : RG_TEX_DEFAULT_STRENGTH;
	ctx.seed = desc->seed ^ (uint32_t)kind * 0x9e3779b9u;
	ctx.fbm.octaves = desc->octaves > 0 ? desc->octaves : RG_TEX_DEFAULT_OCTAVES;
	if (ctx.fbm.octaves > RG_TEX_MAX_OCTAVES) {
		ctx.fbm.octaves = RG_TEX_MAX_OCTAVES;
	}
	ctx.fbm.frequency = 1.0f;
	ctx.fbm.lacunarity = 2.07f;
	ctx.fbm.gain = 0.5f;
	ctx.fbm.seed = ctx.seed;
	return ctx;
}

/* Anisotropic samples must stay integer multiples of the lattice period or the
 * seam reappears, which is why kx/ky are integers. */
static float tex_fbm(const rg_tex_ctx *ctx, float u, float v, int kx, int ky, uint32_t salt,
		     int octaves)
{
	rg_fbm_desc desc = ctx->fbm;
	float period = ctx->period * (float)(kx > 0 ? kx : 1);

	desc.octaves = octaves;
	desc.seed = ctx->seed + salt * 0x85ebca6bu;
	return rg_tileable_fbm2(desc, u * period, v * ctx->period * (float)(ky > 0 ? ky : 1),
				period);
}

static float kind_height(const rg_tex_ctx *ctx, rg_texgen_kind kind, float u, float v)
{
	float height;

	switch (kind) {
	case RG_TEXGEN_GRASS: {
		float clump = tex_fbm(ctx, u, v, 2, 2, 1, ctx->fbm.octaves);
		float blades = tex_fbm(ctx, u, v, 9, 9, 2, 3);
		float tufts = 1.0f - fabsf(tex_fbm(ctx, u, v, 3, 3, 3, 2));

		height = 0.45f + clump * 0.3f + blades * 0.22f * ctx->strength +
			 (tufts - 0.6f) * 0.25f;
		break;
	}
	case RG_TEXGEN_SAND: {
		float warp = tex_fbm(ctx, u, v, 1, 1, 1, 2);
		float ripple = sinf((v * ctx->period * 6.0f + warp * 1.5f) * RG_TAU);
		float grit = tex_fbm(ctx, u, v, 12, 12, 2, 2);

		height = 0.5f + ripple * 0.22f + grit * 0.12f * ctx->strength;
		break;
	}
	case RG_TEXGEN_CRACKED: {
		float plates = tex_fbm(ctx, u, v, 2, 2, 1, ctx->fbm.octaves) * 0.5f + 0.5f;
		float raw = tex_fbm(ctx, u, v, 1, 1, 2, 3);
		float crack = 1.0f - rg_clamp01(fabsf(raw) * 7.0f);
		float grain = tex_fbm(ctx, u, v, 10, 10, 3, 2);

		height = plates * 0.75f + grain * 0.1f * ctx->strength - crack * 0.45f;
		break;
	}
	case RG_TEXGEN_GLOW: {
		float raw = tex_fbm(ctx, u, v, 3, 3, 1, 4);
		float vein = 1.0f - rg_clamp01(fabsf(raw) * 5.5f);
		float halo = tex_fbm(ctx, u, v, 2, 2, 2, 3) * 0.5f + 0.5f;

		height = rg_clamp01(vein * vein * 1.6f + halo * 0.18f);
		break;
	}
	case RG_TEXGEN_RUST: {
		float patch = tex_fbm(ctx, u, v, 1, 1, 1, ctx->fbm.octaves);
		float streak = tex_fbm(ctx, u, v, 10, 1, 2, 3);
		float flake = tex_fbm(ctx, u, v, 6, 6, 3, 3);

		height = 0.5f + patch * 0.28f + streak * 0.18f * ctx->strength + flake * 0.08f;
		break;
	}
	case RG_TEXGEN_SKY_GRADIENT: {
		height = 0.0f;
		break;
	}
	case RG_TEXGEN_ALBEDO:
	case RG_TEXGEN_NORMAL:
	case RG_TEXGEN_ORM:
	case RG_TEXGEN_KIND_COUNT:
	default: {
		float shape = tex_fbm(ctx, u, v, 1, 1, 1, ctx->fbm.octaves);
		float strata = tex_fbm(ctx, u, v, 1, 4, 2, 3);
		float grain = tex_fbm(ctx, u, v, 6, 6, 3, 3);
		float band = 0.5f +
			     0.5f * sinf((v * ctx->period * 3.0f + strata * 2.0f) * RG_TAU);

		height = 0.5f + shape * 0.32f + strata * 0.14f + grain * 0.1f * ctx->strength +
			 (band - 0.5f) * 0.16f;
		break;
	}
	}

	return rg_clamp01(height);
}

static rg_vec3 texture_palette(const rg_tex_ctx *ctx, rg_texgen_kind kind, float height,
			       float variation)
{
	rg_vec3 low = ctx->desc->color_b;
	rg_vec3 high = ctx->desc->color_a;
	float mix;
	rg_vec3 colour;

	switch (kind) {
	case RG_TEXGEN_GRASS: {
		/* Dry patches read through the low tone, lush growth through the high. */
		mix = rg_smoothstep_f(0.28f, 0.72f, height + variation * 0.12f);
		colour = rg_v3_lerp(low, high, mix);
		colour = rg_v3_scale(colour, 0.82f + 0.28f * variation);
		break;
	}
	case RG_TEXGEN_SAND: {
		mix = rg_smoothstep_f(0.25f, 0.8f, height);
		colour = rg_v3_lerp(low, high, mix);
		break;
	}
	case RG_TEXGEN_CRACKED: {
		/* Cracks are shadowed plates: the darker tone sits in the seams. */
		mix = rg_smoothstep_f(0.2f, 0.6f, height);
		colour = rg_v3_lerp(low, high, mix);
		colour = rg_v3_scale(colour, 0.78f + 0.3f * variation);
		break;
	}
	case RG_TEXGEN_GLOW: {
		colour = rg_v3_lerp(low, high, rg_smoothstep_f(0.05f, 0.6f, height));
		break;
	}
	case RG_TEXGEN_RUST: {
		mix = rg_smoothstep_f(0.35f, 0.75f, height);
		colour = rg_v3_lerp(low, high, mix);
		break;
	}
	case RG_TEXGEN_SKY_GRADIENT: {
		colour = rg_v3_lerp(low, high, height);
		break;
	}
	case RG_TEXGEN_ALBEDO:
	case RG_TEXGEN_NORMAL:
	case RG_TEXGEN_ORM:
	case RG_TEXGEN_KIND_COUNT:
	default: {
		float banding = rg_smoothstep_f(0.35f, 0.78f, height);
		mix = rg_smoothstep_f(0.3f, 0.7f, height + variation * 0.1f);
		colour = rg_v3_lerp(low, high, mix);
		/* Weathered rock gets a warm dust film on exposed bands. */
		colour = rg_v3_mul(colour, rg_v3(0.9f + 0.14f * banding, 0.9f + 0.1f * banding,
						 0.86f + 0.08f * banding));
		break;
	}
	}

	return rg_v3(rg_clamp01(colour.x), rg_clamp01(colour.y), rg_clamp01(colour.z));
}

static size_t texture_chain_bytes(uint32_t width, uint32_t height, uint32_t bpp,
				  uint32_t mip_count)
{
	size_t total = 0;
	uint32_t level;

	for (level = 0; level < mip_count; level++) {
		total += (size_t)texture_mip_dimension(width, level) *
			 (size_t)texture_mip_dimension(height, level) * bpp;
	}
	return total;
}

static void texture_fill_offsets(uint32_t width, uint32_t height, uint32_t bpp,
				 uint32_t mip_count, uint32_t *offsets)
{
	size_t offset = 0;
	uint32_t level;

	for (level = 0; level < mip_count; level++) {
		offsets[level] = (uint32_t)offset;
		offset += (size_t)texture_mip_dimension(width, level) *
			  (size_t)texture_mip_dimension(height, level) * bpp;
	}
}

static void texture_height_row(const rg_tex_ctx *ctx, rg_texgen_kind kind, uint32_t width,
			       uint32_t height, uint32_t row, float *out)
{
	float v = ((float)row + 0.5f) / (float)height;
	uint32_t x;

	for (x = 0; x < width; x++) {
		float u = ((float)x + 0.5f) / (float)width;

		out[x] = kind == RG_TEXGEN_SKY_GRADIENT ? v : kind_height(ctx, kind, u, v);
	}
}

static void texture_write_colour_row(const rg_tex_ctx *ctx, rg_texgen_kind kind, uint32_t width,
				     rg_texture_format format, const float *heights, uint8_t *row)
{
	uint32_t shift = width / 3u ? width / 3u : 1u;
	uint32_t x;

	for (x = 0; x < width; x++) {
		float height_value = heights[x];
		float variation = heights[(x + shift) % width];
		rg_vec3 colour;

		if (kind == RG_TEXGEN_SKY_GRADIENT) {
			float horizon = expf(-height_value * 9.0f) * 0.12f;

			colour = rg_v3_lerp(ctx->desc->color_b, ctx->desc->color_a,
					    rg_smoothstep_f(0.0f, 1.0f, height_value));
			colour = rg_v3(rg_clamp01(colour.x + horizon * 0.9f),
				       rg_clamp01(colour.y + horizon * 0.6f),
				       rg_clamp01(colour.z + horizon * 0.3f));
		} else {
			colour = texture_palette(ctx, kind, height_value, variation);
		}

		if (format == RG_TEXTURE_R8) {
			row[x] = texture_byte_from_unit((colour.x + colour.y + colour.z) / 3.0f);
		} else {
			uint8_t *texel = row + (size_t)x * 4u;

			texel[0] = texture_byte_from_unit(colour.x);
			texel[1] = texture_byte_from_unit(colour.y);
			texel[2] = texture_byte_from_unit(colour.z);
			texel[3] = 255u;
		}
	}
}

static uint32_t wrap_index(int32_t value, uint32_t size)
{
	int32_t wrapped = value % (int32_t)size;

	if (wrapped < 0) {
		wrapped += (int32_t)size;
	}
	return (uint32_t)wrapped;
}

static void texture_write_normal_row(const rg_tex_ctx *ctx, uint32_t width, const float *previous,
				     const float *current, const float *next, uint8_t *row)
{
	float gain = RG_TEX_NORMAL_GAIN * ctx->strength;
	uint32_t x;

	for (x = 0; x < width; x++) {
		float left = current[wrap_index((int32_t)x - 1, width)];
		float right = current[wrap_index((int32_t)x + 1, width)];
		rg_vec3 normal = rg_v3_normalize(rg_v3(-(right - left) * 0.5f * gain,
						      -(next[x] - previous[x]) * 0.5f * gain,
						      1.0f));
		uint8_t *texel = row + (size_t)x * 4u;

		texel[0] = texture_byte_from_unit(normal.x * 0.5f + 0.5f);
		texel[1] = texture_byte_from_unit(normal.y * 0.5f + 0.5f);
		texel[2] = texture_byte_from_unit(normal.z * 0.5f + 0.5f);
		texel[3] = 255u;
	}
}

static void texture_write_orm_row(const rg_tex_ctx *ctx, uint32_t width, const float *heights,
				  uint8_t *row)
{
	float roughness_base =
		rg_clamp01(ctx->desc->roughness_base > 0.0f ? ctx->desc->roughness_base : 0.8f);
	float metallic_base = rg_clamp01(ctx->desc->metallic_base);
	uint32_t x;

	for (x = 0; x < width; x++) {
		float height_value = heights[x];
		float occlusion = rg_clamp01(0.62f + 0.38f * height_value);
		/* Recesses catch grime and get rougher; exposed faces polish slightly. */
		float roughness =
			rg_clamp_f(roughness_base * (1.18f - 0.36f * height_value), 0.03f, 1.0f);
		uint8_t *texel = row + (size_t)x * 4u;

		texel[0] = texture_byte_from_unit(occlusion);
		texel[1] = texture_byte_from_unit(roughness);
		texel[2] = texture_byte_from_unit(metallic_base);
		texel[3] = 255u;
	}
}

static void texture_filter_chain(rg_texture_data *data, uint32_t bpp)
{
	bool srgb = texture_format_is_srgb(data->format);
	uint32_t level;

	for (level = 1; level < data->mip_count; level++) {
		const uint8_t *source = data->pixels + data->mip_offsets[level - 1];
		uint8_t *target = data->pixels + data->mip_offsets[level];
		uint32_t source_width = texture_mip_dimension(data->width, level - 1);
		uint32_t source_height = texture_mip_dimension(data->height, level - 1);
		uint32_t target_width = texture_mip_dimension(data->width, level);
		uint32_t target_height = texture_mip_dimension(data->height, level);
		uint32_t y;
		uint32_t x;

		for (y = 0; y < target_height; y++) {
			uint32_t row0 = 2u * y < source_height ? 2u * y : source_height - 1u;
			uint32_t row1 =
				2u * y + 1u < source_height ? 2u * y + 1u : source_height - 1u;

			for (x = 0; x < target_width; x++) {
				uint32_t col0 = 2u * x < source_width ? 2u * x : source_width - 1u;
				uint32_t col1 =
					2u * x + 1u < source_width ? 2u * x + 1u : source_width - 1u;
				const uint8_t *s00 =
					source + ((size_t)row0 * source_width + col0) * bpp;
				const uint8_t *s01 =
					source + ((size_t)row0 * source_width + col1) * bpp;
				const uint8_t *s10 =
					source + ((size_t)row1 * source_width + col0) * bpp;
				const uint8_t *s11 =
					source + ((size_t)row1 * source_width + col1) * bpp;
				uint8_t *out = target + ((size_t)y * target_width + x) * bpp;
				uint32_t channel;

				for (channel = 0; channel < bpp; channel++) {
					bool colour_channel = srgb && channel < 3u;
					float a;
					float b;
					float c;
					float d;
					float sum;

					if (colour_channel) {
						float fa = (float)s00[channel] * (1.0f / 255.0f);
						float fb = (float)s01[channel] * (1.0f / 255.0f);
						float fc = (float)s10[channel] * (1.0f / 255.0f);
						float fd = (float)s11[channel] * (1.0f / 255.0f);
						a = fa * fa;
						b = fb * fb;
						c = fc * fc;
						d = fd * fd;
					} else {
						a = (float)s00[channel] * (1.0f / 255.0f);
						b = (float)s01[channel] * (1.0f / 255.0f);
						c = (float)s10[channel] * (1.0f / 255.0f);
						d = (float)s11[channel] * (1.0f / 255.0f);
					}
					sum = (a + b + c + d) * 0.25f;
					if (colour_channel) {
						sum = sqrtf(sum);
					}
					out[channel] = (uint8_t)(sum * 255.0f + 0.5f);
				}
			}
		}
	}
}

bool rg_texture_generate(const rg_texture_gen_desc *desc, rg_texture_data *out_data,
			 rg_arena *arena)
{
	rg_tex_ctx ctx;
	rg_texture_format format;
	float previous[RG_TEX_MAX_SIZE];
	float current[RG_TEX_MAX_SIZE];
	float next[RG_TEX_MAX_SIZE];
	uint8_t *pixels;
	uint32_t *mip_offsets;
	uint32_t width;
	uint32_t height;
	uint32_t bpp;
	uint32_t mip_count;
	uint32_t row;
	size_t stride;
	size_t total;

	if (!desc || !out_data || !arena) {
		return false;
	}

	format = texture_format_for_kind(desc->kind);
	bpp = texture_bytes_per_pixel(format);
	if (bpp == 0) {
		return false;
	}

	width = desc->width ? desc->width : RG_TEX_DEFAULT_SIZE;
	height = desc->height ? desc->height : RG_TEX_DEFAULT_SIZE;
	if (width > RG_TEX_MAX_SIZE) {
		width = RG_TEX_MAX_SIZE;
	}
	if (height > RG_TEX_MAX_SIZE) {
		height = RG_TEX_MAX_SIZE;
	}

	mip_count = texture_mip_count_for(width, height);
	total = texture_chain_bytes(width, height, bpp, mip_count);

	pixels = rg_arena_alloc(arena, total, RG_ARENA_DEFAULT_ALIGN);
	mip_offsets = rg_arena_alloc(arena, (size_t)mip_count * sizeof(uint32_t),
				     RG_ARENA_DEFAULT_ALIGN);
	if (!pixels || !mip_offsets) {
		return false;
	}
	texture_fill_offsets(width, height, bpp, mip_count, mip_offsets);

	memset(out_data, 0, sizeof(*out_data));
	out_data->width = width;
	out_data->height = height;
	out_data->format = format;
	out_data->mip_count = mip_count;
	out_data->pixels = pixels;
	out_data->mip_offsets = mip_offsets;

	ctx = texture_context(desc, desc->kind);
	stride = (size_t)width * bpp;

	texture_height_row(&ctx, desc->kind, width, height, height - 1u, previous);
	texture_height_row(&ctx, desc->kind, width, height, 0u, current);

	for (row = 0; row < height; row++) {
		uint8_t *target = pixels + (size_t)row * stride;

		texture_height_row(&ctx, desc->kind, width, height, (row + 1u) % height, next);
		if (desc->kind == RG_TEXGEN_NORMAL) {
			texture_write_normal_row(&ctx, width, previous, current, next, target);
		} else if (desc->kind == RG_TEXGEN_ORM) {
			texture_write_orm_row(&ctx, width, current, target);
		} else {
			texture_write_colour_row(&ctx, desc->kind, width, format, current, target);
		}

		memcpy(previous, current, (size_t)width * sizeof(float));
		memcpy(current, next, (size_t)width * sizeof(float));
	}

	texture_filter_chain(out_data, bpp);
	return true;
}

void rg_texture_build_mips(rg_texture_data *data, rg_arena *arena)
{
	uint8_t *pixels;
	uint32_t *mip_offsets;
	uint32_t bpp;
	uint32_t mip_count;
	size_t total;

	if (!data || !arena) {
		return;
	}
	bpp = texture_bytes_per_pixel(data->format);
	/* Only 8-bit formats are filtered: averaging half floats through a byte
	 * pointer would smear their bit patterns, so a 16F texture keeps the single
	 * level it was handed. */
	if (bpp == 0 || bpp > 4u || data->width == 0 || data->height == 0) {
		data->mip_count = data->mip_count ? data->mip_count : 1u;
		return;
	}

	mip_count = texture_mip_count_for(data->width, data->height);
	total = texture_chain_bytes(data->width, data->height, bpp, mip_count);
	pixels = rg_arena_alloc(arena, total, RG_ARENA_DEFAULT_ALIGN);
	mip_offsets = rg_arena_alloc(arena, (size_t)mip_count * sizeof(uint32_t),
				     RG_ARENA_DEFAULT_ALIGN);
	if (!pixels || !mip_offsets) {
		return;
	}
	texture_fill_offsets(data->width, data->height, bpp, mip_count, mip_offsets);

	if (data->pixels) {
		memcpy(pixels, data->pixels, (size_t)data->width * data->height * bpp);
	} else {
		memset(pixels, 0, (size_t)data->width * data->height * bpp);
	}

	data->pixels = pixels;
	data->mip_offsets = mip_offsets;
	data->mip_count = mip_count;
	texture_filter_chain(data, bpp);
}
