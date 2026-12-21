#include "rg_mat.h"

#include <math.h>
#include <string.h>

#include "../core/math/rg_noise.h"

/* Material generation.
 *
 * One pattern evaluation per texel, then one packing pass. The pattern pass writes
 * a small per-texel record (relief, roughness, metallic, cavity, tone, wear,
 * emissive, micro) into a temporary field; the packing pass turns that into the
 * three maps and derives the normal from the relief of the neighbouring texels, so
 * no pattern is evaluated twice and the normal, the colour and the ORM pack are
 * guaranteed to describe the same surface.
 *
 * Tiling: every frequency is an integer number of cycles across the tile and every
 * noise lookup goes through rg_tileable_fbm2 with that cycle count as its lattice
 * period. Opposite edges therefore match exactly, including the normal map, whose
 * gradient wraps. Anisotropic fields scale one axis by an integer multiple of the
 * other, which keeps the wrap exact.
 */

#define RG_MAT_MIN_SIZE 64u
#define RG_MAT_MAX_SIZE 4096u

typedef struct {
	const char *name;
	rg_vec3 tint;	   /* primary colour */
	rg_vec3 accent;	   /* wear, second colour, dust */
	float tile_metres;
	float wear;
	float roughness;
	float metallic;
	float relief_metres; /* world height amplitude of the pattern's 0..1 range */
	float ao_floor;	     /* how dark a fully occluded seam gets */
	float cavity_gain;   /* how strongly relief curvature occludes */
	uint32_t macro_cycles;
	uint32_t meso_cycles;
	uint32_t micro_cycles;
	bool supported;
} mat_family_def;

/* Authored defaults. A family's numbers are its identity: the roughness band, the
 * metalness, the relief and the three frequencies are what make it readable at 1:1
 * next to another family, so they live here and nowhere else. */
static const mat_family_def g_family[RG_MAT_FAMILY_COUNT] = {
	[RG_MAT_PAINTED_METAL] = { "painted_metal", { 0.30f, 0.36f, 0.27f }, { 0.62f, 0.63f, 0.65f },
				   1.20f, 0.35f, 0.46f, 0.0f, 0.0016f, 0.38f, 3.5f, 2u, 18u, 190u, true },
	[RG_MAT_BARE_METAL] = { "bare_metal", { 0.55f, 0.56f, 0.58f }, { 0.33f, 0.34f, 0.36f },
				1.00f, 0.25f, 0.28f, 1.0f, 0.0009f, 0.55f, 3.0f, 2u, 26u, 210u, false },
	[RG_MAT_MACHINED_METAL] = { "machined_metal", { 0.58f, 0.59f, 0.60f },
				    { 0.36f, 0.36f, 0.37f }, 0.80f, 0.15f, 0.32f, 1.0f, 0.0008f,
				    0.55f, 3.0f, 2u, 40u, 260u, true },
	[RG_MAT_ANODISED] = { "anodised", { 0.12f, 0.14f, 0.19f }, { 0.70f, 0.71f, 0.72f }, 1.00f,
			      0.10f, 0.32f, 0.65f, 0.0006f, 0.55f, 3.0f, 2u, 30u, 220u, true },
	[RG_MAT_CARBON] = { "carbon", { 0.055f, 0.057f, 0.062f }, { 0.14f, 0.145f, 0.15f }, 0.55f,
			    0.05f, 0.30f, 0.10f, 0.0008f, 0.60f, 3.0f, 2u, 24u, 200u, true },
	[RG_MAT_GUNMETAL] = { "gunmetal", { 0.27f, 0.28f, 0.30f }, { 0.44f, 0.45f, 0.47f }, 1.10f,
			      0.45f, 0.42f, 1.0f, 0.0015f, 0.40f, 3.5f, 2u, 20u, 180u, true },
	[RG_MAT_RUBBER] = { "rubber", { 0.055f, 0.055f, 0.057f }, { 0.12f, 0.12f, 0.12f }, 0.55f,
			    0.10f, 0.88f, 0.0f, 0.0020f, 0.50f, 3.0f, 3u, 26u, 200u, true },
	[RG_MAT_GLASS] = { "glass", { 0.030f, 0.034f, 0.038f }, { 0.75f, 0.78f, 0.80f }, 1.60f,
			   0.05f, 0.05f, 0.0f, 0.0002f, 0.85f, 1.5f, 1u, 6u, 90u, true },
	[RG_MAT_PLASTIC] = { "plastic", { 0.16f, 0.17f, 0.19f }, { 0.30f, 0.31f, 0.33f }, 0.70f,
			     0.05f, 0.34f, 0.0f, 0.0004f, 0.75f, 2.0f, 2u, 14u, 160u, false },
	[RG_MAT_EMISSIVE] = { "emissive", { 0.10f, 0.12f, 0.14f }, { 0.60f, 0.85f, 1.0f }, 0.60f,
			      0.0f, 0.30f, 0.0f, 0.0004f, 0.70f, 2.0f, 2u, 12u, 140u, false },
	[RG_MAT_ROCK] = { "rock", { 0.40f, 0.37f, 0.335f }, { 0.44f, 0.395f, 0.33f }, 2.40f, 0.40f,
			  0.80f, 0.0f, 0.030f, 0.25f, 3.0f, 3u, 22u, 240u, true },
	[RG_MAT_DUST] = { "dust", { 0.52f, 0.44f, 0.34f }, { 0.62f, 0.55f, 0.44f }, 1.60f, 0.15f,
			  0.88f, 0.0f, 0.006f, 0.60f, 2.0f, 3u, 24u, 260u, false },
	[RG_MAT_ICE] = { "ice", { 0.62f, 0.74f, 0.80f }, { 0.86f, 0.92f, 0.96f }, 2.00f, 0.10f,
			 0.14f, 0.0f, 0.004f, 0.55f, 2.5f, 2u, 16u, 180u, false },
	[RG_MAT_HIDE] = { "hide", { 0.26f, 0.24f, 0.20f }, { 0.34f, 0.20f, 0.16f }, 1.10f, 0.20f,
			  0.56f, 0.0f, 0.0130f, 0.45f, 3.0f, 3u, 14u, 150u, true },
	[RG_MAT_SKIN] = { "skin", { 0.62f, 0.47f, 0.39f }, { 0.52f, 0.34f, 0.29f }, 0.42f, 0.10f,
			  0.52f, 0.0f, 0.0007f, 0.70f, 2.0f, 2u, 20u, 260u, true },
	[RG_MAT_CLOTH] = { "cloth", { 0.30f, 0.32f, 0.28f }, { 0.20f, 0.21f, 0.19f }, 0.40f, 0.10f,
			   0.90f, 0.0f, 0.0014f, 0.55f, 2.5f, 3u, 30u, 240u, true },
	/* Sprayed is not a tint of brushed: it is a different response. Rougher, softer
	   relief and no directional band, because the one thing a sprayed panel must not
	   do is show a toolpath. */
	[RG_MAT_SPRAYED_PAINT] = { "sprayed_paint", { 0.36f, 0.40f, 0.35f },
				   { 0.42f, 0.43f, 0.44f }, 1.10f, 0.20f, 0.56f, 0.0f, 0.0012f,
				   0.40f, 0.40f, 3u, 24u, 180u, true },
};

/* One texel of the pattern field. Roughness and metallic are bytes because the
 * maps they end up in are bytes and quantising them earlier loses nothing; the
 * relief stays a float because the normal is derived from its gradient. */
typedef struct {
	float height;
	uint8_t roughness;
	uint8_t metallic;
	uint8_t cavity;
	uint8_t tone;
	uint8_t wear;
	uint8_t emissive;
	uint8_t micro;
	uint8_t pad;
} mat_texel;

typedef struct {
	const rg_mat_desc *desc;
	const mat_family_def *def;
	rg_mat_bands bands;
	rg_vec3 tint;
	rg_vec3 accent;
	float tile_metres;
	float wear;
	float detail;
	uint32_t seed;
} mat_ctx;

static uint8_t mat_byte(float value)
{
	float scaled = rg_clamp01(value) * 255.0f + 0.5f;

	return (uint8_t)scaled;
}

static uint32_t mat_gcd(uint32_t a, uint32_t b)
{
	while (b != 0u) {
		uint32_t t = a % b;

		a = b;
		b = t;
	}
	return a == 0u ? 1u : a;
}

/* Tileable fractal noise at `cycles` across the tile, in [-1, 1]. */
static float mat_noise(const mat_ctx *c, float u, float v, uint32_t cycles, int octaves,
		       uint32_t salt)
{
	rg_fbm_desc desc;
	float period = (float)cycles;

	desc.octaves = octaves;
	desc.frequency = 1.0f;
	desc.lacunarity = 2.0f;
	desc.gain = 0.5f;
	desc.seed = c->seed + salt * 0x85ebca6bu;
	return rg_tileable_fbm2(desc, u * period, v * period, period);
}

/* Anisotropic noise: `cycles` along one axis and an integer multiple along the
 * other. The lattice period is the smaller count's divisor, so the tile still
 * wraps exactly and the field reads as streaks rather than as a stretched pattern
 * that repeats. */
static float mat_streak(const mat_ctx *c, float u, float v, uint32_t across, uint32_t multiple,
			int octaves, uint32_t salt)
{
	rg_fbm_desc desc;
	uint32_t cycles_along = across * multiple;
	uint32_t period = mat_gcd(across, cycles_along);

	desc.octaves = octaves;
	desc.frequency = 1.0f;
	desc.lacunarity = 2.0f;
	desc.gain = 0.5f;
	desc.seed = c->seed + salt * 0x85ebca6bu;
	if (c->desc->anisotropy) {
		return rg_tileable_fbm2(desc, u * (float)cycles_along, v * (float)across,
					(float)period);
	}
	return rg_tileable_fbm2(desc, u * (float)across, v * (float)cycles_along, (float)period);
}

/* Tileable cellular noise: nearest and second-nearest feature distances, plus the
 * nearest cell's identifier in [0, 1). The lattice wraps at `cells`, so a cell on
 * the tile edge finds the feature that continues on the opposite edge. */
static void mat_cells(float u, float v, uint32_t cells, uint32_t seed, float *out_f1,
		      float *out_f2, float *out_id)
{
	float x = u * (float)cells;
	float y = v * (float)cells;
	int32_t base_x = (int32_t)floorf(x);
	int32_t base_y = (int32_t)floorf(y);
	float best = 8.0f;
	float second = 8.0f;
	float best_id = 0.0f;
	int32_t dy;

	for (dy = -1; dy <= 1; dy++) {
		int32_t dx;

		for (dx = -1; dx <= 1; dx++) {
			int32_t cx = base_x + dx;
			int32_t cy = base_y + dy;
			int32_t wx = ((cx % (int32_t)cells) + (int32_t)cells) % (int32_t)cells;
			int32_t wy = ((cy % (int32_t)cells) + (int32_t)cells) % (int32_t)cells;
			uint32_t h = rg_hash_u32((uint32_t)wx * 73856093u ^ (uint32_t)wy * 19349663u ^
						 seed);
			float fx = (float)cx + (float)(h & 0xffffu) * (1.0f / 65535.0f);
			float fy = (float)cy + (float)((h >> 16) & 0xffffu) * (1.0f / 65535.0f);
			float d = sqrtf((fx - x) * (fx - x) + (fy - y) * (fy - y));

			if (d < best) {
				second = best;
				best = d;
				best_id = (float)(rg_hash_u32(h) & 0xffffffu) * (1.0f / 16777215.0f);
			} else if (d < second) {
				second = d;
			}
		}
	}
	*out_f1 = best;
	*out_f2 = second;
	*out_id = best_id;
}

/* --- painted metal -------------------------------------------------------
 *
 * A sprayed coat over steel. What tells it apart from bare metal is that the
 * specular is dielectric (no metalness) until wear breaks through, the relief is
 * the coat's own orange peel rather than tooling, and the wear is a field of
 * chipped islands with bright metal in them, not a uniform fade.
 */
static void mat_paint_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float macro = mat_noise(c, u, v, c->def->macro_cycles, 3, 11u);
	float peel = mat_noise(c, u, v, c->def->meso_cycles, 3, 12u);
	float pit = mat_noise(c, u, v, c->def->meso_cycles * 3u, 2, 13u);
	float grain = mat_noise(c, u, v, c->def->micro_cycles, 2, 14u) * 0.5f + 0.5f;
	/* Thin lines along the grain: one axis carries many more cycles than the
	 * other, so the noise reads as scratches instead of blobs. */
	float scratch = mat_streak(c, u, v, c->def->meso_cycles / 2u, 40u, 2, 15u);
	float chip = mat_noise(c, u, v, c->def->meso_cycles * 2u, 3, 16u) * 0.5f + 0.5f;
	float scratch_mask = 1.0f - rg_clamp01(fabsf(scratch) * 26.0f);
	/* Wear is the tops of a broken field: most of the coat survives, a minority of
	 * islands are through to metal. Raising `wear` moves the threshold, not the
	 * amplitude, so a lightly worn panel still has whole paint. */
	float wear_threshold = 0.90f - 0.55f * c->wear;
	float chip_amount = rg_smoothstep_f(wear_threshold, wear_threshold + 0.10f, chip);
	float wear = rg_clamp01(chip_amount + scratch_mask * 0.65f * c->wear);

	t->height = 0.55f + macro * 0.05f * c->bands.weight[RG_MAT_BAND_MACRO] +
		    (peel * 0.055f + pit * 0.03f) * c->detail * c->bands.weight[RG_MAT_BAND_MESO] +
		    grain * 0.02f * c->detail * c->bands.weight[RG_MAT_BAND_MICRO];
	t->height = rg_clamp01(t->height - wear * 0.10f);
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + peel * 0.05f + grain * 0.05f -
					   wear * 0.20f));
	/* Paint is dielectric; only the worn islands are metal, and they are polished by
	 * the same wear that removed the coat. */
	t->metallic = mat_byte(wear);
	t->cavity = mat_byte(rg_clamp01(1.0f - rg_max_f(0.0f, pit) * 0.35f - scratch_mask * 0.2f));
	t->tone = mat_byte(macro * 0.5f + 0.5f);
	t->wear = mat_byte(wear);
	t->emissive = 0u;
	t->micro = mat_byte(grain);
}

/* --- rock ----------------------------------------------------------------
 *
 * Bedded mineral. The macro band is the bedding planes and the plate structure,
 * the meso band is the crack network between plates, the micro band is the grain
 * the surface takes a raking light from. Colour follows the same bands: the strata
 * tone varies, the cracks are dark, and dust settles into the low places.
 */
static void mat_rock_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float warp = mat_noise(c, u, v, c->def->macro_cycles, 3, 21u);
	float bedding = 0.5f + 0.5f * sinf((v * (float)c->def->macro_cycles + warp * 0.55f) * RG_TAU);
	float plate = mat_noise(c, u, v, c->def->macro_cycles, 5, 22u) * 0.5f + 0.5f;
	float detail = mat_noise(c, u, v, c->def->meso_cycles, 4, 23u) * 0.5f + 0.5f;
	float grain = mat_noise(c, u, v, c->def->micro_cycles, 2, 24u) * 0.5f + 0.5f;
	float f1;
	float f2;
	float cell_id;

	mat_cells(u, v, c->def->meso_cycles / 2u, c->seed + 0x51ed270bu, &f1, &f2, &cell_id);
	/* A crack is where two plates nearly meet: the gap between the nearest and the
	 * second-nearest feature goes to zero on the boundary between cells. */
	{
		float gap = rg_clamp01((f2 - f1) * 14.0f);
		/* The crack network is meso detail: at a distance it has to fade with the
		   band that carries it, or the far texture keeps a full-strength seam pattern
		   its relief no longer has. */
		float crack = (1.0f - rg_smoothstep_f(0.0f, 0.25f, gap)) *
			      c->bands.weight[RG_MAT_BAND_MESO];
		float plates = cell_id * c->bands.weight[RG_MAT_BAND_MESO];

		t->height = 0.45f + (plate - 0.5f) * 0.55f * c->bands.weight[RG_MAT_BAND_MACRO] +
			    (bedding - 0.5f) * 0.10f * c->bands.weight[RG_MAT_BAND_MACRO] +
			    (detail - 0.5f) * 0.32f * c->detail * c->bands.weight[RG_MAT_BAND_MESO] +
			    (grain - 0.5f) * 0.12f * c->detail * c->bands.weight[RG_MAT_BAND_MICRO];
		t->height = rg_clamp01(t->height - crack * 0.30f);
		t->roughness = mat_byte(rg_clamp01(c->def->roughness + (detail - 0.5f) * 0.16f +
						   crack * 0.08f - (grain - 0.5f) * 0.05f));
		t->metallic = 0u;
		t->cavity = mat_byte(rg_clamp01(1.0f - crack * 0.75f - (1.0f - plate) * 0.15f));
		t->tone = mat_byte(rg_clamp01(bedding * 0.45f + plate * 0.35f + plates * 0.20f));
		t->wear = mat_byte(rg_clamp01((1.0f - crack) * 0.6f + (grain - 0.5f) * 0.4f));
		t->emissive = 0u;
		t->micro = mat_byte(grain);
	}
}

/* --- alien hide ----------------------------------------------------------
 *
 * Scaled skin: a field of overlapping domes with recessed seams between them, a
 * finer ripple across each scale and pores at the smallest band. Colour follows the
 * cells -- each scale carries its own tone and the markings sit on the scale tops --
 * which is what makes a hide read as skin instead of as rough rock.
 */
static void mat_hide_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float f1;
	float f2;
	float cell_id;
	float macro = mat_noise(c, u, v, c->def->macro_cycles, 3, 31u) * 0.5f + 0.5f;
	float ripple = mat_noise(c, u, v, c->def->meso_cycles * 3u, 3, 32u) * 0.5f + 0.5f;
	float pore = mat_noise(c, u, v, c->def->micro_cycles, 2, 33u) * 0.5f + 0.5f;
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];

	mat_cells(u, v, c->def->meso_cycles / 2u, c->seed + 0x2f1e3d4bu, &f1, &f2, &cell_id);
	{
		float seam = (1.0f - rg_smoothstep_f(0.0f, 0.22f, rg_clamp01((f2 - f1) * 16.0f))) * meso;
		float dome = (1.0f - rg_clamp01(f1 * 3.0f)) * meso;

		t->height = 0.5f + (macro - 0.5f) * 0.18f * c->bands.weight[RG_MAT_BAND_MACRO] +
			    (dome - 0.4f) * 0.30f + (ripple - 0.5f) * 0.16f * c->detail +
			    (pore - 0.5f) * 0.10f * c->detail * micro - seam * 0.34f;
		t->height = rg_clamp01(t->height);
		t->roughness = mat_byte(rg_clamp01(c->def->roughness + (ripple - 0.5f) * 0.14f +
						   seam * 0.10f - dome * 0.05f));
		t->metallic = 0u;
		t->cavity = mat_byte(rg_clamp01(1.0f - seam * 0.8f - (1.0f - dome) * 0.12f));
		t->tone = mat_byte(rg_clamp01(macro * 0.45f + cell_id * 0.45f + dome * 0.18f));
		t->wear = mat_byte(rg_clamp01((ripple * 0.6f + dome * 0.4f) * 0.9f + seam * 0.1f));
		t->emissive = 0u;
		t->micro = mat_byte(pore);
	}
}

/* --- human skin ----------------------------------------------------------
 *
 * The opposite problem to hide: almost no relief and no pattern, so the read has to
 * come from how the roughness and the colour vary. Pores at the micro band, fine
 * creases at the meso band, and the slow mottle a forearm actually has.
 */
static void mat_skin_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float macro = mat_noise(c, u, v, c->def->macro_cycles, 3, 41u) * 0.5f + 0.5f;
	float crease = mat_streak(c, u, v, c->def->meso_cycles / 2u, 3u, 3, 42u) * 0.5f + 0.5f;
	float pore_f1;
	float pore_f2;
	float pore_id;
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];
	float meso = c->bands.weight[RG_MAT_BAND_MESO];

	mat_cells(u, v, c->def->micro_cycles / 4u, c->seed ^ 0x5b1c7u, &pore_f1, &pore_f2, &pore_id);
	{
		float pore = rg_clamp01(1.0f - pore_f1 * 4.0f) * micro;
		float crease_dip = rg_smoothstep_f(0.55f, 0.95f, crease) * meso;

		t->height = 0.55f + (macro - 0.5f) * 0.06f * c->bands.weight[RG_MAT_BAND_MACRO] +
			    (crease - 0.5f) * 0.035f * c->detail * meso - pore * 0.14f -
			    crease_dip * 0.05f;
		t->height = rg_clamp01(t->height);
		/* Glossy where the skin is stretched, matte where oil pools: the pores are the
		   rough end and the creases hold a little shadow. */
		t->roughness = mat_byte(rg_clamp01(c->def->roughness + (macro - 0.5f) * 0.16f +
						   pore * 0.18f + crease_dip * 0.04f));
		t->metallic = 0u;
		t->cavity = mat_byte(rg_clamp01(1.0f - pore * 0.55f - crease_dip * 0.20f -
						(1.0f - macro) * 0.06f));
		t->tone = mat_byte(rg_clamp01(macro * 0.55f + pore_id * 0.45f));
		/* `wear` is the flush mask here: more blood near the surface in the creases,
		   which the palette reads as redness rather than as chipping. */
		t->wear = mat_byte(rg_clamp01(crease_dip * 0.7f + (1.0f - macro) * 0.3f));
		t->emissive = 0u;
		t->micro = mat_byte(pore_id);
	}
}

/* --- rubber --------------------------------------------------------------
 *
 * Vulcanised black: a pebbled surface at the meso band, grain at the micro band,
 * mould parting lines as shallow grooves, and a roughness high enough that nearly
 * all of its response is a broad sheen rather than a highlight.
 */
static void mat_rubber_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float f1;
	float f2;
	float cell_id;
	float grain = mat_noise(c, u, v, c->def->micro_cycles, 2, 51u) * 0.5f + 0.5f;
	float mould = mat_streak(c, u, v, c->def->macro_cycles, 24u, 2, 52u);
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];
	float groove = (1.0f - rg_clamp01(fabsf(mould) * 22.0f)) * meso;

	mat_cells(u, v, c->def->meso_cycles, c->seed + 0x9a3fu, &f1, &f2, &cell_id);
	{
		float pebble = (1.0f - rg_clamp01(f1 * 2.4f)) * meso;

		t->height = 0.5f + (pebble - 0.35f) * 0.20f +
			    (grain - 0.5f) * 0.14f * c->detail * micro - groove * 0.16f;
		t->height = rg_clamp01(t->height);
		t->roughness = mat_byte(rg_clamp01(c->def->roughness + (grain - 0.5f) * 0.08f -
						   pebble * 0.05f));
		t->metallic = 0u;
		t->cavity = mat_byte(rg_clamp01(1.0f - groove * 0.55f - (1.0f - pebble) * 0.18f));
		t->tone = mat_byte(rg_clamp01(pebble * 0.7f + cell_id * 0.3f));
		t->wear = 0u;
		t->emissive = 0u;
		t->micro = mat_byte(grain);
	}
}

/* --- cloth ---------------------------------------------------------------
 *
 * A woven sheet: warp and weft crossing on an alternating twill, fuzz at the micro
 * band, and a cavity that lives in the gaps between threads. Integer cycle counts
 * keep it tileable, and the parity of the cell decides which thread is on top,
 * which is what makes it read as cloth instead of as a grid.
 */
static void mat_cloth_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	uint32_t threads = c->def->meso_cycles;
	float fuzz = mat_noise(c, u, v, c->def->micro_cycles, 2, 61u) * 0.5f + 0.5f;
	float slub = mat_noise(c, u, v, c->def->macro_cycles * 2u, 2, 62u) * 0.5f + 0.5f;
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];
	float warp = 0.5f + 0.5f * sinf((u + (slub - 0.5f) * 0.08f) * (float)threads * RG_TAU);
	float weft = 0.5f + 0.5f * sinf(v * (float)threads * RG_TAU);
	/* Warp and weft as a product rather than by parity: the crossing is where both
	   are high, the gap where either is low, and the field stays continuous across
	   every cell boundary, which is what keeps the weave seamless. */
	float on_top = warp * weft;
	float under = 0.5f * (warp + weft);

	t->height = 0.45f + on_top * 0.30f * meso + under * 0.10f * meso +
		    (fuzz - 0.5f) * 0.10f * c->detail * micro +
		    (slub - 0.5f) * 0.06f * c->bands.weight[RG_MAT_BAND_MACRO];
	t->height = rg_clamp01(t->height);
	t->roughness = mat_byte(rg_clamp01(c->def->roughness - on_top * 0.06f +
					   (fuzz - 0.5f) * 0.05f));
	t->metallic = 0u;
	t->cavity = mat_byte(rg_clamp01(0.45f + on_top * 0.40f + under * 0.15f));
	t->tone = mat_byte(rg_clamp01(on_top * 0.6f + slub * 0.4f));
	t->wear = mat_byte(rg_clamp01(fuzz));
	t->emissive = 0u;
	t->micro = mat_byte(fuzz);
}

/* --- machined metal ------------------------------------------------------
 *
 * A tool bit leaves one direction of marks: a tight, high-frequency ripple across
 * the feed direction and almost nothing along it, plus scallops where the pass
 * stepped over. That anisotropy is the whole read -- machined aluminium looks like
 * brushed steel turned ninety degrees and polished, not like a rougher steel.
 */
static void mat_machined_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float feed = mat_streak(c, u, v, c->def->macro_cycles, 90u, 2, 71u);
	float scallop = mat_noise(c, u, v, c->def->meso_cycles, 3, 72u);
	float grain = mat_noise(c, u, v, c->def->micro_cycles, 2, 73u);
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];
	float tool = 0.5f + 0.5f * feed;

	t->height = 0.55f + (tool - 0.5f) * 0.16f * meso + scallop * 0.05f * c->detail * meso +
		    grain * 0.03f * c->detail * micro;
	t->height = rg_clamp01(t->height);
	/* The highlight is tight and it varies with the pass, which is what a machined
	   face does when the light rakes it. */
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + (tool - 0.5f) * 0.16f +
					   scallop * 0.05f));
	t->metallic = 255u;
	t->cavity = mat_byte(rg_clamp01(1.0f - (1.0f - tool) * 0.25f));
	t->tone = mat_byte(tool);
	t->wear = 0u;
	t->emissive = 0u;
	t->micro = mat_byte(grain * 0.5f + 0.5f);
}

/* --- anodised aluminium ---------------------------------------------------
 *
 * A dye in a thin oxide layer over metal. It keeps a metal's specular tint while
 * the colour comes from the film, the surface is nearly as smooth as the metal
 * under it, and it fades unevenly where the bath was weak -- which is what
 * separates it from paint at a glance: paint is dielectric and anodising is not.
 */
static void mat_anodised_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float bath = mat_noise(c, u, v, c->def->macro_cycles, 3, 81u);
	float film = mat_noise(c, u, v, c->def->meso_cycles, 3, 82u);
	float pore = mat_noise(c, u, v, c->def->micro_cycles, 2, 83u) * 0.5f + 0.5f;
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];

	t->height = 0.56f + (bath - 0.5f) * 0.05f + film * 0.035f * c->detail * meso +
		    (pore - 0.5f) * 0.02f * c->detail * micro;
	t->height = rg_clamp01(t->height);
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + film * 0.09f +
					   (pore - 0.5f) * 0.05f));
	/* Half metal: the oxide is dielectric but thin enough that the metal underneath
	   still sets the specular colour. */
	t->metallic = mat_byte(rg_clamp01(0.55f + bath * 0.10f));
	t->cavity = mat_byte(rg_clamp01(1.0f - rg_max_f(0.0f, -film) * 0.2f));
	t->tone = mat_byte(bath * 0.5f + 0.5f);
	t->wear = 0u;
	t->emissive = 0u;
	t->micro = mat_byte(pore);
}

/* --- gunmetal -------------------------------------------------------------
 *
 * Cast and blasted: a blotchy, slightly pitted face that scatters rather than
 * reflects, dark enough that its specular is a sheen instead of a highlight. The
 * pits and the blotches are what tell it from machined metal at 1:1.
 */
static void mat_gunmetal_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float f1;
	float f2;
	float cell_id;
	float blotch = mat_noise(c, u, v, c->def->macro_cycles, 3, 91u);
	float cast = mat_noise(c, u, v, c->def->meso_cycles, 3, 92u);
	float grain = mat_noise(c, u, v, c->def->micro_cycles, 2, 93u) * 0.5f + 0.5f;
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];

	mat_cells(u, v, c->def->micro_cycles / 8u, c->seed + 0x71b3u, &f1, &f2, &cell_id);
	{
		float pit = (1.0f - rg_clamp01(f1 * 3.0f)) * micro;

		t->height = 0.55f + blotch * 0.06f + cast * 0.17f * c->detail * meso +
			    (grain - 0.5f) * 0.06f * c->detail * micro - pit * 0.10f;
		t->height = rg_clamp01(t->height);
		t->roughness = mat_byte(rg_clamp01(c->def->roughness + cast * 0.12f + pit * 0.10f));
		t->metallic = 255u;
		t->cavity = mat_byte(rg_clamp01(1.0f - pit * 0.45f - (1.0f - (cast * 0.5f + 0.5f)) * 0.12f));
		t->tone = mat_byte(rg_clamp01(blotch * 0.5f + 0.5f));
		t->wear = 0u;
		t->emissive = 0u;
		t->micro = mat_byte(grain);
	}
}

/* --- carbon composite -----------------------------------------------------
 *
 * A twill: two fibre directions crossing in a repeating stagger, each bundle with
 * its own fine streaks, under a resin that makes the whole thing glossy. The sheen
 * follows the weave, so the surface reads as anisotropic cloth-in-plastic rather
 * than as dark plastic with a pattern drawn on it.
 */
static void mat_carbon_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	uint32_t bundles = c->def->meso_cycles;
	float warp = 0.5f + 0.5f * sinf(u * (float)bundles * RG_TAU);
	float weft = 0.5f + 0.5f * sinf(v * (float)bundles * RG_TAU);
	float fibre_u = mat_streak(c, u, v, c->def->micro_cycles, 3u, 2, 101u) * 0.5f + 0.5f;
	float fibre_v = mat_streak(c, u, v, c->def->micro_cycles, 3u, 2, 102u) * 0.5f + 0.5f;
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float micro = c->bands.weight[RG_MAT_BAND_MICRO];
	float cross = warp * weft;
	float top = rg_max_f(warp, weft);
	float fibre = ((warp > weft ? fibre_u : fibre_v) - 0.5f);

	t->height = 0.45f + cross * 0.26f * meso + fibre * 0.06f * c->detail * micro;
	t->height = rg_clamp01(t->height);
	/* Resin gloss over bundles that are matte: the roughness difference is the
	   twill read, and it is why carbon never looks like dark paint. */
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + (1.0f - top) * 0.18f +
					   fibre * 0.05f));
	t->metallic = mat_byte(rg_clamp01(c->def->metallic * 255.0f + top * 40.0f));
	t->cavity = mat_byte(rg_clamp01(0.55f + cross * 0.45f));
	t->tone = mat_byte(rg_clamp01(top * 0.7f + cross * 0.3f));
	t->wear = 0u;
	t->emissive = 0u;
	t->micro = mat_byte(fibre_u * 0.5f + 0.5f);
}

/* --- glass ----------------------------------------------------------------
 *
 * Smooth, dark and almost perfectly specular, with the smudges and micro-scratches
 * that make a real pane stop being invisible. Everything here is low amplitude on
 * purpose: a rough glass reads as plastic, and a clean glass reads as nothing.
 */
static void mat_glass_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float smudge = mat_noise(c, u, v, c->def->macro_cycles, 3, 111u) * 0.5f + 0.5f;
	float smear = mat_noise(c, u, v, c->def->meso_cycles, 2, 112u) * 0.5f + 0.5f;
	float scratch = mat_streak(c, u, v, c->def->meso_cycles, 30u, 2, 113u);
	float meso = c->bands.weight[RG_MAT_BAND_MESO];
	float line = (1.0f - rg_clamp01(fabsf(scratch) * 40.0f)) * meso;

	t->height = 0.6f + (smudge - 0.5f) * 0.02f + line * 0.03f;
	t->height = rg_clamp01(t->height);
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + (smudge - 0.5f) * 0.10f +
					   smear * 0.05f + line * 0.08f));
	t->metallic = 0u;
	t->cavity = mat_byte(rg_clamp01(1.0f - line * 0.10f));
	t->tone = mat_byte(smudge);
	t->wear = 0u;
	t->emissive = 0u;
	t->micro = mat_byte(smear * 0.5f + 0.5f);
}

/* --- sprayed paint ---------------------------------------------------------
 *
 * The other kind of painted surface: a panel that came out of a gun, not a plate
 * that went under a brush. Everything here is isotropic on purpose. Painted metal
 * carries a directional stack because a brushed plate has one, and at a panel-sized
 * tile that stack stops being a finish and becomes brush marks across the part --
 * which is why this family exists rather than another wear value.
 *
 * The coat is continuous with a fine orange peel, and wear arrives as a few
 * clusters where the panel has been knocked rather than as dither over the whole
 * surface. Edge wear -- the chips at fasteners and corners that sell a sprayed
 * panel -- needs the geometry, and this generator cannot see it: a scene sets
 * `wear` and, where it has an edge mask, drives it from that. A sprayed panel is
 * intact almost everywhere, so leaving `wear` alone is a better default here than
 * anywhere else in this file.
 */
static void mat_spray_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	float macro = mat_noise(c, u, v, c->def->macro_cycles, 3, 21u);
	float peel = mat_noise(c, u, v, c->def->meso_cycles, 3, 22u);
	float grit = mat_noise(c, u, v, c->def->micro_cycles, 2, 23u) * 0.5f + 0.5f;
	/* Chips come from a large-scale patch mask crossed with a fine threshold, so
	 * they arrive in a few places a panel could plausibly have been knocked. */
	float patch = mat_noise(c, u, v, c->def->macro_cycles * 2u, 3, 24u) * 0.5f + 0.5f;
	float chip = mat_noise(c, u, v, c->def->meso_cycles, 3, 25u) * 0.5f + 0.5f;
	float patch_mask = rg_smoothstep_f(0.54f, 0.74f, patch);
	float wear_threshold = 0.94f - 0.30f * c->wear;
	float chip_amount =
		rg_smoothstep_f(wear_threshold, wear_threshold + 0.06f, chip) * patch_mask;
	float wear = rg_clamp01(chip_amount);

	t->height = 0.55f + macro * 0.030f * c->bands.weight[RG_MAT_BAND_MACRO] +
		    peel * 0.045f * c->detail * c->bands.weight[RG_MAT_BAND_MESO] +
		    grit * 0.015f * c->detail * c->bands.weight[RG_MAT_BAND_MICRO];
	t->height = rg_clamp01(t->height - wear * 0.08f);
	t->roughness = mat_byte(rg_clamp01(c->def->roughness + peel * 0.035f + grit * 0.030f -
					   wear * 0.18f));
	t->metallic = mat_byte(wear);
	t->cavity = mat_byte(rg_clamp01(1.0f - rg_max_f(0.0f, -peel) * 0.10f));
	t->tone = mat_byte(macro * 0.35f + 0.5f);
	t->wear = mat_byte(wear);
	t->emissive = 0u;
	t->micro = mat_byte(grit);
}

static void mat_field(const mat_ctx *c, float u, float v, mat_texel *t)
{
	switch (c->desc->family) {
	case RG_MAT_PAINTED_METAL:
		mat_paint_field(c, u, v, t);
		break;
	case RG_MAT_ROCK:
		mat_rock_field(c, u, v, t);
		break;
	case RG_MAT_HIDE:
		mat_hide_field(c, u, v, t);
		break;
	case RG_MAT_SKIN:
		mat_skin_field(c, u, v, t);
		break;
	case RG_MAT_RUBBER:
		mat_rubber_field(c, u, v, t);
		break;
	case RG_MAT_CLOTH:
		mat_cloth_field(c, u, v, t);
		break;
	case RG_MAT_MACHINED_METAL:
		mat_machined_field(c, u, v, t);
		break;
	case RG_MAT_ANODISED:
		mat_anodised_field(c, u, v, t);
		break;
	case RG_MAT_GUNMETAL:
		mat_gunmetal_field(c, u, v, t);
		break;
	case RG_MAT_CARBON:
		mat_carbon_field(c, u, v, t);
		break;
	case RG_MAT_GLASS:
		mat_glass_field(c, u, v, t);
		break;
	case RG_MAT_SPRAYED_PAINT:
		mat_spray_field(c, u, v, t);
		break;
	default:
		memset(t, 0, sizeof(*t));
		break;
	}
}

/* --- colour -------------------------------------------------------------- */

static void mat_palette(const mat_ctx *c, const mat_texel *t, rg_vec3 *out_colour)
{
	float wear = (float)t->wear * (1.0f / 255.0f);
	float cavity = (float)t->cavity * (1.0f / 255.0f);
	float tone = (float)t->tone * (1.0f / 255.0f);
	float micro = (float)t->micro * (1.0f / 255.0f);
	rg_vec3 colour;

	switch (c->desc->family) {
	case RG_MAT_PAINTED_METAL: {
		/* Coat over steel: paint where the coat survives, bare metal where it does
		 * not, and the cavity darkens both as grime collects. */
		rg_vec3 paint = rg_v3_scale(c->tint, 0.93f + 0.15f * tone);

		colour = rg_v3_lerp(paint, c->accent, wear);
		colour = rg_v3_scale(colour, 0.78f + 0.22f * cavity);
		colour = rg_v3_scale(colour, 0.96f + 0.08f * micro);
		break;
	}
	case RG_MAT_RUBBER: {
		/* Vulcanised black: the pebble tops catch a little more light than the
		   valleys between them. */
		float pebble = (float)t->tone * (1.0f / 255.0f);

		colour = rg_v3_scale(c->tint, 0.80f + 0.55f * pebble);
		colour = rg_v3_scale(colour, 0.85f + 0.15f * cavity);
		break;
	}
	case RG_MAT_CLOTH: {
		/* A dyed weave: the thread on top takes the light, the one under it sits in
		   shadow, and the fuzz pulls the surface towards its accent. */
		float top = (float)t->tone * (1.0f / 255.0f);
		float fuzz = (float)t->micro * (1.0f / 255.0f);

		colour = rg_v3_scale(c->tint, 0.78f + 0.38f * top);
		colour = rg_v3_lerp(colour, c->accent, 0.22f * fuzz);
		colour = rg_v3_scale(colour, 0.80f + 0.20f * cavity);
		break;
	}
	case RG_MAT_HIDE: {
		/* Each scale carries its own tone, the markings ride the scale tops and the
		   seams stay dark: that is what separates hide from rock at 1:1. */
		rg_vec3 scale_colour = rg_v3_lerp(c->tint, c->accent, 0.35f * tone);

		colour = rg_v3_scale(scale_colour, 0.72f + 0.42f * tone);
		colour = rg_v3_lerp(colour, c->accent, 0.30f * wear);
		colour = rg_v3_scale(colour, 0.66f + 0.34f * cavity);
		colour = rg_v3_scale(colour, 0.95f + 0.10f * micro);
		break;
	}
	case RG_MAT_SKIN: {
		/* Skin has no pattern, only a mottle and a flush: the tone runs between tint
		   and accent, the creases carry more blood and the pores a little grey. */
		colour = rg_v3_lerp(c->tint, c->accent, 0.55f * tone);
		colour = rg_v3(colour.x * (1.0f + 0.10f * wear), colour.y * (1.0f - 0.04f * wear),
			       colour.z * (1.0f - 0.08f * wear));
		colour = rg_v3_scale(colour, 0.94f + 0.06f * cavity);
		break;
	}
	case RG_MAT_MACHINED_METAL: {
		/* A cut face: the metal's own colour with the pass marks catching a little
		   more light than the flats between them. */
		float tool = (float)t->tone * (1.0f / 255.0f);

		colour = rg_v3_lerp(c->accent, c->tint, tool);
		colour = rg_v3_scale(colour, 0.94f + 0.08f * tool);
		colour = rg_v3_scale(colour, 0.92f + 0.08f * cavity);
		break;
	}
	case RG_MAT_ANODISED: {
		/* The dye is in the film, so the colour is the tint at full strength and the
		   bath variation only shifts its depth. */
		float bath = (float)t->tone * (1.0f / 255.0f);

		colour = rg_v3_scale(c->tint, 0.82f + 0.30f * bath);
		colour = rg_v3_lerp(colour, c->accent, 0.10f * (1.0f - bath));
		colour = rg_v3_scale(colour, 0.96f + 0.06f * cavity);
		break;
	}
	case RG_MAT_GUNMETAL: {
		/* Dark, cool and uneven: the blotches are the casting, the pits are dark. */
		float blotch = (float)t->tone * (1.0f / 255.0f);

		colour = rg_v3_lerp(rg_v3_scale(c->tint, 0.72f), c->accent, blotch * 0.55f);
		colour = rg_v3_scale(colour, 0.70f + 0.30f * cavity);
		break;
	}
	case RG_MAT_CARBON: {
		/* Resin over bundles: the bundle tops are darker and glossier, the gaps hold
		   a little shadow, and the fibre direction shifts the tone slightly. */
		float top = (float)t->tone * (1.0f / 255.0f);
		float fibre = (float)t->micro * (1.0f / 255.0f);

		colour = rg_v3_scale(c->tint, 0.75f + 0.55f * top);
		colour = rg_v3_lerp(colour, c->accent, 0.20f * fibre);
		colour = rg_v3_scale(colour, 0.72f + 0.28f * cavity);
		break;
	}
	case RG_MAT_GLASS: {
		/* Nearly colourless: what little colour there is comes from the tint and the
		   smudges, and the smudges are where it is dirtiest. */
		float smudge = (float)t->tone * (1.0f / 255.0f);

		colour = rg_v3_lerp(c->tint, c->accent, 0.10f + 0.25f * smudge);
		colour = rg_v3_scale(colour, 0.95f + 0.10f * smudge);
		break;
	}
	case RG_MAT_SPRAYED_PAINT: {
		/* A flat coat with an even film: the tone barely moves across a panel, and
		 * colour only changes where the coat has chipped to the primer's metal. */
		colour = rg_v3_scale(c->tint, 0.97f + 0.07f * tone);
		colour = rg_v3_lerp(colour, c->accent, wear);
		colour = rg_v3_scale(colour, 0.96f + 0.05f * cavity);
		break;
	}
	case RG_MAT_ROCK: {
		/* Mineral: the strata tone runs between the dark and light ends of the tint,
		 * dust film settles on exposed plates, and the seams stay dark. */
		rg_vec3 dark = rg_v3_scale(c->tint, 0.55f);
		rg_vec3 light = rg_v3_scale(c->tint, 1.25f);

		colour = rg_v3_lerp(dark, light, rg_smoothstep_f(0.15f, 0.85f, tone));
		colour = rg_v3_lerp(colour, c->accent, 0.18f * tone * (1.0f - wear));
		colour = rg_v3_scale(colour, 0.62f + 0.38f * cavity);
		colour = rg_v3_scale(colour, 0.94f + 0.12f * micro);
		break;
	}
	default:
		colour = c->tint;
		break;
	}

	out_colour->x = rg_clamp01(colour.x);
	out_colour->y = rg_clamp01(colour.y);
	out_colour->z = rg_clamp01(colour.z);
}

/* --- description --- */

void rg_mat_desc_default(rg_mat_family family, rg_mat_desc *out)
{
	const mat_family_def *def;

	if (out == NULL) {
		return;
	}
	if (family >= RG_MAT_FAMILY_COUNT) {
		family = RG_MAT_ROCK;
	}
	def = &g_family[family];
	memset(out, 0, sizeof(*out));
	out->family = family;
	out->seed = 0u;
	out->tint = def->tint;
	out->accent = def->accent;
	out->tile_metres = def->tile_metres;
	out->wear = def->wear;
	out->roughness_bias = 0.0f;
	out->metallic_bias = 0.0f;
	out->normal_strength = 1.0f;
	out->detail = 1.0f;
	out->emissive = 0.0f;
	out->anisotropy = 0u;
}

const char *rg_mat_family_name(rg_mat_family family)
{
	if (family >= RG_MAT_FAMILY_COUNT) {
		return "unknown";
	}
	return g_family[family].name;
}

bool rg_mat_family_supported(rg_mat_family family)
{
	return family < RG_MAT_FAMILY_COUNT && g_family[family].supported;
}

void rg_mat_bands_full(rg_mat_bands *out)
{
	int band;

	if (out == NULL) {
		return;
	}
	for (band = 0; band < RG_MAT_BAND_COUNT; band++) {
		out->weight[band] = 1.0f;
	}
}

void rg_mat_bands_at_distance(float metres, rg_mat_bands *out)
{
	if (out == NULL) {
		return;
	}
	if (!(metres > 0.0f)) {
		metres = 0.0f;
	}
	/* The macro band is the surface's shape and never fades. The other two fade over
	 * overlapping windows so no distance has two bands switching at once, and each
	 * fade is a smoothstep: the composition loses its fine detail gradually rather
	 * than dropping an octave at a threshold the eye can find. */
	out->weight[RG_MAT_BAND_MACRO] = 1.0f;
	out->weight[RG_MAT_BAND_MESO] = 1.0f - rg_smoothstep_f(20.0f, 90.0f, metres);
	out->weight[RG_MAT_BAND_MICRO] = 1.0f - rg_smoothstep_f(0.6f, 3.0f, metres);
}

uint64_t rg_mat_key(const rg_mat_desc *desc, uint32_t size)
{
	rg_mat_desc copy;

	if (desc == NULL) {
		return 0u;
	}
	/* Zeroed first so the struct's padding can never take part in the key: two
	   descriptors that differ only in padding must be the same asset. */
	memset(&copy, 0, sizeof(copy));
	copy = *desc;
	return rg_hash_bytes(&copy, sizeof(copy)) ^ rg_hash_u64((uint64_t)size << 32);
}

/* --- generation --- */

static size_t mat_field_bytes(uint32_t size)
{
	return (size_t)size * (size_t)size * sizeof(mat_texel);
}

static uint32_t mat_map_bytes(uint32_t size)
{
	return (uint32_t)((size_t)size * (size_t)size * 4u);
}

size_t rg_mat_arena_bytes(uint32_t size)
{
	if (size < RG_MAT_MIN_SIZE) {
		size = RG_MAT_MIN_SIZE;
	}
	if (size > RG_MAT_MAX_SIZE) {
		size = RG_MAT_MAX_SIZE;
	}
	/* The pattern field, the height copy the normal is derived from, and the three
	   maps, plus alignment slack. */
	return mat_field_bytes(size) + (size_t)size * (size_t)size * sizeof(float) +
	       (size_t)mat_map_bytes(size) * 3u + 64u;
}

void rg_mat_normal_from_height(const float *height, uint32_t size, float texel_metres,
			       float relief_metres, float strength, uint8_t *out_rgba)
{
	uint32_t y;
	float metres = texel_metres > 0.0f ? texel_metres : 1.0f;
	float gain = relief_metres * (strength > 0.0f ? strength : 0.0f) / (2.0f * metres);

	if (height == NULL || out_rgba == NULL || size == 0u) {
		return;
	}

	for (y = 0; y < size; y++) {
		uint32_t x;

		for (x = 0; x < size; x++) {
			uint32_t left = (x + size - 1u) % size;
			uint32_t right = (x + 1u) % size;
			uint32_t up = (y + size - 1u) % size;
			uint32_t down = (y + 1u) % size;
			float dhdu = (height[(size_t)y * size + right] - height[(size_t)y * size + left]) *
				     gain;
			float dhdv = (height[(size_t)down * size + x] - height[(size_t)up * size + x]) *
				     gain;
			rg_vec3 normal = rg_v3_normalize(rg_v3(-dhdu, -dhdv, 1.0f));
			uint8_t *texel = out_rgba + ((size_t)y * size + x) * 4u;

			texel[0] = mat_byte(normal.x * 0.5f + 0.5f);
			texel[1] = mat_byte(normal.y * 0.5f + 0.5f);
			texel[2] = mat_byte(normal.z * 0.5f + 0.5f);
			texel[3] = 255u;
		}
	}
}

void rg_mat_projection_weights(rg_vec3 normal, float sharpness, float slope_blend,
			       float out_weights[3])
{
	rg_vec3 n = rg_v3_normalize(normal);
	float ax = fabsf(n.x);
	float ay = fabsf(n.y);
	float az = fabsf(n.z);
	float exponent = sharpness >= 1.0f ? sharpness : 8.0f;
	float slope = 1.0f - rg_clamp01(ay);
	float bias = 1.0f + rg_clamp01(slope_blend) * slope * 2.0f;
	float wx = powf(ax, exponent) * bias;
	float wy = powf(ay, exponent);
	float wz = powf(az, exponent) * bias;
	float total = wx + wy + wz;

	if (!(total > 1e-6f)) {
		out_weights[0] = 0.0f;
		out_weights[1] = 1.0f;
		out_weights[2] = 0.0f;
		return;
	}
	out_weights[0] = wx / total;
	out_weights[1] = wy / total;
	out_weights[2] = wz / total;
}

bool rg_mat_generate(const rg_mat_desc *desc, uint32_t size, rg_mat_maps *out, rg_arena *arena)
{
	rg_mat_bands bands;

	rg_mat_bands_full(&bands);
	return rg_mat_generate_bands(desc, size, &bands, out, arena);
}

bool rg_mat_generate_bands(const rg_mat_desc *desc, uint32_t size, const rg_mat_bands *bands,
			   rg_mat_maps *out, rg_arena *arena)
{
	mat_ctx ctx;
	mat_texel *field;
	rg_arena_mark mark;
	rg_arena_mark temporary;
	uint32_t bytes;
	uint32_t x;
	uint32_t y;
	rg_vec3 albedo_sum = rg_v3(0.0f, 0.0f, 0.0f);
	float roughness_sum = 0.0f;
	float metallic_sum = 0.0f;
	float emissive_sum = 0.0f;

	if (desc == NULL || out == NULL || arena == NULL) {
		return false;
	}
	if (!rg_mat_family_supported(desc->family)) {
		return false;
	}
	if (size < RG_MAT_MIN_SIZE) {
		size = RG_MAT_MIN_SIZE;
	}
	if (size > RG_MAT_MAX_SIZE) {
		size = RG_MAT_MAX_SIZE;
	}

	memset(out, 0, sizeof(*out));
	mark = rg_arena_mark_save(arena);
	bytes = mat_map_bytes(size);
	out->albedo = (uint8_t *)rg_arena_alloc(arena, bytes, 16u);
	out->normal = (uint8_t *)rg_arena_alloc(arena, bytes, 16u);
	out->orm = (uint8_t *)rg_arena_alloc(arena, bytes, 16u);
	/* The pattern field and the height copy are temporaries: they are carved after
	 * this second mark and released before returning, while the three maps live on
	 * above the first mark and belong to the caller. */
	temporary = rg_arena_mark_save(arena);
	field = (mat_texel *)rg_arena_alloc(arena, mat_field_bytes(size), 16u);
	if (field == NULL || out->albedo == NULL || out->normal == NULL || out->orm == NULL) {
		memset(out, 0, sizeof(*out));
		rg_arena_mark_restore(arena, mark);
		return false;
	}

	memset(&ctx, 0, sizeof(ctx));
	ctx.desc = desc;
	ctx.def = &g_family[desc->family];
	ctx.seed = rg_hash_u32(desc->seed ^ ((uint32_t)desc->family + 1u) * 0x9e3779b9u);
	ctx.bands = *bands;
	ctx.tint = rg_v3(desc->tint.x > 0.0f ? desc->tint.x : ctx.def->tint.x,
			 desc->tint.y > 0.0f ? desc->tint.y : ctx.def->tint.y,
			 desc->tint.z > 0.0f ? desc->tint.z : ctx.def->tint.z);
	ctx.accent = rg_v3(desc->accent.x > 0.0f ? desc->accent.x : ctx.def->accent.x,
			   desc->accent.y > 0.0f ? desc->accent.y : ctx.def->accent.y,
			   desc->accent.z > 0.0f ? desc->accent.z : ctx.def->accent.z);
	ctx.tile_metres = desc->tile_metres > 0.0f ? desc->tile_metres : ctx.def->tile_metres;
	ctx.wear = desc->wear >= 0.0f ? rg_clamp01(desc->wear) : ctx.def->wear;
	ctx.detail = desc->detail > 0.0f ? desc->detail : 1.0f;

	/* Pass 1: the pattern, one evaluation per texel. */
	for (y = 0; y < size; y++) {
		float v = ((float)y + 0.5f) / (float)size;

		for (x = 0; x < size; x++) {
			float u = ((float)x + 0.5f) / (float)size;

			mat_field(&ctx, u, v, &field[(size_t)y * size + x]);
		}
	}

	/* Pass 2: relief to normals, field to colour and to the ORM pack. */
	{
		float *heights = (float *)rg_arena_alloc(arena, (size_t)size * size * sizeof(float), 16u);

		if (heights == NULL) {
			memset(out, 0, sizeof(*out));
			rg_arena_mark_restore(arena, mark);
			return false;
		}
		for (y = 0; y < size; y++) {
			for (x = 0; x < size; x++) {
				heights[(size_t)y * size + x] = field[(size_t)y * size + x].height;
			}
		}
		rg_mat_normal_from_height(heights, size, ctx.tile_metres / (float)size,
					  ctx.def->relief_metres,
					  desc->normal_strength > 0.0f ? desc->normal_strength : 1.0f,
					  out->normal);
	}

	for (y = 0; y < size; y++) {
		uint32_t up = (y + size - 1u) % size;
		uint32_t down = (y + 1u) % size;

		for (x = 0; x < size; x++) {
			uint32_t left = (x + size - 1u) % size;
			uint32_t right = (x + 1u) % size;
			const mat_texel *t = &field[(size_t)y * size + x];
			float cavity_relief = rg_max_f(
				0.0f, ((field[(size_t)y * size + left].height +
					field[(size_t)y * size + right].height +
					field[(size_t)up * size + x].height +
					field[(size_t)down * size + x].height) *
					       0.25f -
				       t->height) *
					      ctx.def->cavity_gain * 8.0f);
			/* Wear follows the surface, not the noise: a chip survives in a hollow and
			   is rubbed away on a ridge, which is what makes paint look worn rather
			   than speckled. Convexity is the negative of the curvature the cavity is
			   read from, so it costs nothing extra. */
			float convexity = rg_max_f(
				0.0f, (t->height - (field[(size_t)y * size + left].height +
						    field[(size_t)y * size + right].height +
						    field[(size_t)up * size + x].height +
						    field[(size_t)down * size + x].height) *
						   0.25f) *
					   8.0f);
			mat_texel shaded = *t;
			float cavity = (float)t->cavity * (1.0f / 255.0f);
			float ao = rg_clamp01(cavity * (1.0f - cavity_relief));
			float roughness = rg_clamp01((float)t->roughness * (1.0f / 255.0f) +
						     desc->roughness_bias);
			float metallic = rg_clamp01((float)shaded.metallic * (1.0f / 255.0f) +
						    desc->metallic_bias);
			rg_vec3 colour;
			uint8_t *albedo_texel = out->albedo + ((size_t)y * size + x) * 4u;
			uint8_t *orm_texel = out->orm + ((size_t)y * size + x) * 4u;

			if (t->wear != 0u) {
				float exposed = (float)t->wear * (1.0f / 255.0f) *
						(0.12f + 3.4f * rg_clamp01(convexity * 6.0f));

				shaded.wear = mat_byte(rg_clamp01(exposed));
			}
			mat_palette(&ctx, &shaded, &colour);
			albedo_texel[0] = mat_byte(colour.x);
			albedo_texel[1] = mat_byte(colour.y);
			albedo_texel[2] = mat_byte(colour.z);
			albedo_texel[3] = 255u;

			ao = ctx.def->ao_floor + (1.0f - ctx.def->ao_floor) * ao;
			orm_texel[0] = mat_byte(ao);
			orm_texel[1] = mat_byte(roughness);
			orm_texel[2] = mat_byte(metallic);
			orm_texel[3] = 255u;

			albedo_sum = rg_v3_add(albedo_sum, colour);
			roughness_sum += roughness;
			metallic_sum += metallic;
			emissive_sum += (float)t->emissive * (1.0f / 255.0f) * desc->emissive;
		}
	}

	{
		float inv = 1.0f / (float)((size_t)size * size);

		out->average_albedo = rg_v3(albedo_sum.x * inv, albedo_sum.y * inv,
					    albedo_sum.z * inv);
	}

	out->size = size;
	out->family = desc->family;
	out->average_roughness = roughness_sum / (float)((size_t)size * size);
	out->average_metallic = metallic_sum / (float)((size_t)size * size);
	out->emissive = emissive_sum / (float)((size_t)size * size);
	out->relief_metres = ctx.def->relief_metres;

	/* Everything the generation borrowed goes back to the arena; the maps belong to
	 * the caller and stay above the first mark. */
	rg_arena_mark_restore(arena, temporary);
	return true;
}
