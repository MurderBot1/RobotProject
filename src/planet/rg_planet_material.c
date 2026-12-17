#include "rg_planet_material.h"

#include <math.h>
#include <string.h>

/* Which generator answers each biome, and how big one repeat is in the world. The
 * scale is the part that matters at close range: a 4 m tile of rock reads as rock,
 * and the same texture at 40 m reads as a painted floor. */
rg_vec3 rg_planet_biome_colour(const rg_planet_def *def, rg_planet_biome biome)
{
	const rg_planet_palette *palette = &def->palette;

	switch (biome) {
	case RG_BIOME_REGOLITH:
		return rg_v3_lerp(palette->rock_light, palette->soil, 0.55f);
	case RG_BIOME_DUST:
		return rg_v3_lerp(palette->dust, palette->soil, 0.35f);
	case RG_BIOME_SALT:
		return palette->salt;
	case RG_BIOME_BASALT:
		return palette->rock_deep;
	case RG_BIOME_MOSS:
		return rg_v3_lerp(palette->soil, palette->flora_b, 0.45f);
	case RG_BIOME_FUNGAL:
		return palette->flora_a;
	case RG_BIOME_CRYSTAL:
		return rg_v3_lerp(palette->rock_light, palette->flora_b, 0.40f);
	case RG_BIOME_ICE:
		return palette->ice;
	case RG_BIOME_COUNT:
	default:
		return palette->soil;
	}
}

static void material_for_biome(const rg_planet_def *def, rg_planet_biome biome,
			       rg_planet_material_desc *out)
{
	const rg_planet_palette *palette = &def->palette;

	memset(out, 0, sizeof(*out));
	out->desc.kind = RG_TEXGEN_ALBEDO;
	out->desc.width = 512u;
	out->desc.height = 512u;
	out->desc.seed = def->seed;
	out->desc.octaves = 4;
	out->desc.color_a = palette->soil;
	out->desc.color_b = palette->rock_light;
	out->desc.roughness_base = 0.8f;
	out->desc.metallic_base = 0.0f;
	out->desc.detail_strength = 1.0f;
	out->tile_metres = 18.0f;

	switch (biome) {
	case RG_BIOME_REGOLITH:
		/* Broken rock and gravel: cracked plates, a small tile, hard detail. */
		out->desc.kind = RG_TEXGEN_CRACKED;
		out->desc.color_a = palette->rock_deep;
		out->desc.color_b = palette->rock_light;
		out->desc.scale = 1.6f;
		out->desc.detail_strength = 1.15f;
		out->tile_metres = 16.0f;
		break;
	case RG_BIOME_DUST:
		/* Wind-rippled sand: fine sand grain with a clear direction. */
		out->desc.kind = RG_TEXGEN_SAND;
		/* A sand grain is a colour difference, not a shader trick: the pale tops of
		   ripples against the shaded troughs. */
		out->desc.color_a = rg_v3_scale(palette->dust, 0.78f);
		out->desc.color_b = rg_v3_lerp(palette->dust, palette->salt, 0.40f);
		out->desc.scale = 1.2f;
		out->tile_metres = 22.0f;
		out->desc.roughness_base = 0.92f;
		break;
	case RG_BIOME_SALT:
		/* Cracked alkali crust: plates with salt in the seams. */
		out->desc.kind = RG_TEXGEN_CRACKED;
		out->desc.color_a = palette->salt;
		out->desc.color_b = rg_v3_lerp(palette->salt, palette->soil, 0.35f);
		out->desc.scale = 2.2f;
		out->tile_metres = 14.0f;
		break;
	case RG_BIOME_BASALT:
		/* Glassy volcanic rock: the rock generator, dark and tight. */
		out->desc.kind = RG_TEXGEN_ALBEDO;
		out->desc.color_a = rg_v3_scale(palette->rock_deep, 0.72f);
		out->desc.color_b = rg_v3_lerp(palette->rock_deep, palette->rock_light, 0.75f);
		out->desc.scale = 2.6f;
		out->desc.roughness_base = 0.55f;
		out->desc.metallic_base = 0.10f;
		out->tile_metres = 12.0f;
		break;
	case RG_BIOME_MOSS:
		/* Ground cover: the grass generator, tinted by the flora palette. */
		out->desc.kind = RG_TEXGEN_GRASS;
		/* Ground cover is dark under the mat and bright at the tips; a single flora
		   colour at both ends is a green wash. */
		out->desc.color_a = rg_v3_scale(rg_v3_lerp(palette->soil, palette->flora_b, 0.35f), 0.74f);
		out->desc.color_b = rg_v3_lerp(palette->flora_b, palette->salt, 0.25f);
		out->desc.scale = 1.8f;
		out->tile_metres = 10.0f;
		out->desc.roughness_base = 0.86f;
		break;
	case RG_BIOME_FUNGAL:
		/* Spore mats, lit from within. */
		out->desc.kind = RG_TEXGEN_GLOW;
		out->desc.color_a = rg_v3_scale(palette->flora_a, 0.55f);
		out->desc.color_b = rg_v3_lerp(palette->flora_a, palette->salt, 0.55f);
		out->desc.scale = 1.4f;
		out->tile_metres = 12.0f;
		break;
	case RG_BIOME_CRYSTAL:
		/* Shards: the glow generator over rock, with the emissive palette. */
		out->desc.kind = RG_TEXGEN_GLOW;
		out->desc.color_a = rg_v3_lerp(palette->rock_light, palette->flora_b, 0.45f);
		out->desc.color_b = palette->emissive;
		out->desc.scale = 2.0f;
		out->desc.roughness_base = 0.35f;
		out->desc.metallic_base = 0.25f;
		out->tile_metres = 16.0f;
		break;
	case RG_BIOME_ICE:
		/* Packed snow and ice: pale, smooth, tight detail. */
		out->desc.kind = RG_TEXGEN_ALBEDO;
		out->desc.color_a = palette->ice;
		out->desc.color_b = rg_v3_lerp(palette->ice, palette->salt, 0.40f);
		out->desc.scale = 3.0f;
		out->desc.roughness_base = 0.30f;
		out->desc.metallic_base = 0.05f;
		out->tile_metres = 12.0f;
		break;
	case RG_BIOME_COUNT:
	default:
		break;
	}

	out->tint = rg_planet_biome_colour(def, biome);
}

void rg_planet_material_desc_for(const rg_planet_def *def, rg_planet_biome biome,
				 rg_planet_material_desc *out)
{
	if (!def || !out) {
		return;
	}
	if ((uint32_t)biome >= (uint32_t)RG_BIOME_COUNT) {
		biome = RG_BIOME_REGOLITH;
	}
	material_for_biome(def, biome, out);
}

void rg_planet_material_at(const rg_planet_def *def, const rg_planet_sample *sample,
			   rg_planet_material_desc *out)
{
	rg_vec3 tint = rg_v3(0.0f, 0.0f, 0.0f);
	float sum = 0.0f;
	uint32_t i;

	if (!def || !sample || !out) {
		return;
	}

	material_for_biome(def, (rg_planet_biome)sample->biome, out);

	/* The blend is where the four-weight partition of unity finally shows up in the
	   material: a boundary between regolith and dust is one texture fading into the
	   other's tint, not a seam drawn across the world. */
	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		float weight = sample->weights[i];

		if (weight <= 0.0f) {
			continue;
		}
		tint = rg_v3_add(tint, rg_v3_scale(rg_planet_biome_colour(def, (rg_planet_biome)i), weight));
		sum += weight;
	}
	if (sum > 1.0e-5f) {
		out->tint = rg_v3_scale(tint, 1.0f / sum);
	}

	/* Wet ground is darker and less rough: the material follows the weather. */
	out->desc.roughness_base *= 1.0f - 0.35f * rg_clamp01(sample->wetness);
}
