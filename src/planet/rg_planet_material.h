#ifndef RG_PLANET_MATERIAL_H
#define RG_PLANET_MATERIAL_H

/* Planet materials: what the ground is made of, named so the asset layer can make
 * it.
 *
 * The planet does not generate textures. It says which generator and which palette
 * a patch of ground wants, and `rg_texture_generate` (src/core/asset) produces and
 * caches the texture. That keeps one texture generator in the project instead of
 * two that drift, and it keeps the material decision where the ground is known --
 * here, next to the biome and the strata.
 *
 * The mapping is pure: same planet, same biome, same description, no allocation and
 * no device, so a test can ask for every biome's material and measure the texture
 * it produces without a GPU. */

#include <stdbool.h>
#include <stdint.h>

#include "rg_asset.h"
#include "rg_planet.h"

/* Which generator answers a biome, and the palette and scale it wants. `tile_metres`
 * is the world size one repeat of the texture covers, which is what keeps a pebble
 * a pebble at close range instead of a bedspread. */
typedef struct {
	rg_texture_gen_desc desc;
	float tile_metres;
	rg_vec3 tint; /* the biome's colour, so a material can be recognised and blended */
} rg_planet_material_desc;

/* The colour of a biome on this planet, which both the material and the albedo
 * use, so the texture and the tint cannot disagree. */
rg_vec3 rg_planet_biome_colour(const rg_planet_def *def, rg_planet_biome biome);

/* Fills `out` with the material for `biome` on this planet. Never fails: an
 * unknown biome falls back to the planet's own soil. */
void rg_planet_material_desc_for(const rg_planet_def *def, rg_planet_biome biome,
				 rg_planet_material_desc *out);

/* The material for a patch of ground, which is the biome's material blended by the
 * sample's own weights toward the second-dominant biome. `out` receives the
 * dominant biome's material with `tint` already blended. */
void rg_planet_material_at(const rg_planet_def *def, const rg_planet_sample *sample,
			   rg_planet_material_desc *out);

#endif
