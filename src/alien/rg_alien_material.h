#ifndef RG_ALIEN_MATERIAL_H
#define RG_ALIEN_MATERIAL_H

/* Procedural surface maps for aliens and for the demo's mineral props.
 *
 * Everything here is generated into memory and uploaded as a texture: no asset
 * files, per the project's rule. Each map is driven by the descriptor the alien
 * generator already produces (rg_alien_surface), so a species' skin colour,
 * roughness, glow and pattern scale come from its genome, not from a table.
 *
 * Three maps are produced per species:
 *   albedo  sRGB  — skin tone with scale cells, plate seams and accent markings
 *   normal  linear — the same cell/plate field as a height gradient
 *   orm     linear — R: cavity occlusion, G: roughness, B: metallic
 */

#include <stdbool.h>
#include <stdint.h>

#include "../gfx/rg_gfx.h"
#include "rg_alien.h"

typedef struct {
	rg_texture albedo;
	rg_texture normal;
	rg_texture orm;
} rg_alien_maps;

/* Generates the maps for one species' surface. `resolution` is clamped to
 * 64..1024 and is the width and height of each square map. */
bool rg_alien_maps_build(rg_gfx *gfx, const rg_alien_surface *surface, uint32_t resolution,
			 rg_alien_maps *out);
void rg_alien_maps_destroy(rg_gfx *gfx, rg_alien_maps *maps);

/* A faceted mineral surface for the demo's crystal props: deep body colour with
 * bright facet edges and translucent-looking rim variation, so the props read as
 * rock rather than as flat saturated placeholder colour. */
bool rg_alien_maps_build_mineral(rg_gfx *gfx, rg_vec3 tint, uint32_t seed, uint32_t resolution,
				 rg_alien_maps *out);

#endif /* RG_ALIEN_MATERIAL_H */
