#ifndef RG_SCI_TEXTURE_H
#define RG_SCI_TEXTURE_H

/* The shared procedural texture set the whole squad is drawn with: skin, iris,
 * hair, suit fabric, gear metal and visor glass. Generated once at start-up, in
 * any colour temperature of suit the mission wants.
 *
 * Contract
 *  - One set serves every scientist. Per-person variation is geometry plus the
 *    material tint, which keeps eight scientists at one texture budget instead of
 *    eight and keeps the skin's pore and fold detail identical in quality for
 *    everyone.
 *  - Everything is generated into caller/arena memory: albedo (sRGB), normal and
 *    an ORM pack (R = AO, G = roughness, B = metallic), each a full RGBA8 image.
 *  - Mip chains are the renderer's business (`rg_texture_desc.generate_mips`); this
 *    module hands over level 0 only.
 *  - Deterministic: the same seed and size produce identical bytes.
 *
 * Threading: safe to run on a worker job; writes only the arena and records given.
 * Allocation: arena only.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_gfx_types.h"
#include "rg_mem.h"

typedef enum {
	RG_SCI_TEX_SKIN = 0,
	RG_SCI_TEX_IRIS,
	RG_SCI_TEX_HAIR,
	RG_SCI_TEX_FABRIC,
	RG_SCI_TEX_METAL,
	RG_SCI_TEX_GLASS,
	RG_SCI_TEX_COUNT
} rg_sci_texture_kind;

typedef struct {
	uint32_t size; /* square, level 0 */
	uint8_t *albedo; /* RGBA8, sRGB */
	uint8_t *normal; /* RGBA8, linear, tangent space */
	uint8_t *orm;	 /* RGBA8, linear */
} rg_sci_texture_set;

/* Generates all six sets at `size` (power of two, 256..2048). Skin, hair and
 * fabric read at 1024 and above; iris is small but stays on the same square size
 * so one sampler setting covers the lot. */
bool rg_sci_textures_generate(rg_sci_texture_set out_sets[RG_SCI_TEX_COUNT], rg_arena *arena,
			      uint32_t size, uint32_t seed);

/* Bytes one set needs at this size, for the startup budget. */
size_t rg_sci_textures_arena_bytes(uint32_t size);

/* Maps a material slot onto the texture set it samples. */
rg_sci_texture_kind rg_sci_texture_for_material(uint32_t material_kind);

#endif
