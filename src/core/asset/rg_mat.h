#ifndef RG_MAT_H
#define RG_MAT_H

/* The shared procedural material library: named surface families generated into
 * albedo, normal and ORM maps, driven by one small descriptor.
 *
 * Why it exists: every surface in the game is generated, and before this library
 * each thread hand-rolled its own texture code (planet ground, alien skin, suit
 * fabric). Six surfaces ended up as flat-coloured geometry because the thread
 * bespoke enough; the library is the one place a surface response is written.
 *
 * A family is not a colour. Every generation writes three maps that share one
 * height field, so the normal detail lines up with the colour pattern and the ORM
 * pack answers the same features:
 *
 *   albedo  RGBA8 sRGB    the family's colour model, with wear and grime
 *   normal  RGBA8 linear  tangent-space normal derived from the height field
 *   orm     RGBA8 linear  R = cavity occlusion, G = roughness, B = metallic,
 *                         A = 255 (the renderer reads RGB)
 *
 * Three properties make it a library rather than another one-off:
 *
 *  1. Scale hierarchy. Each family composes macro, meso and micro frequencies --
 *     features at the tile scale, a few centimetres, and millimetres. The three
 *     bands are separate so a caller can fade the fine ones out with distance
 *     (`rg_mat_bands_at_distance`) instead of letting them alias: one surface then
 *     reads at 0.5 m and at 200 m.
 *  2. Projection. Triplanar sampling is a shader path (see `rg_material_desc`
 *     `projection`), because a per-vertex triplanar UV set is discontinuous at
 *     every dominance line. The weight function the shader mirrors is available
 *     here (`rg_mat_projection_weights`) so its maths is testable headless.
 *  3. Determinism and budget. Same descriptor plus same size is the same pixels on
 *     any machine: the only randomness is the project's noise library seeded from
 *     the descriptor. `rg_mat_arena_bytes` is exact, and generation is one pass of
 *     pattern evaluation plus one pass of packing -- no per-frame work anywhere.
 *
 * Contract
 *  - Everything here is headless (`rgcore`): no device call, no file, no globals.
 *  - Allocation: the arena handed to `rg_mat_generate` only, and every temporary
 *    is released before it returns. A worker job may call it.
 *  - Threading: pure; two threads may generate different descriptors at once, and
 *    the same descriptor concurrently, because no state is shared.
 *  - Failures are `false`, never an abort: a size outside 64..4096 is refused, as
 *    is a family this build of the library does not generate yet.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/mem/rg_mem.h"
#include "../gfx/rg_gfx_types.h"

/* Named surface families. The enumeration is stable: a caller stores it, the
 * planet's biomes map onto it, and a new family is appended rather than inserted
 * unless the whole crew is told.
 *
 * Hard surface : bare and machined metal, paint on metal, anodised aluminium,
 *                carbon composite, gunmetal, rubber, glass, moulded plastic,
 *                emissive panels.
 * Natural      : rock, dust and sand, ice, alien hide, human skin, cloth. */
typedef enum {
	RG_MAT_PAINTED_METAL = 0,
	RG_MAT_BARE_METAL,
	RG_MAT_MACHINED_METAL,
	RG_MAT_ANODISED,
	RG_MAT_CARBON,
	RG_MAT_GUNMETAL,
	RG_MAT_RUBBER,
	RG_MAT_GLASS,
	RG_MAT_PLASTIC,
	RG_MAT_EMISSIVE,
	RG_MAT_ROCK,
	RG_MAT_DUST,
	RG_MAT_ICE,
	RG_MAT_HIDE,
	RG_MAT_SKIN,
	RG_MAT_CLOTH,
	/* Appended rather than grouped with the other painted surfaces, so no existing
	 * value moves and nothing that stores a family by number can be repointed at a
	 * different material by a new entry. */
	RG_MAT_SPRAYED_PAINT,
	RG_MAT_FAMILY_COUNT
} rg_mat_family;

/* The three frequency bands. MACRO is the tile-scale structure (plate seams, rock
 * strata), MESO the centimetre structure (pits, weave, orange peel) and MICRO the
 * millimetre structure (grain, pores, fibres). */
typedef enum {
	RG_MAT_BAND_MACRO = 0,
	RG_MAT_BAND_MESO,
	RG_MAT_BAND_MICRO,
	RG_MAT_BAND_COUNT
} rg_mat_band;

/* Per-band amplitude in [0, 1]. 1 is the family's authored band strength. */
typedef struct {
	float weight[RG_MAT_BAND_COUNT];
} rg_mat_bands;

/* The whole parameterisation of a family.
 *
 * `tint` and `accent` are display-space (sRGB) colours, the way an artist picks
 * them: tint is the family's primary colour (paint, mineral, hide) and accent is
 * the secondary one (bare metal under paint, grime, markings). A zero colour means
 * "use the family default", so a caller that only wants a family's own look leaves
 * both alone.
 *
 * `tile_metres` is the world size one UV repeat covers. It is what keeps a pebble
 * a pebble: the generator derives its normal gain from it, so the same descriptor
 * at 0.6 m and at 2 m produces the same surface, not the same picture.
 *
 * Choose it from the size of the feature you want to *see* on that part, never
 * from the part's own size and never from the family default out of habit. What
 * goes wrong when it is wrong is not a generator defect and is routinely misread
 * as one, so know both signs:
 *
 *   - a coarse black-and-white checker, or a plain noise field, where you expected
 *     machining or weave: the tile is too small for the part, and the family's
 *     micro pattern is aliasing. Measured on the drone, which tried 0.4 m and below
 *     on parts a few centimetres across; 0.5-1.3 m turned the same geometry into
 *     machining and weave.
 *   - stripes or bands across a narrow part, where the pattern resolves cleanly and
 *     reads as tooling that is simply too big: the tile is too large. Measured on
 *     the rover's trim, which moired as a striped band at both 1.0 m and 1.9 m.
 *   - strokes or blobs that read as the wrong *finish* rather than the wrong scale
 *     -- brush marks across a sprayed panel -- are a family question, not a tile
 *     one: the directional macro band is doing its job for a brushed plate and the
 *     wrong job for paint. See sprayed paint.
 *
 * The arithmetic that ties it together: a band's features are about
 * `tile_metres / cycles` across (see the per-family cycle counts in rg_mat.c), so a
 * feature the part can hold five of is pattern, and a feature larger than the part
 * is a stripe. The same family has now failed at 0.22 m and at 1.9 m on different
 * parts, so no single tile is safe for a family -- only a tile chosen for the part
 * is. Pick it for the feature, then look at a 1:1 crop: no statistic in this file
 * can see either failure, and the renderer is the only instrument that can.
 *
 * The division of labour, learned the hard way in #87 and #99: the family owns
 * physical amplitude -- how deep a hide's scales are in millimetres, where a pore
 * sits on the roughness axis -- because that is what the material *is*. The
 * descriptor owns scale, because scale is what the use needs, and a face and a
 * wall are the same skin at different `tile_metres`. Hide needed its family
 * changed: its relief was wrong at every scale. Skin needed only its descriptor:
 * the physics was right and the tile was coarse. Reaching for the wrong one is a
 * wasted capture, so ask which of the two the frame is complaining about.
 */
typedef struct {
	rg_mat_family family;
	uint32_t seed;
	rg_vec3 tint;	 /* primary colour, sRGB; 0,0,0 = family default */
	rg_vec3 accent;	 /* wear/grime/second colour, sRGB; 0,0,0 = family default */
	float tile_metres;	 /* world size of one repeat; 0 = family default */
	float wear;		 /* 0..1 how worn the surface is; <0 = family default */
	float roughness_bias;	 /* added to the family's roughness, clamped */
	float metallic_bias;	 /* added to the family's metallic, clamped */
	float normal_strength;	 /* multiplies the height-to-normal gain; 0 = 1 */
	float detail;		 /* meso/micro contrast; 0 = family default 1 */
	float emissive;		 /* 0..1 emissive output for the emissive family */
	uint32_t anisotropy;	 /* 0 = grain along V, 1 = grain along U */
} rg_mat_desc;

/* The generated set. Every map is level 0 only: mip chains are the renderer's
 * business (`rg_texture_desc.generate_mips`), exactly as the suit texture set is.
 *
 * `emissive` and the averages are what a material description wants to know: the
 * scalar the renderer multiplies emissive output by, and the surface's mean
 * response for a flat fallback (a distant LOD that draws no maps). */
typedef struct {
	uint32_t size;	    /* square edge in texels */
	uint8_t *albedo;    /* size*size*4, RGBA8 sRGB */
	uint8_t *normal;    /* size*size*4, RGBA8 linear, tangent space, +Z out */
	uint8_t *orm;	    /* size*size*4, RGBA8 linear, R=ao G=roughness B=metallic */
	rg_mat_family family;
	float emissive;
	rg_vec3 average_albedo;
	float average_roughness;
	float average_metallic;
	float relief_metres; /* the height amplitude the normal gain was built from */
	uint64_t generate_ns; /* measured cost of this generation, for the budget log */
} rg_mat_maps;

/* --- description --- */
/* Fills `out` with the family's authored defaults. An unknown family yields the
 * rock defaults rather than failing, so a corrupt family id degrades to a surface
 * instead of a hole in the world. */
void rg_mat_desc_default(rg_mat_family family, rg_mat_desc *out);
const char *rg_mat_family_name(rg_mat_family family);
/* True when this build generates the family. The others are landed in their own
 * changes with their own captures; asking for one returns false, never a blank
 * map that would look like a shader bug at the call site. */
bool rg_mat_family_supported(rg_mat_family family);

/* --- scale hierarchy --- */
/* Every band at its authored strength: what a close-up texture wants. */
void rg_mat_bands_full(rg_mat_bands *out);
/* Band amplitudes for a viewing distance in metres. The micro band fades out
 * across 0.6..3 m and the meso band across 20..90 m, each with a smoothstep, so a
 * tier boundary is a gradient rather than a visible edge where detail stops. The
 * macro band never fades: it is the surface's shape. */
void rg_mat_bands_at_distance(float metres, rg_mat_bands *out);

/* --- generation --- */
/* Bytes `rg_mat_generate` needs from the arena for one set at this size. Exact:
 * the temporary field buffer plus the three maps. */
size_t rg_mat_arena_bytes(uint32_t size);

/* Generates albedo, normal and ORM for `desc` at `size` (clamped to 64..4096).
 * Returns false for an unsupported family or a refused allocation. */
bool rg_mat_generate(const rg_mat_desc *desc, uint32_t size, rg_mat_maps *out, rg_arena *arena);

/* The same generation with the band weights chosen by the caller, which is how a
 * LOD ring asks for a texture whose fine bands are already faded instead of
 * relying on the mip chain to do it. */
bool rg_mat_generate_bands(const rg_mat_desc *desc, uint32_t size, const rg_mat_bands *bands,
			   rg_mat_maps *out, rg_arena *arena);

/* The cache key a caller uses to share one generated set: FNV-1a over the
 * descriptor's bytes and the size. Equal keys are equal pixels. */
uint64_t rg_mat_key(const rg_mat_desc *desc, uint32_t size);

/* --- pieces the tests drive directly --- */

/* Encodes a tangent-space normal map from a scalar height field.
 *
 * `texel_metres` is the world size of one texel and `relief_metres` the height
 * amplitude the field's 0..1 range stands for, so the slope crossing a texel is
 * `dh * relief_metres / texel_metres` and every family encodes the same meaning.
 * The field is treated as tileable: the gradient wraps at the edges.
 *
 * This is public because "the normal map integrates back to the intended slope" is
 * a property, not a detail: the test reconstructs the height from the encoded
 * normals and compares it with the field it came from. */
void rg_mat_normal_from_height(const float *height, uint32_t size, float texel_metres,
			      float relief_metres, float strength, uint8_t *out_rgba);

/* Triplanar axis weights for a surface normal: the three weights sum to 1 and each
 * is the axis's share of the sample.
 *
 * `sharpness` is the blend exponent (higher = crisper axis transitions, 4..16 is
 * the usable range) and `slope_blend` in [0,1] pushes weight off the vertical
 * projection as a face steepens, so a cliff samples almost purely the horizontal
 * projections and never smears along its fall line. The surface shader implements
 * this same expression per fragment; this copy is what the headless tests check. */
void rg_mat_projection_weights(rg_vec3 normal, float sharpness, float slope_blend,
			       float out_weights[3]);

#endif /* RG_MAT_H */
