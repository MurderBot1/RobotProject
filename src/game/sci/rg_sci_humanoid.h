#ifndef RG_SCI_HUMANOID_H
#define RG_SCI_HUMANOID_H

/* A generated scientist: mesh parts, the skeleton they are bound to, and the
 * material description for each part. This is the whole visual definition of one
 * person, produced from their genome with no asset files.
 *
 * Contract
 *  - Deterministic: rg_sci_humanoid_generate on the same genome writes
 *    byte-identical vertex, index and weight buffers, every run, every machine.
 *  - Self-contained: everything the renderer needs to draw the person is in the
 *    returned record (geometry, weights, per-part material slot). Nothing looks up
 *    a global table that a second person could have overwritten.
 *  - One allocation at generation, into the arena supplied. Nothing allocates after
 *    that: posing and deforming reuse caller buffers.
 *  - Geometry is generated in the skeleton's rest pose. Skin weights are computed
 *    once, here, never per frame.
 *
 * Threading: generation runs on a worker job (§3 of the architecture) and touches
 * only the arena it is given. A generated humanoid is immutable and may be drawn
 * from any thread that owns its destination buffer.
 *
 * Allocation: arena only.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_mem.h"
#include "rg_sci_appearance.h"
#include "rg_sci_identity.h"
#include "rg_skin.h"

/* Material slots a part can name. Textures are shared across the whole squad —
 * per-person variety comes from geometry and from the tint — so eight scientists
 * cost one set of generated textures, not eight. */
typedef enum {
	RG_SCI_MAT_SKIN = 0,
	RG_SCI_MAT_EYE_WHITE,
	RG_SCI_MAT_IRIS,
	RG_SCI_MAT_HAIR,
	RG_SCI_MAT_SUIT,
	RG_SCI_MAT_ACCENT,
	RG_SCI_MAT_METAL,
	RG_SCI_MAT_CLOTH,
	RG_SCI_MAT_BOOT,
	RG_SCI_MAT_GLASS,
	RG_SCI_MAT_COUNT
} rg_sci_material_kind;

#define RG_SCI_MAX_PARTS 24

typedef struct {
	rg_skin_mesh parts[RG_SCI_MAX_PARTS];
	uint32_t part_count;
	rg_skeleton skeleton;
	rg_mat4 inverse_bind[RG_SKELETON_MAX_BONES];
	rg_sci_appearance look;
	rg_sci_genome genome;
	rg_mesh_bounds bounds; /* every part, bind pose */
	uint32_t vertex_total;
	uint32_t triangle_total;
} rg_sci_humanoid;

/* Generates one person into `out`. `arena` must outlive the humanoid (it owns the
 * vertex, index and weight buffers). Returns false on a bad genome version or when
 * the arena cannot satisfy the budget. */
bool rg_sci_humanoid_generate(rg_sci_humanoid *out_humanoid, const rg_sci_genome *genome,
			      rg_arena *arena);

/* Approximate arena bytes one generated person needs, so a spawn budget can be
 * reserved up front and spawn never allocates. */
size_t rg_sci_humanoid_arena_bytes(void);

/* Albedo tint for a part, in linear RGB with .w as the material's own scalar
 * (unused, 1 by default). The app multiplies this into an rg_material_desc. */
rg_vec4 rg_sci_humanoid_tint(const rg_sci_humanoid *humanoid, rg_sci_material_kind kind);

/* Roughness and metallic for a material slot; the geometry cannot supply these. */
void rg_sci_humanoid_material(const rg_sci_humanoid *humanoid, rg_sci_material_kind kind,
			      float *out_roughness, float *out_metallic);

/* FNV-1a over every part's vertices and indices, for the determinism tests. */
uint64_t rg_sci_humanoid_geometry_hash(const rg_sci_humanoid *humanoid);

#endif
