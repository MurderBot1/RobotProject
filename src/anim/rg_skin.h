#ifndef RG_SKIN_H
#define RG_SKIN_H

/* Skinned meshes: bind-pose geometry, per-vertex bone weights, and CPU linear
 * blend skinning into an `rg_vertex` buffer the renderer already accepts.
 *
 * Why CPU skinning: the renderer has one static and one dynamic mesh path and no
 * skinning shader, and `docs/architecture.md` §12 leaves skinning to the feature
 * threads. Deforming on the CPU means no renderer change, no shader/pose drift,
 * and a result the headless tests can assert bit for bit. The cost is bounded and
 * paid once per visible character per frame: a 40k-vertex cast at 60 Hz is a few
 * hundred microseconds across the whole squad, and the destination buffer is
 * allocated once at spawn, never per frame.
 *
 * Contract
 *  - A mesh is generated in its bind pose (skeleton at rest) and never mutated
 *    afterwards, so two scientists generated from the same genome produce
 *    byte-identical buffers.
 *  - Weights are normalised to 1 with at most RG_SKIN_MAX_INFLUENCES entries, and
 *    a vertex with no valid influence is weighted 100% to bone 0 (the root), so a
 *    degenerate bind can never produce NaNs.
 *  - Deformation writes exactly `vertex_count` vertices into caller memory and
 *    allocates nothing.
 *
 * Threading: meshes are immutable; deforming the same mesh on two threads is safe
 * as long as the destination buffers differ.
 *
 * Allocation: none here. Generation fills caller/arena-owned buffers.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_gfx_types.h"
#include "rg_math.h"
#include "rg_skeleton.h"

#define RG_SKIN_MAX_INFLUENCES RG_SKELETON_MAX_INFLUENCES

typedef struct {
	uint16_t bone[RG_SKIN_MAX_INFLUENCES];
	float weight[RG_SKIN_MAX_INFLUENCES];
} rg_skin_weights;

/* One drawable piece of a character: enough to upload, deform and draw.
 *
 * `material` is the character system's own material slot id (see
 * rg_sci_material_kind); this module never interprets it. */
typedef struct {
	rg_vertex *vertices; /* bind pose, `vertex_count` entries */
	uint32_t vertex_count;
	uint32_t *indices;
	uint32_t index_count;
	rg_skin_weights *weights;
	rg_mesh_bounds bounds;
	uint32_t material;
	/* Vertices this part may deform to are bounded by these bones, so a cheap
	   frustum test never skins a hand the camera cannot see. */
	rg_vec3 bind_center;
	float bind_radius;
} rg_skin_mesh;

/* --- binding --- */
/* Computes weights for every vertex of a mesh from the skeleton's bone capsules
 * in its rest pose. Bones with bind == 0 are skipped. A vertex whose nearest bone
 * is further than `max_distance` is weighted to that bone alone rather than left
 * unbound. Returns false when the skeleton has no bindable bone. */
bool rg_skin_bind(rg_skin_mesh *mesh, const rg_skeleton *skeleton, float max_distance);

/* Overwrites the weights of every vertex in [begin, end) with one rigid bone.
 * Used for hair, gear and anything that must not stretch. */
void rg_skin_bind_rigid(rg_skin_mesh *mesh, uint32_t begin, uint32_t end, uint16_t bone);

/* --- deformation --- */
/* Linear blend skinning of one mesh. `skin_matrices` is the output of
 * rg_skeleton_skinning_matrices. `out_vertices` must hold mesh->vertex_count
 * entries and may not alias mesh->vertices. Normals and tangents are transformed
 * by the blended rotation and renormalised, so lighting stays correct. */
void rg_skin_deform(const rg_skin_mesh *mesh, const rg_mat4 skin_matrices[],
		    rg_vertex *out_vertices);

/* Bounds of the deformed result, for culling and for the render harness. */
rg_mesh_bounds rg_skin_deformed_bounds(const rg_skin_mesh *mesh, const rg_vertex *deformed);

#endif
