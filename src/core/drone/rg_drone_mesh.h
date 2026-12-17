#ifndef RG_DRONE_MESH_H
#define RG_DRONE_MESH_H

/* Turns the drone's part list into GPU-ready triangles, one range per material.
 *
 * rg_drone_geometry says what exists, where and how it is shaded; this expands that
 * into positions, normals, UVs and tangents the renderer can draw. It is pure CPU
 * and device-free: the capture path and the tests both call it with their own
 * buffers, and nothing here touches D3D11.
 *
 * Output layout: the vertices of each material slot are contiguous, and each slot's
 * indices are relative to that slot's first vertex. So a caller draws the drone as
 * one mesh per material by passing `vertices + slot.first_vertex` and the slot's
 * index range, and the nine materials get nine generated materials without any
 * per-triangle branching.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../gfx/rg_gfx_types.h"
#include "rg_drone.h"

#define RG_DRONE_MESH_MAX_VERTICES 65536u
#define RG_DRONE_MESH_MAX_INDICES 196608u

typedef struct {
	uint32_t first_vertex;
	uint32_t vertex_count;
	uint32_t first_index;
	uint32_t index_count;
} rg_drone_mesh_slot;

typedef struct {
	rg_drone_mesh_slot slots[RG_DRONE_MATERIAL_COUNT];
	uint32_t vertex_count; /* written across every slot */
	uint32_t index_count;
	uint32_t triangles;
	rg_mesh_bounds bounds; /* body space, over the triangles that were produced */
	/* False when the caller's buffers were too small to hold the airframe. The
	   caller must discard the output in that case rather than draw part of it. */
	bool complete;
} rg_drone_mesh;

/* Builds the triangles for the drone as it stands: current module state, current
   rotor phase. Returns `out->complete`; the arrays are always safe to inspect. */
bool rg_drone_mesh_build(const rg_drone *drone, rg_drone_mesh *out, rg_vertex *vertices,
			 uint32_t vertex_capacity, uint32_t *indices,
			 uint32_t index_capacity);

#endif
