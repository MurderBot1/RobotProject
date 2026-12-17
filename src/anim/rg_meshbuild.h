#ifndef RG_MESHBUILD_H
#define RG_MESHBUILD_H

/* Indexed `rg_vertex` accumulation, the common step every procedural character
 * generator needs: rings, lofts, tubes, spheres, boxes and the normal/tangent
 * passes that turn them into something the renderer accepts.
 *
 * Kept apart from `src/core/asset/rg_mesh_gen.c`, which builds the engine's
 * primitive catalogue: this module builds *character* geometry from arbitrary
 * topology — a lofted skull, a garment shell, a hair cap — and merges many of
 * those into one buffer so a character is a handful of draw calls, not hundreds.
 *
 * Contract
 *  - Growth goes through an `rg_array`; a builder has a fixed budget at creation
 *    and `rg_mb_space_left` reports the headroom. Generation runs off-thread into
 *    arena memory and is uploaded once.
 *  - Every triangle is emitted counter-clockwise when seen from outside, in the
 *    right-handed +Y-up world the engine uses. `rg_mb_winding_check` reports
 *    triangles whose normal points away from the body axis, and the tests run it.
 *  - Normal smoothing merges vertices whose positions coincide within an epsilon,
 *    which is how a wrapped seam and a flat-shaded edge can live in the same mesh:
 *    pass 0 to share by index only.
 *  - Deterministic: same input arrays, same output bytes.
 *
 * Threading: a builder is single-threaded state, owned by the job that fills it.
 * Allocation: none beyond the arena it was given.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rg_gfx_types.h"
#include "rg_mem.h"
#include "rg_skin.h"

typedef struct {
	rg_arena arena;
	rg_vertex *vertices;
	uint32_t vertex_count;
	uint32_t vertex_capacity;
	uint32_t *indices;
	uint32_t index_count;
	uint32_t index_capacity;
	bool failed;
} rg_mb;

/* Carves the builder's whole budget out of `arena`: vertex_capacity vertices and
   index_capacity indices. Returns false on a null arena or on overflow. */
bool rg_mb_begin(rg_mb *mb, rg_arena *arena, uint32_t vertex_capacity, uint32_t index_capacity);

uint32_t rg_mb_space_left(const rg_mb *mb);

/* Appends one position with a caller-supplied normal and uv; returns the index. */
uint32_t rg_mb_vertex(rg_mb *mb, rg_vec3 position, rg_vec3 normal, rg_vec2 uv);

/* Appends a triangle (counter-clockwise from outside). Indices out of range and
   repeated indices are dropped, and the builder is marked failed so a bad
   generator fails a test instead of drawing garbage. */
void rg_mb_triangle(rg_mb *mb, uint32_t a, uint32_t b, uint32_t c);

/* --- surfaces ---
 *
 * A loft is the workhorse: `ring_count` closed loops of `ring_size` points each,
 * joined into a tube, optionally capped with a fan at each end. `rings` is
 * ring_count * ring_size positions in row-major order and is not retained.
 * v runs from the first ring to the last, u around each ring.
 */
void rg_mb_loft(rg_mb *mb, const rg_vec3 *rings, uint32_t ring_count, uint32_t ring_size,
		bool cap_start, bool cap_end);

/* As rg_mb_loft, but the caller supplies the uv of every ring point, which is how
 * the head keeps a stable texture layout while its ring spacing is warped. */
void rg_mb_loft_uv(rg_mb *mb, const rg_vec3 *rings, const rg_vec2 *uvs, uint32_t ring_count,
		   uint32_t ring_size, bool cap_start, bool cap_end);

/* Sweeps a circular cross-section along a polyline with per-point radius, used
 * for fingers, limb trims and hair strands. `closed_caps` adds fan caps. */
void rg_mb_tube(rg_mb *mb, const rg_vec3 *points, const float *radii, uint32_t point_count,
		uint32_t sides, bool cap_start, bool cap_end);

/* Revolves a (radius, height) profile around +Y at `origin`, `segments` around.
   The profile must have at least two points and is taken counter-clockwise in the
   XY half-plane. */
void rg_mb_revolve(rg_mb *mb, rg_vec3 origin, const rg_vec2 *profile, uint32_t profile_count,
		   uint32_t segments);

void rg_mb_sphere(rg_mb *mb, rg_vec3 center, float radius, uint32_t segments, uint32_t rings);
/* Ellipsoid with per-axis radii, the shape most facial detail actually needs. */
void rg_mb_ellipsoid(rg_mb *mb, rg_vec3 center, rg_vec3 radii, rg_quat rotation,
		     uint32_t segments, uint32_t rings);

/* Oriented box. `half` is the half extent along each local axis. */
void rg_mb_box(rg_mb *mb, rg_vec3 center, rg_vec3 half, rg_quat rotation);

/* Rounded box: a box with `radius` bevels, built from a subdivided cube projected
   onto the rounded shape. `segments` is the subdivision per face (>= 2). */
void rg_mb_rounded_box(rg_mb *mb, rg_vec3 center, rg_vec3 half, rg_quat rotation, float radius,
		       uint32_t segments);

/* A flat quad facing `normal`, used for patches, insignia and visor glass. */
void rg_mb_quad(rg_mb *mb, rg_vec3 a, rg_vec3 b, rg_vec3 c, rg_vec3 d, rg_vec3 normal);

/* --- finishing --- */
/* Area-weighted vertex normals. `merge_epsilon` > 0 also shares normals between
   vertices whose positions coincide within that distance (seams, duplicated
   corners); 0 shares by index only. */
void rg_mb_smooth_normals(rg_mb *mb, float merge_epsilon);

/* Per-vertex tangents from uv gradients, with the w channel holding bitangent
   handedness. Run after normals; leaves an orthogonalised, unit-length tangent. */
void rg_mb_tangents(rg_mb *mb);

rg_mesh_bounds rg_mb_bounds(const rg_mb *mb);

/* Returns how many triangles face away from their own part's centroid, which is
 * the cheap test that catches an inside-out generator. */
uint32_t rg_mb_winding_check(const rg_mb *mb);

/* Hands the builder's buffers to a skin mesh record; the builder must not be used
   afterwards. `material` is the character system's material slot. */
void rg_mb_finish(rg_mb *mb, uint32_t material, rg_skin_mesh *out);

#endif
