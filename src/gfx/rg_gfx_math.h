#ifndef RG_GFX_MATH_H
#define RG_GFX_MATH_H

/* Renderer maths that has to be right and has to be testable without a GPU:
 * cascade splits, cluster classification, tonemapping, sorting keys. This file is
 * part of rgcore so the console tests link it; the D3D11 code lives beside it in
 * rgplatform.
 */

#include <stdint.h>

#include "../core/math/rg_math.h"
#include "rg_gfx.h"

/* Practical split scheme (Zhang et al): each cascade's far distance, in world
   units. out_count entries, monotonically increasing, ending at z_far. */
void rg_gfx_cascade_splits(float z_near, float z_far, float lambda, float *out_splits,
			   uint32_t count);

/* One cascade's view-projection, fitted to the camera frustum slice so the shadow
   map covers it tightly. `out_center` receives the world-space cascade centre.
   `light_direction` points towards the sun. */
rg_mat4 rg_gfx_cascade_matrix(rg_mat4 camera_view_projection, rg_vec3 light_direction,
			      float split_near, float split_far, float z_near, float z_far,
			      float shadow_map_size, rg_vec3 *out_center);

/* Cluster grid index for a view-space position. Returns RG_GFX_CLUSTER_COUNT when
   the point is behind the near plane or outside the grid. */
uint32_t rg_gfx_cluster_index(const rg_mat4 *projection, uint32_t width, uint32_t height,
			      float view_x, float view_y, float view_z, float z_near, float z_far);
uint32_t rg_gfx_cluster_count(void);

/* Slice depth bounds; the grid is exponential in Z so near clusters are small. */
float rg_gfx_cluster_slice_depth(uint32_t slice, float z_near, float z_far);

/* ACES filmic approximation (Narkowicz fit), then gamma. `exposure` multiplies
   before the curve, `vignette` and `saturation` grade after it. */
rg_vec3 rg_gfx_tonemap_aces(rg_vec3 color, float exposure);
rg_vec3 rg_gfx_tonemap_grade(rg_vec3 color, float exposure, float saturation, float contrast,
			    float vignette, float vignette_amount);
float rg_gfx_luminance(rg_vec3 color);
/* Deterministic 0..1 noise for dithering the 8-bit output. */
float rg_gfx_dither(float x, float y, uint32_t frame);

/* Depth/length sort keys for transparent submission: packed so a 32-bit bucket
   sort orders them back-to-front. */
uint32_t rg_gfx_depth_key(float view_depth, float z_near, float z_far);

#endif
