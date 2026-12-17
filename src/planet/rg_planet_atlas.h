#ifndef RG_PLANET_ATLAS_H
#define RG_PLANET_ATLAS_H

/* Planet atlas: headless images of a planet, for tuning and for evidence.
 *
 * This is not a renderer. It is a diagnostic that turns the surface function into
 * a picture without a device, so the look of a planet -- its biomes, its
 * stratigraphy, its atmosphere -- can be judged, compared across seeds, and
 * regression-tested on a CI runner with no GPU. The game draws its own way; the
 * albedo function here is the one the terrain material should be matching, so
 * the sheet and the game cannot drift apart on colour.
 *
 * Two products:
 *   - `rg_planet_atlas_map`: a top-down shaded-relief map of a patch, for
 *     reading landform and biome layout at a glance.
 *   - `rg_planet_atlas_view`: a ground-level view, ray-marched through the same
 *     height field, with the planet's sun, sky, fog and weather applied. This is
 *     what a character standing there would see, and it is what proves the
 *     palettes and atmospheres are doing their job.
 *
 * Threading: any thread. Allocation: everything comes from an `rg_arena` the
 * caller owns, so a view costs one start-up allocation and nothing per frame.
 * Pure with respect to the planet: two runs with the same arguments produce
 * byte-identical images.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_mem.h"
#include "rg_png.h"
#include "rg_planet.h"

typedef struct {
	rg_arena arena;
	rg_vec3 origin;
	float extent;
	uint32_t base_cells;
	uint32_t levels;
	float *max_height;
	float *min_height;
} rg_planet_view_cache;

/* The surface colour the terrain material should show: biome blend over strata,
 * water tint, and the linear-light value the tonemap expects. Pure. */
void rg_planet_albedo(const rg_planet_def *def, const rg_planet_sample *sample, float x, float z,
		      rg_vec3 *out);

/* Precomputes the height bounds a view needs to march quickly. `extent` metres
 * are covered around `origin`, `base_cells` cells per side at the finest level.
 * Fails (and logs nothing) when the arena is too small. */
bool rg_planet_view_cache_init(rg_planet_view_cache *cache, const rg_planet_def *def, rg_vec3 origin,
			       float extent, uint32_t base_cells, size_t arena_bytes);
void rg_planet_view_cache_release(rg_planet_view_cache *cache);

/* Ground-level view from `eye` looking along yaw/pitch (radians; yaw 0 looks
 * along -Z, positive yaw turns east towards +X; pitch positive looks up).
 * `sky` may be NULL for a fixed noon sun and the planet's own base atmosphere.
 * Pixels are allocated with rg_malloc; free with rg_image_free. */
bool rg_planet_atlas_view(const rg_planet_view_cache *cache, const rg_planet_def *def,
			  const rg_planet_sky_state *sky, rg_vec3 eye, float yaw, float pitch,
			  float fov_y, uint32_t width, uint32_t height, rg_image *out);

/* Renders rows [y_begin, y_end) of a ground view into an image the caller has
 * already sized and allocated (width, height, channels = 4, pixels from
 * rg_malloc). Rows are independent, so a tool can spread the march across the job
 * system and get the whole picture back. `sky` is required here. */
bool rg_planet_atlas_view_rows(const rg_planet_view_cache *cache, const rg_planet_def *def,
			       const rg_planet_sky_state *sky, rg_vec3 eye, float yaw, float pitch,
			       float fov_y, uint32_t y_begin, uint32_t y_end, rg_image *out);

/* How much of the sun's disc a point sees through the terrain: 0 is full sun, 1
 * is fully in shadow. The edge is a penumbra, not a step, because the sun is a
 * disc: its width grows with the distance to the occluder. Device-free and pure,
 * so the shape of a shadow can be tested without an image. */
float rg_planet_atlas_sun_occlusion(const rg_planet_view_cache *cache, const rg_planet_def *def,
				    rg_vec3 from, rg_vec3 sun, float max_distance,
				    float sun_radius);

/* The penumbra term itself: the fraction of the sun's disc blocked at `depth`
 * metres inside the shadow's core, `distance` metres from the occluder, for a sun
 * of angular radius `sun_radius` radians. */
float rg_planet_penumbra(float depth, float distance, float sun_radius);

/* Top-down shaded-relief map of a square patch, sun from the north-west. */
bool rg_planet_atlas_map(const rg_planet_def *def, rg_vec3 origin, float extent, uint32_t size,
			 rg_image *out);

#endif
