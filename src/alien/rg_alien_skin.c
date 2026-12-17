/* Procedural hide: a plate lattice over a finer scale lattice.
 *
 * Cells are cut from a jittered lattice, so their outlines never repeat exactly
 * the way a grid would, but the jitter is kept narrow: a hide's plates are
 * meant to be a similar size, and wide jitter alone is what made the surface
 * read as a quilt of loose tiles. The height field is smooth inside a plate and
 * drops sharply in the crease between plates, so the light reads a continuous
 * shell with seams cut into it rather than a pile of separate facets.
 */

#include <math.h>

#include "rg_alien_skin.h"

#define SKIN_JITTER_MIN 0.38f
#define SKIN_JITTER_SPAN 0.24f

static float hash01(int32_t x, int32_t y, uint32_t seed)
{
	uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + seed * 2246822519u;

	h ^= h >> 13;
	h *= 1274126177u;
	h ^= h >> 16;
	return (float)(h & 0xffffffu) / 16777215.0f;
}

static float clamp01(float v)
{
	return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static float smooth01(float v)
{
	float t = clamp01(v);

	return t * t * (3.0f - 2.0f * t);
}

/* Nearest jittered lattice point, wrapping at `period`. Returns F1 in cell
 * units, writes the crease width F2-F1 to *edge and the wrapped cell to *id. */
static float lattice(float x, float y, int32_t period, uint32_t seed, float *edge,
		     int32_t *id)
{
	float fx = x * (float)period;
	float fy = y * (float)period;
	int32_t x0 = (int32_t)floorf(fx);
	int32_t y0 = (int32_t)floorf(fy);
	float f1 = 8.0f;
	float f2 = 8.0f;

	*id = 0;
	for (int32_t dy = -1; dy <= 1; dy++) {
		for (int32_t dx = -1; dx <= 1; dx++) {
			int32_t cx = x0 + dx;
			int32_t cy = y0 + dy;
			int32_t wx = ((cx % period) + period) % period;
			int32_t wy = ((cy % period) + period) % period;
			float jx = (float)cx + SKIN_JITTER_MIN +
				   SKIN_JITTER_SPAN * hash01(wx, wy, seed);
			float jy = (float)cy + SKIN_JITTER_MIN +
				   SKIN_JITTER_SPAN * hash01(wx, wy, seed + 131u);
			float ox = jx - fx;
			float oy = jy - fy;
			float d = sqrtf(ox * ox + oy * oy);

			if (d < f1) {
				f2 = f1;
				f1 = d;
				*id = wy * period + wx;
			} else if (d < f2) {
				f2 = d;
			}
		}
	}
	*edge = f2 - f1;
	return f1;
}

void rg_alien_skin_eval(const rg_alien_surface *surface, float u, float v,
			rg_alien_skin_sample *out)
{
	/* A quarter turn per species, so two creatures of the same body plan do not
	 * wear the same lattice in the same direction. Only quarter turns keep the
	 * lattice tiling across the seam of the map. */
	uint32_t turn = surface->pattern_seed & 3u;
	float su = u;
	float sv = v;
	float scale = clamp01(surface->pattern_scale);
	int32_t plates = 6 + (int32_t)(scale * 6.0f + 0.5f);
	int32_t scales = plates * 4 + 6;
	float edge = 1.0f;
	float fine_edge = 1.0f;
	int32_t plate_id = 0;
	int32_t scale_id = 0;
	float plate = lattice(su, sv, plates, surface->pattern_seed, &edge, &plate_id);
	float fine = lattice(su, sv, scales, surface->pattern_seed + 977u, &fine_edge,
			     &scale_id);
	float plate_dome = smooth01(1.0f - plate * 1.15f);
	float fine_dome = smooth01(1.0f - fine * 1.25f);
	float crease = clamp01(1.0f - edge * 26.0f);
	float fine_crease = clamp01(1.0f - fine_edge * 20.0f);

	if (turn == 1u) {
		su = 1.0f - v;
		sv = u;
	} else if (turn == 2u) {
		su = 1.0f - u;
		sv = 1.0f - v;
	} else if (turn == 3u) {
		su = v;
		sv = 1.0f - u;
	}
	(void)scale_id;
	out->plate = plate_id;
	out->plates = plates;
	/* Raised plates, each crowned smoothly, with the creases cut in on top. */
	/* The fine scales carry the form and the plates only undulate gently: a
	 * dome per plate is a dome per facet, which is what reads as loose tiles. */
	out->height = clamp01(0.28f * fine_dome + 0.16f * plate_dome);
	out->seam = clamp01(crease * 0.30f + fine_crease * 0.70f);
}
