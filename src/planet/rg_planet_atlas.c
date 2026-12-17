#include "rg_planet_atlas.h"

#include <math.h>
#include <string.h>

/* Albedo ------------------------------------------------------------------ */

static rg_vec3 biome_colour(const rg_planet_def *def, rg_planet_biome biome)
{
	const rg_planet_palette *palette = &def->palette;

	switch (biome) {
	case RG_BIOME_REGOLITH:
		return rg_v3_lerp(palette->rock_light, palette->soil, 0.55f);
	case RG_BIOME_DUST:
		return rg_v3_lerp(palette->dust, palette->soil, 0.35f);
	case RG_BIOME_SALT:
		return palette->salt;
	case RG_BIOME_BASALT:
		return palette->rock_deep;
	case RG_BIOME_MOSS:
		return rg_v3_lerp(palette->soil, palette->flora_b, 0.45f);
	case RG_BIOME_FUNGAL:
		return palette->flora_a;
	case RG_BIOME_CRYSTAL:
		return rg_v3_lerp(palette->rock_light, palette->flora_b, 0.40f);
	case RG_BIOME_ICE:
		return palette->ice;
	default:
		return palette->soil;
	}
}

void rg_planet_albedo(const rg_planet_def *def, const rg_planet_sample *sample, float x, float z,
		      rg_vec3 *out)
{
	rg_vec3 ground = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 strata;
	float weight_sum = 0.0f;
	uint32_t i;

	if (!def || !sample || !out) {
		return;
	}

	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		float weight = sample->weights[i];

		if (weight <= 0.0f) {
			continue;
		}
		ground = rg_v3_add(ground, rg_v3_scale(biome_colour(def, (rg_planet_biome)i), weight));
		weight_sum += weight;
	}
	if (weight_sum > 1.0e-5f) {
		ground = rg_v3_scale(ground, 1.0f / weight_sum);
	} else {
		ground = def->palette.soil;
	}

	/* Stratigraphy: banded rock shows through wherever the loose material has
	   been stripped, which is what makes a cliff read as layered stone. Gated on
	   exposure, because on gentle ground the same bands become contour lines and
	   the hillside reads as a topographic map. */
	{
		/* Bedding shows on a cliff, and only on a cliff. `strata` is a function of
		   *height*, so any of it on a gentle slope draws contour lines across the
		   hillside -- the difference between a rock face and a topographic model is
		   entirely this gate. The bands are also warped by noise, because bedding
		   planes in rock are not level planes, and a sine of pure height reads as
		   a machined surface however faint it is. */
		float exposure = rg_smoothstep_f(0.58f, 0.88f, rg_clamp01(sample->rock));
		float warp = rg_noise2(x * 0.075f, z * 0.075f, def->seed ^ 0x3Bu) * 0.55f;
		float bands = rg_smoothstep_f(0.32f, 0.68f, sample->strata + warp);

		strata = rg_v3_lerp(def->palette.rock_deep, def->palette.rock_light, bands);
		bands = 0.5f + 0.5f * sinf((sample->strata + warp * 0.7f) * RG_TAU);
		strata = rg_v3_scale(strata, 0.93f + 0.10f * bands);
		ground = rg_v3_lerp(ground, strata, exposure * exposure);
	}

	/* Wet ground is darker and slightly more saturated; vegetation tints what is
	   underfoot towards its own colour at close range. */
	ground = rg_v3_scale(ground, 1.0f - 0.28f * rg_clamp01(sample->wetness));

	if (sample->water_depth > 0.02f) {
		float depth = rg_clamp01(sqrtf(sample->water_depth / 22.0f));
		float shore = 1.0f - rg_smoothstep_f(0.0f, 1.1f, sample->water_depth);

		ground = rg_v3_lerp(def->palette.water_shallow, def->palette.water_deep, depth);
		ground = rg_v3_lerp(ground, def->palette.foam, shore * 0.55f);
		ground = rg_v3_add(ground, rg_v3_scale(def->palette.emissive, def->palette.emissive_strength * 0.15f));
	}

	/* Mottling: a little variation in the loose material so a large smooth slope
	   is not one flat wash of colour. Textures take this over once the asset layer
	   lands; until then it is the difference between ground and vinyl. */
	{
		/* Ground variation in *world space*, at three scales: patches a hundred
		   metres across, a medium grain, and a fine one. Keyed off height instead --
		   the obvious mistake -- a smooth slope has no variation at all and reads as
		   one wash of colour. */
		float mottle = rg_noise2(x * 0.011f, z * 0.011f, def->seed ^ 0x51u) - 0.5f;
		float grain = rg_noise2(x * 0.11f, z * 0.11f, def->seed ^ 0x71u) - 0.5f;
		float fine = rg_noise2(x * 0.55f, z * 0.55f, def->seed ^ 0x77u) - 0.5f;

		ground = rg_v3_scale(ground, 0.80f + 0.40f * rg_clamp01(mottle + 0.5f));
		ground = rg_v3_scale(ground, 0.90f + 0.20f * rg_clamp01(grain + 0.5f));
		ground = rg_v3_scale(ground, 0.95f + 0.10f * rg_clamp01(fine + 0.5f));

		/* Mineral hue variation, not just brightness: dust is one mineral, the
		   rock under it another, and mixing them is what stops a plain reading as
		   a painted surface. */
		{
			float mineral = rg_noise2(x * 0.045f, z * 0.045f, def->seed ^ 0x4Du);

			ground = rg_v3_lerp(ground, rg_v3_lerp(def->palette.rock_light, def->palette.salt, 0.35f),
					    rg_clamp01(mineral * 0.55f + 0.18f) * (0.35f + 0.4f * sample->rock));
		}

		/* Crust and lichen patches where the ground holds a little moisture. */
		{
			float patch = rg_noise2(x * 0.045f, z * 0.045f, def->seed ^ 0x8Bu);
			float growth = rg_clamp01((sample->moisture - 0.35f) * 2.2f) * rg_clamp01(patch * 1.4f);

			ground = rg_v3_lerp(ground, def->palette.flora_a, growth * 0.45f * (1.0f - sample->rock));
		}
	}

	*out = ground;
}

/* Height bounds ------------------------------------------------------------ */

static float max_of(const rg_planet_def *def, float x0, float z0, float step)
{
	float best = rg_planet_height(def, x0, z0);

	best = rg_max_f(best, rg_planet_height(def, x0 + step, z0));
	best = rg_max_f(best, rg_planet_height(def, x0, z0 + step));
	best = rg_max_f(best, rg_planet_height(def, x0 + step, z0 + step));
	best = rg_max_f(best, rg_planet_height(def, x0 + step * 0.5f, z0 + step * 0.5f));

	return best;
}

static float min_of(const rg_planet_def *def, float x0, float z0, float step)
{
	float best = rg_planet_height(def, x0, z0);

	best = rg_min_f(best, rg_planet_height(def, x0 + step, z0));
	best = rg_min_f(best, rg_planet_height(def, x0, z0 + step));
	best = rg_min_f(best, rg_planet_height(def, x0 + step, z0 + step));
	best = rg_min_f(best, rg_planet_height(def, x0 + step * 0.5f, z0 + step * 0.5f));

	return best;
}

bool rg_planet_view_cache_init(rg_planet_view_cache *cache, const rg_planet_def *def, rg_vec3 origin,
			       float extent, uint32_t base_cells, size_t arena_bytes)
{
	size_t total = 0;
	uint32_t level;
	size_t offset;

	if (!cache || !def || base_cells < 8) {
		return false;
	}
	memset(cache, 0, sizeof(*cache));
	if (!rg_arena_create(&cache->arena, arena_bytes, "planet view cache")) {
		return false;
	}

	cache->origin = origin;
	cache->extent = extent;
	cache->base_cells = base_cells;
	cache->levels = 1;
	while ((base_cells >> cache->levels) >= 2) {
		cache->levels++;
	}

	/* One contiguous block per pyramid, level 0 being the finest. */
	for (level = 0; level < cache->levels; level++) {
		uint32_t cells = base_cells >> level;

		total += (size_t)cells * cells * sizeof(float);
	}
	cache->max_height = (float *)rg_arena_alloc(&cache->arena, total, RG_ARENA_DEFAULT_ALIGN);
	cache->min_height = (float *)rg_arena_alloc(&cache->arena, total, RG_ARENA_DEFAULT_ALIGN);
	if (!cache->max_height || !cache->min_height) {
		rg_arena_release(&cache->arena);
		memset(cache, 0, sizeof(*cache));
		return false;
	}

	offset = 0;
	for (level = 0; level < cache->levels; level++) {
		uint32_t cells = base_cells >> level;
		float cell = extent / (float)cells;
		float base_x = origin.x - extent * 0.5f;
		float base_z = origin.z - extent * 0.5f;
		uint32_t y;
		uint32_t x;

		for (y = 0; y < cells; y++) {
			for (x = 0; x < cells; x++) {
				float x0 = base_x + (float)x * cell;
				float z0 = base_z + (float)y * cell;

				if (level == 0) {
					cache->max_height[offset + (size_t)y * cells + x] = max_of(def, x0, z0, cell);
					cache->min_height[offset + (size_t)y * cells + x] = min_of(def, x0, z0, cell);
				} else {
					const float *prev_max = cache->max_height;
					const float *prev_min = cache->min_height;
					uint32_t prev_cells = cells * 2;
					size_t prev_offset = 0;
					uint32_t k;
					float high = -1.0e9f;
					float low = 1.0e9f;

					/* Find the previous level's offset by walking the sizes. */
					for (k = 0; k < level - 1; k++) {
						uint32_t size = base_cells >> k;

						prev_offset += (size_t)size * size;
					}
					(void)prev_cells;
					high = rg_max_f(high, prev_max[prev_offset + (size_t)(y * 2) * (cells * 2) + x * 2]);
					high = rg_max_f(high, prev_max[prev_offset + (size_t)(y * 2) * (cells * 2) + x * 2 + 1]);
					high = rg_max_f(high, prev_max[prev_offset + (size_t)(y * 2 + 1) * (cells * 2) + x * 2]);
					high = rg_max_f(high, prev_max[prev_offset + (size_t)(y * 2 + 1) * (cells * 2) + x * 2 + 1]);
					low = rg_min_f(low, prev_min[prev_offset + (size_t)(y * 2) * (cells * 2) + x * 2]);
					low = rg_min_f(low, prev_min[prev_offset + (size_t)(y * 2) * (cells * 2) + x * 2 + 1]);
					low = rg_min_f(low, prev_min[prev_offset + (size_t)(y * 2 + 1) * (cells * 2) + x * 2]);
					low = rg_min_f(low, prev_min[prev_offset + (size_t)(y * 2 + 1) * (cells * 2) + x * 2 + 1]);
					cache->max_height[offset + (size_t)y * cells + x] = high;
					cache->min_height[offset + (size_t)y * cells + x] = low;
				}
			}
		}
		offset += (size_t)cells * cells;
	}

	return true;
}

void rg_planet_view_cache_release(rg_planet_view_cache *cache)
{
	if (!cache) {
		return;
	}
	rg_arena_release(&cache->arena);
	memset(cache, 0, sizeof(*cache));
}

/* A conservative upper bound on the ground under (x, z). Outside the pyramid it
 * returns the pyramid's own ceiling, which is safe: a ray above it is above all
 * terrain the view can see. */
/* Tone mapping ------------------------------------------------------------- */

static float tonemap(float value)
{
	/* Narkowicz' ACES fit: cheap, keeps highlights from clipping to white, and
	   close enough to the renderer's curve to judge colour against. */
	const float a = 2.51f;
	const float b = 0.03f;
	const float c = 2.43f;
	const float d = 0.59f;
	const float e = 0.14f;

	value = rg_max_f(value, 0.0f);

	return rg_clamp01((value * (a * value + b)) / (value * (c * value + d) + e));
}

static uint8_t to_srgb8(float linear)
{
	float encoded;

	linear = rg_clamp01(linear);
	encoded = linear <= 0.0031308f ? linear * 12.92f : 1.055f * powf(linear, 1.0f / 2.4f) - 0.055f;

	return (uint8_t)rg_clamp_f(encoded * 255.0f + 0.5f, 0.0f, 255.0f);
}

static void put_pixel(rg_image *image, uint32_t x, uint32_t y, rg_vec3 colour, float exposure)
{
	uint32_t index = (y * image->width + x) * 4;
	float scale = powf(2.0f, exposure);

	image->pixels[index + 0] = to_srgb8(tonemap(colour.x * scale));
	image->pixels[index + 1] = to_srgb8(tonemap(colour.y * scale));
	image->pixels[index + 2] = to_srgb8(tonemap(colour.z * scale));
	image->pixels[index + 3] = 255;
}

/* The height range of the ground over a square of `cell_size` around (x, z).
 * Returns false outside the pyramid, where nothing is known and the ray can only
 * be looking at sky. */
static bool height_range(const rg_planet_view_cache *cache, float x, float z, float cell_size,
			 float *out_min, float *out_max)
{
	uint32_t cells = cache->base_cells;
	float base_x = cache->origin.x - cache->extent * 0.5f;
	float base_z = cache->origin.z - cache->extent * 0.5f;
	uint32_t level = 0;
	uint32_t span;
	size_t offset = 0;
	float cell;
	float fx;
	float fz;
	int32_t cx;
	int32_t cz;

	if (!cache->max_height) {
		return false;
	}

	/* Coarsen until the cell is at least as wide as the march step, so one lookup
	   stands for the whole step. */
	while (level + 1 < cache->levels &&
	       (cache->extent / (float)(cells >> (level + 1))) >= cell_size) {
		level++;
	}
	for (span = 0; span < level; span++) {
		uint32_t size = cells >> span;

		offset += (size_t)size * size;
	}

	span = cells >> level;
	cell = cache->extent / (float)span;
	fx = (x - base_x) / cell;
	fz = (z - base_z) / cell;
	if (!(fx >= 0.0f && fz >= 0.0f && fx < (float)span && fz < (float)span)) {
		return false;
	}
	cx = (int32_t)fx;
	cz = (int32_t)fz;

	*out_max = cache->max_height[offset + (size_t)cz * span + (uint32_t)cx];
	*out_min = cache->min_height[offset + (size_t)cz * span + (uint32_t)cx];

	return true;
}

/* Finds the first crossing in [lo, hi] by sub-stepping, then bisecting the step it
 * lands in. Bisecting the whole interval directly would put the hit wherever the
 * bounds cell happened to straddle the surface, which is what a stair-stepped
 * silhouette is. */
static bool find_ground(const rg_planet_def *def, rg_vec3 eye, rg_vec3 direction, float lo, float hi,
			float *out_t)
{
	uint32_t step;
	float span = hi - lo;
	/* Enough substeps that no gap is longer than a third of a metre, so the
	   bisection below starts inside the right step. */
	uint32_t substeps = (uint32_t)(span / 0.33f);
	float previous = lo;

	if (substeps < 8u) {
		substeps = 8u;
	}
	if (substeps > 48u) {
		substeps = 48u;
	}

	for (step = 1; step <= substeps; step++) {
		float t = lo + span * (float)step / (float)substeps;
		rg_vec3 q = rg_v3_add(eye, rg_v3_scale(direction, t));

		if (q.y <= rg_planet_height(def, q.x, q.z)) {
			float low = previous;
			float high = t;
			uint32_t iteration;

			for (iteration = 0; iteration < 12; iteration++) {
				float mid = (low + high) * 0.5f;
				rg_vec3 r = rg_v3_add(eye, rg_v3_scale(direction, mid));

				if (r.y <= rg_planet_height(def, r.x, r.z)) {
					high = mid;
				} else {
					low = mid;
				}
			}
			*out_t = high;
			return true;
		}
		previous = t;
	}
	*out_t = hi;

	return true;
}

static bool march_ground(const rg_planet_view_cache *cache, const rg_planet_def *def, rg_vec3 eye,
			 rg_vec3 direction, float max_distance, float *out_t)
{
	float t = 0.5f;
	uint32_t guard = 0;

	/* Interval marching: skip a cell in one lookup when the ray is above its
	 * highest ground, and evaluate the surface for real only in cells the ray
	 * could actually be inside. That is the difference between a second and a
	 * minute an image. */
	while (t < max_distance && guard < 4000u) {
		rg_vec3 p = rg_v3_add(eye, rg_v3_scale(direction, t));
		float cell = rg_clamp_f(t * 0.030f, 0.75f, 2.0f);
		float low;
		float high;

		guard++;
		if (!height_range(cache, p.x, p.z, cell, &low, &high)) {
			return false;
		}
		/* The bounds pyramid is only allowed to prove that the ray is high above
		   the ground and can skip. Everywhere the ray is inside a cell's range the
		   surface is evaluated for real, however far out it is: stepping blind
		   through a cell near the ground is what puts a quantised depth -- and a
		   contour stripe -- on the near hillside. */
		if (p.y > high + 0.35f) {
			t += cell;
			continue;
		}
		if (p.y <= rg_planet_height(def, p.x, p.z)) {
			return find_ground(def, eye, direction, rg_max_f(t - cell, 0.0f), t, out_t);
		}
		t += cell * 0.45f;
	}

	return false;
}

float rg_planet_penumbra(float depth, float distance, float sun_radius)
{
	/* The sun is a disc, not a point, so the edge of a shadow is a gradient whose
	   width grows with how far the surface is behind the thing blocking it. At a
	   point `depth` metres inside the shadow's core, `distance` metres from the
	   occluder, the fraction of the sun's disc still visible is set by the
	   angular radius: a point `tan(radius) * distance` inside the core sees the
	   whole disc, one that far outside sees none. */
	float softness;
	float fraction;

	if (!(distance > 0.0f)) {
		return depth > 0.0f ? 1.0f : 0.0f;
	}
	softness = tanf(rg_max_f(sun_radius, 1.0e-4f)) * distance;
	fraction = 0.5f + depth / (2.0f * softness);

	return rg_clamp01(fraction);
}

float rg_planet_atlas_sun_occlusion(const rg_planet_view_cache *cache, const rg_planet_def *def,
				    rg_vec3 from, rg_vec3 sun, float max_distance,
				    float sun_radius)
{
	float occlusion = 0.0f;
	float t = 0.6f;
	uint32_t guard = 0;

	while (t < max_distance && guard < 64u) {
		rg_vec3 p = rg_v3_add(from, rg_v3_scale(sun, t));
		float cell = rg_max_f(1.0f, t * 0.08f);
		float low;
		float high;
		float depth;

		guard++;
		if (!height_range(cache, p.x, p.z, cell, &low, &high)) {
			break;
		}
		if (p.y > high + 0.3f) {
			t += cell;
			continue;
		}

		/* Inside this cell's height range: how deep is the ray below the ground?
		   That depth, against the penumbra the sun's disc subtends at this
		   distance, is the shadow. Taking the maximum along the ray is what keeps
		   a thin crest from casting a hard binary edge. */
		depth = rg_planet_height(def, p.x, p.z) - p.y;
		if (depth > 0.0f) {
			occlusion = rg_max_f(occlusion, rg_planet_penumbra(depth, t, sun_radius));
		} else if (low - p.y > 0.3f) {
			occlusion = rg_max_f(occlusion, rg_planet_penumbra(low - p.y, t, sun_radius));
		}
		t += cell * 0.5f;
	}

	return rg_clamp01(occlusion);
}

/* Ground-level view -------------------------------------------------------- */

typedef struct {
	const rg_planet_view_cache *cache;
	const rg_planet_def *def;
	const rg_planet_sky_state *sky;
	rg_vec3 eye;
	float sin_pitch;
	float cos_pitch;
	float sin_yaw;
	float cos_yaw;
	float tan_half;
	float aspect;
	float max_distance;
	rg_image *out;
} view_span;

static void render_span(const view_span *span, uint32_t y_begin, uint32_t y_end)
{
	uint32_t y;
	uint32_t x;

	for (y = y_begin; y < y_end; y++) {
		for (x = 0; x < span->out->width; x++) {
			float ndc_x = ((float)x + 0.5f) / (float)span->out->width * 2.0f - 1.0f;
			float ndc_y = 1.0f - ((float)y + 0.5f) / (float)span->out->height * 2.0f;
			rg_vec3 dir = rg_v3(ndc_x * span->tan_half * span->aspect, ndc_y * span->tan_half, -1.0f);
			const rg_planet_view_cache *cache = span->cache;
			const rg_planet_def *def = span->def;
			const rg_planet_sky_state *sky = span->sky;
			rg_vec3 eye = span->eye;
			float max_distance = span->max_distance;
			float hit_t = 0.0f;
			rg_vec3 tilted;
			rg_vec3 world;
			rg_vec3 colour;
			float exposure = sky->exposure;

			tilted = rg_v3(dir.x, dir.y * span->cos_pitch - dir.z * span->sin_pitch,
				       dir.y * span->sin_pitch + dir.z * span->cos_pitch);
			world = rg_v3(tilted.x * span->cos_yaw + tilted.z * span->sin_yaw, tilted.y,
				      -tilted.x * span->sin_yaw + tilted.z * span->cos_yaw);
			world = rg_v3_normalize(world);

			if (march_ground(cache, def, eye, world, max_distance, &hit_t)) {
				rg_vec3 p = rg_v3_add(eye, rg_v3_scale(world, hit_t));
				rg_planet_sample sample;
				rg_vec3 albedo;
				float diffuse;
				float shadow;
				float sky_light;
				float fog;
				float up_facing;

				rg_planet_sample_at(def, p.x, p.z, &sample);

				/* Micro-relief the mesh is too coarse to carry: the same trick the
				   detail normal map plays in the real renderer. */
				{
					/* Fine relief, weighted down and faded with distance: it stands
					   in for the detail normal map, and it must not turn a rock ten
					   metres away into camouflage. */
					/* A detail normal is a *slope*, so each octave's weight falls with
					   its frequency. Weighting three octaves equally turns the finest
					   one into moire: a 130/m field sampled at a pixel per
					   twenty centimetres is a stripe pattern, not grain. */
					float e = 0.05f;
					float strength = 0.55f / (1.0f + hit_t * 0.045f);
					strength *= rg_clamp01(sample.normal.y * 1.6f);
					float w_coarse = 0.50f;
					float w_mid = 0.50f * (16.0f / 47.0f);
					float w_fine = 0.50f * (16.0f / 130.0f);
					float bump = rg_gradient2(p.x * 16.0f, p.z * 16.0f, def->seed ^ 0x5Du) * w_coarse +
						     rg_gradient2(p.x * 47.0f, p.z * 47.0f, def->seed ^ 0x63u) * w_mid +
						     rg_gradient2(p.x * 130.0f, p.z * 130.0f, def->seed ^ 0x69u) * w_fine;
					float bx = rg_gradient2((p.x + e) * 16.0f, p.z * 16.0f, def->seed ^ 0x5Du) * w_coarse +
						   rg_gradient2((p.x + e) * 47.0f, p.z * 47.0f, def->seed ^ 0x63u) * w_mid +
						   rg_gradient2((p.x + e) * 130.0f, p.z * 130.0f, def->seed ^ 0x69u) * w_fine;
					float bz = rg_gradient2(p.x * 16.0f, (p.z + e) * 16.0f, def->seed ^ 0x5Du) * w_coarse +
						   rg_gradient2(p.x * 47.0f, (p.z + e) * 47.0f, def->seed ^ 0x63u) * w_mid +
						   rg_gradient2(p.x * 130.0f, (p.z + e) * 130.0f, def->seed ^ 0x69u) * w_fine;
					rg_vec3 normal = rg_v3_normalize(rg_v3_add(
						sample.normal,
						rg_v3((bx - bump) * strength, 0.0f, (bz - bump) * strength)));

					sample.normal = normal;
				}

				rg_planet_albedo(def, &sample, p.x, p.z, &albedo);

				diffuse = rg_max_f(rg_v3_dot(sample.normal, sky->sun_direction), 0.0f);
				shadow = 1.0f - rg_planet_atlas_sun_occlusion(cache, def, p, sky->sun_direction,
									      260.0f, def->sun_angular_radius);
				up_facing = 0.5f + 0.5f * sample.normal.y;
				sky_light = 0.35f + 0.65f * up_facing;

				/* A camera exposure, not a shader one: the sun is ~14 W/sr in the
				   planet's own units and the scene has to land under the tonemap's
				   shoulder instead of on it. */
				colour = rg_v3_scale(albedo, 0.80f / RG_PI);
				/* Sky light is not a nicety: without enough of it the side of a
				   hill facing away from the sun is black, which is what a vacuum
				   looks like, not an atmosphere. */
				colour = rg_v3_add(
					rg_v3_scale(rg_v3_mul(colour, sky->sun_colour), diffuse * shadow),
					rg_v3_mul(colour, rg_v3_scale(sky->zenith_colour, sky_light * 2.6f)));

				/* Terrain occlusion: hollows and the feet of cliffs hold less sky. */
				colour = rg_v3_scale(colour, 0.80f + 0.20f * up_facing);

				/* A little sky light in the shadow, warm rather than blue: enough to
				   keep a shadow from turning to mud, not enough to make it look like
				   ice. */
				colour = rg_v3_add(colour, rg_v3_mul(albedo, rg_v3_scale(sky->horizon_colour,
										 (1.0f - shadow) *
											 (0.25f + 0.35f * up_facing) * 0.30f)));

				/* Wet ground catches a specular sheen from the sky. */
				if (sample.wetness > 0.2f) {
					rg_vec3 halfway = rg_v3_normalize(rg_v3_sub(sky->sun_direction, world));
					float specular = powf(rg_max_f(rg_v3_dot(sample.normal, halfway), 0.0f), 24.0f);

					colour = rg_v3_add(colour, rg_v3_scale(sky->sun_colour, specular * shadow * 0.6f));
				}

				/* The planet's emissive palette: lava, crystal light, bioluminescence. */
				if (def->palette.emissive_strength > 0.0f && sample.water_depth > 0.0f) {
					colour = rg_v3_add(colour,
							   rg_v3_scale(def->palette.emissive,
								       def->palette.emissive_strength * 0.9f));
				}

				/* Height fog, tinted by the atmosphere: distance has to read as
				   distance, not as a wall of one colour. */
				fog = 1.0f - expf(-hit_t * sky->fog_density);
				colour = rg_v3_lerp(colour, sky->fog_colour, rg_clamp01(fog) * 0.92f);
			} else {
				float up = rg_clamp01(world.y);
				float sun_dot = rg_max_f(rg_v3_dot(world, sky->sun_direction), 0.0f);
				float disc = powf(sun_dot, 2400.0f);
				float halo = powf(sun_dot, 12.0f);
				float cloud = 0.0f;

				colour = rg_v3_lerp(sky->horizon_colour, sky->zenith_colour, powf(up, 0.45f));
				colour = rg_v3_add(colour, rg_v3_scale(sky->sun_colour, disc * 14.0f));
				colour = rg_v3_add(colour, rg_v3_scale(sky->horizon_colour, halo * 0.22f));

				/* A single cloud layer on a plane above the eye: coverage from the
				   planet's own field, drift from the weather, lit by the sun. */
				if (world.y > 0.035f) {
					float scale = sky->cloud_coverage;
					float deck = def->cloud_altitude;
					float tx = eye.x + world.x * (deck / world.y) + sky->cloud_offset.x * 0.25f;
					float tz = eye.z + world.z * (deck / world.y) + sky->cloud_offset.y * 0.25f;
					float field;
					float thin;

					field = rg_fbm2((rg_fbm_desc){ 4, 1.0f / 3400.0f, 2.1f, 0.55f,
								       def->seed ^ 0xC1u },
							tx, tz) * 0.5f + 0.5f;
					field += rg_fbm2((rg_fbm_desc){ 2, 1.0f / 900.0f, 2.0f, 0.5f,
								       def->seed ^ 0xD3u },
							 tx * 1.7f, tz * 1.7f) * 0.18f;
					thin = rg_smoothstep_f(0.62f - 0.42f * scale, 0.92f - 0.32f * scale, field);
					cloud = thin * rg_smoothstep_f(0.02f, 0.22f, world.y);
					colour = rg_v3_lerp(colour, rg_v3_scale(sky->cloud_colour, 1.35f), cloud *
							    (0.55f + 0.45f * halo));
				}
				exposure = sky->exposure - 0.35f;
			}

			put_pixel(span->out, x, y, colour, exposure);
		}
	}
}

static bool view_span_setup(view_span *span, const rg_planet_view_cache *cache,
			    const rg_planet_def *def, const rg_planet_sky_state *sky, rg_vec3 eye,
			    float yaw, float pitch, float fov_y, rg_image *out)
{
	span->cache = cache;
	span->def = def;
	span->sky = sky;
	span->eye = eye;
	span->sin_pitch = sinf(pitch);
	span->cos_pitch = cosf(pitch);
	span->sin_yaw = sinf(yaw);
	span->cos_yaw = cosf(yaw);
	span->tan_half = tanf(fov_y * 0.5f);
	span->aspect = (float)out->width / (float)out->height;
	span->max_distance = rg_min_f(rg_planet_horizon_distance(def, rg_max_f(eye.y - def->datum, 1.0f)),
				      cache->extent * 0.55f);
	span->max_distance = rg_max_f(span->max_distance, 400.0f);
	span->out = out;

	return true;
}

bool rg_planet_atlas_view(const rg_planet_view_cache *cache, const rg_planet_def *def,
			  const rg_planet_sky_state *sky, rg_vec3 eye, float yaw, float pitch,
			  float fov_y, uint32_t width, uint32_t height, rg_image *out)
{
	rg_planet_sky_state local_sky;
	rg_planet_weather weather;
	view_span span;

	if (!cache || !def || !out || width == 0 || height == 0) {
		return false;
	}
	if (!sky) {
		rg_planet_weather_init(&weather, def);
		rg_planet_sky_evaluate(def, &weather, def->day_length * 0.42, 0u, &local_sky);
		sky = &local_sky;
	}

	out->width = width;
	out->height = height;
	out->channels = 4;
	out->pixels = (uint8_t *)rg_malloc((size_t)width * height * 4u);
	if (!out->pixels) {
		return false;
	}

	view_span_setup(&span, cache, def, sky, eye, yaw, pitch, fov_y, out);
	render_span(&span, 0u, height);

	return true;
}

bool rg_planet_atlas_view_rows(const rg_planet_view_cache *cache, const rg_planet_def *def,
			       const rg_planet_sky_state *sky, rg_vec3 eye, float yaw, float pitch,
			       float fov_y, uint32_t y_begin, uint32_t y_end, rg_image *out)
{
	view_span span;

	if (!cache || !def || !sky || !out || !out->pixels || out->width == 0 || out->height == 0) {
		return false;
	}
	if (y_begin >= y_end || y_end > out->height) {
		return false;
	}

	view_span_setup(&span, cache, def, sky, eye, yaw, pitch, fov_y, out);
	render_span(&span, y_begin, y_end);

	return true;
}

/* Top-down map ------------------------------------------------------------- */
bool rg_planet_atlas_map(const rg_planet_def *def, rg_vec3 origin, float extent, uint32_t size,
			 rg_image *out)
{
	rg_vec3 sun = rg_v3_normalize(rg_v3(-0.45f, 0.78f, -0.44f));
	uint32_t y;
	uint32_t x;

	if (!def || !out || size < 2) {
		return false;
	}
	out->width = size;
	out->height = size;
	out->channels = 4;
	out->pixels = (uint8_t *)rg_malloc((size_t)size * size * 4u);
	if (!out->pixels) {
		return false;
	}

	for (y = 0; y < size; y++) {
		for (x = 0; x < size; x++) {
			float u = ((float)x + 0.5f) / (float)size - 0.5f;
			float v = ((float)y + 0.5f) / (float)size - 0.5f;
			float px = origin.x + u * extent;
			float pz = origin.z + v * extent;
			rg_planet_sample sample;
			rg_vec3 albedo;
			rg_vec3 colour;
			float diffuse;
			float ao;

			rg_planet_sample_at(def, px, pz, &sample);
			rg_planet_albedo(def, &sample, px, pz, &albedo);
			diffuse = rg_max_f(rg_v3_dot(sample.normal, sun), 0.0f);
			ao = rg_clamp01(0.55f + 0.45f * sample.normal.y);

			colour = rg_v3_scale(albedo, (0.35f + 0.75f * diffuse) * ao / RG_PI);
			if (sample.water_depth > 0.0f) {
				colour = rg_v3_add(colour, rg_v3_scale(rg_v3(0.02f, 0.05f, 0.08f), 1.0f));
			}
			put_pixel(out, x, y, colour, 1.6f + 2.0f);
		}
	}

	return true;
}
