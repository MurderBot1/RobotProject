/* Procedural skin and mineral maps, generated into memory and uploaded. */

#include "rg_alien_material.h"

#include "../core/asset/rg_mat.h"
#include "../core/mem/rg_mem.h"
#include "rg_alien_skin.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Tileable value noise, so the maps repeat without a visible seam. */
static float hash01(int32_t x, int32_t y, uint32_t seed)
{
	uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + seed * 2246822519u;

	h ^= h >> 13;
	h *= 1274126177u;
	h ^= h >> 16;
	return (float)(h & 0xFFFFFFu) / (float)0xFFFFFF;
}

static float smooth(float t)
{
	return t * t * (3.0f - 2.0f * t);
}

/* Value noise over a lattice of `period` cells, wrapping at the period. */
static float tile_noise(float x, float y, int32_t period, uint32_t seed)
{
	float fx = x * (float)period;
	float fy = y * (float)period;
	int32_t x0 = (int32_t)floorf(fx);
	int32_t y0 = (int32_t)floorf(fy);
	float tx = smooth(fx - (float)x0);
	float ty = smooth(fy - (float)y0);
	int32_t xa = ((x0 % period) + period) % period;
	int32_t ya = ((y0 % period) + period) % period;
	int32_t xb = (xa + 1) % period;
	int32_t yb = (ya + 1) % period;
	float v00 = hash01(xa, ya, seed);
	float v10 = hash01(xb, ya, seed);
	float v01 = hash01(xa, yb, seed);
	float v11 = hash01(xb, yb, seed);

	return (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) + (v01 * (1.0f - tx) + v11 * tx) * ty;
}

static float tile_fbm(float x, float y, int32_t period, int32_t octaves, uint32_t seed)
{
	float total = 0.0f;
	float amplitude = 0.5f;
	float norm = 0.0f;
	int32_t cells = period;

	for (int32_t i = 0; i < octaves; i++) {
		total += tile_noise(x, y, cells, seed + (uint32_t)i * 7919u) * amplitude;
		norm += amplitude;
		amplitude *= 0.5f;
		cells *= 2;
	}
	return norm > 0.0f ? total / norm : 0.0f;
}

/* Distance to the nearest jittered lattice point, wrapping at `period`: the cell
 * function that makes scales and plates. Returns F1 in cells, plus the edge
 * distance F2-F1 in *edge so seams can be found cheaply. */
static float tile_cells(float x, float y, int32_t period, uint32_t seed, float *edge)
{
	float fx = x * (float)period;
	float fy = y * (float)period;
	int32_t x0 = (int32_t)floorf(fx);
	int32_t y0 = (int32_t)floorf(fy);
	float f1 = 8.0f;
	float f2 = 8.0f;

	for (int32_t dy = -1; dy <= 1; dy++) {
		for (int32_t dx = -1; dx <= 1; dx++) {
			int32_t cx = x0 + dx;
			int32_t cy = y0 + dy;
			int32_t wx = ((cx % period) + period) % period;
			int32_t wy = ((cy % period) + period) % period;
			float jx = (float)cx + 0.15f + 0.70f * hash01(wx, wy, seed);
			float jy = (float)cy + 0.15f + 0.70f * hash01(wx, wy, seed + 131u);
			float d = sqrtf((jx - fx) * (jx - fx) + (jy - fy) * (jy - fy));

			if (d < f1) {
				f2 = f1;
				f1 = d;
			} else if (d < f2) {
				f2 = d;
			}
		}
	}
	if (edge) {
		*edge = f2 - f1;
	}
	return f1;
}

static float clamp01(float v)
{
	return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static float lerp(float a, float b, float t)
{
	return a + (b - a) * t;
}

static float smoothstep01(float v)
{
	float t = clamp01(v);

	return t * t * (3.0f - 2.0f * t);
}

/* Height field shared by the albedo and the normal map, so the bumps the light
 * catches are the same cells the albedo darkens. The field itself lives in
 * rg_alien_skin so its cell statistics can be tested without a device. */
static float skin_height(const rg_alien_surface *surface, float u, float v, float *seam)
{
	rg_alien_skin_sample sample;

	rg_alien_skin_eval(surface, u, v, &sample);
	if (seam) {
		*seam = sample.seam;
	}
	return sample.height;
}

static void skin_pixel(const rg_alien_surface *surface, float u, float v, uint8_t *albedo,
		       float *roughness, float *occlusion)
{
	float seam = 0.0f;
	float height = skin_height(surface, u, v, &seam);
	float mottle = tile_fbm(u, v, 8, 4, surface->pattern_seed + 13u);
	float shell = smoothstep01(0.30f + height * 0.9f - seam * 0.55f);
	float tone = 0.95f + mottle * 0.55f;

	/* Skin on the flanks, shell colour on the raised plates, accent in the seams
	 * so the glow the genome asks for appears along the joins rather than as a
	 * wash over the whole animal. */
	/* The shell tint pulls the skin towards it, it does not replace it: two
	 * colours meeting at every cell border is the quilt of loose tiles. */
	float tint = shell * 0.45f;
	float r = lerp(surface->skin_albedo.x, surface->shell_albedo.x, tint);
	float g = lerp(surface->skin_albedo.y, surface->shell_albedo.y, tint);
	float b = lerp(surface->skin_albedo.z, surface->shell_albedo.z, tint);
	float accent = clamp01(surface->glow) * seam * 0.55f;
	float darken = 1.0f - seam * 0.22f;

	r = clamp01((r * tone + surface->accent.x * accent) * darken);
	g = clamp01((g * tone + surface->accent.y * accent) * darken);
	b = clamp01((b * tone + surface->accent.z * accent) * darken);

	albedo[0] = (uint8_t)(r * 255.0f);
	albedo[1] = (uint8_t)(g * 255.0f);
	albedo[2] = (uint8_t)(b * 255.0f);
	albedo[3] = 255u;
	/* Roughness rises on the plates and falls in the seams, so the surface has
	 * varying sheen instead of one flat value. */
	*roughness = clamp01(surface->roughness * (0.82f + shell * 0.42f) - seam * 0.10f);
	*occlusion = clamp01(1.0f - seam * 0.30f - (1.0f - height) * 0.12f);
}

static void normal_pixel(const rg_alien_surface *surface, float u, float v, float step,
			 uint8_t *normal)
{
	float seam = 0.0f;
	float height = skin_height(surface, u, v, &seam);
	float height_u = skin_height(surface, u + step, v, &seam);
	float height_v = skin_height(surface, u, v + step, &seam);
	float strength = 0.85f;
	rg_vec3 tangent = rg_v3(1.0f, 0.0f, (height - height_u) * strength * 14.0f);
	rg_vec3 bitangent = rg_v3(0.0f, 1.0f, (height - height_v) * strength * 14.0f);
	rg_vec3 n = rg_v3_normalize(rg_v3_cross(tangent, bitangent));

	if (n.z < 0.0f) {
		n = rg_v3_scale(n, -1.0f);
	}
	normal[0] = (uint8_t)(clamp01(n.x * 0.5f + 0.5f) * 255.0f);
	normal[1] = (uint8_t)(clamp01(n.y * 0.5f + 0.5f) * 255.0f);
	normal[2] = (uint8_t)(clamp01(n.z * 0.5f + 0.5f) * 255.0f);
	normal[3] = 255u;
}

bool rg_alien_maps_build(rg_gfx *gfx, const rg_alien_surface *surface, uint32_t resolution,
			 rg_alien_maps *out)
{
	uint32_t size;
	uint8_t *albedo;
	uint8_t *normal;
	uint8_t *orm;
	rg_texture_desc desc;

	if (!gfx || !surface || !out) {
		return false;
	}
	size = resolution < 64u ? 64u : (resolution > 1024u ? 1024u : resolution);
	memset(out, 0, sizeof(*out));
	albedo = malloc((size_t)size * size * 4u);
	normal = malloc((size_t)size * size * 4u);
	orm = malloc((size_t)size * size * 4u);
	if (!albedo || !normal || !orm) {
		free(albedo);
		free(normal);
		free(orm);
		return false;
	}

	for (uint32_t y = 0; y < size; y++) {
		for (uint32_t x = 0; x < size; x++) {
			float u = ((float)x + 0.5f) / (float)size;
			float v = ((float)y + 0.5f) / (float)size;
			size_t i = ((size_t)y * size + x) * 4u;
			float roughness = 0.5f;
			float occlusion = 1.0f;

			skin_pixel(surface, u, v, &albedo[i], &roughness, &occlusion);
			orm[i + 0u] = (uint8_t)(clamp01(occlusion) * 255.0f);
			orm[i + 1u] = (uint8_t)(clamp01(roughness) * 255.0f);
			orm[i + 2u] = (uint8_t)(clamp01(surface->metallic) * 255.0f);
			orm[i + 3u] = 255u;
			normal_pixel(surface, u, v, 1.0f / (float)size, &normal[i]);
		}
	}

	memset(&desc, 0, sizeof(desc));
	desc.width = size;
	desc.height = size;
	desc.generate_mips = true;
	desc.repeat = true;

	desc.format = RG_TEXTURE_RGBA8_SRGB;
	desc.debug_name = "alien skin albedo";
	out->albedo = rg_gfx_texture_create(gfx, &desc, albedo, 0u);
	desc.format = RG_TEXTURE_RGBA8;
	desc.debug_name = "alien skin normal";
	out->normal = rg_gfx_texture_create(gfx, &desc, normal, 0u);
	desc.debug_name = "alien skin orm";
	out->orm = rg_gfx_texture_create(gfx, &desc, orm, 0u);

	free(albedo);
	free(normal);
	free(orm);
	return out->albedo != RG_TEXTURE_NONE && out->normal != RG_TEXTURE_NONE &&
	       out->orm != RG_TEXTURE_NONE;
}

bool rg_alien_maps_build_hide(rg_gfx *gfx, const rg_alien_surface *surface, float tile_metres,
			      uint32_t resolution, rg_alien_maps *out)
{
	rg_mat_desc desc;
	rg_mat_maps maps;
	rg_arena arena;
	rg_texture_desc texture_desc;
	uint32_t size;
	bool built = false;

	if (!gfx || !surface || !out) {
		return false;
	}
	size = resolution < 64u ? 64u : (resolution > 1024u ? 1024u : resolution);
	memset(out, 0, sizeof(*out));
	if (!rg_arena_create(&arena, 512u * RG_MIB, "alien hide maps")) {
		return false;
	}
	rg_mat_desc_default(RG_MAT_HIDE, &desc);
	desc.seed = surface->pattern_seed;
	/* A hide family authored for rock-scale lighting is far darker than a
	 * creature should be at 1:1: lift the genome's own colour towards neutral and
	 * brighten it, then let the ORM pack decide the sheen. */
	desc.tint = rg_v3(surface->skin_albedo.x * 0.70f + 0.30f * surface->shell_albedo.x + 0.16f,
			  surface->skin_albedo.y * 0.70f + 0.30f * surface->shell_albedo.y + 0.15f,
			  surface->skin_albedo.z * 0.70f + 0.30f * surface->shell_albedo.z + 0.14f);
	desc.accent = surface->shell_albedo;
	desc.roughness_bias = 0.14f;
	desc.tile_metres = tile_metres > 0.02f ? tile_metres : 0.5f;
	desc.normal_strength = 0.9f;
	if (rg_mat_generate(&desc, size, &maps, &arena)) {
		memset(&texture_desc, 0, sizeof(texture_desc));
		texture_desc.width = maps.size;
		texture_desc.height = maps.size;
		texture_desc.generate_mips = true;
		texture_desc.repeat = true;
		texture_desc.format = RG_TEXTURE_RGBA8_SRGB;
		texture_desc.debug_name = "alien hide albedo";
		out->albedo = rg_gfx_texture_create(gfx, &texture_desc, maps.albedo, 0u);
		texture_desc.format = RG_TEXTURE_RGBA8;
		texture_desc.debug_name = "alien hide normal";
		out->normal = rg_gfx_texture_create(gfx, &texture_desc, maps.normal, 0u);
		texture_desc.debug_name = "alien hide orm";
		out->orm = rg_gfx_texture_create(gfx, &texture_desc, maps.orm, 0u);
		built = out->albedo != RG_TEXTURE_NONE && out->normal != RG_TEXTURE_NONE &&
			out->orm != RG_TEXTURE_NONE;
	}
	rg_arena_release(&arena);
	if (!built) {
		out->albedo = RG_TEXTURE_NONE;
		out->normal = RG_TEXTURE_NONE;
		out->orm = RG_TEXTURE_NONE;
	}
	return built;
}

bool rg_alien_maps_build_eye(rg_gfx *gfx, float tile_metres, uint32_t resolution,
			     rg_alien_maps *out)
{
	rg_mat_desc desc;
	rg_mat_maps maps;
	rg_arena arena;
	rg_texture_desc texture_desc;
	uint32_t size;
	bool built = false;

	if (!gfx || !out) {
		return false;
	}
	size = resolution < 64u ? 64u : (resolution > 512u ? 512u : resolution);
	memset(out, 0, sizeof(*out));
	if (!rg_arena_create(&arena, 256u * RG_MIB, "alien eye maps")) {
		return false;
	}
	rg_mat_desc_default(RG_MAT_GLASS, &desc);
	desc.seed = 7331u;
	desc.tint = rg_v3(0.06f, 0.07f, 0.10f);
	desc.accent = rg_v3(0.30f, 0.34f, 0.42f);
	desc.tile_metres = tile_metres > 0.05f ? tile_metres : 0.4f;
	if (rg_mat_generate(&desc, size, &maps, &arena)) {
		memset(&texture_desc, 0, sizeof(texture_desc));
		texture_desc.width = maps.size;
		texture_desc.height = maps.size;
		texture_desc.generate_mips = true;
		texture_desc.repeat = true;
		texture_desc.format = RG_TEXTURE_RGBA8_SRGB;
		texture_desc.debug_name = "alien eye albedo";
		out->albedo = rg_gfx_texture_create(gfx, &texture_desc, maps.albedo, 0u);
		texture_desc.format = RG_TEXTURE_RGBA8;
		texture_desc.debug_name = "alien eye normal";
		out->normal = rg_gfx_texture_create(gfx, &texture_desc, maps.normal, 0u);
		texture_desc.debug_name = "alien eye orm";
		out->orm = rg_gfx_texture_create(gfx, &texture_desc, maps.orm, 0u);
		built = out->albedo != RG_TEXTURE_NONE && out->normal != RG_TEXTURE_NONE &&
			out->orm != RG_TEXTURE_NONE;
	}
	rg_arena_release(&arena);
	if (!built) {
		out->albedo = RG_TEXTURE_NONE;
		out->normal = RG_TEXTURE_NONE;
		out->orm = RG_TEXTURE_NONE;
	}
	return built;
}

void rg_alien_maps_destroy(rg_gfx *gfx, rg_alien_maps *maps)
{
	if (!gfx || !maps) {
		return;
	}
	if (maps->albedo != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, maps->albedo);
	}
	if (maps->normal != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, maps->normal);
	}
	if (maps->orm != RG_TEXTURE_NONE) {
		rg_gfx_texture_destroy(gfx, maps->orm);
	}
	memset(maps, 0, sizeof(*maps));
}

/* --- mineral --- */

static void mineral_pixel(rg_vec3 tint, uint32_t seed, float u, float v, uint8_t *albedo,
			  float *roughness, float *occlusion)
{
	float edge_a = 1.0f;
	float edge_b = 1.0f;
	float facet_a = tile_cells(u, v, 4, seed, &edge_a);
	float facet_b = tile_cells(u, v, 9, seed + 311u, &edge_b);
	float veins = tile_fbm(u, v, 16, 4, seed + 77u);
	float crack = clamp01(1.0f - (edge_a * 7.0f + edge_b * 7.0f) * 0.5f);
	/* Facets catch light at their centres, cracks go dark and rough. */
	float facet = clamp01(1.0f - facet_a * 1.1f) * 0.6f + clamp01(1.0f - facet_b * 1.1f) * 0.4f;
	float shade = 0.35f + facet * 0.75f + veins * 0.28f - crack * 0.30f;
	float r = clamp01(tint.x * shade + veins * 0.06f);
	float g = clamp01(tint.y * shade + veins * 0.09f);
	float b = clamp01(tint.z * shade + veins * 0.12f);

	albedo[0] = (uint8_t)(r * 255.0f);
	albedo[1] = (uint8_t)(g * 255.0f);
	albedo[2] = (uint8_t)(b * 255.0f);
	albedo[3] = 255u;
	*roughness = clamp01(0.16f + crack * 0.55f + (1.0f - facet) * 0.18f);
	*occlusion = clamp01(1.0f - crack * 0.45f);
}

static void mineral_normal(rg_vec3 tint, uint32_t seed, float u, float v, uint8_t *normal)
{
	float ignored = 1.0f;
	float centre = tile_cells(u, v, 9, seed + 311u, &ignored);
	float du = tile_cells(u + 0.002f, v, 9, seed + 311u, &ignored);
	float dv = tile_cells(u, v + 0.002f, 9, seed + 311u, &ignored);
	rg_vec3 tangent = rg_v3(1.0f, 0.0f, (centre - du) * 90.0f);
	rg_vec3 bitangent = rg_v3(0.0f, 1.0f, (centre - dv) * 90.0f);
	rg_vec3 n = rg_v3_normalize(rg_v3_cross(tangent, bitangent));

	(void)tint;
	if (n.z < 0.0f) {
		n = rg_v3_scale(n, -1.0f);
	}
	normal[0] = (uint8_t)(clamp01(n.x * 0.5f + 0.5f) * 255.0f);
	normal[1] = (uint8_t)(clamp01(n.y * 0.5f + 0.5f) * 255.0f);
	normal[2] = (uint8_t)(clamp01(n.z * 0.5f + 0.5f) * 255.0f);
	normal[3] = 255u;
}

bool rg_alien_maps_build_mineral(rg_gfx *gfx, rg_vec3 tint, uint32_t seed, uint32_t resolution,
				 rg_alien_maps *out)
{
	uint32_t size;
	uint8_t *albedo;
	uint8_t *normal;
	uint8_t *orm;
	rg_texture_desc desc;

	if (!gfx || !out) {
		return false;
	}
	size = resolution < 64u ? 64u : (resolution > 1024u ? 1024u : resolution);
	memset(out, 0, sizeof(*out));
	albedo = malloc((size_t)size * size * 4u);
	normal = malloc((size_t)size * size * 4u);
	orm = malloc((size_t)size * size * 4u);
	if (!albedo || !normal || !orm) {
		free(albedo);
		free(normal);
		free(orm);
		return false;
	}
	for (uint32_t y = 0; y < size; y++) {
		for (uint32_t x = 0; x < size; x++) {
			float u = ((float)x + 0.5f) / (float)size;
			float v = ((float)y + 0.5f) / (float)size;
			size_t i = ((size_t)y * size + x) * 4u;
			float roughness = 0.4f;
			float occlusion = 1.0f;

			mineral_pixel(tint, seed, u, v, &albedo[i], &roughness, &occlusion);
			orm[i + 0u] = (uint8_t)(clamp01(occlusion) * 255.0f);
			orm[i + 1u] = (uint8_t)(clamp01(roughness) * 255.0f);
			orm[i + 2u] = 40u;
			orm[i + 3u] = 255u;
			mineral_normal(tint, seed, u, v, &normal[i]);
		}
	}

	memset(&desc, 0, sizeof(desc));
	desc.width = size;
	desc.height = size;
	desc.generate_mips = true;
	desc.repeat = true;
	desc.format = RG_TEXTURE_RGBA8_SRGB;
	desc.debug_name = "mineral albedo";
	out->albedo = rg_gfx_texture_create(gfx, &desc, albedo, 0u);
	desc.format = RG_TEXTURE_RGBA8;
	desc.debug_name = "mineral normal";
	out->normal = rg_gfx_texture_create(gfx, &desc, normal, 0u);
	desc.debug_name = "mineral orm";
	out->orm = rg_gfx_texture_create(gfx, &desc, orm, 0u);
	free(albedo);
	free(normal);
	free(orm);
	return out->albedo != RG_TEXTURE_NONE && out->normal != RG_TEXTURE_NONE &&
	       out->orm != RG_TEXTURE_NONE;
}
