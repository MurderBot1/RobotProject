/* Offline preview renderer for the alien module.
 *
 * The game renderer (src/gfx) is not in the tree yet, so this tool lets the
 * creature art be judged at 2560x1440 before D3D11 arrives: it takes the real
 * generated meshes, the real skeleton, the real gait/pose solver and the real
 * population behaviour, and rasterises them on the CPU through rg_png. It is a
 * development tool, not part of the game: nothing under src/ links it, and the
 * committed PNGs are the evidence it produced.
 *
 * Build and run from the repository root (MinGW):
 *   gcc -O2 -std=c11 -I src -I src/core -I src/core/math -I src/core/mem \
 *       -I src/core/job -I src/core/png -I src/alien tools/alien_preview.c \
 *       bin/Release/rgcore.lib -o bin/preview.exe -lm
 *   ./bin/preview.exe renders/ROBO-10
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rg_alien.h"
#include "rg_png.h"

#define WIDTH 2560u
#define HEIGHT 1440u
#define MAX_SKINNED 40000u

typedef struct {
	uint32_t x0, y0, x1, y1;
} viewport;

typedef struct {
	uint8_t *colour;
	float *depth;
	viewport view;
	rg_mat4 view_projection;
	rg_vec3 eye;
	rg_vec3 sun;
} preview;

typedef struct {
	rg_vec3 position;
	rg_vec3 target;
} camera;

typedef struct {
	rg_alien_mesh meshes[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS][2];
	uint8_t built[RG_ALIEN_SPECIES_COUNT][RG_ALIEN_MORPH_VARIANTS][2];
	rg_alien_vertex *skinned;
	rg_arena arena;
} mesh_cache;

/* --------------------------------------------------------------- colour -- */

static rg_vec3 sky_colour(float up)
{
	rg_vec3 horizon = rg_v3(0.68f, 0.66f, 0.60f);
	rg_vec3 zenith = rg_v3(0.20f, 0.32f, 0.50f);

	return rg_v3_lerp(horizon, zenith, rg_clamp01(up));
}

static float terrain_height(float x, float z)
{
	rg_fbm_desc fbm;

	fbm.octaves = 5;
	fbm.frequency = 0.010f;
	fbm.lacunarity = 2.03f;
	fbm.gain = 0.47f;
	fbm.seed = 2026u;
	return rg_fbm2(fbm, x, z) * 26.0f + rg_gradient2(x * 0.06f, z * 0.06f, 77u) * 1.8f;
}

static rg_vec3 terrain_normal(float x, float z)
{
	float step = 0.7f;
	float dx = terrain_height(x + step, z) - terrain_height(x - step, z);
	float dz = terrain_height(x, z + step) - terrain_height(x, z - step);

	return rg_v3_normalize(rg_v3(-dx, 2.0f * step, -dz));
}

static rg_vec3 terrain_albedo(float x, float z, rg_vec3 normal)
{
	float dust = rg_fbm2((rg_fbm_desc){ 4, 0.055f, 2.2f, 0.52f, 11u }, x, z);
	float grit = rg_ridged2((rg_fbm_desc){ 3, 0.14f, 2.4f, 0.5f, 29u }, x, z);
	float rock = rg_clamp01((1.0f - normal.y) * 7.0f);
	float speckle = rg_worley2(x * 0.55f, z * 0.55f, 5u);
	rg_vec3 soil = rg_v3(0.20f, 0.15f, 0.10f);
	rg_vec3 sand = rg_v3(0.50f, 0.40f, 0.26f);
	rg_vec3 stone = rg_v3(0.26f, 0.24f, 0.23f);
	rg_vec3 base = rg_v3_lerp(soil, sand, rg_clamp01(dust * 1.3f));

	base = rg_v3_mul(base, rg_v3_splat(0.66f + grit * 0.55f + speckle * 0.16f));
	base = rg_v3_lerp(base, stone, rock);
	/* Wind-scoured sand keeps its ripples: a fine ridged layer at a metre scale. */
	{
		float ripple = rg_ridged2((rg_fbm_desc){ 2, 1.7f, 2.0f, 0.5f, 3u }, x, z);

		base = rg_v3_mul(base, rg_v3_splat(0.94f + ripple * 0.10f));
	}
	return base;
}

/* ------------------------------------------------------------ rasteriser -- */

static bool project(preview *frame, rg_vec3 world, rg_vec3 *screen, float *reciprocal)
{
	rg_vec4 clip = rg_mat4_transform_vec4(frame->view_projection, rg_v4_from_v3(world, 1.0f));

	if (clip.w <= 0.05f) {
		return false;
	}
	screen->x = (clip.x / clip.w * 0.5f + 0.5f) * (float)WIDTH;
	screen->y = (0.5f - clip.y / clip.w * 0.5f) * (float)HEIGHT;
	screen->z = clip.z / clip.w;
	*reciprocal = 1.0f / clip.w;
	return true;
}

static float edge_fn(rg_vec3 a, rg_vec3 b, float px, float py)
{
	return (b.x - a.x) * (py - a.y) - (b.y - a.y) * (px - a.x);
}

static void raster(preview *frame, const rg_vec3 *screen, const float *reciprocal,
		   const rg_vec3 *normals, const rg_vec3 *colours, rg_vec3 to_eye,
		   float distance)
{
	float area = edge_fn(screen[0], screen[1], screen[2].x, screen[2].y);
	float min_x;
	float max_x;
	float min_y;
	float max_y;
	int32_t x0, x1, y0, y1;

	if (fabsf(area) < 1e-6f) {
		return;
	}
	min_x = rg_min_f(screen[0].x, rg_min_f(screen[1].x, screen[2].x));
	max_x = rg_max_f(screen[0].x, rg_max_f(screen[1].x, screen[2].x));
	min_y = rg_min_f(screen[0].y, rg_min_f(screen[1].y, screen[2].y));
	max_y = rg_max_f(screen[0].y, rg_max_f(screen[1].y, screen[2].y));
	x0 = (int32_t)rg_max_f(min_x, (float)frame->view.x0);
	x1 = (int32_t)rg_min_f(max_x + 1.0f, (float)frame->view.x1);
	y0 = (int32_t)rg_max_f(min_y, (float)frame->view.y0);
	y1 = (int32_t)rg_min_f(max_y + 1.0f, (float)frame->view.y1);
	if (x0 >= x1 || y0 >= y1) {
		return;
	}

	for (int32_t y = y0; y < y1; y++) {
		for (int32_t x = x0; x < x1; x++) {
			float px = (float)x + 0.5f;
			float py = (float)y + 0.5f;
			float b0 = edge_fn(screen[1], screen[2], px, py) / area;
			float b1 = edge_fn(screen[2], screen[0], px, py) / area;
			float b2 = 1.0f - b0 - b1;
			float depth;
			size_t index;
			float perspective;
			rg_vec3 normal;
			rg_vec3 albedo;
			rg_vec3 light_colour;
			float lambert;
			float rim;
			float fog;
			rg_vec3 lit;

			if (b0 < 0.0f || b1 < 0.0f || b2 < 0.0f) {
				continue;
			}
			depth = b0 * screen[0].z + b1 * screen[1].z + b2 * screen[2].z;
			index = (size_t)y * WIDTH + (size_t)x;
			if (depth <= 0.0f || depth >= frame->depth[index] || depth > 1.0f) {
				continue;
			}
			perspective = b0 * reciprocal[0] + b1 * reciprocal[1] + b2 * reciprocal[2];
			{
				float inverse = 1.0f / rg_max_f(perspective, 1e-8f);

				normal = rg_v3_scale(
					rg_v3_add(rg_v3_scale(normals[0], b0 * reciprocal[0]),
						  rg_v3_add(rg_v3_scale(normals[1],
									b1 * reciprocal[1]),
							    rg_v3_scale(normals[2],
									b2 * reciprocal[2]))),
					inverse);
				albedo = rg_v3_scale(
					rg_v3_add(rg_v3_scale(colours[0], b0 * reciprocal[0]),
						  rg_v3_add(rg_v3_scale(colours[1],
									b1 * reciprocal[1]),
							    rg_v3_scale(colours[2],
									b2 * reciprocal[2]))),
					inverse);
			}
			if (rg_v3_length_sq(normal) < 1e-10f) {
				continue;
			}
			normal = rg_v3_normalize(normal);
			if (rg_v3_dot(normal, to_eye) < -0.15f) {
				continue; /* back face of a closed shell */
			}
			/* The sun is a temperature, not a coloured direction: using its vector
			 * as a light colour tints every surface green as soon as one component
			 * is negative. */
			lambert = powf(rg_max_f(rg_v3_dot(normal, frame->sun), 0.0f), 1.2f);
			rim = powf(1.0f - rg_clamp01(rg_v3_dot(normal, to_eye)), 3.0f);
			light_colour = rg_v3_add(rg_v3_scale(rg_v3(1.0f, 0.93f, 0.84f),
							     lambert * 1.25f),
						 rg_v3(0.07f, 0.09f, 0.13f));
			light_colour = rg_v3_add(
				light_colour,
				rg_v3_scale(rg_v3(0.75f, 0.82f, 0.95f), rim * 0.22f));
			lit = rg_v3_mul(albedo, light_colour);
			/* Sky occlusion: surfaces facing down near the ground lose the sky. */
			lit = rg_v3_scale(lit, 0.55f + 0.45f * rg_clamp01(normal.y * 0.5f + 0.5f));
			fog = 1.0f - expf(-distance * 0.0032f);
			lit = rg_v3_lerp(lit, sky_colour(0.14f), rg_clamp01(fog * 0.85f));
			frame->depth[index] = depth;
			frame->colour[index * 4u + 0u] =
				(uint8_t)(rg_clamp01(powf(rg_max_f(lit.x, 0.0f), 1.0f / 2.2f)) * 255.0f);
			frame->colour[index * 4u + 1u] =
				(uint8_t)(rg_clamp01(powf(rg_max_f(lit.y, 0.0f), 1.0f / 2.2f)) * 255.0f);
			frame->colour[index * 4u + 2u] =
				(uint8_t)(rg_clamp01(powf(rg_max_f(lit.z, 0.0f), 1.0f / 2.2f)) * 255.0f);
		}
	}
}

static void draw_triangle(preview *frame, rg_vec3 a, rg_vec3 b, rg_vec3 c, rg_vec3 na, rg_vec3 nb,
			  rg_vec3 nc, rg_vec3 ca, rg_vec3 cb, rg_vec3 cc)
{
	rg_vec3 screen[3];
	rg_vec3 normals[3];
	rg_vec3 colours[3];
	float reciprocal[3];
	rg_vec3 centroid = rg_v3_scale(rg_v3_add(a, rg_v3_add(b, c)), 1.0f / 3.0f);
	rg_vec3 to_eye = rg_v3_normalize(rg_v3_sub(frame->eye, centroid));
	float distance = rg_v3_distance(frame->eye, centroid);

	/* No near-plane clipping: a triangle that straddles the eye is dropped, which
	 * is correct enough for a preview and cannot produce the classic wrapped
	 * triangles. */
	if (!project(frame, a, &screen[0], &reciprocal[0]) ||
	    !project(frame, b, &screen[1], &reciprocal[1]) ||
	    !project(frame, c, &screen[2], &reciprocal[2])) {
		return;
	}
	normals[0] = na;
	normals[1] = nb;
	normals[2] = nc;
	colours[0] = ca;
	colours[1] = cb;
	colours[2] = cc;
	raster(frame, screen, reciprocal, normals, colours, to_eye, distance);
}

/* ----------------------------------------------------------------- scene -- */

static void draw_sky(preview *frame)
{
	for (uint32_t y = frame->view.y0; y < frame->view.y1; y++) {
		float up = 1.0f - (float)(y - frame->view.y0) /
					  (float)(frame->view.y1 - frame->view.y0);

		for (uint32_t x = frame->view.x0; x < frame->view.x1; x++) {
			size_t index = (size_t)y * WIDTH + x;
			rg_vec3 colour = sky_colour(up * 1.15f - 0.12f);
			float glow = expf(-fabsf(up - 0.30f) * 8.0f) * 0.18f;
			rg_vec3 lit = rg_v3_add(colour, rg_v3(glow, glow * 0.75f, glow * 0.35f));

			frame->colour[index * 4u + 0u] =
				(uint8_t)(rg_clamp01(powf(lit.x, 1.0f / 2.2f)) * 255.0f);
			frame->colour[index * 4u + 1u] =
				(uint8_t)(rg_clamp01(powf(lit.y, 1.0f / 2.2f)) * 255.0f);
			frame->colour[index * 4u + 2u] =
				(uint8_t)(rg_clamp01(powf(lit.z, 1.0f / 2.2f)) * 255.0f);
			frame->colour[index * 4u + 3u] = 255u;
			frame->depth[index] = 1.0f;
		}
	}
}

static void draw_terrain(preview *frame, float extent, float spacing)
{
	for (float z = -extent; z < extent; z += spacing) {
		for (float x = -extent; x < extent; x += spacing) {
			rg_vec3 a = rg_v3(x, terrain_height(x, z), z);
			rg_vec3 b = rg_v3(x + spacing, terrain_height(x + spacing, z), z);
			rg_vec3 c = rg_v3(x + spacing, terrain_height(x + spacing, z + spacing),
					  z + spacing);
			rg_vec3 d = rg_v3(x, terrain_height(x, z + spacing), z + spacing);
			rg_vec3 na = terrain_normal(a.x, a.z);
			rg_vec3 nb = terrain_normal(b.x, b.z);
			rg_vec3 nc = terrain_normal(c.x, c.z);
			rg_vec3 nd = terrain_normal(d.x, d.z);

			draw_triangle(frame, a, b, c, na, nb, nc, terrain_albedo(a.x, a.z, na),
				      terrain_albedo(b.x, b.z, nb), terrain_albedo(c.x, c.z, nc));
			draw_triangle(frame, a, c, d, na, nc, nd, terrain_albedo(a.x, a.z, na),
				      terrain_albedo(c.x, c.z, nc), terrain_albedo(d.x, d.z, nd));
		}
	}
}

static void fill_rect(preview *frame, viewport clip)
{
	for (uint32_t y = clip.y0; y < clip.y1; y++) {
		for (uint32_t x = clip.x0; x < clip.x1; x++) {
			size_t index = (size_t)y * WIDTH + x;

			frame->colour[index * 4u + 0u] = 0u;
			frame->colour[index * 4u + 1u] = 0u;
			frame->colour[index * 4u + 2u] = 0u;
			frame->colour[index * 4u + 3u] = 255u;
			frame->depth[index] = 1.0f;
		}
	}
}

static rg_mat4 camera_matrix(camera cam, float aspect)
{
	rg_mat4 view = rg_mat4_look_at(cam.position, cam.target, rg_v3(0.0f, 1.0f, 0.0f));
	rg_mat4 projection = rg_mat4_perspective(0.78f, aspect, 0.12f, 900.0f);

	return rg_mat4_mul(projection, view);
}

/* The creature's skin colour, varied per vertex so the silhouette reads as skin
 * rather than plastic: species palette plus a mottled pattern in object space. */
static rg_vec3 creature_albedo(const rg_alien_surface *surface, rg_vec3 position, rg_vec3 normal)
{
	float pattern = rg_fbm3((rg_fbm_desc){ 3, surface->pattern_scale, 2.1f, 0.5f,
					      surface->pattern_seed },
				position.x, position.y, position.z);
	/* Two sizes of cell: broad plates and the finer scales on top of them, so the
	 * hide has structure at both the silhouette and the close-up scale. */
	float plate_f = surface->pattern_scale * 2.6f;
	float scale_f = surface->pattern_scale * 9.0f;
	float plate = rg_worley3(position.x * plate_f, position.y * plate_f,
				 position.z * plate_f, surface->pattern_seed);
	float scales = rg_worley3(position.x * scale_f, position.y * scale_f,
				  position.z * scale_f, surface->pattern_seed + 31u);
	float grain = rg_fbm3((rg_fbm_desc){ 2, surface->pattern_scale * 22.0f, 2.4f, 0.55f,
					     surface->pattern_seed + 7u },
			      position.x, position.y, position.z);
	float shell = rg_clamp01(normal.y * 0.9f + 0.35f);
	rg_vec3 base = rg_v3_lerp(surface->skin_albedo, surface->shell_albedo, shell);
	/* Darken the seams where the cells meet: flat plastic becomes a hide. */
	float seams = (0.72f + 0.28f * rg_clamp01(1.0f - plate * 1.5f)) *
		      (0.82f + 0.18f * rg_clamp01(1.0f - scales * 1.4f));
	rg_vec3 striped = rg_v3_mul(base, rg_v3_splat((0.62f + pattern * 0.72f + grain * 0.20f) *
						     seams));

	/* Glowing markings along the spine and the eyes. */
	if (surface->glow > 0.4f) {
		float band = powf(rg_max_f(sinf(position.z * surface->pattern_scale * 2.4f), 0.0f), 8.0f);
		striped = rg_v3_add(striped,
				    rg_v3_scale(surface->accent, band * surface->glow * 0.35f));
	}
	return striped;
}

static const rg_alien_mesh *get_mesh(mesh_cache *cache, const rg_alien_genome *genome, uint32_t lod)
{
	uint32_t variant = genome->variant % RG_ALIEN_MORPH_VARIANTS;
	uint32_t level = lod > 1u ? 1u : 0u;

	if (!cache->built[genome->species][variant][level]) {
		rg_alien_genome shared = *genome;

		shared.variant = variant;
		if (!rg_alien_mesh_build(&cache->arena, &shared,
					 level == 0u ? 0u : 1u,
					 &cache->meshes[genome->species][variant][level])) {
			return NULL;
		}
		cache->built[genome->species][variant][level] = 1;
	}
	return &cache->meshes[genome->species][variant][level];
}

static void draw_creature(preview *frame, mesh_cache *cache, const rg_alien_genome *genome,
			  const rg_alien_anim *anim, const rg_alien_ground *ground, rg_vec3 position,
			  float yaw, uint32_t lod, float scale_boost)
{
	rg_alien_skeleton skeleton;
	const rg_alien_mesh *mesh;
	rg_alien_surface surface;
	rg_alien_pose pose;
	rg_mat4 palette[RG_ALIEN_MAX_JOINTS];
	rg_transform root;
	rg_mat4 model;
	uint32_t vertex_count;

	mesh = get_mesh(cache, genome, lod);
	if (!mesh) {
		return;
	}
	rg_alien_skeleton_build(genome, &skeleton);
	root.position = position;
	root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), yaw);
	root.scale = rg_v3_splat(scale_boost);
	rg_alien_pose_solve(genome, &skeleton, anim, ground, root, &pose);
	rg_alien_pose_palette(&skeleton, &pose, palette);

	vertex_count = mesh->vertex_count;
	if (vertex_count > MAX_SKINNED) {
		vertex_count = MAX_SKINNED;
	}
	rg_alien_skin_cpu(mesh, palette, cache->skinned);
	rg_alien_surface_from_genome(genome, &surface);
	model = rg_mat4_mul(rg_mat4_from_transform(root), rg_mat4_identity());

	for (uint32_t i = 0; i + 2u < mesh->index_count; i += 3u) {
		uint32_t ia = mesh->indices[i];
		uint32_t ib = mesh->indices[i + 1u];
		uint32_t ic = mesh->indices[i + 2u];
		rg_vec3 pa;
		rg_vec3 pb;
		rg_vec3 pc;
		rg_vec3 na;
		rg_vec3 nb;
		rg_vec3 nc;

		if (ia >= vertex_count || ib >= vertex_count || ic >= vertex_count) {
			break;
		}
		pa = rg_mat4_transform_point(model, cache->skinned[ia].position);
		pb = rg_mat4_transform_point(model, cache->skinned[ib].position);
		pc = rg_mat4_transform_point(model, cache->skinned[ic].position);
		na = rg_mat4_transform_direction(model, cache->skinned[ia].normal);
		nb = rg_mat4_transform_direction(model, cache->skinned[ib].normal);
		nc = rg_mat4_transform_direction(model, cache->skinned[ic].normal);
		draw_triangle(frame, pa, pb, pc, na, nb, nc,
			      creature_albedo(&surface, cache->skinned[ia].position, na),
			      creature_albedo(&surface, cache->skinned[ib].position, nb),
			      creature_albedo(&surface, cache->skinned[ic].position, nc));
	}
}

/* Every scene draws its own ground plane, so the shadow has to follow that
 * surface rather than the world terrain: projecting onto the terrain under a
 * plateau leaves the blob hanging in the air. */
static float (*shadow_ground_height)(float x, float z) = terrain_height;

/* A soft contact shadow keeps the creature from floating in a flat-lit scene. */
static void draw_shadow(preview *frame, rg_vec3 centre, float radius)
{
	rg_vec3 points[24];
	rg_vec3 normal;
	uint32_t segments = 20;

	normal = rg_v3(0.0f, 1.0f, 0.0f);
	for (uint32_t i = 0; i < segments; i++) {
		float angle = (float)i / (float)segments * RG_TAU;

		points[i] = rg_v3(centre.x + cosf(angle) * radius * 1.35f, 0.0f,
				  centre.z + sinf(angle) * radius * 0.85f);
		points[i].y = shadow_ground_height(points[i].x, points[i].z) + 0.05f;
	}
	for (uint32_t i = 1; i + 1u < segments; i++) {
		rg_vec3 a = points[0];
		rg_vec3 b = points[i];
		rg_vec3 c = points[i + 1u];

		draw_triangle(frame, a, b, c, normal, normal, normal, rg_v3(0.06f, 0.055f, 0.05f),
			      rg_v3(0.06f, 0.055f, 0.05f), rg_v3(0.06f, 0.055f, 0.05f));
	}
}

static void save(preview *frame, const char *directory, const char *name)
{
	rg_image image;
	char path[512];

	image.width = WIDTH;
	image.height = HEIGHT;
	image.channels = 4;
	image.pixels = frame->colour;
	snprintf(path, sizeof(path), "%s/%s", directory, name);
	if (rg_png_write_file(path, &image)) {
		printf("wrote %s\n", path);
	} else {
		printf("FAILED %s\n", path);
	}
}

static void reset_frame(preview *frame, viewport view, camera cam, rg_vec3 sun)
{
	size_t pixels = (size_t)WIDTH * HEIGHT;

	frame->view = view;
	for (size_t i = 0; i < pixels; i++) {
		frame->depth[i] = 1.0f;
	}
	frame->eye = cam.position;
	frame->sun = rg_v3_normalize(sun);
	frame->view_projection =
		camera_matrix(cam, (float)(view.x1 - view.x0) / (float)(view.y1 - view.y0));
}

/* ---------------------------------------------------------------- scenes -- */

/* Fit the camera to the creature's actual bounds, so nothing is ever cropped and
 * nothing is a dot: a 0.9 m swarmer and a 9 m titan both fill their frame. */
static camera fit_camera(rg_vec3 centre, float radius, float heading, float elevation,
			 float orbit)
{
	camera cam;
	float fov = 0.78f;
	/* Generous: the rasteriser has no clipping, so a frame that merely touches the
	 * creature loses limbs. Over-frame and let the silhouette own the middle. */
	float distance = radius / tanf(fov * 0.5f) * 1.55f;
	float angle = heading + orbit;
	rg_vec3 direction = rg_v3(sinf(angle) * cosf(elevation), sinf(elevation),
				  -cosf(angle) * cosf(elevation));

	cam.target = centre;
	cam.position = rg_v3_add(centre, rg_v3_scale(direction, distance));
	return cam;
}

static float ground_height_cb(void *user, float x, float z)
{
	(void)user;
	return terrain_height(x, z);
}

static rg_vec3 ground_normal_cb(void *user, float x, float z)
{
	(void)user;
	return terrain_normal(x, z);
}

static rg_alien_ground scene_ground(void)
{
	rg_alien_ground ground;

	ground.height = ground_height_cb;
	ground.normal = ground_normal_cb;
	ground.user = NULL;
	return ground;
}

static float plateau_height(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return 0.0f;
}

static float flat_shadow_height(float x, float z)
{
	(void)x;
	(void)z;
	return 0.0f;
}

static rg_vec3 plateau_normal(void *user, float x, float z)
{
	(void)user;
	(void)x;
	(void)z;
	return rg_v3(0.0f, 1.0f, 0.0f);
}

static void draw_flat_ground(preview *frame, float extent, float spacing)
{
	rg_vec3 up = rg_v3(0.0f, 1.0f, 0.0f);

	for (float z = -extent; z < extent; z += spacing) {
		for (float x = -extent; x < extent; x += spacing) {
			rg_vec3 a = rg_v3(x, 0.0f, z);
			rg_vec3 b = rg_v3(x + spacing, 0.0f, z);
			rg_vec3 c = rg_v3(x + spacing, 0.0f, z + spacing);
			rg_vec3 d = rg_v3(x, 0.0f, z + spacing);

			draw_triangle(frame, a, b, c, up, up, up,
				      terrain_albedo(a.x, a.z, up), terrain_albedo(b.x, b.z, up),
				      terrain_albedo(c.x, c.z, up));
			draw_triangle(frame, a, c, d, up, up, up, terrain_albedo(a.x, a.z, up),
				      terrain_albedo(c.x, c.z, up), terrain_albedo(d.x, d.z, up));
		}
	}
}

static void render_lineup(preview *frame, mesh_cache *cache, const char *directory)
{
	rg_alien_ground ground;
	camera cam;
	viewport full = { 0u, 0u, WIDTH, HEIGHT };
	float cursor = 0.0f;

	ground.height = plateau_height;
	ground.normal = plateau_normal;
	ground.user = NULL;
	shadow_ground_height = flat_shadow_height;
	cam.position = rg_v3(0.0f, 5.6f, 24.0f);
	cam.target = rg_v3(0.0f, 2.2f, 0.0f);
	reset_frame(frame, full, cam, rg_v3(-0.55f, 0.72f, 0.42f));
	draw_sky(frame);
	draw_flat_ground(frame, 90.0f, 3.0f);

	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_genome genome;
		rg_alien_skeleton skeleton;
		rg_alien_anim anim;
		rg_vec3 position;

		rg_alien_genome_variant(species, 5150u, species % RG_ALIEN_MORPH_VARIANTS, &genome);
		rg_alien_skeleton_build(&genome, &skeleton);
		rg_alien_anim_init(&genome, 11u + species, &anim);
		anim.gait_phase = 0.32f;
		for (uint32_t tick = 0; tick < 30; tick++) {
			rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, genome.speed * 0.30f, 0.0f);
		}
		position = rg_v3(cursor, 0.0f, 0.0f);
		cursor += skeleton.half_width * 2.0f + 1.6f;
		draw_shadow(frame, position, genome.body_radius * genome.scale * 1.5f);
		draw_creature(frame, cache, &genome, &anim, &ground, position, 0.0f, 0u, 1.0f);
	}
	save(frame, directory, "lineup.png");
}

/* Contact sheet: each species is rendered as its own full frame and then cropped
 * into its tile, so every panel shares one scale, one exposure and one horizon.
 * Rendering straight into tile viewports left the panels at different sizes and
 * overprinting one another. */
static void render_gaits(preview *frame, mesh_cache *cache, const char *directory)
{
	const uint32_t columns = 4;
	const uint32_t rows = 2;
	rg_alien_ground ground;
	uint8_t *sheet = malloc((size_t)WIDTH * HEIGHT * 4u);

	if (!sheet) {
		return;
	}
	ground.height = plateau_height;
	ground.normal = plateau_normal;
	ground.user = NULL;
	shadow_ground_height = flat_shadow_height;

	for (uint32_t index = 0; index < columns * rows; index++) {
		uint32_t species = index;
		uint32_t tile_x = (index % columns) * (WIDTH / columns);
		uint32_t tile_y = (index / columns) * (HEIGHT / rows);
		uint32_t tile_w = WIDTH / columns;
		uint32_t tile_h = HEIGHT / rows;
		viewport full = { 0u, 0u, WIDTH, HEIGHT };

		if (species < RG_ALIEN_SPECIES_COUNT) {
			rg_alien_genome genome;
			rg_alien_skeleton skeleton;
			rg_alien_anim anim;
			rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
			const rg_alien_mesh *panel_mesh;
			camera cam;

			rg_alien_genome_variant(species, 5150u, 2u, &genome);
			rg_alien_skeleton_build(&genome, &skeleton);
			rg_alien_anim_init(&genome, 21u + species, &anim);
			anim.gait_phase = 0.18f + (float)species * 0.13f;
			for (uint32_t tick = 0; tick < 60; tick++) {
				rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f,
						   genome.speed * 0.55f, 0.2f);
			}
			panel_mesh = get_mesh(cache, &genome, 0u);
			{
				rg_vec3 centre = panel_mesh
							 ? rg_v3_scale(rg_v3_add(panel_mesh->bounds_min,
										 panel_mesh->bounds_max),
								       0.5f)
							 : rg_v3(0.0f, 0.8f, 0.0f);
				float radius = panel_mesh
						       ? rg_v3_distance(panel_mesh->bounds_min,
									panel_mesh->bounds_max) * 0.5f
						       : 1.5f;

				centre.y = radius * 0.55f;
				cam = fit_camera(centre, radius, 0.55f, 0.10f, 0.78f);
			}
			reset_frame(frame, full, cam, rg_v3(-0.45f, 0.78f, 0.44f));
			draw_sky(frame);
			draw_flat_ground(frame, 40.0f, 2.0f);
			draw_shadow(frame, position, genome.body_radius * genome.scale * 1.8f);
			draw_creature(frame, cache, &genome, &anim, &ground, position, 0.55f, 0u, 1.0f);
		} else {
			viewport full = { 0u, 0u, WIDTH, HEIGHT };

			reset_frame(frame, full, fit_camera(rg_v3(0.0f, 1.2f, 0.0f), 3.0f, 0.55f,
							   0.10f, 0.78f),
				    rg_v3(-0.45f, 0.78f, 0.44f));
			draw_sky(frame);
			draw_flat_ground(frame, 40.0f, 2.0f);
		}
		/* Crop the middle of the full frame, at the tile's aspect, into the sheet. */
		{
			uint32_t crop_h = (uint32_t)((float)HEIGHT * 0.86f);
			uint32_t crop_w = (uint32_t)((float)crop_h * (float)tile_w / (float)tile_h);
			uint32_t crop_x = (WIDTH - crop_w) / 2u;
			uint32_t crop_y = (HEIGHT - crop_h) / 2u;

			for (uint32_t y = 0; y < tile_h; y++) {
				uint32_t sy = crop_y + (uint32_t)((float)y * (float)crop_h / (float)tile_h);

				for (uint32_t x = 0; x < tile_w; x++) {
					uint32_t sx =
						crop_x + (uint32_t)((float)x * (float)crop_w /
								    (float)tile_w);
					size_t dst = ((size_t)(tile_y + y) * WIDTH + tile_x + x) * 4u;
					size_t src = ((size_t)sy * WIDTH + sx) * 4u;

					sheet[dst + 0u] = frame->colour[src + 0u];
					sheet[dst + 1u] = frame->colour[src + 1u];
					sheet[dst + 2u] = frame->colour[src + 2u];
					sheet[dst + 3u] = 255u;
				}
			}
		}
	}
	/* A hairline between panels, so the grid reads as a grid and not as a seam. */
	for (uint32_t x = 0; x < WIDTH; x++) {
		for (uint32_t row = 1; row < rows; row++) {
			uint32_t y = row * (HEIGHT / rows);

			for (uint32_t band = 0; band < 2u && y + band < HEIGHT; band++) {
				size_t index = ((size_t)(y + band) * WIDTH + x) * 4u;

				sheet[index + 0u] = 18u;
				sheet[index + 1u] = 18u;
				sheet[index + 2u] = 20u;
			}
		}
	}
	for (uint32_t column = 1; column < columns; column++) {
		uint32_t x = column * (WIDTH / columns);

		for (uint32_t y = 0; y < HEIGHT; y++) {
			for (uint32_t band = 0; band < 2u && x + band < WIDTH; band++) {
				size_t index = ((size_t)y * WIDTH + x + band) * 4u;

				sheet[index + 0u] = 18u;
				sheet[index + 1u] = 18u;
				sheet[index + 2u] = 20u;
			}
		}
	}
	memcpy(frame->colour, sheet, (size_t)WIDTH * HEIGHT * 4u);
	free(sheet);
	save(frame, directory, "gaits.png");
}

/* A herd on the generated terrain, driven by the real population tick: what the
 * frame shows is what the behaviour produced, not a posed tableau. */
static void draw_posed_creature(preview *frame, mesh_cache *cache,
				const rg_alien_population *population, uint32_t slot)
{
	const rg_alien_genome *genome = rg_alien_population_genome_at(population, slot);
	const rg_alien_skeleton *skeleton = rg_alien_population_skeleton(population, slot);
	const rg_alien_pose *pose = rg_alien_population_pose_at(population, slot);
	rg_alien_surface surface;
	rg_mat4 palette[RG_ALIEN_MAX_JOINTS];
	rg_mat4 model;
	rg_transform root;
	const rg_alien_mesh *mesh;
	uint32_t vertex_count;

	if (!genome || !skeleton || !pose) {
		return;
	}
	mesh = get_mesh(cache, genome, 0u);
	if (!mesh) {
		return;
	}
	root.position = rg_alien_population_position_at(population, slot);
	{
		rg_alien_result result;

		rg_alien_population_result(population, slot, &result);
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), result.yaw);
	}
	root.scale = rg_v3_splat(1.0f);
	model = rg_mat4_from_transform(root);

	rg_alien_pose_palette(skeleton, pose, palette);
	rg_alien_skin_cpu(mesh, palette, cache->skinned);
	rg_alien_surface_from_genome(genome, &surface);

	vertex_count = mesh->vertex_count > MAX_SKINNED ? MAX_SKINNED : mesh->vertex_count;
	for (uint32_t i = 0; i + 2u < mesh->index_count; i += 3u) {
		uint32_t ia = mesh->indices[i];
		uint32_t ib = mesh->indices[i + 1u];
		uint32_t ic = mesh->indices[i + 2u];
		rg_vec3 pa;
		rg_vec3 pb;
		rg_vec3 pc;
		rg_vec3 na;
		rg_vec3 nb;
		rg_vec3 nc;

		if (ia >= vertex_count || ib >= vertex_count || ic >= vertex_count) {
			break;
		}
		pa = rg_mat4_transform_point(model, cache->skinned[ia].position);
		pb = rg_mat4_transform_point(model, cache->skinned[ib].position);
		pc = rg_mat4_transform_point(model, cache->skinned[ic].position);
		na = cache->skinned[ia].normal;
		nb = cache->skinned[ib].normal;
		nc = cache->skinned[ic].normal;
		draw_triangle(frame, pa, pb, pc, na, nb, nc,
			      creature_albedo(&surface, cache->skinned[ia].position, na),
			      creature_albedo(&surface, cache->skinned[ib].position, nb),
			      creature_albedo(&surface, cache->skinned[ic].position, nc));
	}
}

static void render_herd(preview *frame, mesh_cache *cache, const char *directory)
{
	rg_alien_population_desc desc;
	rg_alien_population *population;
	rg_alien_ground ground;
	rg_job_system *jobs;
	rg_alien_stimulus stimuli[3];
	camera cam;
	viewport full = { 0u, 0u, WIDTH, HEIGHT };
	uint32_t posed;

	ground = scene_ground();
	shadow_ground_height = terrain_height;
	desc = rg_alien_population_default_desc();
	desc.capacity = 512u;
	desc.target = 380u;
	desc.max_spawns_per_tick = 512u;
	desc.pose_budget = 320u;
	desc.ground = ground;
	desc.world_extent = 190.0f;
	desc.seed = 4242424u;
	jobs = rg_job_system_create(0);
	desc.jobs = jobs;

	population = rg_alien_population_create(&cache->arena, &desc);
	if (!population) {
		printf("herd: population create failed\n");
		rg_job_system_destroy(jobs);
		return;
	}
	memset(stimuli, 0, sizeof(stimuli));
	stimuli[0].position = rg_v3(6.0f, 0.0f, 14.0f);
	stimuli[0].radius = 0.6f;
	stimuli[0].hostility = 1.0f;
	stimuli[0].id = 1u;
	stimuli[1].position = rg_v3(-22.0f, 0.0f, -8.0f);
	stimuli[1].radius = 0.6f;
	stimuli[1].hostility = -1.0f;
	stimuli[1].id = 2u;
	stimuli[2].position = rg_v3(30.0f, 0.0f, -26.0f);
	stimuli[2].radius = 0.6f;
	stimuli[2].hostility = 1.0f;
	stimuli[2].id = 3u;

	for (uint32_t tick = 0; tick < 900; tick++) {
		rg_alien_population_tick(population, stimuli, 3, rg_v3(2.0f, 0.0f, 22.0f),
					 1.0f / 60.0f);
	}
	posed = rg_alien_population_pose(population, rg_v3(2.0f, 0.0f, 22.0f), &ground);
	printf("herd: %u alive, %u posed\n", rg_alien_population_alive(population), posed);

	{
		/* Pick a subject creature in the near-middle distance and frame it: a
		 * camera dropped at a fixed point ends up inside somebody's flank. */
		rg_vec3 anchor = rg_v3(0.0f, 0.0f, 0.0f);
		float best = 1e30f;

		for (uint32_t i = 0; i < posed; i++) {
			uint32_t slot = rg_alien_population_posed_slot(population, i);
			rg_vec3 point;
			float distance;

			if (slot == 0xFFFFFFFFu) {
				continue;
			}
			point = rg_alien_population_position_at(population, slot);
			distance = rg_v3_distance(point, rg_v3(0.0f, 0.0f, 0.0f));
			/* Flat ground only: a subject on a ridge crest reads as hovering. */
			if (rg_v3_dot(terrain_normal(point.x, point.z), rg_v3(0.0f, 1.0f, 0.0f)) < 0.985f) {
				continue;
			}
			if (distance > 12.0f && distance < 45.0f && distance < best) {
				best = distance;
				anchor = point;
			}
		}
		cam.target = rg_v3(anchor.x, anchor.y + 1.1f, anchor.z);
		cam.position = rg_v3(anchor.x - 6.5f,
				     terrain_height(anchor.x - 6.5f, anchor.z + 10.0f) + 3.2f,
				     anchor.z + 10.0f);
	}
	reset_frame(frame, full, cam, rg_v3(-0.45f, 0.78f, 0.44f));
	draw_sky(frame);
	draw_terrain(frame, 220.0f, 2.6f);

	for (uint32_t i = 0; i < posed; i++) {
		uint32_t slot = rg_alien_population_posed_slot(population, i);

		if (slot == 0xFFFFFFFFu) {
			continue;
		}
		if (rg_v3_distance(rg_alien_population_position_at(population, slot),
				   cam.position) < 6.0f) {
			continue;
		}
		draw_posed_creature(frame, cache, population, slot);
	}
	save(frame, directory, "herd.png");
	rg_job_system_destroy(jobs);
}

/* Close range on the head and shoulder, where the loft, the plate seams and the
 * eye seating either hold up or do not. */
static void render_closeup(preview *frame, mesh_cache *cache, const char *directory,
			   uint32_t species, uint32_t variant, const char *name)
{
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	rg_alien_ground ground;
	rg_alien_pose pose;
	rg_mat4 palette[RG_ALIEN_MAX_JOINTS];
	rg_transform root;
	const rg_alien_mesh *mesh;
	rg_vec3 centre;
	rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
	float yaw = 0.55f;
	camera cam;
	viewport full = { 0u, 0u, WIDTH, HEIGHT };

	ground.height = plateau_height;
	ground.normal = plateau_normal;
	ground.user = NULL;
	shadow_ground_height = flat_shadow_height;
	rg_alien_genome_variant(species, 5150u, variant, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 31u + species, &anim);
	rg_alien_anim_look(&genome, &anim, rg_v3(-3.0f, 1.4f, -5.0f));
	for (uint32_t tick = 0; tick < 45; tick++) {
		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, 0.0f, 0.0f);
	}
	mesh = get_mesh(cache, &genome, 0u);
	if (!mesh) {
		return;
	}
	root.position = position;
	root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), yaw);
	root.scale = rg_v3_splat(1.0f);
	rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, root, &pose);
	rg_alien_pose_palette(&skeleton, &pose, palette);
	rg_alien_skin_cpu(mesh, palette, cache->skinned);
	{
		rg_mat4 model = rg_mat4_from_transform(root);
		rg_vec3 head = rg_mat4_transform_point(model, skeleton.joint_rest[skeleton.head_joint]);
		float radius = skeleton.joints[skeleton.head_joint].radius * genome.scale;

		centre = rg_v3(head.x, head.y - radius * 0.9f, head.z);
		/* Front three-quarter: the face, the jaw line and the eyes are the point
		 * of a close-up, and the creature faces down -Z at this yaw. */
		cam = fit_camera(centre, radius * 3.2f, yaw + 2.35f, 0.05f, 0.85f);
	}
	reset_frame(frame, full, cam, rg_v3(-0.42f, 0.80f, 0.42f));
	draw_sky(frame);
	draw_flat_ground(frame, 40.0f, 0.9f);
	draw_shadow(frame, position, genome.body_radius * genome.scale * 1.8f);
	draw_creature(frame, cache, &genome, &anim, &ground, position, yaw, 0u, 1.0f);
	save(frame, directory, name);
}

/* A single creature, framed from its own dimensions: the shot the art has to
 * survive, because this is what the player sees when one is on top of them. */
static void render_hero(preview *frame, mesh_cache *cache, const char *directory,
			uint32_t species, uint32_t variant, float yaw, float side, float speed_ratio,
			const char *name)
{
	rg_alien_ground ground;
	viewport full = { 0u, 0u, WIDTH, HEIGHT };
	rg_alien_genome genome;
	rg_alien_skeleton skeleton;
	rg_alien_anim anim;
	rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
	const rg_alien_mesh *mesh;
	rg_vec3 centre;
	camera cam;

	ground.height = plateau_height;
	ground.normal = plateau_normal;
	ground.user = NULL;
	shadow_ground_height = flat_shadow_height;
	rg_alien_genome_variant(species, 5150u, variant, &genome);
	rg_alien_skeleton_build(&genome, &skeleton);
	rg_alien_anim_init(&genome, 31u + species, &anim);
	anim.gait_phase = 0.27f;
	rg_alien_anim_look(&genome, &anim, rg_v3(-2.0f, 1.6f, -5.0f));
	for (uint32_t tick = 0; tick < 45; tick++) {
		rg_alien_anim_tick(&genome, &anim, 1.0f / 60.0f, genome.speed * speed_ratio, 0.15f);
	}
	mesh = get_mesh(cache, &genome, 0u);
	if (!mesh) {
		return;
	}
	/* Fit the *posed* creature, not its rest mesh: a mid-stride pose is taller and
	 * longer than the rest pose, and fitting the rest bounds crops the head. */
	{
		rg_transform root;
		rg_vec3 low = rg_v3(1e30f, 1e30f, 1e30f);
		rg_vec3 high = rg_v3(-1e30f, -1e30f, -1e30f);

		root.position = position;
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), yaw);
		root.scale = rg_v3_splat(1.0f);
		for (uint32_t joint = 0; joint < skeleton.joint_count; joint++) {
			rg_vec3 point =
				rg_mat4_transform_point(rg_mat4_from_transform(root),
							skeleton.joint_rest[joint]);

			low = rg_v3_min(low, point);
			high = rg_v3_max(high, point);
		}
		centre = rg_v3_scale(rg_v3_add(low, high), 0.5f);
		printf("pose bounds low %.2f %.2f %.2f high %.2f %.2f %.2f centre %.2f %.2f %.2f\n",
		       low.x, low.y, low.z, high.x, high.y, high.z, centre.x, centre.y, centre.z);
		{
			float radius = rg_v3_distance(low, high) * 0.5f +
				       genome.body_radius * genome.scale;
			float orbit = side >= 0.0f ? 0.85f : -0.85f;

			cam = fit_camera(centre, radius, yaw, 0.10f, orbit);
		}
	}
	reset_frame(frame, full, cam, rg_v3(-0.42f, 0.80f, 0.42f));
	draw_sky(frame);
	draw_flat_ground(frame, 70.0f, 1.6f);
	draw_shadow(frame, position, genome.body_radius * genome.scale * 1.8f);
	draw_creature(frame, cache, &genome, &anim, &ground, position, yaw, 0u, 1.0f);
	{
		rg_alien_pose pose;
		rg_mat4 palette[RG_ALIEN_MAX_JOINTS];
		rg_transform root;
		rg_mat4 model;
		rg_vec3 low = rg_v3(1e30f, 1e30f, 1e30f);
		rg_vec3 high = rg_v3(-1e30f, -1e30f, -1e30f);

		root.position = position;
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), yaw);
		root.scale = rg_v3_splat(1.0f);
		model = rg_mat4_from_transform(root);
		rg_alien_pose_solve(&genome, &skeleton, &anim, &ground, root, &pose);
		rg_alien_pose_palette(&skeleton, &pose, palette);
		rg_alien_skin_cpu(mesh, palette, cache->skinned);
		for (uint32_t i = 0; i < mesh->vertex_count; i++) {
			rg_vec3 point = rg_mat4_transform_point(model, cache->skinned[i].position);
			low = rg_v3_min(low, point);
			high = rg_v3_max(high, point);
		}
		printf("skinned y %.2f..%.2f z %.2f..%.2f cam %.1f %.1f %.1f target %.1f %.1f %.1f\n",
		       low.y, high.y, low.z, high.z, cam.position.x, cam.position.y, cam.position.z,
		       cam.target.x, cam.target.y, cam.target.z);
	}
	save(frame, directory, name);
	printf("hero %s: %.2fx%.2fx%.2f m bounds, %u triangles\n",
	       name, mesh->bounds_max.x - mesh->bounds_min.x,
	       mesh->bounds_max.y - mesh->bounds_min.y,
	       mesh->bounds_max.z - mesh->bounds_min.z, mesh->index_count / 3u);
}

int main(int argc, char **argv)
{
	preview *frame;
	mesh_cache *cache;
	const char *directory = argc > 1 ? argv[1] : "renders/ROBO-10";
	size_t pixels = (size_t)WIDTH * HEIGHT;

	frame = calloc(1, sizeof(*frame));
	cache = calloc(1, sizeof(*cache));
	if (!frame || !cache) {
		printf("out of memory\n");
		return 1;
	}
	frame->colour = malloc(pixels * 4u);
	frame->depth = malloc(pixels * sizeof(float));
	cache->skinned = malloc((size_t)MAX_SKINNED * sizeof(rg_alien_vertex));
	if (!frame->colour || !frame->depth || !cache->skinned) {
		printf("out of memory\n");
		return 1;
	}
	if (!rg_arena_create(&cache->arena, 768u * RG_MIB, "preview meshes")) {
		printf("arena failed\n");
		return 1;
	}

	render_lineup(frame, cache, directory);
	render_gaits(frame, cache, directory);
	render_closeup(frame, cache, directory, RG_ALIEN_SPECIES_STALKER, 5u, "closeup.png");
	render_hero(frame, cache, directory, RG_ALIEN_SPECIES_STALKER, 5u, 0.35f, 0.55f, 0.35f,
		    "stalker.png");
	render_hero(frame, cache, directory, RG_ALIEN_SPECIES_TITAN, 1u, 0.30f, -0.5f, 0.30f,
		    "titan.png");
	render_hero(frame, cache, directory, RG_ALIEN_SPECIES_SERPENT, 2u, 0.55f, 0.7f, 0.60f,
		    "serpent.png");
	render_herd(frame, cache, directory);

	rg_arena_release(&cache->arena);
	free(frame->colour);
	free(frame->depth);
	free(cache->skinned);
	free(frame);
	free(cache);
	return 0;
}
