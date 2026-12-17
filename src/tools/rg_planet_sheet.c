/* Planet sheet: writes headless images and a summary of each archetype.
 *
 *   rgplanet-sheet <output-dir> [width] [height]
 *
 * Not part of the game. It exists so a planet can be looked at and compared
 * without a GPU, and so the look of a planet is regression-tested by a person or
 * a script rather than by trust. See src/planet/rg_planet_atlas.h.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rg_job.h"
#include "rg_planet.h"
#include "rg_planet_atlas.h"

/* The march is pure per pixel, so the sheet spends its time on every core. On a
   machine without the job system it still renders, just slower. */
typedef struct {
	const rg_planet_view_cache *cache;
	const rg_planet_def *def;
	const rg_planet_sky_state *sky;
	rg_vec3 eye;
	float yaw;
	float pitch;
	float fov;
	rg_image *image;
	bool ok;
} view_task;

static void view_task_rows(void *data, uint32_t begin, uint32_t end)
{
	view_task *task = (view_task *)data;

	if (!rg_planet_atlas_view_rows(task->cache, task->def, task->sky, task->eye, task->yaw,
				       task->pitch, task->fov, begin, end, task->image)) {
		task->ok = false;
	}
}

/* A camera with a hill twenty metres in front of it photographs the hill. Walk
   the azimuth away from the chosen heading until the near ground is clear, and
   give up on the original if nothing is. */
static float clear_azimuth(const rg_planet_def *def, rg_vec3 eye, float yaw, float *out_eye_y)
{
	int32_t attempt;

	*out_eye_y = eye.y;

	for (attempt = 0; attempt < 24; attempt++) {
		float step = ((attempt & 1) ? -1.0f : 1.0f) * (float)((attempt + 1) / 2) * (RG_TAU / 24.0f);
		float candidate = yaw + step;
		float dx = sinf(candidate);
		float dz = -cosf(candidate);
		float reach;
		bool clear = true;

		for (reach = 8.0f; reach <= 72.0f; reach *= 1.6f) {
			if (rg_planet_height(def, eye.x + dx * reach, eye.z + dz * reach) > eye.y - 1.2f) {
				clear = false;
				break;
			}
		}
		if (clear) {
			return candidate;
		}
	}

	/* Nothing is open at eye level: stand on the highest ground within a hundred
	   metres and look out from there. A photograph of the inside of a hill is not
	   a view, and a blank frame is not evidence. */
	{
		float best = eye.y;
		int32_t k;

		for (k = 0; k < 8; k++) {
			float a = (float)k * (RG_TAU / 8.0f);
			float h = rg_planet_height(def, eye.x + cosf(a) * 100.0f, eye.z + sinf(a) * 100.0f);

			if (h > best) {
				best = h;
			}
		}
		*out_eye_y = best + 6.0f;
	}

	return yaw;
}

static bool render_view(rg_job_system *jobs, const rg_planet_view_cache *cache,
			const rg_planet_def *def, const rg_planet_sky_state *sky, rg_vec3 eye, float yaw,
			float pitch, float fov, uint32_t width, uint32_t height, rg_image *out)
{
	view_task task;

	if (!jobs) {
		return rg_planet_atlas_view(cache, def, sky, eye, yaw, pitch, fov, width, height, out);
	}

	out->width = width;
	out->height = height;
	out->channels = 4;
	out->pixels = (uint8_t *)rg_malloc((size_t)width * height * 4u);
	if (!out->pixels) {
		return false;
	}

	task.cache = cache;
	task.def = def;
	task.sky = sky;
	task.eye = eye;
	task.yaw = yaw;
	task.pitch = pitch;
	task.fov = fov;
	task.image = out;
	task.ok = true;

	{
		uint32_t batches = rg_job_worker_count(jobs) * 4u + 4u;
		uint32_t rows = height / batches;

		if (rows < 1u) {
			rows = 1u;
		}
		rg_job_parallel_for(jobs, height, rows, view_task_rows, &task);
	}

	return task.ok;
}

static uint32_t g_count[RG_PLANET_BIOME_MAX];
static float g_temp_min;
static float g_temp_max;
static float g_moist_min;
static float g_moist_max;

static void survey(const rg_planet_def *def)
{
	int ix;
	int iz;

	memset(g_count, 0, sizeof(g_count));
	g_temp_min = 1.0f;
	g_temp_max = 0.0f;
	g_moist_min = 1.0f;
	g_moist_max = 0.0f;

	for (iz = -40; iz <= 40; iz++) {
		for (ix = -40; ix <= 40; ix++) {
			rg_planet_sample sample;

			rg_planet_sample_at(def, (float)ix * 900.0f, (float)iz * 900.0f, &sample);
			g_count[sample.biome]++;
			g_temp_min = sample.temperature < g_temp_min ? sample.temperature : g_temp_min;
			g_temp_max = sample.temperature > g_temp_max ? sample.temperature : g_temp_max;
			g_moist_min = sample.moisture < g_moist_min ? sample.moisture : g_moist_min;
			g_moist_max = sample.moisture > g_moist_max ? sample.moisture : g_moist_max;
		}
	}
}

static void describe(const rg_planet_def *def, FILE *out)
{
	uint32_t i;

	fprintf(out, "## %s  (%s, seed %u)\n\n", def->name, rg_planet_archetype_name(def->archetype),
		def->seed);
	fprintf(out, "- radius %.0f km, gravity %.1f m/s^2, day %.1f h, tilt %.0f deg, sea level %+.0f m\n",
		(double)def->radius / 1000.0, (double)def->gravity, (double)def->day_length / 3600.0,
		(double)def->axial_tilt * 57.2958, (double)def->sea_level);
	fprintf(out, "- relief: continents %.0f m at %.0f m, mountains %.0f m at %.0f m (sharpness %.1f), "
		    "canyons %.0f m, terrace %.0f m x %.2f, craters %.2f, roughness %.1f m at %.0f m\n",
		(double)def->continent_amplitude, (double)(1.0f / def->continent_frequency),
		(double)def->mountain_amplitude, (double)(1.0f / def->mountain_frequency),
		(double)def->mountain_sharpness, (double)def->canyon_depth, (double)def->terrace_step,
		(double)def->terrace_strength, (double)def->crater_density,
		(double)def->roughness_amplitude, (double)(1.0f / def->roughness_frequency));
	fprintf(out, "- climate: temperature %.2f base (sampled %.2f..%.2f), moisture %.2f base "
		    "(sampled %.2f..%.2f), vegetation %.2f at up to %.1f m\n",
		(double)def->temperature_base, (double)g_temp_min, (double)g_temp_max,
		(double)def->moisture_base, (double)g_moist_min, (double)g_moist_max,
		(double)def->vegetation_density, (double)def->vegetation_height);
	fprintf(out, "- air: rayleigh (%.1f, %.1f, %.1f) e-6/m, sun %.1f, fog %.5f /m, cloud %.2f\n",
		(double)def->sky_rayleigh.x * 1.0e6, (double)def->sky_rayleigh.y * 1.0e6,
		(double)def->sky_rayleigh.z * 1.0e6, (double)def->sun_intensity,
		(double)def->fog_density, (double)def->cloud_coverage);
	fprintf(out, "- palette: rock %.2f %.2f %.2f, dust %.2f %.2f %.2f, flora %.2f %.2f %.2f, "
		    "water %.2f %.2f %.2f\n",
		(double)def->palette.rock_light.x, (double)def->palette.rock_light.y,
		(double)def->palette.rock_light.z, (double)def->palette.dust.x,
		(double)def->palette.dust.y, (double)def->palette.dust.z, (double)def->palette.flora_a.x,
		(double)def->palette.flora_a.y, (double)def->palette.flora_a.z,
		(double)def->palette.water_shallow.x, (double)def->palette.water_shallow.y,
		(double)def->palette.water_shallow.z);
	fprintf(out, "- ground mix:");
	for (i = 0; i < RG_PLANET_BIOME_MAX; i++) {
		if (g_count[i] > 0) {
			fprintf(out, " %s %.0f%%", rg_planet_biome_name((rg_planet_biome)i),
				100.0 * (double)g_count[i] / (81.0 * 81.0));
		}
	}
	fprintf(out, "\n\n");
}

int main(int argc, char **argv)
{
	const char *directory = argc > 1 ? argv[1] : "renders";
	uint32_t width = argc > 2 ? (uint32_t)atoi(argv[2]) : 2560u;
	uint32_t height = argc > 3 ? (uint32_t)atoi(argv[3]) : 1440u;
	char path[512];
	FILE *summary;
	uint32_t archetype;
	rg_job_system *jobs = rg_job_system_create(0u);

	if (width < 64u) {
		width = 2560u;
	}
	if (height < 64u) {
		height = 1440u;
	}

	snprintf(path, sizeof(path), "%s/summary.md", directory);
	summary = fopen(path, "wb");
	if (!summary) {
		fprintf(stderr, "cannot write %s\n", path);
		return 1;
	}
	fprintf(summary, "# Planet sheet\n\nGenerated by `rgplanet-sheet`, headless, from the surface "
			 "function alone. Ground views are ray-marched through the same height field the "
			 "physics uses.\n\n");

	{
		uint32_t first = 0;
		uint32_t last = (uint32_t)RG_PLANET_ARCH_COUNT;

		if (argc > 4) {
			first = (uint32_t)atoi(argv[4]);
			last = first + 1u;
		}
		for (archetype = first; archetype < last && archetype < (uint32_t)RG_PLANET_ARCH_COUNT;
		     archetype++) {
		rg_planet_def def;
		rg_vec3 landing;
		rg_planet_view_cache cache;
		rg_planet_weather weather;
		rg_planet_sky_state sky;
		rg_image image;

		rg_planet_def_from_seed(&def, 20261217u + archetype * 977u, (rg_planet_archetype)archetype);
		if (!rg_planet_find_landing(&def, archetype + 1u, &landing)) {
			fprintf(stderr, "%s: no landing site\n", def.name);
			continue;
		}
		survey(&def);
		describe(&def, summary);
		printf("%-9s %-20s landing %8.1f %8.1f %7.1f\n", rg_planet_archetype_name((rg_planet_archetype)archetype),
		       def.name, (double)landing.x, (double)landing.z, (double)landing.y);

		if (!rg_planet_view_cache_init(&cache, &def, landing, 4096.0f, 512u, 128 * 1024 * 1024)) {
			fprintf(stderr, "%s: cache failed\n", def.name);
			continue;
		}

		rg_planet_weather_init(&weather, &def);
		/* Mid-morning: long shadows, warm light. */
		rg_planet_sky_evaluate(&def, &weather, def.day_length * 0.34, 1200u, &sky);

		snprintf(path, sizeof(path), "%s/%s-ground.png", directory,
			 rg_planet_archetype_name((rg_planet_archetype)archetype));
		{
			rg_vec3 eye = rg_v3(landing.x, landing.y + 1.75f, landing.z);
			float yaw = (float)archetype * 0.9f;
			float pitch = -0.10f;
			/* A showcase viewpoint: the highest ground within 1.6 km, looking
			   towards the lowest, so the shot has a foreground and a horizon with
			   something on it. */
			{
				int32_t gx;
				int32_t gz;
				float best = -1.0e9f;
				float best_azimuth = 0.0f;
				rg_planet_sample here;

				rg_planet_sample_at(&def, landing.x, landing.z, &here);
				for (gz = -8; gz <= 8; gz++) {
					for (gx = -8; gx <= 8; gx++) {
						float px = landing.x + (float)gx * 200.0f;
						float pz = landing.z + (float)gz * 200.0f;
						rg_planet_sample probe;
						float score;

						rg_planet_sample_at(&def, px, pz, &probe);
						if (probe.water_depth > 0.0f) {
							continue;
						}
						/* Prefer a rise with country in front of it: height above the
						   local mean, plus how much the ground around it varies. A
						   summit on a smooth dome makes a dull photograph. */
						{
							float mean = 0.0f;
							float variance = 0.0f;
							int32_t s;
							uint32_t blocked = 0;

							/* Openness: ground within 120 m must not stand up in front
							   of the eye, or the shot is a wall of dirt. */
							for (s = 0; s < 8; s++) {
								float a = (float)s * (RG_TAU / 8.0f);
								float h40 = rg_planet_height(&def, px + cosf(a) * 40.0f,
											    pz + sinf(a) * 40.0f);
								float h120 = rg_planet_height(&def, px + cosf(a) * 120.0f,
											      pz + sinf(a) * 120.0f);

								if (h40 > probe.height - 2.0f || h120 > probe.height - 1.0f) {
									blocked++;
								}
							}
							if (blocked > 2) {
								continue;
							}

							for (s = 0; s < 8; s++) {
								float a = (float)s * (RG_TAU / 8.0f);
								float h = rg_planet_height(&def, px + cosf(a) * 320.0f,
											   pz + sinf(a) * 320.0f);

								mean += h;
								variance += h * h;
							}
							mean /= 8.0f;
							variance = variance / 8.0f - mean * mean;
							score = (probe.height - mean) + sqrtf(rg_max_f(variance, 0.0f)) * 0.45f;
							score += 6.0f * rg_v3_distance(probe.normal, rg_v3(0.0f, 1.0f, 0.0f)) * 100.0f;
						}
						if (score > best) {
							float down_x = 0.0f;
							float down_z = 0.0f;
							int32_t k;

							best = score;
							eye = rg_v3(px, probe.height + 2.4f, pz);
							for (k = 0; k < 12; k++) {
								float angle = (float)k * (RG_TAU / 12.0f);
								float sx = px + cosf(angle) * 700.0f;
								float sz = pz + sinf(angle) * 700.0f;

								down_x += cosf(angle) * rg_planet_height(&def, sx, sz);
								down_z += sinf(angle) * rg_planet_height(&def, sx, sz);
							}
							best_azimuth = atan2f(-(down_x - 12.0f * probe.height), -(down_z - 12.0f * probe.height));
						}
					}
				}
				if (best > -1.0e8f) {
					float lifted = eye.y;

					yaw = clear_azimuth(&def, eye, best_azimuth, &lifted);
					eye.y = lifted;
				}
			}

			if (render_view(jobs, &cache, &def, &sky, eye, yaw, pitch, 1.32f, width, height, &image)) {
				if (!rg_png_write_file(path, &image)) {
					fprintf(stderr, "cannot write %s\n", path);
				}
				rg_image_free(&image);
			}
		}

		snprintf(path, sizeof(path), "%s/%s-map.png", directory,
			 rg_planet_archetype_name((rg_planet_archetype)archetype));
		if (rg_planet_atlas_map(&def, landing, 3600.0f, 1024u, &image)) {
			if (!rg_png_write_file(path, &image)) {
				fprintf(stderr, "cannot write %s\n", path);
			}
			rg_image_free(&image);
		}

			rg_planet_view_cache_release(&cache);
		}
	}

	/* One sky over a day, to check the atmosphere and the sun path. */
	printf("day strip\n");
	{
		rg_planet_def def;
		rg_planet_weather weather;
		rg_planet_sky_state sky;
		uint32_t frame;
		const uint32_t frames = 6u;
		uint32_t strip_width = width / frames;
		uint32_t strip_height = strip_width * 9u / 16u;
		rg_image strip;
		rg_image frame_image;

		rg_planet_def_from_seed(&def, 20261217u, RG_PLANET_ARCH_ROCKY);
		rg_planet_weather_init(&weather, &def);

		strip.width = strip_width * frames;
		strip.height = strip_height;
		strip.channels = 4;
		strip.pixels = (uint8_t *)rg_malloc((size_t)strip.width * strip.height * 4u);
		if (strip.pixels) {
			rg_vec3 landing;
			rg_planet_view_cache cache;
			uint32_t done = 0;

			rg_planet_find_landing(&def, 5u, &landing);
			if (rg_planet_view_cache_init(&cache, &def, landing, 3072.0f, 384u, 128 * 1024 * 1024)) {
				for (frame = 0; frame < frames; frame++) {
					uint32_t row;

					rg_planet_sky_evaluate(&def, &weather,
							       def.day_length * (0.10 + 0.16 * (double)frame),
							       1000u + frame, &sky);
					if (!render_view(jobs, &cache, &def, &sky,
							 rg_v3(landing.x, landing.y + 1.75f, landing.z),
							 0.6f, 0.02f, 1.30f, strip_width, strip_height,
							 &frame_image)) {
						break;
					}
					for (row = 0; row < strip_height; row++) {
						memcpy(strip.pixels + ((size_t)row * strip.width + (size_t)frame * strip_width) * 4u,
						       frame_image.pixels + (size_t)row * strip_width * 4u,
						       (size_t)strip_width * 4u);
					}
					rg_image_free(&frame_image);
					done++;
				}
				if (done == frames) {
					snprintf(path, sizeof(path), "%s/day-strip.png", directory);
					rg_png_write_file(path, &strip);
				}
				rg_planet_view_cache_release(&cache);
			}
			rg_free(strip.pixels);
		}
	}

	fprintf(summary, "Images: `*-ground.png` (ground level, %ux%u), `*-map.png` (top-down, 3.6 km), "
			 "`day-strip.png` (one planet through the day).\n", width, height);
	fclose(summary);
	printf("wrote %s\n", directory);
	return 0;
}
