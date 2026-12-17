#include "game.h"

/* High sun on a plateau rim, looking along a valley: shadow quality, SSAO and
   the specular response of rock at close range. */

static const rg_demo_sky noon_sky = {
	.elevation_deg = 54.0f,
	.azimuth_deg = 140.0f,
	.sun_color = { 1.0f, 0.96f, 0.90f },
	.sun_intensity = 2.1f,
	.zenith = { 0.13f, 0.31f, 0.62f },
	.horizon = { 0.72f, 0.80f, 0.90f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 1.8f,
	.cloud_coverage = 0.22f,
	.exposure = 1.15f,
	.fog_density = 0.0020f,
};

static void noon_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &noon_sky);
	rg_demo_scene_aim(frame, rg_v3(0.0f, 3.0f, 40.0f), rg_v3(120.0f, 10.0f, -20.0f), 60.0f);
}

RG_DEMO_SCENE(noon) = {
	.name = "scene-02-noon",
	.frame = noon_frame,
	.draw = NULL,
	.reset = NULL,
};
