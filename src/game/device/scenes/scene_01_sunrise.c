#include "game.h"

/* A low sun across eroded ridges: long shadows toward the camera, the
   atmosphere gradient, and terrain detail close enough to read. The camera sits
   on high ground west of the origin and looks east down into the valley. */

static const rg_demo_sky sunrise_sky = {
	.elevation_deg = 14.0f,
	.azimuth_deg = 96.0f,
	.sun_color = { 1.0f, 0.62f, 0.34f },
	.sun_intensity = 3.6f,
	.zenith = { 0.14f, 0.26f, 0.54f },
	.horizon = { 0.98f, 0.70f, 0.47f },
	.ground = { 0.24f, 0.21f, 0.18f },
	.rayleigh = 1.6f,
	.turbidity = 2.4f,
	.cloud_coverage = 0.30f,
	.exposure = 1.55f,
	.fog_density = 0.0030f,
};

static void sunrise_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &sunrise_sky);
	rg_demo_scene_aim(frame, rg_v3(-120.0f, 2.2f, -60.0f), rg_v3(30.0f, 8.0f, -50.0f), 60.0f);
}

RG_DEMO_SCENE(sunrise) = {
	.name = "scene-01-sunrise",
	.frame = sunrise_frame,
	.draw = NULL,
	.reset = NULL,
};
