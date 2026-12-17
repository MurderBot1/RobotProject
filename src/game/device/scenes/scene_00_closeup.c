#include "game.h"

/* A fixed camera looking at the ring of generated props at the world origin:
   the frame that shows the shading path up close with the fog off, so a
   regression in material response is visible in one screenshot. */

static const rg_demo_sky closeup_sky = {
	.elevation_deg = 34.0f,
	.azimuth_deg = 210.0f,
	.sun_color = { 1.0f, 0.95f, 0.88f },
	.sun_intensity = 2.1f,
	.zenith = { 0.16f, 0.32f, 0.62f },
	.horizon = { 0.74f, 0.82f, 0.92f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.15f,
	.fog_density = 0.0f,
};

static void closeup_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &closeup_sky);
	rg_demo_scene_aim(frame, rg_v3(0.0f, 12.0f, 30.0f), rg_v3(0.0f, 6.0f, 0.0f), 68.0f);
}

RG_DEMO_SCENE(closeup) = {
	.name = "scene-00-closeup",
	.frame = closeup_frame,
	.draw = NULL,
	.reset = NULL,
};
