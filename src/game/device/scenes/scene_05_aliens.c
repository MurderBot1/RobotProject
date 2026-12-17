#include "game.h"

/* The alien roster on real terrain: seven species in a line, posed by the
   procedural animation solver and lit by the full pipeline. The aliens thread
   owns the creatures; this file owns the framing. */

static const rg_demo_sky aliens_sky = {
	.elevation_deg = 26.0f,
	.azimuth_deg = 120.0f,
	.sun_color = { 1.0f, 0.92f, 0.82f },
	.sun_intensity = 3.1f,
	.zenith = { 0.16f, 0.34f, 0.62f },
	.horizon = { 0.86f, 0.78f, 0.68f },
	.ground = { 0.30f, 0.26f, 0.20f },
	.rayleigh = 1.4f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.26f,
	.exposure = 1.30f,
	.fog_density = 0.0f,
};

static void aliens_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &aliens_sky);
	rg_demo_scene_aim(frame, rg_v3(0.0f, 5.0f, 17.0f), rg_v3(0.0f, 1.2f, 8.0f), 60.0f);
}

RG_DEMO_SCENE(aliens) = {
	.name = "scene-04-aliens",
	.frame = aliens_frame,
	.draw = NULL,
	.reset = rg_demo_spawn_aliens,
};
