#include "game.h"

/* Dusk with the squad map inset in the corner: the frame that proves the
   multi-view path, since the inset is a second view of the same scene. */

static const rg_demo_sky dusk_sky = {
	.elevation_deg = 9.0f,
	.azimuth_deg = 250.0f,
	.sun_color = { 1.0f, 0.45f, 0.26f },
	.sun_intensity = 4.2f,
	.zenith = { 0.09f, 0.15f, 0.36f },
	.horizon = { 0.60f, 0.36f, 0.44f },
	.ground = { 0.16f, 0.14f, 0.14f },
	.rayleigh = 2.1f,
	.turbidity = 3.0f,
	.cloud_coverage = 0.42f,
	.exposure = 1.75f,
	.fog_density = 0.0028f,
};

static void dusk_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &dusk_sky);
	rg_demo_scene_aim(frame, rg_v3(40.0f, 2.2f, 130.0f), rg_v3(-90.0f, 6.0f, -10.0f), 60.0f);
	rg_demo_scene_add_map(frame);
}

RG_DEMO_SCENE(dusk) = {
	.name = "scene-03-dusk-map",
	.frame = dusk_frame,
	.draw = NULL,
	.reset = NULL,
};
