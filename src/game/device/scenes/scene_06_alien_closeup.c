#include "game.h"

/* One alien at 1:1: low raking sun so the normal map and the roughness split have
   to show, camera close enough that the surface fills the frame. The creatures are
   drawn by the aliens renderer, which this scene has to be named for. */

static const rg_demo_sky closeup_sky = {
	.elevation_deg = 16.0f,
	.azimuth_deg = 118.0f,
	.sun_color = { 1.0f, 0.86f, 0.70f },
	.sun_intensity = 3.4f,
	.zenith = { 0.15f, 0.30f, 0.58f },
	.horizon = { 0.78f, 0.66f, 0.54f },
	.ground = { 0.26f, 0.22f, 0.17f },
	.rayleigh = 1.7f,
	.turbidity = 2.6f,
	.cloud_coverage = 0.30f,
	.exposure = 1.80f,
	.fog_density = 0.0f,
};

static void alien_closeup_frame(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &closeup_sky);
	/* Three metres from the stalker's chest at chest height: the face, the neck
	   seam and the shoulder plating all in one frame. */
	rg_demo_scene_aim(frame, rg_v3(1.6f, 2.2f, 12.4f), rg_v3(0.0f, 2.3f, 9.6f), 42.0f);
}

RG_DEMO_SCENE(alien_closeup) = {
	.name = "scene-06-alien-closeup",
	.frame = alien_closeup_frame,
	.draw = NULL,
	.reset = NULL,
};
