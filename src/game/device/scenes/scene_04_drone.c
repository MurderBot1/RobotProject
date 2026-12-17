#include "game.h"

/* Three framings of the drone airframe, which the demo spawns above the origin.
   The scene owns the camera and the sky; the drone thread keeps the content. */

/* Three framings of the same airframe: a hero three-quarter with both modules
   fitted, an underside that shows the turret, and a close pass on the module
   decks. Anchors are heights above the terrain at that point. */

static const rg_demo_sky drone_sky_three_quarter = {
	.elevation_deg = 42.0f,
	.azimuth_deg = 205.0f,
	.sun_color = { 1.0f, 0.95f, 0.88f },
	.sun_intensity = 2.4f,
	.zenith = { 0.16f, 0.32f, 0.62f },
	.horizon = { 0.74f, 0.82f, 0.92f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.15f,
	.fog_density = 0.0f,
};

static const rg_demo_sky drone_sky_underside = {
	.elevation_deg = 34.0f,
	.azimuth_deg = 150.0f,
	.sun_color = { 1.0f, 0.93f, 0.86f },
	.sun_intensity = 2.1f,
	.zenith = { 0.15f, 0.30f, 0.60f },
	.horizon = { 0.72f, 0.80f, 0.90f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.10f,
	.fog_density = 0.0f,
};

static const rg_demo_sky drone_sky_modules = {
	.elevation_deg = 48.0f,
	.azimuth_deg = 230.0f,
	.sun_color = { 1.0f, 0.96f, 0.90f },
	.sun_intensity = 2.6f,
	.zenith = { 0.16f, 0.32f, 0.62f },
	.horizon = { 0.74f, 0.82f, 0.92f },
	.ground = { 0.30f, 0.27f, 0.24f },
	.rayleigh = 1.0f,
	.turbidity = 2.0f,
	.cloud_coverage = 0.25f,
	.exposure = 1.20f,
	.fog_density = 0.0f,
};

static void drone_frame_three_quarter(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_three_quarter);
	rg_vec3 p = rg_demo_drone_origin();

	rg_demo_scene_aim_world(frame, rg_v3(p.x + 1.35f, p.y + 3.15f, p.z + 2.05f), p, 50.0f);
}

static void drone_frame_underside(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_underside);
	rg_vec3 p = rg_demo_drone_origin();

	rg_demo_scene_aim_world(frame, rg_v3(p.x + 1.05f, p.y + 1.70f, p.z + 1.55f), p, 50.0f);
}

static void drone_frame_modules(rg_gfx_frame *frame)
{
	rg_demo_scene_sky(frame, &drone_sky_modules);
	rg_vec3 p = rg_demo_drone_origin();

	rg_demo_scene_aim_world(frame, rg_v3(p.x + 0.62f, p.y + 1.25f, p.z + 0.80f), p, 45.0f);
}

RG_DEMO_SCENE(drone_three_quarter) = {
	.name = "drone-three-quarter",
	.frame = drone_frame_three_quarter,
	.draw = NULL,
	.reset = rg_demo_spawn_drone,
};

RG_DEMO_SCENE(drone_underside) = {
	.name = "drone-underside",
	.frame = drone_frame_underside,
	.draw = NULL,
	.reset = rg_demo_spawn_drone,
};

RG_DEMO_SCENE(drone_modules) = {
	.name = "drone-modules",
	.frame = drone_frame_modules,
	.draw = NULL,
	.reset = rg_demo_spawn_drone,
};
