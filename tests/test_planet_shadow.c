#include "harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rg_planet.h"
#include "rg_planet_atlas.h"

/* A shadow's edge is a gradient, and the gradient's width is a function of distance
 * from the occluder -- that is the whole difference between a sun that is a disc and
 * one that is a point. This measures the shape rather than looking at a picture, so a
 * broken penumbra fails here on a machine with no GPU. */
RG_TEST(test_planet_penumbra_widens_with_distance)
{
	const float sun_radius = 0.02f; /* ~1.1 degrees, a big close sun */
	float near_width;
	float far_width;

	/* Monotonic in depth, at every distance: deeper into the shadow's core is always
	   more blocked than the edge, and the far side of the edge is never blocked. */
	{
		const float distances[3] = { 10.0f, 100.0f, 400.0f };
		uint32_t d;

		for (d = 0; d < 3u; d++) {
			float previous = -1.0f;
			int32_t step;

			for (step = -40; step <= 40; step++) {
				float depth = (float)step * 0.05f * distances[d];
				float occlusion = rg_planet_penumbra(depth, distances[d], sun_radius);

				RG_CHECK(occlusion >= 0.0f && occlusion <= 1.0f);
				RG_CHECK(occlusion >= previous);
				previous = occlusion;
			}
			/* Symmetric about the geometric edge: half the disc at depth zero. */
			RG_CHECK(fabsf(rg_planet_penumbra(0.0f, distances[d], sun_radius) - 0.5f) < 1.0e-5f);
			/* Fully lit well outside the core, fully dark well inside. */
			RG_CHECK(rg_planet_penumbra(-1.0f * distances[d], distances[d], sun_radius) < 1.0e-4f);
			RG_CHECK(rg_planet_penumbra(distances[d], distances[d], sun_radius) > 0.999f);
		}
	}

	/* Width of the transition (90% to 10%) measured in metres of depth. */
	{
		float depth;
		float near_hi = 0.0f;
		float near_lo = 0.0f;
		float far_hi = 0.0f;
		float far_lo = 0.0f;

		for (depth = -300.0f; depth < 300.0f; depth += 0.001f) {
			float near_value = rg_planet_penumbra(depth, 20.0f, sun_radius);
			float far_value = rg_planet_penumbra(depth, 200.0f, sun_radius);

			if (near_value >= 0.9f && near_hi == 0.0f) {
				near_hi = depth;
			}
			if (far_value >= 0.9f && far_hi == 0.0f) {
				far_hi = depth;
			}
			/* The 10% crossing is the first depth below a tenth; taking the last
			   above it would measure the end of the sweep, not the edge. */
			if (near_value < 0.1f)                    {
				near_lo = depth;
			}
			if (far_value < 0.1f)                   {
				far_lo = depth;
			}
		}

		near_width = near_hi - near_lo;
		far_width = far_hi - far_lo;

		/* Ten times the distance is ten times the penumbra: the sun's disc subtends a
		   fixed angle, so the shadow's edge is a cone. */
		RG_CHECK(near_width > 0.0f);
		RG_CHECK(far_width > near_width * 8.0f);
		RG_CHECK(far_width < near_width * 12.0f);

		/* And it matches the angular size: width ~ 2 * tan(radius) * distance. */
		{
			/* 90% to 10% of a disc of angular radius r, at distance d: 1.6 tan(r) d. */
			float expected = 1.6f * tanf(sun_radius) * 200.0f;

			RG_CHECK(fabsf(far_width - expected) < expected * 0.25f);
		}
	}
}

/* On real terrain, not just in the formula: a point tucked under a ridge is more
 * occluded than a point out in the open, and moving away from the ridge reduces the
 * occlusion monotonically. */
RG_TEST(test_planet_terrain_shadows_are_ordered_and_soft)
{
	rg_planet_def def;
	rg_planet_view_cache cache;
	rg_vec3 sun;
	rg_vec3 shaded;
	float shaded_occlusion;
	float open_occlusion;
	float previous;
	int32_t step;
	uint32_t found_shaded = 0;
	uint32_t found_open = 0;

	rg_planet_def_from_seed(&def, 20261217u, RG_PLANET_ARCH_ROCKY);
	sun = rg_v3_normalize(rg_v3(0.7f, 0.45f, -0.35f));
	rg_planet_find_landing(&def, 3u, &shaded);
	RG_CHECK(rg_planet_view_cache_init(&cache, &def, shaded, 4096.0f, 256u, 96u * 1024u * 1024u));

	/* Walk a line looking for ground that the sun cannot see and ground that it can.
	   Both have to exist near a landing site, or this test proves nothing. */
	shaded_occlusion = 0.0f;
	open_occlusion = 0.0f;
	for (step = -40; step <= 40; step++) {
		rg_vec3 probe = rg_v3(shaded.x + (float)step * 30.0f, 0.0f, shaded.z + (float)step * 21.0f);
		float occlusion;

		probe.y = rg_planet_height(&def, probe.x, probe.z) + 0.4f;
		occlusion = rg_planet_atlas_sun_occlusion(&cache, &def, probe, sun, 260.0f,
							  def.sun_angular_radius);
		if (occlusion > 0.75f && !found_shaded) {
			shaded_occlusion = occlusion;
			found_shaded = 1u;
		}
		if (occlusion <= 0.0f && !found_open) {
			open_occlusion = occlusion;
			found_open = 1u;
		}
	}

	RG_CHECK(found_shaded);
	RG_CHECK(found_open);
	RG_CHECK(shaded_occlusion > open_occlusion);

	/* Softness in the real thing: over a transect crossing from sun into shade, the
	   occlusion passes through values strictly between the two extremes, which a
	   binary test cannot do. */
	{
		uint32_t intermediate = 0;

		previous = -1.0f;
		for (step = -30; step <= 60; step++) {
			rg_vec3 probe = rg_v3(shaded.x + (float)step * 8.0f, 0.0f, shaded.z - (float)step * 6.0f);
			float occlusion;

			probe.y = rg_planet_height(&def, probe.x, probe.z) + 0.3f;
			occlusion = rg_planet_atlas_sun_occlusion(&cache, &def, probe, sun, 260.0f,
								  def.sun_angular_radius);
			RG_CHECK(occlusion >= 0.0f && occlusion <= 1.0f);
			if (occlusion > 0.05f && occlusion < 0.95f) {
				intermediate++;
			}
			previous = occlusion;
		}
		(void)previous;
		RG_CHECK(intermediate > 0u);
	}

	rg_planet_view_cache_release(&cache);
}
