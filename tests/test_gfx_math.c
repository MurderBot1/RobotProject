#include "harness.h"

#include <math.h>

#include "rg_gfx_math.h"
#include "tests.h"

static bool near_f(float actual, float expected, float tolerance)
{
	return fabsf(actual - expected) <= tolerance;
}

/* Camera looking down -Z from the origin with the game's field of view, used for
 * both the cascade fit and the cluster grid. */
static rg_mat4 test_projection(void)
{
	return rg_mat4_perspective(60.0f * RG_DEG_TO_RAD, 16.0f / 9.0f, 0.1f, 1000.0f);
}

static rg_mat4 test_view(void)
{
	return rg_mat4_look_at(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, -1.0f), rg_v3(0.0f, 1.0f, 0.0f));
}

RG_TEST(test_gfx_shadow_cascades)
{
	float splits[4];
	float pure_log[4];
	float pure_uniform[4];

	/* Pure logarithmic: z_near * (z_far/z_near)^((i+1)/count). */
	rg_gfx_cascade_splits(0.1f, 100.0f, 1.0f, pure_log, 4);
	RG_CHECK(near_f(pure_log[0], 0.56234133f, 1e-5f));
	RG_CHECK(near_f(pure_log[1], 3.1622777f, 1e-5f));
	RG_CHECK(near_f(pure_log[2], 17.782795f, 1e-4f));
	RG_CHECK(pure_log[3] == 100.0f);

	/* Pure uniform: equal world-space steps. */
	rg_gfx_cascade_splits(0.1f, 100.0f, 0.0f, pure_uniform, 4);
	RG_CHECK(near_f(pure_uniform[0], 25.075f, 1e-4f));
	RG_CHECK(near_f(pure_uniform[1], 50.05f, 1e-4f));
	RG_CHECK(near_f(pure_uniform[2], 75.025f, 1e-4f));
	RG_CHECK(pure_uniform[3] == 100.0f);

	/* The blend sits between the two schemes and stays strictly increasing. */
	rg_gfx_cascade_splits(0.1f, 100.0f, 0.9f, splits, 4);
	RG_CHECK(splits[0] > 0.1f);
	RG_CHECK(splits[0] < splits[1]);
	RG_CHECK(splits[1] < splits[2]);
	RG_CHECK(splits[2] < splits[3]);
	RG_CHECK(splits[3] == 100.0f);
	RG_CHECK(splits[0] > pure_log[0] && splits[0] < pure_uniform[0]);
	RG_CHECK(splits[2] > pure_log[2] && splits[2] < pure_uniform[2]);

	/* One cascade always covers the whole range, and a degenerate range still
	   produces usable ordering instead of NaNs. */
	rg_gfx_cascade_splits(0.1f, 100.0f, 0.9f, splits, 1);
	RG_CHECK(splits[0] == 100.0f);
	rg_gfx_cascade_splits(0.0f, 0.0f, 0.5f, splits, 4);
	RG_CHECK(rg_isfinite_f(splits[0]) && rg_isfinite_f(splits[3]));
	RG_CHECK(splits[0] < splits[1] && splits[1] < splits[2] && splits[2] < splits[3]);

	/* The fitted cascade has to contain the frustum slice: every corner of the
	   slice lands inside the unit box, and the box is tight enough to be worth
	   the resolution. */
	{
		const float shadow_map_size = 1024.0f;
		const rg_vec3 light = rg_v3(0.4f, -0.8f, 0.3f);
		rg_mat4 camera_vp = rg_mat4_mul(test_view(), test_projection());
		bool invertible = false;
		rg_mat4 inverse_vp = rg_mat4_inverse(camera_vp, &invertible);
		rg_vec3 center;
		rg_mat4 shadow =
			rg_gfx_cascade_matrix(camera_vp, light, 0.1f, 12.0f, 0.1f, 1000.0f,
					      shadow_map_size, &center);
		float max_x = 0.0f;
		float max_y = 0.0f;
		unsigned inside = 0;

		RG_CHECK(invertible);
		/* Slice corners the way the renderer builds them: the eye plus the near
		   plane ray scaled to the slice depth. */
		{
			rg_vec4 eye_clip = rg_mat4_transform_vec4(inverse_vp, rg_v4(0.0f, 0.0f, 0.0f, 1.0f));
			rg_vec3 eye = rg_v3(eye_clip.x / eye_clip.w, eye_clip.y / eye_clip.w,
					    eye_clip.z / eye_clip.w);

			for (unsigned side = 0; side < 8; side++) {
				float ndc_x = (side & 1) ? 1.0f : -1.0f;
				float ndc_y = (side & 2) ? 1.0f : -1.0f;
				rg_vec4 near_clip = rg_mat4_transform_vec4(
					inverse_vp, rg_v4(ndc_x, ndc_y, 0.0f, 1.0f));
				rg_vec3 near_point = rg_v3(near_clip.x / near_clip.w,
							   near_clip.y / near_clip.w,
							   near_clip.z / near_clip.w);
				rg_vec3 ray = rg_v3_sub(near_point, eye);
				float depth = (side & 4) ? 12.0f : 0.1f;
				rg_vec3 corner = rg_v3_add(eye, rg_v3_scale(ray, depth / 0.1f));
				rg_vec4 shadow_clip =
					rg_mat4_transform_vec4(shadow, rg_v4_from_v3(corner, 1.0f));

				/* Snapping shifts the box by up to half a texel, so a corner
				   may sit that far outside the unit square. */
				if (fabsf(shadow_clip.x) <= 1.0f + 2e-3f &&
				    fabsf(shadow_clip.y) <= 1.0f + 2e-3f &&
				    shadow_clip.z >= -2e-3f && shadow_clip.z <= 1.0f + 2e-3f) {
					inside++;
				}
				max_x = rg_max_f(max_x, fabsf(shadow_clip.x));
				max_y = rg_max_f(max_y, fabsf(shadow_clip.y));
			}
		}

		RG_CHECK_INT(inside, 8);
		RG_CHECK(max_x > 0.97f);
		RG_CHECK(max_y > 0.97f);
		/* The cascade centre has to sit in front of the camera, close to the
		   middle of the slice. */
		RG_CHECK(center.z < 0.0f);
		RG_CHECK(center.z > -12.0f);
	}

	/* Texel snapping: a sub-texel camera move must not move the shadow matrix,
	   which is what stops the cascades shimmering as the player walks. */
	{
		rg_mat4 camera_vp = rg_mat4_mul(test_view(), test_projection());
		rg_mat4 moved_vp =
			rg_mat4_mul(rg_mat4_look_at(rg_v3(0.001f, 0.0f, 0.0f),
						    rg_v3(0.001f, 0.0f, -1.0f), rg_v3(0.0f, 1.0f, 0.0f)),
				    test_projection());
		rg_vec3 light = rg_v3(0.0f, -1.0f, 0.0f);
		rg_vec3 center_a;
		rg_vec3 center_b;
		rg_mat4 a = rg_gfx_cascade_matrix(camera_vp, light, 0.1f, 12.0f, 0.1f, 1000.0f,
						  1024.0f, &center_a);
		rg_mat4 b = rg_gfx_cascade_matrix(moved_vp, light, 0.1f, 12.0f, 0.1f, 1000.0f,
						  1024.0f, &center_b);

		RG_CHECK(near_f(a.m[3][0], b.m[3][0], 1e-5f));
		RG_CHECK(near_f(a.m[3][1], b.m[3][1], 1e-5f));
		RG_CHECK(near_f(a.m[3][2], b.m[3][2], 1e-5f));
		RG_CHECK(near_f(center_a.x, center_b.x, 1e-4f));
	}
}

RG_TEST(test_gfx_cluster_index)
{
	const uint32_t width = 1920;
	const uint32_t height = 1080;
	rg_mat4 projection = test_projection();
	uint32_t count = rg_gfx_cluster_count();

	RG_CHECK_INT(count, RG_GFX_CLUSTER_COUNT);
	RG_CHECK_INT(count, 16 * 9 * 24);

	/* Straight ahead at half a metre (view z is negative in front of the camera):
	   middle tile, and slice = floor(log(0.5/0.1) / log(1000/0.1) * 24) = 4, so
	   index = (4 * 9 + 4) * 16 + 8. */
	RG_CHECK_INT(
		rg_gfx_cluster_index(&projection, width, height, 0.0f, 0.0f, -0.5f, 0.1f, 1000.0f),
		648);

	/* The exponential slices put 0.5 m between slice 3's outer edge (0.4643) and
	   slice 4's (0.6813), which is the whole point of the scheme. */
	RG_CHECK(near_f(rg_gfx_cluster_slice_depth(3, 0.1f, 1000.0f), 0.4643f, 5e-4f));
	RG_CHECK(near_f(rg_gfx_cluster_slice_depth(4, 0.1f, 1000.0f), 0.6813f, 5e-4f));
	RG_CHECK(near_f(rg_gfx_cluster_slice_depth(0, 0.1f, 1000.0f), 0.14678f, 5e-5f));
	RG_CHECK(rg_gfx_cluster_slice_depth(24, 0.1f, 1000.0f) == 1000.0f);
	RG_CHECK(rg_gfx_cluster_slice_depth(5, 0.1f, 1000.0f) >
		 rg_gfx_cluster_slice_depth(4, 0.1f, 1000.0f));

	/* Off-screen, behind the near plane and past the far plane all read as "no
	   cluster", which is what tells the cull to skip the light. */
	RG_CHECK_INT(rg_gfx_cluster_index(&projection, width, height, 1.0f, 0.0f, -0.5f, 0.1f,
					  1000.0f),
		     count);
	RG_CHECK_INT(rg_gfx_cluster_index(&projection, width, height, 0.0f, 0.0f, 5.0f, 0.1f,
					  1000.0f),
		     count);
	RG_CHECK_INT(rg_gfx_cluster_index(&projection, width, height, 0.0f, 0.0f, -0.05f, 0.1f,
					  1000.0f),
		     count);
	RG_CHECK_INT(rg_gfx_cluster_index(&projection, width, height, 0.0f, 0.0f, -2000.0f, 0.1f,
					  1000.0f),
		     count);

	/* Moving right and down walks the tile grid; the corner case lands in the
	   last tile rather than out of range. */
	{
		float ndc = 0.6f;
		/* view_x for a given NDC x at half a metre: x = ndc * |z| * aspect * tan(fov/2). */
		float x = ndc * 0.5f * (16.0f / 9.0f) * 0.57735027f;
		uint32_t index =
			rg_gfx_cluster_index(&projection, width, height, x, 0.0f, -0.5f, 0.1f, 1000.0f);

		RG_CHECK_INT(index, 648 + 4);
	}
}

RG_TEST(test_gfx_tonemap_math)
{
	rg_vec3 mid_grey = rg_v3(0.18f, 0.18f, 0.18f);
	rg_vec3 mapped;

	/* Luminance weights are Rec.709; a pure channel weighs exactly its luma. */
	RG_CHECK(near_f(rg_gfx_luminance(rg_v3(1.0f, 1.0f, 1.0f)), 1.0f, 1e-6f));
	RG_CHECK(near_f(rg_gfx_luminance(rg_v3(1.0f, 0.0f, 0.0f)), 0.2126f, 1e-6f));
	RG_CHECK(near_f(rg_gfx_luminance(rg_v3(0.0f, 0.0f, 1.0f)), 0.0722f, 1e-6f));

	/* Black stays black, mid-grey lands where the curve puts it, and a full
	   white input does not clip: the highlight keeps its shape. */
	mapped = rg_gfx_tonemap_aces(rg_v3(0.0f, 0.0f, 0.0f), 1.0f);
	RG_CHECK(mapped.x == 0.0f && mapped.y == 0.0f && mapped.z == 0.0f);

	mapped = rg_gfx_tonemap_aces(mid_grey, 1.0f);
	RG_CHECK(near_f(mapped.x, 0.548591f, 1e-5f));

	mapped = rg_gfx_tonemap_aces(rg_v3(1.0f, 1.0f, 1.0f), 1.0f);
	RG_CHECK(mapped.x > 0.9f);
	RG_CHECK(mapped.x < 0.99f);
	RG_CHECK(near_f(mapped.x, 0.905492f, 1e-5f));

	/* Exposure multiplies before the curve, and the curve is monotonic. */
	RG_CHECK(rg_gfx_tonemap_aces(rg_v3(0.5f, 0.5f, 0.5f), 2.0f).x >
		 rg_gfx_tonemap_aces(rg_v3(0.5f, 0.5f, 0.5f), 1.0f).x);
	RG_CHECK(rg_gfx_tonemap_aces(rg_v3(-1.0f, -1.0f, -1.0f), 1.0f).x == 0.0f);

	/* Grading at neutral values is the identity, so the pipeline can switch the
	   whole grade off with a single flag. */
	{
		rg_vec3 graded = rg_gfx_tonemap_grade(rg_v3(0.5f, 0.25f, 0.75f), 1.0f, 1.0f, 1.0f, 0.0f,
						      0.0f);

		RG_CHECK(near_f(graded.x, 0.5f, 1e-6f));
		RG_CHECK(near_f(graded.y, 0.25f, 1e-6f));
		RG_CHECK(near_f(graded.z, 0.75f, 1e-6f));
	}

	/* Contrast pivots at mid-grey, so the exposure the player set survives. */
	{
		rg_vec3 pivot = rg_gfx_tonemap_grade(rg_v3(0.18f, 0.18f, 0.18f), 1.0f, 1.0f, 2.0f, 0.0f,
						     0.0f);
		rg_vec3 up = rg_gfx_tonemap_grade(rg_v3(0.28f, 0.28f, 0.28f), 1.0f, 1.0f, 2.0f, 0.0f,
						  0.0f);

		RG_CHECK(near_f(pivot.x, 0.18f, 1e-5f));
		RG_CHECK(near_f(up.x, 0.38f, 1e-5f));
	}

	/* Zero saturation collapses to luminance; full vignette blacks the corner. */
	{
		rg_vec3 grey = rg_gfx_tonemap_grade(rg_v3(0.9f, 0.1f, 0.1f), 1.0f, 0.0f, 1.0f, 0.0f, 0.0f);
		rg_vec3 dark = rg_gfx_tonemap_grade(rg_v3(0.5f, 0.5f, 0.5f), 1.0f, 1.0f, 1.0f, 1.0f,
						   1.0f);
		float luma = rg_gfx_luminance(rg_v3(0.9f, 0.1f, 0.1f));

		RG_CHECK(near_f(grey.x, luma, 1e-6f));
		RG_CHECK(near_f(grey.y, luma, 1e-6f));
		RG_CHECK(dark.x == 0.0f && dark.y == 0.0f && dark.z == 0.0f);
	}

	/* Grade output is display-referred, so it clamps instead of wrapping. */
	{
		rg_vec3 hot = rg_gfx_tonemap_grade(rg_v3(4.0f, 4.0f, 4.0f), 1.0f, 1.0f, 1.0f, 0.0f, 0.0f);

		RG_CHECK(hot.x == 1.0f);
	}

	/* Dither is deterministic, in [0,1), and spread evenly enough to break up
	   8-bit banding rather than paint a pattern. */
	{
		float sum = 0.0f;

		RG_CHECK(rg_gfx_dither(12.0f, 34.0f, 7u) == rg_gfx_dither(12.0f, 34.0f, 7u));
		RG_CHECK(rg_gfx_dither(12.0f, 34.0f, 7u) != rg_gfx_dither(13.0f, 34.0f, 7u));
		for (int y = 0; y < 16; y++) {
			for (int x = 0; x < 16; x++) {
				float value = rg_gfx_dither((float)x, (float)y, 3u);

				RG_CHECK(value >= 0.0f && value < 1.0f);
				sum += value;
			}
		}
		RG_CHECK(sum / 256.0f > 0.45f);
		RG_CHECK(sum / 256.0f < 0.55f);
	}

	/* Depth keys increase as the surface gets closer, so an ascending 32-bit
	   sort walks the frame back to front. */
	{
		RG_CHECK_INT(rg_gfx_depth_key(0.1f, 0.1f, 100.0f), 0xFFFFFFFFu);
		RG_CHECK_INT(rg_gfx_depth_key(100.0f, 0.1f, 100.0f), 0xFF000000u);
		RG_CHECK(rg_gfx_depth_key(5.0f, 0.1f, 100.0f) < rg_gfx_depth_key(2.0f, 0.1f, 100.0f));
		RG_CHECK(rg_gfx_depth_key(50.0f, 0.1f, 100.0f) < rg_gfx_depth_key(5.0f, 0.1f, 100.0f));
		/* Outside the range the keys saturate instead of wrapping. */
		RG_CHECK_INT(rg_gfx_depth_key(-5.0f, 0.1f, 100.0f), 0xFFFFFFFFu);
		RG_CHECK_INT(rg_gfx_depth_key(500.0f, 0.1f, 100.0f), 0xFF000000u);
	}
}
