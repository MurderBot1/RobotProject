#include "harness.h"

#include <math.h>

#include "tests.h"

#include "rg_noise.h"

#define RG_NEAR(a, b) RG_CHECK(fabsf((a) - (b)) < 1e-4f)

static rg_fbm_desc make_desc(uint32_t seed)
{
	rg_fbm_desc desc;

	desc.octaves = 5;
	desc.frequency = 1.0f;
	desc.lacunarity = 2.0f;
	desc.gain = 0.5f;
	desc.seed = seed;
	return desc;
}

RG_TEST(test_noise_determinism)
{
	rg_fbm_desc desc = make_desc(1337u);
	float first = rg_noise2(1.25f, -3.5f, 7u);
	float min_value = 1e9f;
	float max_value = -1e9f;
	float min_fbm = 1e9f;
	float max_fbm = -1e9f;
	float min_billow = 1e9f;
	float max_billow = -1e9f;
	float min_ridged = 1e9f;
	float max_ridged = -1e9f;
	int x;

	/* Same input, same output: the whole asset layer depends on it. */
	RG_CHECK(rg_noise2(1.25f, -3.5f, 7u) == first);
	RG_CHECK_INT(rg_hash_u32(0u), rg_hash_u32(0u));
	RG_CHECK(rg_hash_u32(12345u) == rg_hash_u32(12345u));
	RG_CHECK(rg_hash_u32(12345u) != rg_hash_u32(12346u));
	RG_CHECK_INT((int)rg_hash_u64(42u), (int)rg_hash_u64(42u));
	RG_CHECK(rg_hash_u64(42u) != rg_hash_u64(43u));
	RG_CHECK(rg_hash_bytes("abc", 3) == rg_hash_bytes("abc", 3));
	RG_CHECK(rg_hash_bytes("abc", 3) != rg_hash_bytes("abd", 3));
	RG_CHECK(rg_hash_bytes("", 0) == 0xCBF29CE484222325ull);

	/* Ranges, sampled on a grid that must straddle the whole distribution. */
	for (x = 0; x < 64; x++) {
		float fx = (float)x * 0.37f;
		float value = rg_noise2(fx, fx * 0.61f, 3u);
		float fbm = rg_fbm2(desc, fx, fx * 0.61f);
		float billow = rg_billow2(desc, fx, fx * 0.61f);
		float ridged = rg_ridged2(desc, fx, fx * 0.61f);
		float gradient = rg_gradient2(fx, fx * 0.61f, 3u);
		float gradient3 = rg_gradient3(fx, fx * 0.61f, fx * 0.13f, 3u);
		float worley = rg_worley2(fx, fx * 0.61f, 5u);

		RG_CHECK(value >= 0.0f && value < 1.0f);
		RG_CHECK(fbm >= -1.0f && fbm <= 1.0f);
		RG_CHECK(billow >= 0.0f && billow <= 1.0f);
		RG_CHECK(ridged >= 0.0f && ridged <= 1.0f);
		RG_CHECK(gradient >= -1.0f && gradient <= 1.0f);
		RG_CHECK(gradient3 >= -1.0f && gradient3 <= 1.0f);
		RG_CHECK(worley >= 0.0f && worley <= 1.5f);

		min_value = rg_min_f(min_value, value);
		max_value = rg_max_f(max_value, value);
		min_fbm = rg_min_f(min_fbm, fbm);
		max_fbm = rg_max_f(max_fbm, fbm);
		min_billow = rg_min_f(min_billow, billow);
		max_billow = rg_max_f(max_billow, billow);
		min_ridged = rg_min_f(min_ridged, ridged);
		max_ridged = rg_max_f(max_ridged, ridged);
	}

	/* A field that never varies would pass every range check above. */
	RG_CHECK(max_value - min_value > 0.5f);
	RG_CHECK(max_fbm - min_fbm > 0.2f);
	RG_CHECK(max_billow - min_billow > 0.15f);
	RG_CHECK(max_ridged - min_ridged > 0.15f);

	/* Different seeds must produce different fields; the same seed must not. */
	RG_CHECK(rg_fbm2(desc, 0.4f, 0.8f) == rg_fbm2(desc, 0.4f, 0.8f));
	RG_CHECK(rg_fbm2(desc, 0.4f, 0.8f) != rg_fbm2(make_desc(1338u), 0.4f, 0.8f));

	/* Noise is continuous: adjacent samples differ by little. */
	{
		float a = rg_fbm3(desc, 2.0f, 1.0f, 0.5f);
		float b = rg_fbm3(desc, 2.0f + 1e-3f, 1.0f, 0.5f);

		RG_CHECK(fabsf(a - b) < 0.1f);
	}

	/* Value noise is zero-gradient smooth at lattice points, so its average over
	   many samples sits near the middle of its range. */
	{
		float sum = 0.0f;
		int count = 0;

		for (x = 0; x < 256; x++) {
			sum += rg_noise2((float)x * 0.173f, (float)x * 0.291f, 9u);
			count++;
		}
		{
			float mean = sum / (float)count;

			RG_CHECK(mean > 0.35f && mean < 0.65f);
		}
	}

	/* Tileable noise wraps exactly at the period, for every octave. */
	{
		rg_vec2 warped = rg_warp2(desc, 4.5f, 2.5f, 0.5f);
		int sample;

		RG_CHECK(rg_tileable_fbm2(desc, 0.25f, 0.5f, 8.0f) ==
			 rg_tileable_fbm2(desc, 8.25f, 0.5f, 8.0f));
		RG_CHECK(rg_tileable_fbm2(desc, 0.25f, 0.5f, 8.0f) ==
			 rg_tileable_fbm2(desc, 0.25f, 8.5f, 8.0f));
		/* Seam continuity: the last step before the wrap lines up with the first. */
		/* The seamless period is `period` in input space at any frequency, not
		   only at frequency 1: the lattice wraps every `period` cells and a cell is
		   1/frequency wide. */
		desc.frequency = 0.25f;
		RG_CHECK(fabsf(rg_tileable_fbm2(desc, 0.25f, 0.5f, 8.0f) -
			       rg_tileable_fbm2(desc, 0.25f + 8.0f, 0.5f, 8.0f)) < 1e-4f);
		desc.frequency = 1.0f;
		RG_CHECK(fabsf(rg_tileable_fbm2(desc, 7.999f, 0.5f, 8.0f) -
			       rg_tileable_fbm2(desc, 0.0f, 0.5f, 8.0f)) < 0.05f);
		/* And the field still varies inside one period. */
		{
			float minimum = 2.0f;
			float maximum = -2.0f;

			for (sample = 0; sample < 32; sample++) {
				float value = rg_tileable_fbm2(desc, (float)sample * 0.25f,
							       (float)sample * 0.11f, 8.0f);

				minimum = rg_min_f(minimum, value);
				maximum = rg_max_f(maximum, value);
			}
			RG_CHECK(maximum - minimum > 0.2f);
		}

		RG_CHECK(fabsf(warped.x) <= 0.5f + 1e-4f);
		RG_CHECK(fabsf(warped.y) <= 0.5f + 1e-4f);

		/* Warp offset actually moves a sample. */
		RG_CHECK(fabsf(warped.x) + fabsf(warped.y) > 0.0f);
	}

	/* 3D noise must depend on all three axes. */
	RG_CHECK(rg_noise3(1.5f, 2.5f, 3.5f, 4u) != rg_noise3(1.5f, 2.5f, 4.5f, 4u));
	RG_CHECK(rg_gradient3(0.37f, 2.11f, 0.9f, 4u) !=
		 rg_gradient3(0.37f, 3.11f, 0.9f, 4u));
	RG_CHECK(rg_gradient3(0.37f, 2.11f, 0.9f, 4u) !=
		 rg_gradient3(0.37f, 2.11f, 1.9f, 4u));
	RG_CHECK(rg_worley3(1.5f, 2.5f, 3.5f, 4u) >= 0.0f);
	RG_CHECK(rg_ridged3(desc, 1.5f, 2.5f, 3.5f) >= 0.0f);
	RG_CHECK(rg_fbm3(desc, 1.5f, 2.5f, 3.5f) >= -1.0f);
	RG_NEAR(rg_hash_to_unit(3.0f, 4.0f), rg_hash_to_unit(3.0f, 4.0f));
	RG_CHECK(rg_hash_to_unit3(1.0f, 2.0f, 3.0f) < 1.0f);
}
