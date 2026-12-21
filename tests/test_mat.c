#include "harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "rg_mat.h"
#include "rg_noise.h"

/* The material library is judged by what the maps contain, and all of that is
 * measurable without a device:
 *
 *  - the ORM channels stay inside the ranges their meaning allows, and the family
 *    means match the family (rock is rough and non-metallic, paint is mostly
 *    dielectric with metal only where the coat is worn through);
 *  - the normal map integrates back to the height field it came from, so the
 *    relief it encodes is the relief the albedo describes;
 *  - a 2x2 and 3x3 repeat show no seam: the wrap difference is no worse than the
 *    interior's;
 *  - the same descriptor is the same pixels, and a different seed is not;
 *  - the band fade is continuous and monotone, and fades the high frequencies
 *    rather than dropping an octave at a threshold.
 *
 * The visual claim -- that a family is recognisable at 1:1 -- is made in the PR
 * with captures from the real renderer. These checks are what stops the maps
 * quietly degrading between those captures.
 */

#define TEST_ARENA_BYTES (24u * 1024u * 1024u)
#define TEST_SIZE 256u

static unsigned char g_arena_memory[TEST_ARENA_BYTES];

static void prepare_arena(rg_arena *arena)
{
	rg_arena_init(arena, g_arena_memory, TEST_ARENA_BYTES, "mat_test");
}

/* Mean tangent-space slope carried by the normal map: the direct measure of how
 * much relief detail a set holds, independent of how the palette happens to
 * colour it. */
static float normal_energy(const rg_mat_maps *maps)
{
	double total = 0.0;
	size_t count = (size_t)maps->size * maps->size;
	size_t i;

	for (i = 0; i < count; i++) {
		float nx = ((float)maps->normal[i * 4u] * (1.0f / 255.0f)) * 2.0f - 1.0f;
		float ny = ((float)maps->normal[i * 4u + 1u] * (1.0f / 255.0f)) * 2.0f - 1.0f;

		total += (double)(nx * nx + ny * ny);
	}
	return count ? (float)(total / (double)count) : 0.0f;
}

static float channel_mean(const rg_mat_maps *maps, uint32_t channel)
{
	double total = 0.0;
	size_t count = (size_t)maps->size * maps->size;
	size_t i;

	for (i = 0; i < count; i++) {
		total += (double)maps->orm[i * 4u + channel];
	}
	return count ? (float)(total / (double)count) * (1.0f / 255.0f) : 0.0f;
}

/* Mean absolute difference across an edge that wraps, against the same difference
 * measured one texel inside. A seamless tile makes the first no worse than the
 * second; a visible seam makes it several times larger. */
static float wrap_ratio(const rg_mat_maps *maps)
{
	double seam = 0.0;
	double interior = 0.0;
	uint32_t y;

	for (y = 0; y < maps->size; y++) {
		const uint8_t *row = maps->albedo + (size_t)y * maps->size * 4u;
		const uint8_t *first = row;
		const uint8_t *last = row + (size_t)(maps->size - 1u) * 4u;
		const uint8_t *second = row + 4u;

		seam += fabs((double)first[0] - (double)last[0]) + fabs((double)first[1] - (double)last[1]) +
			fabs((double)first[2] - (double)last[2]);
		interior += fabs((double)second[0] - (double)first[0]) +
			    fabs((double)second[1] - (double)first[1]) +
			    fabs((double)second[2] - (double)first[2]);
	}
	if (interior < 1e-6) {
		return seam < 1e-6 ? 1.0f : 1000.0f;
	}
	return (float)(seam / interior);
}

RG_TEST(mat_determinism)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_maps a;
	rg_mat_maps b;
	rg_mat_desc other;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_PAINTED_METAL, &desc);
	desc.seed = 4242u;
	RG_CHECK(rg_mat_generate(&desc, 128u, &a, &arena));
	RG_CHECK(rg_mat_generate(&desc, 128u, &b, &arena));
	RG_CHECK_INT(a.size, b.size);
	RG_CHECK(a.albedo != NULL && a.normal != NULL && a.orm != NULL);
	RG_CHECK(memcmp(a.albedo, b.albedo, (size_t)a.size * a.size * 4u) == 0);
	RG_CHECK(memcmp(a.normal, b.normal, (size_t)a.size * a.size * 4u) == 0);
	RG_CHECK(memcmp(a.orm, b.orm, (size_t)a.size * a.size * 4u) == 0);

	other = desc;
	other.seed = 4243u;
	RG_CHECK(rg_mat_generate(&other, 128u, &b, &arena));
	RG_CHECK(memcmp(a.albedo, b.albedo, (size_t)a.size * a.size * 4u) != 0);

	/* The key is what the asset cache shares on, so equal descriptors must share it
	   and a seed change must not. */
	RG_CHECK_INT(rg_mat_key(&desc, 128u) == rg_mat_key(&other, 128u), 0);
	other.seed = 4242u;
	RG_CHECK_INT(rg_mat_key(&desc, 128u) == rg_mat_key(&other, 128u), 1);
}

RG_TEST(mat_orm_channels_within_family_meaning)
{
	rg_arena arena;
	rg_mat_desc paint;
	rg_mat_desc rock;
	rg_mat_maps maps;
	uint32_t i;
	uint32_t count;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_PAINTED_METAL, &paint);
	paint.seed = 7u;
	rg_mat_desc_default(RG_MAT_ROCK, &rock);
	rock.seed = 7u;

	RG_CHECK(rg_mat_generate(&paint, TEST_SIZE, &maps, &arena));
	count = maps.size * maps.size;
	for (i = 0; i < count; i++) {
		uint8_t ao = maps.orm[i * 4u];
		uint8_t roughness = maps.orm[i * 4u + 1u];
		uint8_t alpha = maps.orm[i * 4u + 3u];

		RG_CHECK(ao > 20u);	 /* a surface never reads as fully occluded */
		RG_CHECK(roughness > 0u); /* and never as a perfect mirror */
		RG_CHECK_INT(alpha, 255);
		if (rg_tests.case_failures > 20) {
			break; /* one range failure is the finding; do not print 65536 of them */
		}
	}
	/* Paint is a dielectric coat with metal only where it has worn through, and
	   rock is never metallic and always rougher. */
	RG_CHECK(channel_mean(&maps, 2u) < 0.5f);
	RG_CHECK(channel_mean(&maps, 2u) > 0.005f);
	RG_CHECK(channel_mean(&maps, 1u) > 0.25f);
	RG_CHECK(channel_mean(&maps, 1u) < 0.75f);

	RG_CHECK(rg_mat_generate(&rock, TEST_SIZE, &maps, &arena));
	RG_CHECK_INT((int)(channel_mean(&maps, 2u) * 255.0f + 0.5f), 0);
	RG_CHECK(channel_mean(&maps, 1u) > 0.60f);
	RG_CHECK(channel_mean(&maps, 0u) < 0.95f);
}

RG_TEST(mat_normal_integrates_to_height)
{
	float *height = (float *)malloc((size_t)64u * 64u * sizeof(float));
	uint8_t *normal = (uint8_t *)malloc((size_t)64u * 64u * 4u);
	/* Chosen so one texel's rise is a large fraction of the normal's range: the
	   encoded slope must dominate quantisation, or the check measures rounding. */
	float texel_metres = 0.001f;
	float relief_metres = 0.05f;
	double reconstructed;
	double expected;
	uint32_t x;
	uint32_t y;

	RG_CHECK(height != NULL && normal != NULL);
	if (height == NULL || normal == NULL) {
		free(height);
		free(normal);
		return;
	}

	/* A flat field is a straight-up normal, exactly. */
	for (y = 0; y < 64u; y++) {
		for (x = 0; x < 64u; x++) {
			height[y * 64u + x] = 0.5f;
		}
	}
	rg_mat_normal_from_height(height, 64u, texel_metres, relief_metres, 1.0f, normal);
	/* 0.5 encodes to 128 by rounding, so the flat normal is (128, 128, 255) and
	   decodes to within half a quantisation step of straight up. */
	RG_CHECK(fabsf(((float)normal[0] * (1.0f / 255.0f)) * 2.0f - 1.0f) < 0.01f);
	RG_CHECK(fabsf(((float)normal[1] * (1.0f / 255.0f)) * 2.0f - 1.0f) < 0.01f);
	RG_CHECK_INT(normal[2], 255);

	/* A ramp: the encoded normal's slope must be the ramp's slope, and integrating
	   the normal back along x must return the height it came from. The wrap at the
	   tile's edge is why the ramp is checked on the interior only. */
	for (y = 0; y < 64u; y++) {
		for (x = 0; x < 64u; x++) {
			height[y * 64u + x] = 0.25f + 0.5f * (float)x / 63.0f;
		}
	}
	rg_mat_normal_from_height(height, 64u, texel_metres, relief_metres, 1.0f, normal);
	reconstructed = 0.0;
	for (x = 1; x + 1u < 64u; x++) {
		const uint8_t *texel = normal + ((size_t)32u * 64u + x) * 4u;
		float nx = ((float)texel[0] * (1.0f / 255.0f)) * 2.0f - 1.0f;
		float nz = ((float)texel[2] * (1.0f / 255.0f)) * 2.0f - 1.0f;
		double slope = -(double)nx / (double)nz; /* dh/dmetre */

		reconstructed += slope * (double)texel_metres / (double)relief_metres;
	}
	/* The ramp climbs 0.5 over 63 texels; the integral over the 62 interior steps
	   must match that to within quantisation error. */
	expected = 0.5 * 62.0 / 63.0;
	RG_CHECK(fabs(reconstructed - expected) < 0.01);

	free(height);
	free(normal);
}

RG_TEST(mat_tiling_has_no_visible_seam)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_maps maps;
	float ratios[RG_MAT_FAMILY_COUNT];
	uint32_t families = 0;
	uint32_t i;

	prepare_arena(&arena);
	for (i = 0; i < (uint32_t)RG_MAT_FAMILY_COUNT; i++) {
		if (!rg_mat_family_supported((rg_mat_family)i)) {
			continue;
		}
		rg_mat_desc_default((rg_mat_family)i, &desc);
		desc.seed = 99u;
		RG_CHECK(rg_mat_generate(&desc, TEST_SIZE, &maps, &arena));
		ratios[families] = wrap_ratio(&maps);
		/* A seamless tile's wrap difference is the same scale as its interior
		   difference; a visible seam is several times that. 1.5 leaves room for the
		   pattern genuinely changing across the wrap. */
		if (ratios[families] >= 1.5f) {
			printf("seam ratio %s: %.3f\n", rg_mat_family_name((rg_mat_family)i),
			       (double)ratios[families]);
		}
		RG_CHECK(ratios[families] < 1.5f);
		families++;
	}
	RG_CHECK(families >= 2u);
}

RG_TEST(mat_band_fade_is_continuous_and_monotone)
{
	rg_mat_bands previous;
	rg_mat_bands bands;
	float distance;
	float worst_step = 0.0f;
	float step;

	rg_mat_bands_full(&previous);
	for (distance = 0.1f; distance < 300.0f; distance *= 1.05f) {
		rg_mat_bands_at_distance(distance, &bands);
		/* Every band stays in range and never rises with distance. */
		RG_CHECK(bands.weight[RG_MAT_BAND_MACRO] >= 0.999f);
		RG_CHECK(bands.weight[RG_MAT_BAND_MESO] <= previous.weight[RG_MAT_BAND_MESO] + 1e-5f);
		RG_CHECK(bands.weight[RG_MAT_BAND_MICRO] <= previous.weight[RG_MAT_BAND_MICRO] + 1e-5f);
		/* Each 5% step in distance moves a weight by a small amount: a hard edge
		   would show up as a step near 1. */
		step = fabsf(bands.weight[RG_MAT_BAND_MICRO] - previous.weight[RG_MAT_BAND_MICRO]);
		step = rg_max_f(step, fabsf(bands.weight[RG_MAT_BAND_MESO] -
					    previous.weight[RG_MAT_BAND_MESO]));
		if (step > worst_step) {
			worst_step = step;
		}
		previous = bands;
	}
	RG_CHECK(worst_step < 0.25f);
	rg_mat_bands_at_distance(0.2f, &bands);
	RG_CHECK(bands.weight[RG_MAT_BAND_MICRO] > 0.99f);
	rg_mat_bands_at_distance(200.0f, &bands);
	RG_CHECK(bands.weight[RG_MAT_BAND_MICRO] < 0.01f);
	RG_CHECK(bands.weight[RG_MAT_BAND_MESO] < 0.01f);
	RG_CHECK(bands.weight[RG_MAT_BAND_MACRO] > 0.99f);
}

RG_TEST(mat_bands_change_the_detail_the_maps_carry)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_bands near_bands;
	rg_mat_bands mid_bands;
	rg_mat_bands far_bands;
	rg_mat_maps maps;
	float near_energy;
	float mid_energy;
	float far_energy;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_ROCK, &desc);
	desc.seed = 5u;
	rg_mat_bands_at_distance(0.3f, &near_bands);
	rg_mat_bands_at_distance(8.0f, &mid_bands);
	rg_mat_bands_at_distance(300.0f, &far_bands);

	RG_CHECK(rg_mat_generate_bands(&desc, TEST_SIZE, &near_bands, &maps, &arena));
	near_energy = normal_energy(&maps);
	RG_CHECK(rg_mat_generate_bands(&desc, TEST_SIZE, &mid_bands, &maps, &arena));
	mid_energy = normal_energy(&maps);
	RG_CHECK(rg_mat_generate_bands(&desc, TEST_SIZE, &far_bands, &maps, &arena));
	far_energy = normal_energy(&maps);

	printf("mat bands: near %.5f mid %.5f far %.5f", (double)near_energy, (double)mid_energy,
	       (double)far_energy);
	/* A distance tier has to lose relief, and the middle tier has to sit between the
	   two ends rather than jump: that is the whole point of a fade band. */
	RG_CHECK(near_energy > mid_energy);
	RG_CHECK(mid_energy > far_energy);
	RG_CHECK(far_energy > 0.0f); /* the macro band survives: the surface still reads */
}

RG_TEST(mat_families_are_distinguishable)
{
	rg_arena arena;
	rg_mat_desc paint;
	rg_mat_desc rock;
	rg_mat_maps paint_maps;
	rg_mat_maps rock_maps;
	rg_vec3 tint_distance;
	float roughness_distance;
	float paint_relief;
	float rock_relief;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_PAINTED_METAL, &paint);
	paint.seed = 3u;
	rg_mat_desc_default(RG_MAT_ROCK, &rock);
	rock.seed = 3u;

	RG_CHECK(rg_mat_generate(&paint, TEST_SIZE, &paint_maps, &arena));
	RG_CHECK(rg_mat_generate(&rock, TEST_SIZE, &rock_maps, &arena));

	/* Colour, roughness and relief all have to separate them: a family that only
	   differs in tint is a palette entry, not a material. */
	tint_distance = rg_v3_sub(paint_maps.average_albedo, rock_maps.average_albedo);
	RG_CHECK(rg_v3_length(tint_distance) > 0.05f);
	roughness_distance = fabsf(paint_maps.average_roughness - rock_maps.average_roughness);
	RG_CHECK(roughness_distance > 0.15f);
	paint_relief = paint_maps.relief_metres;
	rock_relief = rock_maps.relief_metres;
	RG_CHECK(rock_relief > paint_relief * 5.0f);
}

RG_TEST(mat_projection_weights_are_a_partition_of_unity)
{
	rg_vec3 normals[5];
	float weights[3];
	uint32_t i;
	uint32_t axis;

	normals[0] = rg_v3(0.0f, 1.0f, 0.0f);
	normals[1] = rg_v3(1.0f, 0.0f, 0.0f);
	normals[2] = rg_v3(0.0f, 0.0f, -1.0f);
	normals[3] = rg_v3_normalize(rg_v3(0.6f, 0.4f, 0.7f));
	normals[4] = rg_v3_normalize(rg_v3(0.92f, 0.38f, 0.05f)); /* a 68-degree slope */

	for (i = 0; i < 5u; i++) {
		float sum;

		rg_mat_projection_weights(normals[i], 8.0f, 1.0f, weights);
		sum = weights[0] + weights[1] + weights[2];
		RG_CHECK(fabsf(sum - 1.0f) < 1e-4f);
		for (axis = 0; axis < 3u; axis++) {
			RG_CHECK(weights[axis] >= 0.0f);
			RG_CHECK(weights[axis] <= 1.0f);
		}
	}

	/* A flat top and a wall each land on their own axis, and a steep face is
	   dominated by the horizontal projections however the noise is tuned. */
	rg_mat_projection_weights(normals[0], 8.0f, 1.0f, weights);
	RG_CHECK(weights[1] > 0.97f);
	rg_mat_projection_weights(normals[1], 8.0f, 1.0f, weights);
	RG_CHECK(weights[0] > 0.97f);
	rg_mat_projection_weights(normals[4], 8.0f, 1.0f, weights);
	RG_CHECK(weights[1] < 0.01f);

	/* Continuity: the weights are what the shader blends with per fragment, so a
	   small turn of the normal must not step the blend. */
	{
		rg_vec3 base = rg_v3_normalize(rg_v3(0.5f, 0.72f, 0.48f));
		rg_vec3 tilted = rg_v3_normalize(rg_v3(0.5f, 0.729f, 0.48f));
		float a[3];
		float b[3];

		rg_mat_projection_weights(base, 8.0f, 1.0f, a);
		rg_mat_projection_weights(tilted, 8.0f, 1.0f, b);
		RG_CHECK(fabsf(a[0] - b[0]) < 0.05f);
		RG_CHECK(fabsf(a[1] - b[1]) < 0.05f);
		RG_CHECK(fabsf(a[2] - b[2]) < 0.05f);
	}
}

RG_TEST(mat_slope_blend_takes_weight_off_the_vertical)
{
	rg_vec3 steep = rg_v3_normalize(rg_v3(0.86f, 0.51f, 0.0f));
	float plain[3];
	float blended[3];

	rg_mat_projection_weights(steep, 8.0f, 0.0f, plain);
	rg_mat_projection_weights(steep, 8.0f, 1.0f, blended);
	RG_CHECK(blended[1] < plain[1]);
	RG_CHECK(blended[0] > plain[0]);
}

RG_TEST(mat_generation_cost_is_bounded)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_maps maps;
	clock_t reference_start;
	clock_t generate_start;
	double reference_seconds;
	double generate_seconds;
	uint32_t texels = TEST_SIZE * TEST_SIZE;
	uint32_t i;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_ROCK, &desc);
	desc.seed = 11u;
	/* Warm up: the first run pays for page faults in the arena, and this test is
	   about the cost of the maths, not of first touch. */
	RG_CHECK(rg_mat_generate(&desc, 64u, &maps, &arena));

	/* Reference workload: the same noise library the generator calls, one call per
	   texel, measured in this process. A ratio against it keeps the check honest on
	   a shared runner where absolute milliseconds mean nothing. */
	reference_start = clock();
	{
		rg_fbm_desc fbm;

		fbm.octaves = 3;
		fbm.frequency = 1.0f;
		fbm.lacunarity = 2.0f;
		fbm.gain = 0.5f;
		fbm.seed = 3u;
		for (i = 0; i < texels; i++) {
			float u = (float)(i % TEST_SIZE) / (float)TEST_SIZE;

			(void)rg_tileable_fbm2(fbm, u * 32.0f, u * 32.0f, 32.0f);
		}
	}
	reference_seconds = (double)(clock() - reference_start) / (double)CLOCKS_PER_SEC;

	generate_start = clock();
	RG_CHECK(rg_mat_generate(&desc, TEST_SIZE, &maps, &arena));
	generate_seconds = (double)(clock() - generate_start) / (double)CLOCKS_PER_SEC;

	/* A texel costs about fifteen band lookups plus a handful of cells, so the whole
	   set is a few dozen reference units per texel. Forty is a bound that catches an
	   accidental per-texel loop over the whole image without failing on a busy
	   runner. */
	if (reference_seconds > 1e-6) {
		double ratio = generate_seconds / reference_seconds;

		printf("mat: %u^2 in %.3f ms, reference %.3f ms, ratio %.1f\n", (unsigned)TEST_SIZE,
		       generate_seconds * 1000.0, reference_seconds * 1000.0, ratio);
		RG_CHECK(ratio < 40.0);
	}
}

RG_TEST(mat_arena_budget_is_exact)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_maps maps;
	size_t needed;

	rg_mat_desc_default(RG_MAT_ROCK, &desc);
	desc.seed = 1u;
	needed = rg_mat_arena_bytes(128u);
	RG_CHECK(needed > 0u);
	RG_CHECK(needed < 8u * 1024u * 1024u);
	rg_arena_init(&arena, g_arena_memory, needed, "mat_budget");
	RG_CHECK(rg_mat_generate(&desc, 128u, &maps, &arena));
	/* The temporaries are returned, so what the arena keeps after generation is the
	   three maps plus alignment -- never the field buffer as well. */
	RG_CHECK(rg_arena_remaining(&arena) >
		 needed - ((size_t)128u * 128u * 4u * 3u + 8192u));
}

RG_TEST(mat_organic_families_generate)
{
	struct {
		rg_mat_family family;
		float roughness_low;
		float roughness_high;
	} const specs[] = {
		{ RG_MAT_HIDE, 0.35f, 0.75f },
		{ RG_MAT_SKIN, 0.35f, 0.75f },
		{ RG_MAT_RUBBER, 0.75f, 1.0f },
		{ RG_MAT_CLOTH, 0.75f, 1.0f },
	};
	rg_arena arena;
	size_t i;

	prepare_arena(&arena);
	for (i = 0; i < sizeof(specs) / sizeof(specs[0]); i++) {
		rg_mat_desc desc;
		rg_mat_maps maps;
		size_t texel;
		int failures_before = rg_tests.case_failures;

		rg_mat_desc_default(specs[i].family, &desc);
		desc.seed = 123u;
		RG_CHECK(rg_mat_family_supported(specs[i].family));
		RG_CHECK(rg_mat_generate(&desc, TEST_SIZE, &maps, &arena));
		if (maps.albedo == NULL || maps.orm == NULL || maps.normal == NULL) {
			continue;
		}
		for (texel = 0; texel < (size_t)maps.size * maps.size; texel++) {
			RG_CHECK(maps.orm[texel * 4u] > 20u);
			RG_CHECK(maps.orm[texel * 4u + 1u] > 0u);
			RG_CHECK_INT(maps.orm[texel * 4u + 2u], 0);
			if (rg_tests.case_failures > failures_before + 8) {
				break;
			}
		}
		RG_CHECK(maps.average_roughness >= specs[i].roughness_low);
		RG_CHECK(maps.average_roughness <= specs[i].roughness_high);
	}
}

RG_TEST(mat_supported_families_are_pairwise_distinct)
{
	rg_arena arena;
	rg_mat_maps maps[RG_MAT_FAMILY_COUNT];
	float albedo[RG_MAT_FAMILY_COUNT][3];
	float roughness[RG_MAT_FAMILY_COUNT];
	bool have[RG_MAT_FAMILY_COUNT];
	uint32_t count = 0;
	uint32_t i;
	uint32_t j;

	prepare_arena(&arena);
	memset(have, 0, sizeof have);
	for (i = 0; i < (uint32_t)RG_MAT_FAMILY_COUNT; i++) {
		rg_mat_desc desc;

		if (!rg_mat_family_supported((rg_mat_family)i)) {
			continue;
		}
		rg_mat_desc_default((rg_mat_family)i, &desc);
		desc.seed = 17u;
		if (!rg_mat_generate(&desc, 128u, &maps[i], &arena)) {
			RG_CHECK(false);
			continue;
		}
		albedo[i][0] = maps[i].average_albedo.x;
		albedo[i][1] = maps[i].average_albedo.y;
		albedo[i][2] = maps[i].average_albedo.z;
		roughness[i] = maps[i].average_roughness;
		have[i] = true;
		count++;
	}
	RG_CHECK(count >= 4u);
	for (i = 0; i < (uint32_t)RG_MAT_FAMILY_COUNT; i++) {
		for (j = i + 1u; j < (uint32_t)RG_MAT_FAMILY_COUNT; j++) {
			float dc;
			float dr;
			float distance;

			if (!have[i] || !have[j]) {
				continue;
			}
			dc = sqrtf((albedo[i][0] - albedo[j][0]) * (albedo[i][0] - albedo[j][0]) +
				   (albedo[i][1] - albedo[j][1]) * (albedo[i][1] - albedo[j][1]) +
				   (albedo[i][2] - albedo[j][2]) * (albedo[i][2] - albedo[j][2]));
			dr = fabsf(roughness[i] - roughness[j]);
			distance = dc + dr * 0.5f;
			if (distance < 0.06f) {
				printf("families too close: %s vs %s = %.3f",
				       rg_mat_family_name((rg_mat_family)i),
				       rg_mat_family_name((rg_mat_family)j), (double)distance);
			}
			RG_CHECK(distance >= 0.06f);
		}
	}
}

/* Two painted surfaces, one family apart. The claim is not that they are different
 * colours -- tint alone does that, and a caller who wants a darker brushed plate
 * should have it -- but that they are different *surfaces*: sprayed paint is
 * rougher, and it carries less relief, because a panel out of a gun has a fine even
 * peel where a plate under a brush has a toolpath. Both are generated here with the
 * same seed, the same tile and the same colour, and their hue is checked to match,
 * so nothing that differs between them can be a palette difference.
 */
RG_TEST(mat_sprayed_paint_differs_from_brushed_by_response)
{
	rg_arena arena;
	rg_mat_maps brushed;
	rg_mat_maps sprayed;
	rg_mat_desc desc;
	rg_mat_bands near_bands;
	rg_vec3 colour = { 0.4f, 0.4f, 0.4f };
	rg_vec3 second = { 0.5f, 0.5f, 0.5f };

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_PAINTED_METAL, &desc);
	desc.seed = 23u;
	desc.tint = colour;
	desc.accent = second;
	desc.tile_metres = 0.30f;
	desc.wear = 0.0f;
	rg_mat_bands_at_distance(0.3f, &near_bands);
	RG_CHECK(rg_mat_generate_bands(&desc, TEST_SIZE, &near_bands, &brushed, &arena));
	rg_mat_desc_default(RG_MAT_SPRAYED_PAINT, &desc);
	desc.seed = 23u;
	desc.tint = colour;
	desc.accent = second;
	desc.tile_metres = 0.30f;
	desc.wear = 0.0f;
	RG_CHECK(rg_mat_generate_bands(&desc, TEST_SIZE, &near_bands, &sprayed, &arena));

	printf("spray vs brushed: roughness %.3f vs %.3f, relief %.5f vs %.5f",
	       (double)sprayed.average_roughness, (double)brushed.average_roughness,
	       (double)normal_energy(&sprayed), (double)normal_energy(&brushed));

	/* A sprayed coat is rougher than a brushed plate. That difference is why its
	 * highlight sits in a band instead of a line, and it is the difference a wear
	 * value cannot produce. */
	RG_CHECK(sprayed.average_roughness >= brushed.average_roughness + 0.04f);
	/* And the peel is finer than the toolpath: less relief, not more. */
	RG_CHECK(normal_energy(&sprayed) <= normal_energy(&brushed) * 0.70f);
	/* Same colour, so neither of the above is a palette effect. Both palettes scale
	 * the tint uniformly, so their channel ratios have to agree even though their
	 * brightness does not. */
	RG_CHECK(fabsf(sprayed.average_albedo.x / sprayed.average_albedo.y -
		       brushed.average_albedo.x / brushed.average_albedo.y) <= 0.02f);
}

/* Every family the header offers as supported has to produce maps. This is the
 * case that was missing when a shipped scene asked for anodised metal, got `false`
 * back, and silently drew nothing: an enum entry nobody can generate is a trap, and
 * the caller cannot tell "no such family" from "generated fine".
 */
RG_TEST(mat_every_supported_family_generates)
{
	rg_arena arena;
	uint32_t family;

	prepare_arena(&arena);
	for (family = 0; family < (uint32_t)RG_MAT_FAMILY_COUNT; family++) {
		rg_mat_desc desc;
		rg_mat_maps maps;
		size_t texel;
		int failures_before = rg_tests.case_failures;

		if (!rg_mat_family_supported((rg_mat_family)family)) {
			continue;
		}
		rg_mat_desc_default((rg_mat_family)family, &desc);
		desc.seed = 0x5a1du + family;
		if (!rg_mat_generate(&desc, 128u, &maps, &arena)) {
			printf("supported family refused: %s",
			       rg_mat_family_name((rg_mat_family)family));
			RG_CHECK(false);
			continue;
		}
		RG_CHECK(maps.albedo != NULL && maps.normal != NULL && maps.orm != NULL);
		RG_CHECK_INT(maps.size, 128u);
		for (texel = 0; texel < (size_t)maps.size * maps.size; texel++) {
			RG_CHECK(maps.orm[texel * 4u] > 15u);
			RG_CHECK(maps.orm[texel * 4u + 1u] > 0u);
			if (rg_tests.case_failures > failures_before + 4) {
				break;
			}
		}
	}
}

/* The families the shipped scenes ask for right now. Any of these going unsupported
 * again makes a draw disappear, which is invisible in a suite and obvious only in a
 * frame, so it is asserted here by name.
 */
RG_TEST(mat_families_shipped_scenes_use_are_supported)
{
	rg_arena arena;
	static const struct {
		rg_mat_family family;
		const char *consumer;
	} in_use[] = {
		{ RG_MAT_PAINTED_METAL, "robot hull, rover wheel" },
		{ RG_MAT_ROCK, "planet props" },
		{ RG_MAT_HIDE, "aliens" },
		{ RG_MAT_SKIN, "scientists" },
		{ RG_MAT_CLOTH, "scientists' suits" },
		{ RG_MAT_RUBBER, "rover tyre, boots" },
		{ RG_MAT_ANODISED, "drone airframe" },
		{ RG_MAT_MACHINED_METAL, "drone and rover metalwork" },
		{ RG_MAT_GUNMETAL, "rover trim" },
		{ RG_MAT_CARBON, "drone shell" },
		{ RG_MAT_GLASS, "drone optics, rover sensor" },
	};
	size_t i;

	prepare_arena(&arena);
	for (i = 0; i < sizeof(in_use) / sizeof(in_use[0]); i++) {
		rg_mat_desc desc;
		rg_mat_maps maps;

		if (!rg_mat_family_supported(in_use[i].family)) {
			printf("scene needs %s for %s but the library refuses it",
			       rg_mat_family_name(in_use[i].family), in_use[i].consumer);
			RG_CHECK(false);
			continue;
		}
		rg_mat_desc_default(in_use[i].family, &desc);
		desc.seed = 11u;
		RG_CHECK(rg_mat_generate(&desc, 64u, &maps, &arena));
	}
}

RG_TEST(mat_unsupported_family_is_refused_not_blank)
{
	rg_arena arena;
	rg_mat_desc desc;
	rg_mat_maps maps;

	prepare_arena(&arena);
	rg_mat_desc_default(RG_MAT_ICE, &desc);
	if (!rg_mat_family_supported(RG_MAT_ICE)) {
		memset(&maps, 0, sizeof(maps));
		RG_CHECK(!rg_mat_generate(&desc, 64u, &maps, &arena));
		RG_CHECK(maps.albedo == NULL);
	}
	RG_CHECK(!rg_mat_generate(NULL, 64u, &maps, &arena));
	RG_CHECK(strcmp(rg_mat_family_name(RG_MAT_ROCK), "rock") == 0);
}
