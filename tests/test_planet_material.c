#include "harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rg_planet.h"
#include "rg_planet_material.h"

/* A material is only worth having if the texture behind it has detail, differs from
 * the next biome's, and does not tile visibly. All three are measurable on a CI runner
 * with no GPU, so all three are asserted here rather than left to an eye. */

static uint32_t pixels_per_row(const rg_texture_data *data)
{
	return data->format == RG_TEXTURE_R8 ? 1u : 4u;
}

/* Luminance of a texel at mip 0, 0..1. */
static float texel_luma(const rg_texture_data *data, uint32_t x, uint32_t y)
{
	uint32_t bpp = pixels_per_row(data);
	const uint8_t *row = data->pixels + (size_t)y * data->width * bpp;
	const uint8_t *p = row + (size_t)x * bpp;

	if (bpp == 1u) {
		return (float)p[0] * (1.0f / 255.0f);
	}

	return ((float)p[0] * 0.2126f + (float)p[1] * 0.7152f + (float)p[2] * 0.0722f) * (1.0f / 255.0f);
}

/* Mean absolute difference between a column and the next one, wrapping. A seamless
 * tile's wrap difference is no worse than its interior differences. */
static float column_step(const rg_texture_data *data, uint32_t x0, uint32_t x1, uint32_t y_begin,
			 uint32_t y_end)
{
	float sum = 0.0f;
	uint32_t y;

	for (y = y_begin; y < y_end; y++) {
		sum += fabsf(texel_luma(data, x0, y) - texel_luma(data, x1, y));
	}

	return sum / (float)(y_end - y_begin);
}

RG_TEST(test_planet_materials_are_named_for_every_biome)
{
	rg_planet_def def;
	uint32_t archetype;

	for (archetype = 0; archetype < (uint32_t)RG_PLANET_ARCH_COUNT; archetype++) {
		uint32_t biome;

		rg_planet_def_from_seed(&def, 1234u + archetype, (rg_planet_archetype)archetype);

		for (biome = 0; biome < (uint32_t)RG_BIOME_COUNT; biome++) {
			rg_planet_material_desc material;

			memset(&material, 0, sizeof(material));
			rg_planet_material_desc_for(&def, (rg_planet_biome)biome, &material);

			/* A named generator, a real tile size and a tint that is the biome's. */
			RG_CHECK((uint32_t)material.desc.kind < (uint32_t)RG_TEXGEN_KIND_COUNT);
			RG_CHECK(material.desc.width >= 64u && material.desc.width <= 2048u);
			RG_CHECK(material.desc.height == material.desc.width);
			RG_CHECK(material.tile_metres >= 2.0f && material.tile_metres <= 40.0f);
			RG_CHECK(material.desc.seed == def.seed);
			RG_CHECK(rg_v3_distance(material.tint, rg_planet_biome_colour(&def, (rg_planet_biome)biome)) <
				 1.0e-6f);
			/* An opaque material: nothing here is a light source. */
			RG_CHECK(material.tint.x >= 0.0f && material.tint.y >= 0.0f && material.tint.z >= 0.0f);
			RG_CHECK(material.tint.x <= 1.0f && material.tint.y <= 1.0f && material.tint.z <= 1.0f);
		}
	}
}

RG_TEST(test_planet_material_blends_across_a_boundary)
{
	rg_planet_def def;
	rg_planet_sample sample;
	rg_planet_material_desc material;
	rg_vec3 pure_rock;
	rg_vec3 pure_dust;

	rg_planet_def_from_seed(&def, 77u, RG_PLANET_ARCH_ROCKY);

	memset(&sample, 0, sizeof(sample));
	sample.biome = RG_BIOME_REGOLITH;
	sample.weights[RG_BIOME_REGOLITH] = 1.0f;
	rg_planet_material_at(&def, &sample, &material);
	pure_rock = material.tint;

	sample.biome = RG_BIOME_DUST;
	sample.weights[RG_BIOME_REGOLITH] = 0.0f;
	sample.weights[RG_BIOME_DUST] = 1.0f;
	rg_planet_material_at(&def, &sample, &material);
	pure_dust = material.tint;

	/* Exactly on the boundary the tint is the mean of the two, and it is strictly
	   between them -- that is what makes the boundary invisible. */
	{
		rg_vec3 middle;

		sample.biome = RG_BIOME_REGOLITH;
		sample.weights[RG_BIOME_REGOLITH] = 0.5f;
		sample.weights[RG_BIOME_DUST] = 0.5f;
		rg_planet_material_at(&def, &sample, &material);
		middle = material.tint;

		RG_CHECK(rg_v3_distance(middle, rg_v3_scale(rg_v3_add(pure_rock, pure_dust), 0.5f)) < 1.0e-5f);
		RG_CHECK(rg_v3_distance(middle, pure_rock) > 1.0e-4f);
		RG_CHECK(rg_v3_distance(middle, pure_dust) > 1.0e-4f);
	}

	/* Wet ground is a different material, not the same one with a shinier shader. */
	{
		float dry_roughness;
		float wet_roughness;

		sample.biome = RG_BIOME_DUST;
		sample.weights[RG_BIOME_REGOLITH] = 0.0f;
		sample.weights[RG_BIOME_DUST] = 1.0f;
		sample.wetness = 0.0f;
		rg_planet_material_at(&def, &sample, &material);
		dry_roughness = material.desc.roughness_base;

		sample.wetness = 1.0f;
		rg_planet_material_at(&def, &sample, &material);
		wet_roughness = material.desc.roughness_base;

		RG_CHECK(wet_roughness < dry_roughness * 0.8f);
	}
}

RG_TEST(test_planet_material_textures_have_detail_and_no_seam)
{
	rg_planet_def def;
	rg_arena arena;
	uint32_t biome;
	rg_vec3 mean_tint[RG_BIOME_COUNT];

	RG_CHECK(rg_arena_create(&arena, RG_MIB * 96u, "test_planet_material"));
	rg_planet_def_from_seed(&def, 20261217u, RG_PLANET_ARCH_ROCKY);

	for (biome = 0; biome < (uint32_t)RG_BIOME_COUNT; biome++) {
		rg_planet_material_desc material;
		rg_texture_data data;
		rg_arena scratch;
		float mean = 0.0f;
		float variance = 0.0f;
		float high_frequency = 0.0f;
		float wrap_step;
		float interior_step = 0.0f;
		uint32_t x;
		uint32_t y;
		uint32_t count;

		rg_planet_material_desc_for(&def, (rg_planet_biome)biome, &material);
		/* Small enough to stay inside a CI budget, big enough to carry frequency
		   content: the generator is scale-invariant in cost per texel. */
		material.desc.width = 128u;
		material.desc.height = 128u;

		memset(&data, 0, sizeof(data));
		RG_CHECK(rg_arena_create(&scratch, RG_MIB * 8u, "planet_material_tile"));
		RG_CHECK(rg_texture_generate(&material.desc, &data, &scratch));

		count = data.width * data.height;
		for (y = 0; y < data.height; y++) {
			for (x = 0; x < data.width; x++) {
				float luma = texel_luma(&data, x, y);

				mean += luma;
				variance += luma * luma;
			}
		}
		mean /= (float)count;
		variance = variance / (float)count - mean * mean;

		/* Close-range detail: the mean absolute Laplacian, which is zero for a flat
		   wash and grows with the amount of fine structure. */
		for (y = 1; y + 1 < data.height; y++) {
			for (x = 1; x + 1 < data.width; x++) {
				float centre = texel_luma(&data, x, y);
				float lap = 4.0f * centre - texel_luma(&data, x - 1, y) - texel_luma(&data, x + 1, y) -
					    texel_luma(&data, x, y - 1) - texel_luma(&data, x, y + 1);

				high_frequency += fabsf(lap);
			}
		}
		high_frequency /= (float)((data.width - 2u) * (data.height - 2u));

		/* A material has to have structure. A flat tint is the defect this whole
		   module exists to fix, so a low variance is a failure, not a style. */
		RG_CHECK(variance > 0.0003f);
		RG_CHECK(high_frequency > 0.002f);

		/* Seamless: the wrapped column pair is no harder a step than the interior
		   average, so a 2-3 repeat of this tile has no visible line. */
		wrap_step = column_step(&data, data.width - 1u, 0u, 1u, data.height - 1u);
		for (x = 0; x + 1 < data.width; x += 7u) {
			interior_step += column_step(&data, x, x + 1u, 1u, data.height - 1u);
		}
		interior_step /= (float)((data.width + 6u) / 7u);
		RG_CHECK(wrap_step < interior_step * 2.5f + 0.01f);

		mean_tint[biome] = material.tint;
		rg_arena_release(&scratch);
	}

	/* Biomes must not all be the same material: the mean tints have to be
	   distinguishable, or blending between them means nothing. */
	{
		uint32_t a;
		uint32_t distinct = 0;

		for (a = 0; a < (uint32_t)RG_BIOME_COUNT; a++) {
			uint32_t b;

			for (b = a + 1; b < (uint32_t)RG_BIOME_COUNT; b++) {
				if (rg_v3_distance(mean_tint[a], mean_tint[b]) > 0.02f) {
					distinct++;
				}
			}
		}
		RG_CHECK(distinct >= 20u);
	}

	rg_arena_release(&arena);
}
