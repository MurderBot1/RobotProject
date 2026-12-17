#include <string.h>

#include "harness.h"
#include "rg_alien.h"

RG_TEST(test_alien_genome_is_deterministic)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_genome a;
		rg_alien_genome b;

		rg_alien_genome_make(species, 0x1234567u, &a);
		rg_alien_genome_make(species, 0x1234567u, &b);
		RG_CHECK(memcmp(&a, &b, sizeof(a)) == 0);
		RG_CHECK(a.species == species);
		RG_CHECK(a.locomotion == rg_alien_species_info(species)->locomotion);
		RG_CHECK(a.variant < RG_ALIEN_MORPH_VARIANTS);
	}
}

RG_TEST(test_alien_genome_stays_in_range)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		const rg_alien_species_def *def = rg_alien_species_info(species);

		for (uint32_t i = 0; i < 64; i++) {
			rg_alien_genome genome;

			rg_alien_genome_make(species, i * 7919u + 13u, &genome);
			RG_CHECK(genome.scale >= def->scale_min - 1e-4f);
			RG_CHECK(genome.scale <= def->scale_max * 1.2f);
			RG_CHECK(genome.body_radius >= def->body_radius_min - 1e-4f);
			RG_CHECK(genome.limb_length >= def->limb_length_min - 1e-4f);
			RG_CHECK(genome.limb_length <= def->limb_length_max + 1e-4f);
			RG_CHECK(genome.limbs >= def->limbs_min);
			RG_CHECK(genome.limbs <= def->limbs_max);
			RG_CHECK(genome.limbs % 2u == 0);
			RG_CHECK(genome.segments >= def->segments_min);
			RG_CHECK(genome.segments <= def->segments_max);
			RG_CHECK(genome.pitch >= def->pitch_min - 1e-3f);
			RG_CHECK(genome.pitch <= def->pitch_max + 1e-3f);
			RG_CHECK(genome.speed >= def->speed_min - 1e-4f);
			RG_CHECK(genome.damage >= def->damage_min - 1e-4f);
			RG_CHECK(genome.health >= def->health_min - 1e-4f);
			RG_CHECK(genome.mass >= def->mass_min - 1e-4f);
			RG_CHECK(genome.hip_height > 0.05f);
			RG_CHECK(genome.eyes >= def->eyes_min && genome.eyes <= def->eyes_max);
			RG_CHECK(genome.reach >= def->reach_min - 1e-4f);
			RG_CHECK(genome.reach <= def->reach_max + 1e-4f);
		}
	}
}

RG_TEST(test_alien_genome_varies_between_individuals)
{
	uint32_t distinct_scales = 0;
	uint32_t distinct_palettes = 0;
	rg_alien_genome previous;
	uint32_t previous_palette = 0;

	rg_alien_genome_make(RG_ALIEN_SPECIES_STALKER, 1u, &previous);
	previous_palette = rg_hash_u32((uint32_t)(previous.skin_albedo.x * 255.0f) |
				       ((uint32_t)(previous.skin_albedo.y * 255.0f) << 8));

	for (uint32_t i = 2; i < 200; i++) {
		rg_alien_genome genome;
		uint32_t palette;

		rg_alien_genome_make(RG_ALIEN_SPECIES_STALKER, i, &genome);
		if (genome.scale != previous.scale) {
			distinct_scales++;
		}
		palette = rg_hash_u32((uint32_t)(genome.skin_albedo.x * 255.0f) |
				      ((uint32_t)(genome.skin_albedo.y * 255.0f) << 8));
		if (palette != previous_palette) {
			distinct_palettes++;
		}
		previous = genome;
		previous_palette = palette;
	}
	RG_CHECK(distinct_scales > 190);
	RG_CHECK(distinct_palettes > 190);
}

RG_TEST(test_alien_genome_variants_are_shared_and_stable)
{
	rg_alien_genome first;
	rg_alien_genome again;
	rg_alien_genome other;

	rg_alien_genome_variant(RG_ALIEN_SPECIES_SERPENT, 4242u, 3u, &first);
	rg_alien_genome_variant(RG_ALIEN_SPECIES_SERPENT, 4242u, 3u, &again);
	rg_alien_genome_variant(RG_ALIEN_SPECIES_SERPENT, 4242u, 4u, &other);

	RG_CHECK(memcmp(&first, &again, sizeof(first)) == 0);
	RG_CHECK(first.variant == 3u);
	RG_CHECK(other.variant == 4u);
	RG_CHECK(memcmp(&first, &other, sizeof(first)) != 0);
}

RG_TEST(test_alien_species_table_is_coherent)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		const rg_alien_species_def *def = rg_alien_species_info(species);

		RG_CHECK(def->name != NULL);
		RG_CHECK(strlen(def->name) > 0);
		RG_CHECK(def->scale_min > 0.0f && def->scale_max >= def->scale_min);
		RG_CHECK(def->limbs_max <= RG_ALIEN_MAX_LIMBS);
		RG_CHECK(def->limbs_min <= def->limbs_max);
		RG_CHECK(def->segments_max <= 4);
		RG_CHECK(def->tail_max <= 3);
		RG_CHECK(def->sense_radius > 0.0f);
		RG_CHECK(def->approach_radius > 0.0f);
		RG_CHECK(def->attack_cooldown >= 0.0f);
		RG_CHECK(rg_alien_species_name(species) == def->name);
	}
	RG_CHECK(rg_alien_species_info(RG_ALIEN_SPECIES_COUNT + 5u) ==
		 rg_alien_species_info(0));
	RG_CHECK_STR(rg_alien_state_name(RG_ALIEN_STATE_FLEE), "flee");
	RG_CHECK_STR(rg_alien_locomotion_name(RG_ALIEN_LOCOMOTION_SLITHER), "slither");
}
