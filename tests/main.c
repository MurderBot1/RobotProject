#include "harness.h"

#include <stdbool.h>
#include <stdio.h>

rg_test_state rg_tests = { 0, 0, "", 0 };

/* Registration is generated: premake5.lua scans tests/test_*.c for the cases
   they define and writes tests/generated/registry.c. A new test file needs no
   edit here, and this file is not a list to append to. */

/* Refuse to report a green suite that covers fewer cases than the tree holds:
   every globbed test file must account for its cases in the table. */
static bool registry_adds_up(void)
{
	unsigned int registered = 0;
	for (unsigned int i = 0; i < rg_test_source_count; ++i) {
		if (rg_test_sources[i].cases == 0) {
			printf("FAIL registry: %s contributed no case\n", rg_test_sources[i].file);
			return false;
		}
		registered += rg_test_sources[i].cases;
	}
	if (registered != rg_test_registry_count) {
		printf("FAIL registry: %u test files account for %u cases but %u are registered\n",
		       rg_test_source_count, registered, rg_test_registry_count);
		return false;
	}
	return true;
}

int main(void)
{
	if (!registry_adds_up()) {
		printf("tests: 0 checks, 1 failure\n");
		return 1;
	}

	for (unsigned int i = 0; i < rg_test_registry_count; ++i) {
		rg_tests.case_name = rg_test_registry[i].name;
		rg_tests.case_failures = 0;
		rg_test_registry[i].fn();
		if (rg_tests.case_failures == 0) {
			printf("ok   %s\n", rg_test_registry[i].name);
		}
	}

	/* Procedural aliens: genome, geometry, animation, behaviour and population */
	RG_RUN(test_alien_genome_is_deterministic);
	RG_RUN(test_alien_genome_stays_in_range);
	RG_RUN(test_alien_genome_varies_between_individuals);
	RG_RUN(test_alien_genome_variants_are_shared_and_stable);
	RG_RUN(test_alien_species_table_is_coherent);
	RG_RUN(test_alien_mesh_builds_every_species_and_lod);
	RG_RUN(test_alien_mesh_is_reproducible);
	RG_RUN(test_alien_skeleton_hierarchy_is_sound);
	RG_RUN(test_alien_surface_describes_material);
	RG_RUN(test_alien_gait_advances_with_distance);
	RG_RUN(test_alien_feet_stand_on_the_ground);
	RG_RUN(test_alien_feet_follow_a_slope);
	RG_RUN(test_alien_pose_is_stable_over_ten_thousand_ticks);
	RG_RUN(test_alien_hit_reaction_decays);
	RG_RUN(test_alien_patrols_when_alone);
	RG_RUN(test_alien_hunts_approaches_and_strikes);
	RG_RUN(test_alien_flees_when_hurt);
	RG_RUN(test_alien_panic_spreads_to_the_herd);
	RG_RUN(test_alien_grazers_migrate);
	RG_RUN(test_alien_tick_is_deterministic_across_workers);
	RG_RUN(test_alien_tick_does_not_allocate);
	RG_RUN(test_alien_corpses_retire);
	RG_RUN(test_alien_population_respects_capacity);
	RG_RUN(test_alien_voice_is_deterministic_and_bounded);
	RG_RUN(test_alien_species_sound_different);
	RG_RUN(test_alien_states_have_different_calls);
	RG_RUN(test_alien_footsteps_sound_per_species);
	RG_RUN(test_alien_stress_thousands_of_creatures);
	RG_RUN(test_alien_pose_budget_is_flat);

	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
