#ifndef RG_TESTS_H
#define RG_TESTS_H

/* Test cases are registered automatically. premake5.lua globs tests/test_*.c,
   reads every case each file defines (RG_TEST(name) or void test_name(void))
   and writes tests/generated/registry.c, which main.c walks. Adding a case file
   is the whole procedure -- there is no list to append a case to, here or in
   main.c, and adding one would be merged away.

   This header stays because test files include it by habit; it exists only to
   keep those includes valid. */

#include "harness.h"

void test_alien_genome_is_deterministic(void);
void test_alien_genome_stays_in_range(void);
void test_alien_genome_varies_between_individuals(void);
void test_alien_genome_variants_are_shared_and_stable(void);
void test_alien_species_table_is_coherent(void);
void test_alien_mesh_builds_every_species_and_lod(void);
void test_alien_mesh_is_reproducible(void);
void test_alien_skeleton_hierarchy_is_sound(void);
void test_alien_surface_describes_material(void);
void test_alien_gait_advances_with_distance(void);
void test_alien_feet_stand_on_the_ground(void);
void test_alien_feet_follow_a_slope(void);
void test_alien_pose_is_stable_over_ten_thousand_ticks(void);
void test_alien_hit_reaction_decays(void);
void test_alien_patrols_when_alone(void);
void test_alien_hunts_approaches_and_strikes(void);
void test_alien_flees_when_hurt(void);
void test_alien_panic_spreads_to_the_herd(void);
void test_alien_grazers_migrate(void);
void test_alien_tick_is_deterministic_across_workers(void);
void test_alien_tick_does_not_allocate(void);
void test_alien_corpses_retire(void);
void test_alien_population_respects_capacity(void);
void test_alien_stress_thousands_of_creatures(void);
void test_alien_pose_budget_is_flat(void);
void test_alien_voice_is_deterministic_and_bounded(void);
void test_alien_species_sound_different(void);
void test_alien_states_have_different_calls(void);
void test_alien_footsteps_sound_per_species(void);

#endif
