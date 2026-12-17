#include "harness.h"

#include <stdio.h>

#include "tests.h"

rg_test_state rg_tests = { 0, 0, "", 0 };

int main(void)
{
	RG_RUN(test_version_parses_release_tags);
	RG_RUN(test_version_rejects_malformed_text);
	RG_RUN(test_version_compares_and_orders);
	RG_RUN(test_version_formats_round_trip);
	RG_RUN(test_version_build_define_is_valid);
	RG_RUN(test_timestep_emits_one_tick_per_step);
	RG_RUN(test_timestep_keeps_the_remainder);
	RG_RUN(test_timestep_clamps_long_frames);
	RG_RUN(test_timestep_reports_alpha);
	RG_RUN(test_timestep_ignores_bad_deltas);
	RG_RUN(test_update_decides_from_tag);
	RG_RUN(test_update_reports_indeterminate);
	RG_RUN(test_update_selects_the_published_asset);
	RG_RUN(test_update_payload_version_check);
	RG_RUN(test_json_reads_flat_strings);
	RG_RUN(test_json_reads_asset_url);
	RG_RUN(test_json_ignores_release_name);
	RG_RUN(test_json_reports_missing_keys);
	RG_RUN(test_scene_spawn_destroy);
	RG_RUN(test_scene_components);
	RG_RUN(test_scene_hierarchy);
	RG_RUN(test_scene_deferred);
	RG_RUN(test_input_axes);
	RG_RUN(test_input_deadzone);
	RG_RUN(test_input_look);
	RG_RUN(test_input_pad);
	RG_RUN(test_view_projection);
	RG_RUN(test_view_orbit_map);
	RG_RUN(test_view_switch);
	RG_RUN(test_view_screen_ray);
	RG_RUN(test_gfx_shadow_cascades);
	RG_RUN(test_gfx_cluster_index);
	RG_RUN(test_gfx_tonemap_math);

	RG_RUN(test_planet_definitions_are_valid);
	RG_RUN(test_planet_validate_repairs_anything);
	RG_RUN(test_planet_surface_is_deterministic);
	RG_RUN(test_planet_surface_is_continuous);
	RG_RUN(test_planet_curvature_is_a_sphere);
	RG_RUN(test_planet_mesh_and_physics_agree);
	RG_RUN(test_planet_normals_match_the_height_field);
	RG_RUN(test_planet_water_and_biomes);
	RG_RUN(test_planet_biomes_follow_climate);
	RG_RUN(test_planet_seeds_feel_different);
	RG_RUN(test_planet_surface_is_stable_across_the_stream_radius);
	RG_RUN(test_planet_landing_sites_are_usable);
	RG_RUN(test_planet_sun_and_sky);
	RG_RUN(test_planet_weather_is_deterministic);
	RG_RUN(test_planet_sample_cost);
	RG_RUN(test_phys_body_step);
	RG_RUN(test_phys_raycast);
	RG_RUN(test_phys_character);
	RG_RUN(test_phys_suspension);
	RG_RUN(test_terrain_height);
	RG_RUN(test_mesh_primitive);
	RG_RUN(test_texture_gen);
	RG_RUN(test_texture_mips);
	RG_RUN(test_asset_cache);
	RG_RUN(test_asset_budget);
	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
