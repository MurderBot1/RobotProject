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
	RG_RUN(test_math_vec_ops);
	RG_RUN(test_math_mat4_basics);
	RG_RUN(test_math_quat_roundtrip);
	RG_RUN(test_math_projection);
	RG_RUN(test_math_geometry);
	RG_RUN(test_math_frustum);
	RG_RUN(test_noise_determinism);
	RG_RUN(test_mem_arena);
	RG_RUN(test_mem_arena_alignment);
	RG_RUN(test_mem_scratch);
	RG_RUN(test_mem_handles);
	RG_RUN(test_mem_array);
	RG_RUN(test_job_parallel_for);
	RG_RUN(test_job_counters);
	RG_RUN(test_job_nested);
	RG_RUN(test_png_crc);
	RG_RUN(test_png_roundtrip);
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
	RG_RUN(test_planet_mesh_capacity_is_exact);
	RG_RUN(test_planet_mesh_vertices_sit_on_the_surface);
	RG_RUN(test_planet_mesh_draws_the_mesh_height);
	RG_RUN(test_planet_mesh_skirts_seal_a_level_step);
	RG_RUN(test_planet_mesh_skirts_face_outward);
	RG_RUN(test_planet_mesh_sky_ao_is_continuous);
	RG_RUN(test_planet_mesh_water_sheet);
	RG_RUN(test_planet_mesh_vegetation);
	RG_RUN(test_planet_mesh_triangles_are_sound);
	RG_RUN(test_planet_mesh_build_cost);
	RG_RUN(test_planet_stream_releases_every_handle);
	RG_RUN(test_planet_stream_stays_bounded);
	RG_RUN(test_planet_stream_does_not_allocate_per_frame);
	RG_RUN(test_planet_stream_has_no_hitch);
	RG_RUN(test_planet_stream_covers_the_view);
	RG_RUN(test_planet_stream_lod_discipline);
	RG_RUN(test_planet_stream_is_deterministic);
	RG_RUN(test_planet_stream_update_cost);
	RG_RUN(test_planet_stream_evicts_under_a_tight_budget);
	RG_RUN(test_planet_stream_runs_on_the_job_system);

	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
