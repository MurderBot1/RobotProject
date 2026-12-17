#ifndef RG_TESTS_H
#define RG_TESTS_H

/* Every test case is a void function registered in main.c. Headless only: no
   test may create a window, a device or an audio endpoint. */

void test_version_parses_release_tags(void);
void test_version_rejects_malformed_text(void);
void test_version_compares_and_orders(void);
void test_version_formats_round_trip(void);
void test_version_build_define_is_valid(void);
void test_timestep_emits_one_tick_per_step(void);
void test_timestep_keeps_the_remainder(void);
void test_timestep_clamps_long_frames(void);
void test_timestep_reports_alpha(void);
void test_timestep_ignores_bad_deltas(void);
void test_update_decides_from_tag(void);
void test_update_reports_indeterminate(void);
void test_update_selects_the_published_asset(void);
void test_update_payload_version_check(void);
void test_json_reads_flat_strings(void);
void test_json_reads_asset_url(void);
void test_json_ignores_release_name(void);
void test_json_reports_missing_keys(void);
void test_math_vec_ops(void);
void test_math_mat4_basics(void);
void test_math_quat_roundtrip(void);
void test_math_projection(void);
void test_math_geometry(void);
void test_math_frustum(void);
void test_noise_determinism(void);
void test_mem_arena(void);
void test_mem_arena_alignment(void);
void test_mem_scratch(void);
void test_mem_handles(void);
void test_mem_array(void);
void test_job_parallel_for(void);
void test_job_counters(void);
void test_job_nested(void);
void test_png_crc(void);
void test_png_roundtrip(void);
void test_planet_definitions_are_valid(void);
void test_planet_validate_repairs_anything(void);
void test_planet_surface_is_deterministic(void);
void test_planet_surface_is_continuous(void);
void test_planet_curvature_is_a_sphere(void);
void test_planet_mesh_and_physics_agree(void);
void test_planet_normals_match_the_height_field(void);
void test_planet_water_and_biomes(void);
void test_planet_biomes_follow_climate(void);
void test_planet_seeds_feel_different(void);
void test_planet_surface_is_stable_across_the_stream_radius(void);
void test_planet_landing_sites_are_usable(void);
void test_planet_sun_and_sky(void);
void test_planet_weather_is_deterministic(void);
void test_planet_sample_cost(void);
void test_planet_mesh_capacity_is_exact(void);
void test_planet_mesh_vertices_sit_on_the_surface(void);
void test_planet_mesh_draws_the_mesh_height(void);
void test_planet_mesh_skirts_seal_a_level_step(void);
void test_planet_mesh_skirts_face_outward(void);
void test_planet_mesh_sky_ao_is_continuous(void);
void test_planet_mesh_water_sheet(void);
void test_planet_mesh_vegetation(void);
void test_planet_mesh_triangles_are_sound(void);
void test_planet_mesh_build_cost(void);

#endif
