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
void test_scene_spawn_destroy(void);
void test_scene_components(void);
void test_scene_hierarchy(void);
void test_scene_deferred(void);
void test_input_axes(void);
void test_input_deadzone(void);
void test_input_look(void);
void test_input_pad(void);
void test_view_projection(void);
void test_view_orbit_map(void);
void test_view_switch(void);
void test_view_screen_ray(void);
void test_gfx_shadow_cascades(void);
void test_gfx_cluster_index(void);
void test_gfx_tonemap_math(void);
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

void test_phys_body_step(void);
void test_phys_raycast(void);
void test_phys_character(void);
void test_phys_suspension(void);
void test_terrain_height(void);
void test_mesh_primitive(void);
void test_texture_gen(void);
void test_texture_mips(void);
void test_asset_cache(void);
void test_asset_budget(void);

#endif
