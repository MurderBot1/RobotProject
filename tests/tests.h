#ifndef RG_TESTS_H
#define RG_TESTS_H

/* Every test case is a void function registered in main.c. Headless only: no
   test may create a window, a device or an audio endpoint. */

void test_rover_rests_without_jitter(void);
void test_rover_ride_height_matches_static_load(void);
void test_rover_friction_curve_peaks_and_decays(void);
void test_rover_surface_ordering_and_slope(void);
void test_rover_combined_force_respects_friction_circle(void);
void test_rover_climbs_rock_slope(void);
void test_rover_stalls_on_dust_slope(void);
void test_rover_shifts_load_on_a_slope(void);
void test_rover_transfers_weight_under_braking(void);
void test_rover_does_not_sink_or_fly(void);
void test_rover_absorbs_a_drop(void);
void test_rover_spins_a_wheel_in_the_air(void);
void test_rover_is_deterministic(void);
void test_rover_bump_stop_arrests_a_hard_landing(void);
void test_rover_steering_turns_the_way_it_is_asked(void);
void test_rover_crab_steering_moves_sideways(void);
void test_rover_reverses(void);
void test_rover_handbrake_locks_the_rear_axle(void);
void test_rover_traction_control_bounds_slip(void);
void test_rover_survives_a_hostile_world(void);
void test_rover_recovers_from_under_the_surface(void);
void test_rover_cameras(void);
void test_rover_view_registers_as_a_rover_view(void);
void test_rover_view_driver_camera_sits_in_the_drivers_head(void);
void test_rover_view_chase_sits_behind_and_above(void);
void test_rover_view_activation_switches_control_and_the_listener(void);
void test_rover_view_switching_modes_does_not_fly_the_camera(void);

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

void test_synth_oscillators(void);
void test_synth_envelope(void);
void test_mixer_sum(void);
void test_mixer_limiter(void);
void test_mixer_pan(void);
void test_mixer_distance(void);
void test_mixer_doppler(void);
void test_mixer_voice_lifetime(void);

/* Flight model: hover, climb, tilt, modules, wind, determinism */
void test_drone_hover_holds_altitude(void);
void test_drone_climbs_and_descends(void);
void test_drone_tilt_translates(void);
void test_drone_modules_change_mass_and_handling(void);
void test_drone_yaw_follows_the_stick(void);
void test_drone_wind_changes_ground_speed(void);
void test_drone_freefall_is_finite(void);
void test_drone_replay_is_deterministic(void);
void test_drone_input_gate_and_trim(void);
void test_drone_stick_response_is_heading_independent(void);
void test_drone_tilt_is_limited(void);
void test_drone_top_speed_is_bounded(void);
void test_drone_state_is_fully_deterministic(void);

/* Four stabilised camera feeds */
void test_drone_cameras_face_four_ways(void);
void test_drone_camera_follows_the_airframe(void);
void test_drone_camera_stays_level_in_a_gust(void);
void test_drone_camera_locked_mode_is_rigid(void);
void test_drone_camera_switching_is_a_view_switch(void);

/* The four feeds as engine views */
void test_drone_views_register_four_feeds(void);
void test_drone_views_switch_is_a_view_switch(void);
void test_drone_views_track_the_airframe(void);

/* Scanner and turret module states */
void test_drone_module_states_are_four(void);
void test_drone_scanner_sweeps_and_reports(void);
void test_drone_scanner_respects_range_and_occlusion(void);
void test_drone_scanner_reports_age(void);
void test_drone_turret_aims_at_target(void);
void test_drone_turret_respects_arcs(void);
void test_drone_turret_fires_on_cadence(void);
void test_drone_turret_recoil_moves_the_drone(void);
void test_drone_turret_requires_module(void);
void test_drone_turret_leads_a_moving_target(void);
void test_drone_turret_ammunition_runs_out(void);

/* Hold, orbit, follow, return */
void test_drone_autopilot_holds_station(void);
void test_drone_autopilot_converges_from_offset(void);
void test_drone_autopilot_hold_is_stable_in_wind(void);
void test_drone_autopilot_orbit_stays_on_the_circle(void);
void test_drone_autopilot_follow_tracks_a_mover(void);
void test_drone_autopilot_return_switches_to_hold(void);
void test_drone_autopilot_yields_to_the_player(void);
void test_drone_autopilot_holds_in_a_gusting_wind(void);
void test_drone_autopilot_orbit_from_inside_the_circle(void);

/* Procedural part list and thruster audio */
void test_drone_geometry_module_states(void);
void test_drone_geometry_reports_hardpoints(void);
void test_drone_audio_rises_with_throttle(void);

#endif
