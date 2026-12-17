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

void test_drone_audio_level_tracks_rotor_speed(void);
void test_drone_audio_is_silent_with_rotors_stopped(void);
void test_drone_audio_speaks_when_the_rotors_spin(void);
void test_drone_audio_gets_quieter_with_distance(void);
void test_drone_audio_restarts_only_on_a_level_change(void);
void test_drone_audio_shutdown_and_detach_release_the_voice(void);
void test_drone_audio_caps_the_number_of_drones(void);
void test_drone_audio_is_deterministic(void);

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

/* The humanoid robot thread. */
void test_anim_feet_stay_on_the_ground(void);
void test_anim_phase_follows_distance(void);
void test_anim_landing_compresses_and_recovers(void);
void test_anim_head_holds_level(void);
void test_anim_ramp_feet_follow_slope(void);
void test_anim_pose_is_deterministic(void);
void test_anim_joint_limits_hold_in_every_state(void);
void test_anim_fp_recoil_settles(void);
void test_anim_fp_hands_sit_in_front_of_the_eye(void);
void test_anim_planted_foot_stands_still(void);
void test_body_covers_every_bone(void);
void test_body_parts_are_sane(void);
void test_body_height_and_bulk(void);
void test_body_cannon_owns_the_silhouette(void);
void test_body_forearms_are_asymmetric(void);
void test_body_muzzles_clear_the_fists(void);
void test_body_build_is_deterministic(void);
void test_weapons_table_contract(void);
void test_weapons_arc_cadence_exact(void);
void test_weapons_overheat_lockout(void);
void test_weapons_energy_gate(void);
void test_weapons_cannon_deploy_charge_cycle(void);
void test_weapons_spread_cone_bounds(void);
void test_weapons_spread_blooms_and_settles(void);
void test_weapons_damage_falloff(void);
void test_weapons_hitscan_provider(void);
void test_weapons_recoil_spring(void);
void test_weapons_hit_feedback(void);
void test_weapons_determinism(void);
void test_weapons_edge_cases(void);
void test_rig_rest_table_matches_the_brief(void);
void test_rig_rest_positions_match_evaluate(void);
void test_rig_bone_lengths_survive_random_poses(void);
void test_rig_sockets_move_with_their_bone(void);
void test_rig_ik_reaches_sphere_sweep(void);
void test_rig_ik_single_target_and_elbow_direction(void);
void test_rig_ik_clamps_unreachable_and_survives_degenerates(void);
void test_rig_clamp_pose_limits(void);
void test_rig_contains_point_capsules(void);
void test_rig_evaluate_is_deterministic(void);
void test_rig_aim_splits_yaw_and_points_the_head(void);
void test_squad_capacity_and_slots(void);
void test_squad_count_by_kind(void);
void test_squad_nearest_honours_mask_and_range(void);
void test_squad_project_and_pick(void);
void test_squad_cycle_wraps_and_skips(void);
void test_viewport_init_is_first_person(void);
void test_viewport_enter_map_blends_ortho_mix(void);
void test_viewport_transition_path_is_seamless(void);
void test_viewport_select_unit_camera(void);
void test_viewport_select_refusals(void);
void test_viewport_unit_without_map_returns_to_first_person(void);
void test_viewport_stack_never_exceeds_limit(void);
void test_viewport_always_unwinds_to_first_person(void);
void test_viewport_zoom_clamps(void);
void test_viewport_map_camera_frames_the_robot(void);
void test_viewport_is_deterministic(void);
void test_hud_reset_clears_counts(void);
void test_hud_crosshair_gap_tracks_spread(void);
void test_hud_quad_capacity_is_enforced(void);
void test_hud_text_truncates_at_pool_limit(void);
void test_hud_text_pool_stays_inside_its_bounds(void);
void test_hud_map_draws_one_group_per_marker(void);
void test_hud_flash_changes_reticle_and_decays(void);
void test_hud_map_open_hides_weapon_readout(void);
void test_hud_weapon_bars_are_real_fractions(void);
void test_hud_status_reads_battery_and_speed(void);
void test_hud_build_is_deterministic(void);
void test_hud_reticle_tracks_spread(void);
void test_input_defaults_bind_every_action(void);
void test_input_edges_across_press_hold_release(void);
void test_input_held_key_never_repeats_pressed(void);
void test_input_shift_tab_cycles_backwards(void);
void test_input_rebind_takes_effect(void);
void test_input_unbound_action_never_fires(void);
void test_input_trigger_mask_matches_fire_buttons(void);
void test_input_axes_look_and_wheel_pass_through(void);
void test_input_is_a_pure_function_of_the_frames(void);
void test_robot_input_reads_the_engine_snapshot(void);
void test_audio_steps_are_one_event_per_arrival(void);
void test_audio_silent_when_nothing_changes(void);
void test_audio_one_fire_event_per_shot(void);
void test_audio_cannon_deploy_and_charge_once(void);
void test_audio_mode_switch_clicks_once(void);
void test_audio_patches_are_ordered_and_sane(void);
void test_view_binding_first_person_is_robot(void);
void test_view_binding_map_and_unit_switch(void);
void test_view_binding_unregistered_view_is_refused(void);
void test_view_binding_render_matrix_matches_the_view(void);

#endif
