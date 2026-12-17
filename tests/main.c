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
	RG_RUN(test_synth_oscillators);
	RG_RUN(test_synth_envelope);
	RG_RUN(test_mixer_sum);
	RG_RUN(test_mixer_limiter);
	RG_RUN(test_mixer_pan);
	RG_RUN(test_mixer_distance);
	RG_RUN(test_mixer_doppler);
	RG_RUN(test_mixer_voice_lifetime);
	/* Flight model: hover, climb, tilt, modules, wind, determinism */
	RG_RUN(test_drone_hover_holds_altitude);
	RG_RUN(test_drone_climbs_and_descends);
	RG_RUN(test_drone_tilt_translates);
	RG_RUN(test_drone_modules_change_mass_and_handling);
	RG_RUN(test_drone_yaw_follows_the_stick);
	RG_RUN(test_drone_wind_changes_ground_speed);
	RG_RUN(test_drone_freefall_is_finite);
	RG_RUN(test_drone_replay_is_deterministic);
	RG_RUN(test_drone_input_gate_and_trim);
	RG_RUN(test_drone_stick_response_is_heading_independent);
	RG_RUN(test_drone_tilt_is_limited);
	RG_RUN(test_drone_top_speed_is_bounded);
	RG_RUN(test_drone_state_is_fully_deterministic);

	/* Four stabilised camera feeds */
	RG_RUN(test_drone_cameras_face_four_ways);
	RG_RUN(test_drone_camera_follows_the_airframe);
	RG_RUN(test_drone_camera_stays_level_in_a_gust);
	RG_RUN(test_drone_camera_locked_mode_is_rigid);
	RG_RUN(test_drone_camera_switching_is_a_view_switch);

	/* The four feeds as engine views */
	RG_RUN(test_drone_views_register_four_feeds);
	RG_RUN(test_drone_views_switch_is_a_view_switch);
	RG_RUN(test_drone_views_track_the_airframe);
	RG_RUN(test_drone_audio_level_tracks_rotor_speed);
	RG_RUN(test_drone_audio_is_silent_with_rotors_stopped);
	RG_RUN(test_drone_audio_speaks_when_the_rotors_spin);
	RG_RUN(test_drone_audio_gets_quieter_with_distance);
	RG_RUN(test_drone_audio_restarts_only_on_a_level_change);
	RG_RUN(test_drone_audio_shutdown_and_detach_release_the_voice);
	RG_RUN(test_drone_audio_caps_the_number_of_drones);
	RG_RUN(test_drone_audio_is_deterministic);

	/* Scanner and turret module states */
	RG_RUN(test_drone_module_states_are_four);
	RG_RUN(test_drone_scanner_sweeps_and_reports);
	RG_RUN(test_drone_scanner_respects_range_and_occlusion);
	RG_RUN(test_drone_scanner_reports_age);
	RG_RUN(test_drone_turret_aims_at_target);
	RG_RUN(test_drone_turret_respects_arcs);
	RG_RUN(test_drone_turret_fires_on_cadence);
	RG_RUN(test_drone_turret_recoil_moves_the_drone);
	RG_RUN(test_drone_turret_requires_module);
	RG_RUN(test_drone_turret_leads_a_moving_target);
	RG_RUN(test_drone_turret_ammunition_runs_out);

	/* Hold, orbit, follow, return */
	RG_RUN(test_drone_autopilot_holds_station);
	RG_RUN(test_drone_autopilot_converges_from_offset);
	RG_RUN(test_drone_autopilot_hold_is_stable_in_wind);
	RG_RUN(test_drone_autopilot_orbit_stays_on_the_circle);
	RG_RUN(test_drone_autopilot_follow_tracks_a_mover);
	RG_RUN(test_drone_autopilot_return_switches_to_hold);
	RG_RUN(test_drone_autopilot_yields_to_the_player);
	RG_RUN(test_drone_autopilot_holds_in_a_gusting_wind);
	RG_RUN(test_drone_autopilot_orbit_from_inside_the_circle);

	/* Procedural part list and thruster audio */
	RG_RUN(test_drone_geometry_module_states);
	RG_RUN(test_drone_geometry_reports_hardpoints);
	RG_RUN(test_drone_audio_rises_with_throttle);

	RG_RUN(test_anim_feet_stay_on_the_ground);
	RG_RUN(test_anim_phase_follows_distance);
	RG_RUN(test_anim_landing_compresses_and_recovers);
	RG_RUN(test_anim_head_holds_level);
	RG_RUN(test_anim_ramp_feet_follow_slope);
	RG_RUN(test_anim_pose_is_deterministic);
	RG_RUN(test_anim_joint_limits_hold_in_every_state);
	RG_RUN(test_anim_fp_recoil_settles);
	RG_RUN(test_anim_fp_hands_sit_in_front_of_the_eye);
	RG_RUN(test_anim_planted_foot_stands_still);
	RG_RUN(test_body_covers_every_bone);
	RG_RUN(test_body_parts_are_sane);
	RG_RUN(test_body_height_and_bulk);
	RG_RUN(test_body_cannon_owns_the_silhouette);
	RG_RUN(test_body_forearms_are_asymmetric);
	RG_RUN(test_body_muzzles_clear_the_fists);
	RG_RUN(test_body_build_is_deterministic);
	RG_RUN(test_weapons_table_contract);
	RG_RUN(test_weapons_arc_cadence_exact);
	RG_RUN(test_weapons_overheat_lockout);
	RG_RUN(test_weapons_energy_gate);
	RG_RUN(test_weapons_cannon_deploy_charge_cycle);
	RG_RUN(test_weapons_spread_cone_bounds);
	RG_RUN(test_weapons_spread_blooms_and_settles);
	RG_RUN(test_weapons_damage_falloff);
	RG_RUN(test_weapons_hitscan_provider);
	RG_RUN(test_weapons_recoil_spring);
	RG_RUN(test_weapons_hit_feedback);
	RG_RUN(test_weapons_determinism);
	RG_RUN(test_weapons_edge_cases);
	RG_RUN(test_rig_rest_table_matches_the_brief);
	RG_RUN(test_rig_rest_positions_match_evaluate);
	RG_RUN(test_rig_bone_lengths_survive_random_poses);
	RG_RUN(test_rig_sockets_move_with_their_bone);
	RG_RUN(test_rig_ik_reaches_sphere_sweep);
	RG_RUN(test_rig_ik_single_target_and_elbow_direction);
	RG_RUN(test_rig_ik_clamps_unreachable_and_survives_degenerates);
	RG_RUN(test_rig_clamp_pose_limits);
	RG_RUN(test_rig_contains_point_capsules);
	RG_RUN(test_rig_evaluate_is_deterministic);
	RG_RUN(test_rig_aim_splits_yaw_and_points_the_head);
	RG_RUN(test_squad_capacity_and_slots);
	RG_RUN(test_squad_count_by_kind);
	RG_RUN(test_squad_nearest_honours_mask_and_range);
	RG_RUN(test_squad_project_and_pick);
	RG_RUN(test_squad_cycle_wraps_and_skips);
	RG_RUN(test_viewport_init_is_first_person);
	RG_RUN(test_viewport_enter_map_blends_ortho_mix);
	RG_RUN(test_viewport_transition_path_is_seamless);
	RG_RUN(test_viewport_select_unit_camera);
	RG_RUN(test_viewport_select_refusals);
	RG_RUN(test_viewport_unit_without_map_returns_to_first_person);
	RG_RUN(test_viewport_stack_never_exceeds_limit);
	RG_RUN(test_viewport_always_unwinds_to_first_person);
	RG_RUN(test_viewport_zoom_clamps);
	RG_RUN(test_viewport_map_camera_frames_the_robot);
	RG_RUN(test_viewport_is_deterministic);
	RG_RUN(test_hud_reset_clears_counts);
	RG_RUN(test_hud_crosshair_gap_tracks_spread);
	RG_RUN(test_hud_quad_capacity_is_enforced);
	RG_RUN(test_hud_text_truncates_at_pool_limit);
	RG_RUN(test_hud_text_pool_stays_inside_its_bounds);
	RG_RUN(test_hud_map_draws_one_group_per_marker);
	RG_RUN(test_hud_flash_changes_reticle_and_decays);
	RG_RUN(test_hud_map_open_hides_weapon_readout);
	RG_RUN(test_hud_weapon_bars_are_real_fractions);
	RG_RUN(test_hud_status_reads_battery_and_speed);
	RG_RUN(test_hud_build_is_deterministic);
	RG_RUN(test_hud_reticle_tracks_spread);
	RG_RUN(test_input_defaults_bind_every_action);
	RG_RUN(test_input_edges_across_press_hold_release);
	RG_RUN(test_input_held_key_never_repeats_pressed);
	RG_RUN(test_input_shift_tab_cycles_backwards);
	RG_RUN(test_input_rebind_takes_effect);
	RG_RUN(test_input_unbound_action_never_fires);
	RG_RUN(test_input_trigger_mask_matches_fire_buttons);
	RG_RUN(test_input_axes_look_and_wheel_pass_through);
	RG_RUN(test_input_is_a_pure_function_of_the_frames);
	RG_RUN(test_robot_input_reads_the_engine_snapshot);
	RG_RUN(test_audio_steps_are_one_event_per_arrival);
	RG_RUN(test_audio_silent_when_nothing_changes);
	RG_RUN(test_audio_one_fire_event_per_shot);
	RG_RUN(test_audio_cannon_deploy_and_charge_once);
	RG_RUN(test_audio_mode_switch_clicks_once);
	RG_RUN(test_audio_patches_are_ordered_and_sane);
	RG_RUN(test_view_binding_first_person_is_robot);
	RG_RUN(test_view_binding_map_and_unit_switch);
	RG_RUN(test_view_binding_unregistered_view_is_refused);
	RG_RUN(test_view_binding_render_matrix_matches_the_view);

	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
