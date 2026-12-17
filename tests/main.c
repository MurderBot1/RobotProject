#include "harness.h"

#include <stdio.h>

#include "tests.h"

rg_test_state rg_tests = { 0, 0, "", 0 };

int main(void)
{
	RG_RUN(test_rover_rests_without_jitter);
	RG_RUN(test_rover_ride_height_matches_static_load);
	RG_RUN(test_rover_friction_curve_peaks_and_decays);
	RG_RUN(test_rover_surface_ordering_and_slope);
	RG_RUN(test_rover_combined_force_respects_friction_circle);
	RG_RUN(test_rover_climbs_rock_slope);
	RG_RUN(test_rover_stalls_on_dust_slope);
	RG_RUN(test_rover_shifts_load_on_a_slope);
	RG_RUN(test_rover_transfers_weight_under_braking);
	RG_RUN(test_rover_does_not_sink_or_fly);
	RG_RUN(test_rover_absorbs_a_drop);
	RG_RUN(test_rover_spins_a_wheel_in_the_air);
	RG_RUN(test_rover_is_deterministic);
	RG_RUN(test_rover_bump_stop_arrests_a_hard_landing);
	RG_RUN(test_rover_steering_turns_the_way_it_is_asked);
	RG_RUN(test_rover_crab_steering_moves_sideways);
	RG_RUN(test_rover_reverses);
	RG_RUN(test_rover_handbrake_locks_the_rear_axle);
	RG_RUN(test_rover_traction_control_bounds_slip);
	RG_RUN(test_rover_survives_a_hostile_world);
	RG_RUN(test_rover_recovers_from_under_the_surface);
	RG_RUN(test_rover_cameras);
	RG_RUN(test_rover_view_registers_as_a_rover_view);
	RG_RUN(test_rover_view_driver_camera_sits_in_the_drivers_head);
	RG_RUN(test_rover_view_chase_sits_behind_and_above);
	RG_RUN(test_rover_view_activation_switches_control_and_the_listener);
	RG_RUN(test_rover_view_switching_modes_does_not_fly_the_camera);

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

	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
