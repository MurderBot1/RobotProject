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

	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
