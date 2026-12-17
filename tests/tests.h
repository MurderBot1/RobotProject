#ifndef RG_TESTS_H
#define RG_TESTS_H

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

#endif
