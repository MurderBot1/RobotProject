#include "harness.h"

#include "tests.h"
#include "update_logic.h"
#include "version.h"

RG_TEST(test_update_decides_from_tag)
{
	rg_version latest;

	RG_CHECK_INT(rg_update_decide("0.1.0", "v0.1.0", &latest), RG_UPDATE_UP_TO_DATE);
	RG_CHECK_INT(rg_update_decide("0.1.0", "v0.1.1", &latest), RG_UPDATE_AVAILABLE);
	RG_CHECK_INT(latest.patch, 1);
	RG_CHECK_INT(rg_update_decide("0.1.3", "v0.2.0", &latest), RG_UPDATE_AVAILABLE);
	RG_CHECK_INT(rg_update_decide("1.0.0", "v0.9.9", &latest), RG_UPDATE_UP_TO_DATE);
	RG_CHECK_INT(rg_update_decide("0.1.0", "v0.1.0-rc1", &latest), RG_UPDATE_UP_TO_DATE);
	RG_CHECK_INT(rg_update_decide("0.1.0-dev", "v0.1.1", &latest), RG_UPDATE_AVAILABLE);
}

RG_TEST(test_update_reports_indeterminate)
{
	rg_version latest;

	RG_CHECK_INT(rg_update_decide("0.1.0", "nightly", &latest), RG_UPDATE_INDETERMINATE);
	RG_CHECK_INT(rg_update_decide("garbage", "v0.1.1", &latest), RG_UPDATE_INDETERMINATE);
	RG_CHECK_INT(rg_update_decide("0.1.0", "", &latest), RG_UPDATE_INDETERMINATE);
	RG_CHECK_INT(rg_update_decide(NULL, "v0.1.1", &latest), RG_UPDATE_INDETERMINATE);
}

RG_TEST(test_update_selects_the_published_asset)
{
	const char *with_exact[] = { "notes.txt", "RobotGame.exe", "RobotGame.exe.sig" };
	const char *with_case[] = { "notes.txt", "robotgame.EXE" };
	const char *fallback[] = { "notes.txt", "RobotGame.Debug.exe" };
	const char *none[] = { "notes.txt", "checksums.txt" };

	RG_CHECK_INT(rg_update_select_asset(with_exact, 3), 1);
	RG_CHECK_INT(rg_update_select_asset(with_case, 2), 1);
	RG_CHECK_INT(rg_update_select_asset(fallback, 2), 1);
	RG_CHECK_INT(rg_update_select_asset(none, 2), -1);
	RG_CHECK_INT(rg_update_select_asset(NULL, 0), -1);
	RG_CHECK_INT(rg_update_select_asset(with_exact, 0), -1);
}

RG_TEST(test_update_payload_version_check)
{
	/* Stand-in for a downloaded executable: the version string sits inside a
	   run of other bytes, as it does inside the real resource section. */
	static const char payload[] = "MZ-header ... RobotGame 0.1.1 ... trailer";
	size_t payload_length = strlen(payload);

	RG_CHECK(rg_update_payload_matches_version(payload, payload_length, "0.1.1"));
	RG_CHECK(!rg_update_payload_matches_version(payload, payload_length, "0.1.2"));
	RG_CHECK(!rg_update_payload_matches_version(payload, payload_length, "9.9.9"));

	/* The search stays inside the bytes actually downloaded. */
	RG_CHECK(!rg_update_payload_matches_version("0.1.1", 4, "0.1.1"));
	RG_CHECK(rg_update_payload_matches_version("0.1.1", 5, "0.1.1"));
	RG_CHECK(!rg_update_payload_matches_version(payload, payload_length, ""));
	RG_CHECK(!rg_update_payload_matches_version(payload, 0, "0.1.1"));

	RG_CHECK(!rg_update_payload_matches_version(NULL, payload_length, "0.1.1"));
	RG_CHECK(!rg_update_payload_matches_version(payload, payload_length, NULL));
}
