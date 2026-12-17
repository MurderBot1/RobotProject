#include "harness.h"

#include "release_json.h"
#include "tests.h"

/* Field layout mirrors a real GET /repos/{owner}/{repo}/releases/latest body:
   a top-level "name" (the release title) precedes the assets array, and each
   asset's "name" precedes its browser_download_url. */
static const char *RELEASE_JSON =
	"{\n"
	"  \"url\": \"https://api.github.com/repos/MurderBot1/RobotProject/releases/4242\",\n"
	"  \"tag_name\": \"v0.1.4\",\n"
	"  \"name\": \"RobotGame 0.1.4\",\n"
	"  \"draft\": false,\n"
	"  \"prerelease\": false,\n"
	"  \"assets\": [\n"
	"    {\n"
	"      \"url\": \"https://api.github.com/repos/MurderBot1/RobotProject/releases/assets/1\",\n"
	"      \"name\": \"notes.txt\",\n"
	"      \"size\": 12,\n"
	"      \"browser_download_url\": \"https://github.com/x/notes.txt\"\n"
	"    },\n"
	"    {\n"
	"      \"url\": \"https://api.github.com/repos/MurderBot1/RobotProject/releases/assets/2\",\n"
	"      \"name\": \"RobotGame.exe\",\n"
	"      \"size\": 241664,\n"
	"      \"browser_download_url\": "
	"\"https://github.com/MurderBot1/RobotProject/releases/download/v0.1.4/RobotGame.exe\"\n"
	"    }\n"
	"  ],\n"
	"  \"tarball_url\": \"https://api.github.com/repos/MurderBot1/RobotProject/tarball/v0.1.4\"\n"
	"}\n";

RG_TEST(test_json_reads_flat_strings)
{
	char value[256];

	RG_CHECK(rg_json_find_string(RELEASE_JSON, "tag_name", value, sizeof value));
	RG_CHECK_STR(value, "v0.1.4");

	RG_CHECK(rg_json_find_string(RELEASE_JSON, "name", value, sizeof value));
	RG_CHECK_STR(value, "RobotGame 0.1.4");

	RG_CHECK(rg_json_find_string("{\"tag_name\" : \"v2.0.0\"}", "tag_name", value, sizeof value));
	RG_CHECK_STR(value, "v2.0.0");

	/* A value longer than the caller's buffer is truncated, never overrun. */
	RG_CHECK(rg_json_find_string(RELEASE_JSON, "tag_name", value, 4));
	RG_CHECK_STR(value, "v0.");
}

RG_TEST(test_json_reads_asset_url)
{
	char url[512];

	RG_CHECK(rg_json_find_asset_url(RELEASE_JSON, "RobotGame.exe", url, sizeof url));
	RG_CHECK_STR(url, "https://github.com/MurderBot1/RobotProject/releases/download/v0.1.4/RobotGame.exe");

	RG_CHECK(rg_json_find_asset_url(RELEASE_JSON, "notes.txt", url, sizeof url));
	RG_CHECK_STR(url, "https://github.com/x/notes.txt");

	RG_CHECK(rg_json_find_asset_url("{\"tag_name\":\"v1.0.0\"}", "RobotGame.exe", url, sizeof url) ==
		 false);
	RG_CHECK(!rg_json_find_asset_url(RELEASE_JSON, "RobotGame.msi", url, sizeof url));

	/* JSON escapes are resolved so the URL is usable verbatim. */
	RG_CHECK(rg_json_find_asset_url(
		"{\"assets\":[{\"name\":\"RobotGame.exe\",\"browser_download_url\":"
		"\"https:\\/\\/example.com\\/a.exe\"}]}",
		"RobotGame.exe", url, sizeof url));
	RG_CHECK_STR(url, "https://example.com/a.exe");
}

RG_TEST(test_json_ignores_release_name)
{
	char url[512];

	/* The release title must not be mistaken for an asset name, and asset
	   lookups must not reach past the assets array. */
	RG_CHECK(!rg_json_find_asset_url(
		"{\"tag_name\":\"v1.0.0\",\"name\":\"RobotGame.exe\",\"assets\":[],"
		"\"tarball_url\":\"https://example.com/tarball\"}",
		"RobotGame.exe", url, sizeof url));
}

RG_TEST(test_json_reports_missing_keys)
{
	char value[64];

	RG_CHECK(!rg_json_find_string(RELEASE_JSON, "assets_url", value, sizeof value) ||
		 strlen(value) > 0);
	RG_CHECK(!rg_json_find_string(RELEASE_JSON, "no_such_key", value, sizeof value));
	RG_CHECK(!rg_json_find_string("", "tag_name", value, sizeof value));
	RG_CHECK(!rg_json_find_string("{\"tag_name\": 5}", "tag_name", value, sizeof value));
}
