#include "harness.h"

#include <string.h>

#include "tests.h"
#include "version.h"

RG_TEST(test_version_parses_release_tags)
{
	rg_version version;

	RG_CHECK(rg_version_parse("1.2.3", &version));
	RG_CHECK_INT(version.major, 1);
	RG_CHECK_INT(version.minor, 2);
	RG_CHECK_INT(version.patch, 3);

	RG_CHECK(rg_version_parse("v0.1.4", &version));
	RG_CHECK_INT(version.major, 0);
	RG_CHECK_INT(version.minor, 1);
	RG_CHECK_INT(version.patch, 4);

	RG_CHECK(rg_version_parse("V10.20.30", &version));
	RG_CHECK_INT(version.major, 10);
	RG_CHECK_INT(version.minor, 20);
	RG_CHECK_INT(version.patch, 30);

	RG_CHECK(rg_version_parse("0.1.0-dev", &version));
	RG_CHECK_INT(version.major, 0);
	RG_CHECK_INT(version.minor, 1);
	RG_CHECK_INT(version.patch, 0);

	RG_CHECK(rg_version_parse("v2.3.4+build.7", &version));
	RG_CHECK_INT(version.patch, 4);

	RG_CHECK(rg_version_parse("  3.4.5  ", &version));
	RG_CHECK_INT(version.major, 3);
	RG_CHECK_INT(version.patch, 5);
}

RG_TEST(test_version_rejects_malformed_text)
{
	rg_version version;

	RG_CHECK(!rg_version_parse("", &version));
	RG_CHECK(!rg_version_parse(NULL, &version));
	RG_CHECK(!rg_version_parse("1", &version));
	RG_CHECK(!rg_version_parse("1.2", &version));
	RG_CHECK(!rg_version_parse("1.2.3.4", &version));
	RG_CHECK(!rg_version_parse("a.b.c", &version));
	RG_CHECK(!rg_version_parse("latest", &version));
	RG_CHECK(!rg_version_parse("v", &version));
	RG_CHECK(!rg_version_parse("1.2.x", &version));
	RG_CHECK(!rg_version_parse("1.2.3 trailing", &version));
	RG_CHECK(!rg_version_parse("99999999.1.1", &version));
	RG_CHECK(!rg_version_parse("1.-2.3", &version));
}

RG_TEST(test_version_compares_and_orders)
{
	rg_version a;
	rg_version b;

	rg_version_parse("0.1.0", &a);
	rg_version_parse("0.1.0", &b);
	RG_CHECK_INT(rg_version_compare(a, b), 0);

	rg_version_parse("0.1.1", &b);
	RG_CHECK_INT(rg_version_compare(a, b), -1);
	RG_CHECK_INT(rg_version_compare(b, a), 1);

	rg_version_parse("0.2.0", &b);
	RG_CHECK_INT(rg_version_compare(a, b), -1);

	rg_version_parse("1.0.0", &b);
	RG_CHECK_INT(rg_version_compare(a, b), -1);

	rg_version_parse("0.0.9", &b);
	RG_CHECK_INT(rg_version_compare(a, b), 1);
}

RG_TEST(test_version_formats_round_trip)
{
	rg_version version;
	rg_version reparsed;
	char buffer[32];

	rg_version_parse("12.34.56", &version);
	RG_CHECK_INT(rg_version_format(version, buffer, sizeof buffer), 8);
	RG_CHECK_STR(buffer, "12.34.56");

	RG_CHECK(rg_version_parse(buffer, &reparsed));
	RG_CHECK_INT(rg_version_compare(version, reparsed), 0);

	RG_CHECK_INT(rg_version_format(version, buffer, 4), 0);
	RG_CHECK_STR(buffer, "");
}

RG_TEST(test_version_build_define_is_valid)
{
	rg_version version;

	/* Whatever ROBOTGAME_VERSION was set to, the binary must be able to reason
	   about its own version or the updater silently never fires. */
	RG_CHECK(rg_version_parse(rg_version_current(), &version));
	RG_CHECK(strlen(rg_version_current()) > 0);
}
