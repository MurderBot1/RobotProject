#include "update_logic.h"

#include <string.h>

static int lower(int c)
{
	if (c >= 'A' && c <= 'Z') {
		return c - 'A' + 'a';
	}
	return c;
}

static bool equals_ignore_case(const char *lhs, const char *rhs)
{
	while (*lhs && *rhs) {
		if (lower((unsigned char)*lhs) != lower((unsigned char)*rhs)) {
			return false;
		}
		lhs++;
		rhs++;
	}
	return *lhs == '\0' && *rhs == '\0';
}

static bool ends_with_ignore_case(const char *text, const char *suffix)
{
	size_t text_length = strlen(text);
	size_t suffix_length = strlen(suffix);

	if (suffix_length > text_length) {
		return false;
	}
	return equals_ignore_case(text + text_length - suffix_length, suffix);
}

rg_update_decision rg_update_decide(const char *current_version, const char *latest_tag,
				    rg_version *latest_out)
{
	rg_version current;
	rg_version latest;

	if (!rg_version_parse(current_version, &current)) {
		return RG_UPDATE_INDETERMINATE;
	}
	if (!rg_version_parse(latest_tag, &latest)) {
		return RG_UPDATE_INDETERMINATE;
	}

	if (latest_out) {
		*latest_out = latest;
	}

	return rg_version_compare(latest, current) > 0 ? RG_UPDATE_AVAILABLE : RG_UPDATE_UP_TO_DATE;
}

bool rg_update_payload_matches_version(const char *payload, size_t length, const char *version)
{
	size_t version_length;

	if (!payload || !version) {
		return false;
	}

	version_length = strlen(version);
	if (version_length == 0 || version_length > length) {
		return false;
	}

	for (size_t i = 0; i + version_length <= length; i++) {
		if (memcmp(payload + i, version, version_length) == 0) {
			return true;
		}
	}

	return false;
}

int rg_update_select_asset(const char *const *names, size_t count)
{
	int fallback = -1;

	if (!names) {
		return -1;
	}

	for (size_t i = 0; i < count; i++) {
		if (!names[i]) {
			continue;
		}
		if (equals_ignore_case(names[i], RG_ASSET_NAME)) {
			return (int)i;
		}
		if (fallback < 0 && ends_with_ignore_case(names[i], ".exe")) {
			fallback = (int)i;
		}
	}

	return fallback;
}
