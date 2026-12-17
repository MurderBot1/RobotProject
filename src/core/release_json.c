#include "release_json.h"

#include <string.h>

static bool is_space(char c)
{
	return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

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

/* Reads a JSON string starting at *cursor (after whitespace/colon) and copies it
   into out, resolving the escapes that can appear in URLs and tags. */
static bool read_string(const char **cursor, char *out, size_t capacity)
{
	const char *p = *cursor;
	size_t written = 0;

	while (is_space(*p)) {
		p++;
	}
	if (*p != '"') {
		return false;
	}
	p++;

	while (*p && *p != '"') {
		char c = *p;

		if (c == '\\') {
			p++;
			switch (*p) {
			case 'n':
				c = '\n';
				break;
			case 'r':
				c = '\r';
				break;
			case 't':
				c = '\t';
				break;
			case 'u':
				/* No version string or asset name we care about is non-ASCII;
				   consume the escape so the scan stays in sync. */
				for (int i = 0; i < 4 && p[1]; i++) {
					p++;
				}
				c = '?';
				break;
			case '\0':
				return false;
			default:
				c = *p;
				break;
			}
		}

		if (out && written + 1 < capacity) {
			out[written++] = c;
		}
		p++;
	}

	if (*p != '"') {
		return false;
	}
	if (out && capacity > 0) {
		out[written] = '\0';
	}

	*cursor = p + 1;
	return true;
}

static bool key_matches(const char *p, const char *key)
{
	size_t length = strlen(key);

	if (p[0] != '"' || strncmp(p + 1, key, length) != 0 || p[1 + length] != '"') {
		return false;
	}

	p += length + 2;
	while (is_space(*p)) {
		p++;
	}
	return *p == ':';
}

const char *rg_json_find_string_from(const char *json, const char *end, const char *key, char *out,
				     size_t capacity)
{
	const char *p = json;
	const char *limit = end ? end : json + strlen(json);

	if (!json || !key) {
		return NULL;
	}

	for (; p < limit && *p; p++) {
		if (*p != '"' || !key_matches(p, key)) {
			continue;
		}

		p += strlen(key) + 2;
		while (is_space(*p)) {
			p++;
		}
		p++; /* ':' */

		if (read_string(&p, out, capacity)) {
			return p;
		}
	}

	return NULL;
}

bool rg_json_find_string(const char *json, const char *key, char *out, size_t capacity)
{
	return rg_json_find_string_from(json, NULL, key, out, capacity) != NULL;
}

bool rg_json_find_asset_url(const char *json, const char *asset_name, char *out, size_t capacity)
{
	const char *assets;
	const char *end;
	const char *p;
	char name[256];

	if (!json || !asset_name) {
		return false;
	}

	assets = strstr(json, "\"assets\"");
	if (!assets) {
		return false;
	}

	/* The release payload ends the asset array with a following top-level
	   object; bounding the scan keeps a missed name from matching a field
	   outside the array. */
	end = strstr(assets, "\"tarball_url\"");
	if (!end) {
		end = json + strlen(json);
	}

	p = assets;
	while ((p = rg_json_find_string_from(p, end, "name", name, sizeof name)) != NULL) {
		if (equals_ignore_case(name, asset_name)) {
			return rg_json_find_string_from(p, end, "browser_download_url", out, capacity) != NULL;
		}
	}

	return false;
}
