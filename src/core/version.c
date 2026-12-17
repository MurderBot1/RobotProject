#include "version.h"

#include <stdio.h>

static bool is_digit(char c)
{
	return c >= '0' && c <= '9';
}

static bool is_space(char c)
{
	return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

static void skip_spaces(const char **cursor)
{
	while (is_space(**cursor)) {
		(*cursor)++;
	}
}

static bool parse_number(const char **cursor, int *out)
{
	const char *p = *cursor;
	int value = 0;
	int digits = 0;

	while (is_digit(*p)) {
		if (value > 1000000) {
			return false;
		}
		value = value * 10 + (*p - '0');
		p++;
		digits++;
	}

	if (digits == 0) {
		return false;
	}

	*out = value;
	*cursor = p;
	return true;
}

bool rg_version_parse(const char *text, rg_version *out)
{
	rg_version parsed = { 0, 0, 0 };
	const char *p = text;

	if (!text || !out) {
		return false;
	}

	skip_spaces(&p);
	if (*p == 'v' || *p == 'V') {
		p++;
	}

	if (!parse_number(&p, &parsed.major)) {
		return false;
	}
	if (*p != '.') {
		return false;
	}
	p++;
	if (!parse_number(&p, &parsed.minor)) {
		return false;
	}
	if (*p != '.') {
		return false;
	}
	p++;
	if (!parse_number(&p, &parsed.patch)) {
		return false;
	}

	if (*p == '-' || *p == '+') {
		while (*p && !is_space(*p)) {
			p++;
		}
	}

	skip_spaces(&p);
	if (*p != '\0') {
		return false;
	}

	*out = parsed;
	return true;
}

int rg_version_compare(rg_version lhs, rg_version rhs)
{
	if (lhs.major != rhs.major) {
		return lhs.major < rhs.major ? -1 : 1;
	}
	if (lhs.minor != rhs.minor) {
		return lhs.minor < rhs.minor ? -1 : 1;
	}
	if (lhs.patch != rhs.patch) {
		return lhs.patch < rhs.patch ? -1 : 1;
	}
	return 0;
}

size_t rg_version_format(rg_version version, char *buffer, size_t capacity)
{
	int written;

	if (!buffer || capacity == 0) {
		return 0;
	}

	written = snprintf(buffer, capacity, "%d.%d.%d", version.major, version.minor, version.patch);
	if (written < 0 || (size_t)written >= capacity) {
		buffer[0] = '\0';
		return 0;
	}
	return (size_t)written;
}

const char *rg_version_current(void)
{
	return APP_VERSION;
}
