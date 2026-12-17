#ifndef RG_CORE_VERSION_H
#define RG_CORE_VERSION_H

#include <stdbool.h>
#include <stddef.h>

/* The version compiled into this binary, from the APP_VERSION define that
   premake5.lua fills in from ROBOTGAME_VERSION. */
#ifndef APP_VERSION
#define APP_VERSION "0.0.0-unknown"
#endif

typedef struct {
	int major;
	int minor;
	int patch;
} rg_version;

/* Parses "1.2.3", "v1.2.3", and release-tag style "v1.2.3-dev"/"1.2.3+sha".
   Requires all three numeric components; escapes must be nothing but whitespace
   after an optional metadata suffix. */
bool rg_version_parse(const char *text, rg_version *out);

/* -1, 0 or 1 for less-than, equal, greater-than. */
int rg_version_compare(rg_version lhs, rg_version rhs);

/* Writes "major.minor.patch". Returns the number of characters written, or 0
   when the buffer cannot hold the text. */
size_t rg_version_format(rg_version version, char *buffer, size_t capacity);

const char *rg_version_current(void);

#endif
