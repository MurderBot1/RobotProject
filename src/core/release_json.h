#ifndef RG_CORE_RELEASE_JSON_H
#define RG_CORE_RELEASE_JSON_H

#include <stdbool.h>
#include <stddef.h>

/* Scans GitHub's release payload for the handful of flat string fields the
   updater needs. This is deliberately not a general JSON parser: it walks
   "key": "value" pairs and ignores structure beyond the assets array. */

/* Reads the first "key": "value" pair in [json, end). Returns a pointer just
   past the value's closing quote, or NULL when the key is absent. */
const char *rg_json_find_string_from(const char *json, const char *end, const char *key, char *out,
				     size_t capacity);

/* Convenience wrapper over the whole string. */
bool rg_json_find_string(const char *json, const char *key, char *out, size_t capacity);

/* Finds browser_download_url for the asset named asset_name (case-insensitive),
   searching only inside the "assets" array. */
bool rg_json_find_asset_url(const char *json, const char *asset_name, char *out, size_t capacity);

#endif
