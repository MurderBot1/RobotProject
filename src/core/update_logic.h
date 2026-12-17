#ifndef RG_CORE_UPDATE_LOGIC_H
#define RG_CORE_UPDATE_LOGIC_H

#include <stdbool.h>
#include <stddef.h>

#include "version.h"

/* The asset name every release publishes, and what the updater looks for. */
#define RG_ASSET_NAME "RobotGame.exe"

typedef enum {
	RG_UPDATE_INDETERMINATE = 0, /* a version or tag could not be parsed */
	RG_UPDATE_UP_TO_DATE,
	RG_UPDATE_AVAILABLE
} rg_update_decision;

/* Compares the baked-in version against the tag of the latest release. */
rg_update_decision rg_update_decide(const char *current_version, const char *latest_tag,
				    rg_version *latest_out);

/* Picks the asset to download: exact RG_ASSET_NAME first, then any .exe.
   Returns the index, or -1 when there is no usable asset. */
int rg_update_select_asset(const char *const *names, size_t count);

#endif
