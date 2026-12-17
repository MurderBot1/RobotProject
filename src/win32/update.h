#ifndef RG_WIN32_UPDATE_H
#define RG_WIN32_UPDATE_H

#include <stdbool.h>

typedef enum {
	RG_UPDATE_RESULT_NOTHING = 0, /* up to date, or the check could not run */
	RG_UPDATE_RESULT_APPLIED,     /* new binary swapped in and relaunched */
	RG_UPDATE_RESULT_FAILED       /* a newer release exists but could not be used */
} rg_update_result;

/* Queries the latest GitHub release, and when it is newer than the baked-in
   version downloads it, swaps the running binary aside, and relaunches.
   headless is propagated to the relaunched process so an update chain started
   with --update-only never opens a window. */
rg_update_result rg_update_run(bool headless);

/* Deletes the renamed-aside binaries a previous update left behind (and any
   partial download), on the assumption that a running image cannot be removed
   but its successor can. */
void rg_update_cleanup_leftovers(void);

#endif
