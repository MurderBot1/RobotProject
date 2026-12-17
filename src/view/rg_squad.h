#ifndef RG_VIEW_SQUAD_H
#define RG_VIEW_SQUAD_H

/* The player robot's squad, as one read model: every drone, rover and scientist
 * the robot can see on the map, plus the camera to switch into.
 *
 * This is the only contract between the robot's map view and the drone, rover
 * and alien threads. They own their simulation and write a small snapshot here
 * once per tick; the map reads it and never touches their internals.
 *
 * Contract
 *  - Fixed capacity, preallocated, no allocation at runtime. Slot indices are
 *    stable until removed; a removed index is never handed out twice without the
 *    generation changing, so `rg_squad_get` after removal returns NULL.
 *  - Main thread only: the drone and rover threads write from the tick that runs
 *    on the main thread. Nothing here is thread-safe by design.
 *  - The map view uses `camera_*` for anything it switches into; a unit without a
 *    registered camera cannot be selected.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_mem.h"
#include "rg_math.h"

#define RG_SQUAD_CAPACITY 32
#define RG_SQUAD_INDEX_NONE 0xFFFFFFFFu

typedef enum {
	RG_SQUAD_DRONE = 0,
	RG_SQUAD_ROVER = 1,
	RG_SQUAD_SCIENTIST = 2,
	RG_SQUAD_KIND_COUNT = 3,
} rg_squad_kind;

enum {
	RG_SQUAD_FLAG_SCANNER = 1u << 0,
	RG_SQUAD_FLAG_TURRET = 1u << 1,
	RG_SQUAD_FLAG_ALERT = 1u << 2,
	RG_SQUAD_FLAG_DOCKED = 1u << 3,
	RG_SQUAD_FLAG_BUSY = 1u << 4,
	RG_SQUAD_FLAG_DAMAGED = 1u << 5,
};

typedef struct {
	rg_squad_kind kind;
	rg_vec3 position;
	/* Facing yaw, radians, 0 = -Z. */
	float heading;
	/* 0..1 charge of whatever the unit runs on. */
	float battery;
	uint32_t flags;
	/* Short label the HUD draws in the marker, e.g. "D2" or "R1". Owned by the
	   writer and stable for the unit's life. */
	const char *label;
	/* Camera to switch into, owned by the unit's thread. `view` may be
	   RG_HANDLE_NONE for a unit that has never registered one. */
	rg_handle view;
	rg_vec3 camera_position;
	rg_quat camera_rotation;
	float camera_fov;
	/* Bumped by the writer when its content changes; the HUD uses it to avoid
	   rebuilding markers, and the tests use it to prove a write landed. */
	uint32_t revision;
} rg_squad_unit;

typedef struct {
	rg_squad_unit units[RG_SQUAD_CAPACITY];
	uint32_t generations[RG_SQUAD_CAPACITY];
	bool live[RG_SQUAD_CAPACITY];
	uint32_t count;
	uint32_t total_added;
} rg_squad;

void rg_squad_init(rg_squad *squad);

/* Adds a unit and returns its slot. Returns RG_SQUAD_INDEX_NONE when full. */
uint32_t rg_squad_add(rg_squad *squad, const rg_squad_unit *unit);

/* Overwrites a slot. Returns false for a stale index. */
bool rg_squad_set(rg_squad *squad, uint32_t index, const rg_squad_unit *unit);

/* Replacement for producers that update in place: returns the slot to write
   into, adding the unit when the slot is stale. */
uint32_t rg_squad_upsert(rg_squad *squad, uint32_t index, const rg_squad_unit *unit);

bool rg_squad_remove(rg_squad *squad, uint32_t index);

/* NULL for a stale index or a zeroed one. */
const rg_squad_unit *rg_squad_get(const rg_squad *squad, uint32_t index);

uint32_t rg_squad_generation(const rg_squad *squad, uint32_t index);
uint32_t rg_squad_count(const rg_squad *squad, rg_squad_kind kind);

/* Nearest unit of the given kind mask (bit per rg_squad_kind) within
   max_distance metres of `point`; RG_SQUAD_INDEX_NONE when none is close. */
uint32_t rg_squad_nearest(const rg_squad *squad, rg_vec3 point, uint32_t kind_mask,
			  float max_distance);

/* Maps a world point to pixels inside a viewport rectangle. False when the point
   is behind the camera. */
bool rg_squad_project(rg_mat4 view_projection, rg_vec2 viewport_size, rg_vec3 world,
		      rg_vec2 *out_pixels);

/* The unit whose marker is nearest the cursor within max_pixels, so clicking a
   marker selects it rather than whatever is closest in the world. Units whose
   camera is not registered are still drawn but cannot be picked. */
uint32_t rg_squad_pick(const rg_squad *squad, rg_mat4 view_projection, rg_vec2 viewport_size,
		       rg_vec2 cursor_pixels, float max_pixels, uint32_t kind_mask);

/* Next/previous unit of the kind mask, wrapping, skipping units with no camera.
   Starting from RG_SQUAD_INDEX_NONE, direction +1 starts at the lowest index. */
uint32_t rg_squad_cycle(const rg_squad *squad, uint32_t current, int direction,
			uint32_t kind_mask);

#endif
