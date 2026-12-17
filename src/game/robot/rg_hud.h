#ifndef RG_GAME_ROBOT_HUD_H
#define RG_GAME_ROBOT_HUD_H

/* The robot's HUD: a per-frame draw list of rectangles and text, built headless.
 *
 * The renderer draws the list; it never decides layout. That split is what lets
 * the tests assert the reticle tells the truth about the weapon: the crosshair
 * gap is a function of the weapon's actual spread cone, and the heat ring is the
 * weapon's actual heat, not a guess.
 *
 * Contract
 *  - One list, reused every frame, no allocation. Reset, then build.
 *  - Text is copied into the list's own pool, so strings formatted this frame do
 *    not need to outlive it and no heap is touched.
 *  - Coordinates are pixels in the viewport the HUD is drawn into; the caller
 *    passes the size, so a map inset and a full-screen frame use the same code.
 *  - Pure: no device, no logging, deterministic for a given state.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_squad.h"
#include "rg_weapons.h"

#define RG_HUD_MAX_QUADS 1024
#define RG_HUD_MAX_TEXTS 96
#define RG_HUD_TEXT_POOL 1536
#define RG_HUD_MAX_MARKERS RG_SQUAD_CAPACITY

typedef struct {
	rg_vec2 min;
	rg_vec2 max;
	rg_vec4 color;
	/* 0 = solid fill. Values above zero are reserved for engine icons the
	   renderer may draw procedurally. */
	uint16_t icon;
} rg_hud_quad;

enum {
	RG_HUD_ALIGN_LEFT = 0,
	RG_HUD_ALIGN_CENTER = 1,
	RG_HUD_ALIGN_RIGHT = 2,
};

typedef struct {
	rg_vec2 position;
	float size; /* pixel height */
	rg_vec4 color;
	uint16_t align;
	uint16_t reserved;
	const char *text;
} rg_hud_text;

typedef struct {
	rg_hud_quad quads[RG_HUD_MAX_QUADS];
	rg_hud_text texts[RG_HUD_MAX_TEXTS];
	uint32_t quad_count;
	uint32_t text_count;
	char pool[RG_HUD_TEXT_POOL];
	uint32_t pool_used;
	bool overflow; /* set when anything had to be dropped */
} rg_hud_list;

/* Marker the map draws, already projected to pixels by the caller. */
typedef struct {
	rg_vec2 pixels;
	rg_squad_kind kind;
	uint32_t flags;
	float heading;
	float battery;
	const char *label;
	bool selected;
	/* True when the unit is outside the map rectangle: draw a clamped arrow
	   instead of a marker. */
	bool clamped;
} rg_hud_marker;

typedef struct {
	rg_vec2 pixels;
	/* Weapon presentation. */
	int weapon;                  /* 0 arc, 1 pulse, 2 cannon */
	float heat[RG_WEAPON_COUNT]; /* 0..1, per weapon; index by id */
	float energy[RG_WEAPON_COUNT];
	float spread; /* radians, the active weapon's live cone */
	float fov_y;  /* radians, vertical field of view the reticle is drawn for;
			 0 or less uses the module's default */
	float deploy;
	float charge; /* 0..1 while the cannon winds up */
	bool overheated;
	bool ready[RG_WEAPON_COUNT];

	/* Feedback. */
	float hit_flash;  /* 0..1, decays */
	float kill_flash; /* 0..1, decays */
	float damage;     /* 0..1, red vignette */
	float battery;    /* 0..1, the robot's own power cell */
	float speed;      /* m/s, for the speed readout */

	/* Map. */
	bool map_open;
	rg_vec2 map_pixels;
	float map_zoom;
	uint8_t markers_count;
	rg_hud_marker markers[RG_HUD_MAX_MARKERS];
	bool selecting; /* a selection is armed: draw the cursor reticle */

	/* Prompts. */
	const char *prompt;     /* may be NULL */
	const char *subtitle;   /* may be NULL */
	/* 0..1: how far a view transition has progressed, for a thin fade band. */
	float transition;
} rg_hud_state;

void rg_hud_reset(rg_hud_list *list);

/* Builds the whole frame: reticle, weapon readouts, status, map overlay. */
void rg_hud_build(rg_hud_list *list, const rg_hud_state *state);

/* Adds a rectangle; returns false when the list is full. */
bool rg_hud_quad_add(rg_hud_list *list, rg_vec2 min, rg_vec2 max, rg_vec4 color, uint16_t icon);

/* Copies `text` into the pool and adds a text run. Long strings are truncated,
   never overrun. Returns false when the list is full. */
bool rg_hud_text_add(rg_hud_list *list, const char *text, rg_vec2 position, float size,
		     rg_vec4 color, uint16_t align);

/* Crosshair gap in pixels for a spread cone of `spread` radians at the given
   vertical field of view: the number the reticle uses, exposed so the tests can
   assert it rather than trusting the drawing code. */
float rg_hud_crosshair_gap(float spread, float fov_y, float pixels_y);

/* The three weapon names, in rg_weapon_id order, for the readout and the tests. */
const char *rg_hud_weapon_name(int weapon);

#endif
