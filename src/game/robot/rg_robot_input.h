#ifndef RG_GAME_ROBOT_INPUT_H
#define RG_GAME_ROBOT_INPUT_H

/* The robot's bindings: raw device state in, gameplay commands out.
 *
 * The robot never sees a Win32 message. The app's input adapter fills
 * `rg_robot_raw_input` from the engine's per-frame input snapshot and this module
 * turns it into edge-detected commands, so bindings, rebinding and the whole
 * command set are testable headless with synthetic frames.
 *
 * Contract
 *  - Pure function of (raw, bindings, previous raw). No allocation, no device.
 *  - Every action has two key slots, so a default binding never prevents the
 *    player from using their own.
 *  - Edge detection compares against the caller's previous raw frame, so a held
 *    key produces `pressed` exactly once even if a tick is missed.
 *  - Virtual-key codes are Win32's; the tests use the same constants.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_input.h"
#include "rg_math.h"

typedef enum {
	RG_ROBOT_BUTTON_FIRE_PRIMARY = 0, /* left hand */
	RG_ROBOT_BUTTON_FIRE_SECONDARY,   /* right hand */
	RG_ROBOT_BUTTON_FIRE_CANNON,      /* back cannon */
	RG_ROBOT_BUTTON_JUMP,
	RG_ROBOT_BUTTON_CROUCH,
	RG_ROBOT_BUTTON_SPRINT,
	RG_ROBOT_BUTTON_INTERACT,
	RG_ROBOT_BUTTON_MAP,
	RG_ROBOT_BUTTON_CONFIRM,
	RG_ROBOT_BUTTON_BACK,
	RG_ROBOT_BUTTON_NEXT,
	RG_ROBOT_BUTTON_PREVIOUS,
	RG_ROBOT_BUTTON_WEAPON_NEXT,
	RG_ROBOT_BUTTON_WEAPON_PREVIOUS,
	RG_ROBOT_BUTTON_COUNT,
} rg_robot_button;

#define RG_ROBOT_KEYS 256

typedef struct {
	/* Held keys this tick, one bit per virtual key, and the same for the tick
	   before, which is what edge detection reads. */
	uint64_t down[4];
	uint64_t previous[4];
	/* Movement axes, -1..1, already deadzoned and rescaled by the adapter. */
	float move_x;
	float move_y;
	/* Look delta for this tick, radians. */
	float look_x;
	float look_y;
	/* Wheel notches this tick, positive away from the player. */
	float wheel;
} rg_robot_raw_input;

typedef struct {
	/* Two virtual keys per action; 0 leaves the slot unbound. The second slot of
	   a mouse button is normally a keyboard alternative. */
	uint16_t keys[RG_ROBOT_BUTTON_COUNT][2];
	/* Virtual key that must be held for the action to fire; 0 means the action
	   needs no modifier. This is what makes Tab and Shift+Tab distinct actions.
	   An unmodified action is suppressed while a modified action sharing one of
	   its keys has its modifier held, so Tab alone never fires "previous". */
	uint16_t modifier[RG_ROBOT_BUTTON_COUNT];
} rg_robot_bindings;

typedef struct {
	float move_x;
	float move_y;
	float look_x;
	float look_y;
	float wheel;
	uint32_t held;    /* bit per rg_robot_button */
	uint32_t pressed; /* bit per rg_robot_button, this tick only */
	uint32_t released;
} rg_robot_commands;

/* WASD and mouse, plus M for the map, Tab to cycle squad units, Esc to back out. */
rg_robot_bindings rg_robot_bindings_default(void);

void rg_robot_input_map(const rg_robot_raw_input *raw, const rg_robot_bindings *bindings,
			rg_robot_commands *out);

/* Fills the raw frame from the engine's per-frame input snapshot: key bits, the
   edges the snapshot already computed, the dead-zoned gamepad axes and the mouse
   delta converted to radians by `sensitivity`. This is the one adapter between
   the engine's input layer and the robot's bindings, and it is the only reason
   the raw struct exists: the mapping above stays testable without a window. */
void rg_robot_input_from_snapshot(const rg_input *snapshot, float look_sensitivity,
				  rg_robot_raw_input *out);

/* True when the action is held this tick. */
bool rg_robot_command_held(const rg_robot_commands *commands, rg_robot_button button);
bool rg_robot_command_pressed(const rg_robot_commands *commands, rg_robot_button button);
bool rg_robot_command_released(const rg_robot_commands *commands, rg_robot_button button);

/* Trigger bitmask the weapons step expects, built from the held commands. */
uint32_t rg_robot_command_trigger_mask(const rg_robot_commands *commands);

#endif
