#ifndef RG_INPUT_H
#define RG_INPUT_H

/* Input: keyboard, mouse and XInput, polled once per frame.
 *
 * The app layer (src/win32) translates window messages and XInput state into
 * this snapshot; gameplay only ever reads the snapshot. That split is what keeps
 * input testable headless: rg_input_* functions are pure state, no window.
 *
 * Key codes are Win32 virtual-key codes (VK_*) so there is no translation table
 * to keep in sync. Mouse deltas are in pixels of client area, accumulated between
 * frames.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"

#define RG_INPUT_MAX_KEYS 256
#define RG_INPUT_MAX_PADS 4
#define RG_INPUT_MAX_BUTTONS 16

enum {
	RG_MOUSE_LEFT = 0,
	RG_MOUSE_RIGHT = 1,
	RG_MOUSE_MIDDLE = 2,
	RG_MOUSE_X1 = 3,
	RG_MOUSE_X2 = 4,
	RG_MOUSE_BUTTON_COUNT = 5
};

enum {
	RG_PAD_A = 0,
	RG_PAD_B,
	RG_PAD_X,
	RG_PAD_Y,
	RG_PAD_LEFT_BUMPER,
	RG_PAD_RIGHT_BUMPER,
	RG_PAD_BACK,
	RG_PAD_START,
	RG_PAD_LEFT_STICK,
	RG_PAD_RIGHT_STICK,
	RG_PAD_DPAD_UP,
	RG_PAD_DPAD_DOWN,
	RG_PAD_DPAD_LEFT,
	RG_PAD_DPAD_RIGHT,
	RG_PAD_BUTTON_COUNT
};

typedef struct {
	bool connected;
	/* Sticks and triggers are already dead-zoned and normalized to [-1, 1]. */
	rg_vec2 left_stick;
	rg_vec2 right_stick;
	float left_trigger;
	float right_trigger;
	bool down[RG_PAD_BUTTON_COUNT];
	bool pressed[RG_PAD_BUTTON_COUNT];
	bool released[RG_PAD_BUTTON_COUNT];
} rg_gamepad;

typedef struct {
	bool down[RG_INPUT_MAX_KEYS];
	bool pressed[RG_INPUT_MAX_KEYS];
	bool released[RG_INPUT_MAX_KEYS];

	bool mouse_down[RG_MOUSE_BUTTON_COUNT];
	bool mouse_pressed[RG_MOUSE_BUTTON_COUNT];
	bool mouse_released[RG_MOUSE_BUTTON_COUNT];
	float mouse_dx;
	float mouse_dy;
	float wheel;
	int32_t mouse_x;
	int32_t mouse_y;
	bool mouse_in_window;
	bool mouse_captured;

	rg_gamepad pads[RG_INPUT_MAX_PADS];
	uint32_t pad_count;

	/* Text typed this frame, for the console and debug fields. */
	char text[32];
	uint32_t text_length;

	/* Absolute time since start, for hold/repeat logic. */
	double time;
} rg_input;

/* Clears per-frame deltas; keeps held state. Call once per frame, before polling. */
void rg_input_begin_frame(rg_input *input, double time);
void rg_input_end_frame(rg_input *input);

/* Event feed, called by the window procedure. */
void rg_input_key(rg_input *input, uint32_t vk, bool down);
void rg_input_char(rg_input *input, char character);
void rg_input_mouse_button(rg_input *input, uint32_t button, bool down);
void rg_input_mouse_move(rg_input *input, int32_t x, int32_t y, bool relative);
void rg_input_mouse_wheel(rg_input *input, float delta);
void rg_input_mouse_leave(rg_input *input);

/* Snapshot of one XInput controller; the pad thread in src/win32 calls this. */
typedef struct {
	bool connected;
	float left_x, left_y;
	float right_x, right_y;
	float left_trigger, right_trigger;
	uint16_t buttons;
} rg_pad_state;

void rg_input_set_pad(rg_input *input, uint32_t index, const rg_pad_state *state);

bool rg_input_down(const rg_input *input, uint32_t vk);
bool rg_input_pressed(const rg_input *input, uint32_t vk);
bool rg_input_released(const rg_input *input, uint32_t vk);
float rg_input_axis(const rg_input *input, uint32_t negative_vk, uint32_t positive_vk);
float rg_input_mouse_down(const rg_input *input, uint32_t button);

/* Look delta in degrees for a mouse-driven camera: sensitivity is deg/pixel. */
rg_vec2 rg_input_look_delta(const rg_input *input, float sensitivity, bool invert_y);
/* Radial dead zone applied to a stick, preserving direction and rescaling the
   remaining range to 0..1. */
rg_vec2 rg_input_deadzone(rg_vec2 stick, float deadzone);

#endif
