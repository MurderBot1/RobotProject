#include "rg_input.h"

#include <string.h>

/* Sticks and triggers are normalised once, where the pad snapshot arrives, so
   gameplay never sees raw hardware ranges. */
#define RG_PAD_STICK_DEADZONE 0.15f
#define RG_PAD_TRIGGER_BYTE 255.0f

/* XInput's button bits, transcribed rather than included so this file stays
   free of Windows headers and links into the headless tests unchanged. */
enum {
	RG_PAD_BIT_DPAD_UP = 0x0001,
	RG_PAD_BIT_DPAD_DOWN = 0x0002,
	RG_PAD_BIT_DPAD_LEFT = 0x0004,
	RG_PAD_BIT_DPAD_RIGHT = 0x0008,
	RG_PAD_BIT_START = 0x0010,
	RG_PAD_BIT_BACK = 0x0020,
	RG_PAD_BIT_LEFT_THUMB = 0x0040,
	RG_PAD_BIT_RIGHT_THUMB = 0x0080,
	RG_PAD_BIT_LEFT_SHOULDER = 0x0100,
	RG_PAD_BIT_RIGHT_SHOULDER = 0x0200,
	RG_PAD_BIT_A = 0x1000,
	RG_PAD_BIT_B = 0x2000,
	RG_PAD_BIT_X = 0x4000,
	RG_PAD_BIT_Y = 0x8000
};

static const uint16_t pad_button_bits[RG_PAD_BUTTON_COUNT] = {
	[RG_PAD_A] = RG_PAD_BIT_A,
	[RG_PAD_B] = RG_PAD_BIT_B,
	[RG_PAD_X] = RG_PAD_BIT_X,
	[RG_PAD_Y] = RG_PAD_BIT_Y,
	[RG_PAD_LEFT_BUMPER] = RG_PAD_BIT_LEFT_SHOULDER,
	[RG_PAD_RIGHT_BUMPER] = RG_PAD_BIT_RIGHT_SHOULDER,
	[RG_PAD_BACK] = RG_PAD_BIT_BACK,
	[RG_PAD_START] = RG_PAD_BIT_START,
	[RG_PAD_LEFT_STICK] = RG_PAD_BIT_LEFT_THUMB,
	[RG_PAD_RIGHT_STICK] = RG_PAD_BIT_RIGHT_THUMB,
	[RG_PAD_DPAD_UP] = RG_PAD_BIT_DPAD_UP,
	[RG_PAD_DPAD_DOWN] = RG_PAD_BIT_DPAD_DOWN,
	[RG_PAD_DPAD_LEFT] = RG_PAD_BIT_DPAD_LEFT,
	[RG_PAD_DPAD_RIGHT] = RG_PAD_BIT_DPAD_RIGHT
};

/* Triggers arrive as the raw 0..255 XInput byte; a caller that already scaled
   them to 0..1 passes through unchanged. */
static float pad_trigger(float raw)
{
	float value = raw;

	if (value > 1.0f) {
		value /= RG_PAD_TRIGGER_BYTE;
	}

	return rg_clamp01(value);
}

void rg_input_begin_frame(rg_input *input, double time)
{
	uint32_t i;

	if (!input) {
		return;
	}

	memset(input->pressed, 0, sizeof input->pressed);
	memset(input->released, 0, sizeof input->released);
	memset(input->mouse_pressed, 0, sizeof input->mouse_pressed);
	memset(input->mouse_released, 0, sizeof input->mouse_released);

	input->mouse_dx = 0.0f;
	input->mouse_dy = 0.0f;
	input->wheel = 0.0f;
	input->text_length = 0;
	input->text[0] = '\0';
	input->time = time;

	/* Held pad buttons survive so the next rg_input_set_pad derives its edges
	   from the state the previous frame ended with. */
	for (i = 0; i < RG_INPUT_MAX_PADS; i++) {
		memset(input->pads[i].pressed, 0, sizeof input->pads[i].pressed);
		memset(input->pads[i].released, 0, sizeof input->pads[i].released);
	}
}

void rg_input_end_frame(rg_input *input)
{
	/* The snapshot is complete once polling stops: nothing is deferred to the
	   end of the frame. The call exists so the app loop states its boundaries. */
	(void)input;
}

void rg_input_key(rg_input *input, uint32_t vk, bool down)
{
	if (!input || vk >= RG_INPUT_MAX_KEYS) {
		return;
	}

	if (down && !input->down[vk]) {
		input->pressed[vk] = true;
	} else if (!down && input->down[vk]) {
		input->released[vk] = true;
	}

	input->down[vk] = down;
}

void rg_input_char(rg_input *input, char character)
{
	if (!input || character == '\0' || input->text_length + 1u >= sizeof input->text) {
		return;
	}

	input->text[input->text_length++] = character;
	input->text[input->text_length] = '\0';
}

void rg_input_mouse_button(rg_input *input, uint32_t button, bool down)
{
	if (!input || button >= RG_MOUSE_BUTTON_COUNT) {
		return;
	}

	if (down && !input->mouse_down[button]) {
		input->mouse_pressed[button] = true;
	} else if (!down && input->mouse_down[button]) {
		input->mouse_released[button] = true;
	}

	input->mouse_down[button] = down;
}

void rg_input_mouse_move(rg_input *input, int32_t x, int32_t y, bool relative)
{
	if (!input) {
		return;
	}

	/* A relative move is motion, not presence: raw input samples carry no cursor
	   position, so the absolute fields stay as the window layer last reported
	   them. */
	if (relative) {
		input->mouse_dx += (float)x;
		input->mouse_dy += (float)y;
		return;
	}

	/* The first absolute position only establishes the cursor: treating it as a
	   delta from a stale origin would snap the view on focus. */
	if (input->mouse_in_window) {
		input->mouse_dx += (float)(x - input->mouse_x);
		input->mouse_dy += (float)(y - input->mouse_y);
	}

	input->mouse_x = x;
	input->mouse_y = y;
	input->mouse_in_window = true;
}

void rg_input_mouse_wheel(rg_input *input, float delta)
{
	if (!input) {
		return;
	}

	input->wheel += delta;
}

void rg_input_mouse_leave(rg_input *input)
{
	uint32_t i;

	if (!input) {
		return;
	}

	input->mouse_in_window = false;

	/* A button released outside the window never sends its WM_*BUTTONUP here;
	   clearing them keeps a captured drag from sticking across focus changes. */
	for (i = 0; i < RG_MOUSE_BUTTON_COUNT; i++) {
		if (input->mouse_down[i]) {
			input->mouse_down[i] = false;
			input->mouse_released[i] = true;
		}
	}
}

void rg_input_set_pad(rg_input *input, uint32_t index, const rg_pad_state *state)
{
	rg_gamepad *pad;
	uint32_t i;

	if (!input || !state || index >= RG_INPUT_MAX_PADS) {
		return;
	}

	pad = &input->pads[index];
	if (index + 1u > input->pad_count) {
		input->pad_count = index + 1u;
	}

	if (!state->connected) {
		/* Unplugging drops the held buttons too, so nothing sticks down. */
		memset(pad, 0, sizeof *pad);
		return;
	}

	pad->connected = true;
	pad->left_stick = rg_input_deadzone(rg_v2(state->left_x, state->left_y), RG_PAD_STICK_DEADZONE);
	pad->right_stick =
		rg_input_deadzone(rg_v2(state->right_x, state->right_y), RG_PAD_STICK_DEADZONE);
	pad->left_trigger = pad_trigger(state->left_trigger);
	pad->right_trigger = pad_trigger(state->right_trigger);

	for (i = 0; i < RG_PAD_BUTTON_COUNT; i++) {
		bool down = (state->buttons & pad_button_bits[i]) != 0;

		pad->pressed[i] = down && !pad->down[i];
		pad->released[i] = !down && pad->down[i];
		pad->down[i] = down;
	}
}

bool rg_input_down(const rg_input *input, uint32_t vk)
{
	return input && vk < RG_INPUT_MAX_KEYS && input->down[vk];
}

bool rg_input_pressed(const rg_input *input, uint32_t vk)
{
	return input && vk < RG_INPUT_MAX_KEYS && input->pressed[vk];
}

bool rg_input_released(const rg_input *input, uint32_t vk)
{
	return input && vk < RG_INPUT_MAX_KEYS && input->released[vk];
}

float rg_input_axis(const rg_input *input, uint32_t negative_vk, uint32_t positive_vk)
{
	float axis = 0.0f;

	if (rg_input_down(input, negative_vk)) {
		axis -= 1.0f;
	}
	if (rg_input_down(input, positive_vk)) {
		axis += 1.0f;
	}

	return axis;
}

float rg_input_mouse_down(const rg_input *input, uint32_t button)
{
	if (!input || button >= RG_MOUSE_BUTTON_COUNT) {
		return 0.0f;
	}

	return input->mouse_down[button] ? 1.0f : 0.0f;
}

rg_vec2 rg_input_look_delta(const rg_input *input, float sensitivity, bool invert_y)
{
	float yaw_degrees;
	float pitch_degrees;

	if (!input) {
		return rg_v2(0.0f, 0.0f);
	}

	yaw_degrees = input->mouse_dx * sensitivity;
	/* Client-area y grows downwards; looking up is positive pitch, so the sign
	   flips once here and again when the player asked for inverted look. */
	pitch_degrees = -input->mouse_dy * sensitivity;

	if (invert_y) {
		pitch_degrees = -pitch_degrees;
	}

	return rg_v2(yaw_degrees, pitch_degrees);
}

rg_vec2 rg_input_deadzone(rg_vec2 stick, float deadzone)
{
	float magnitude;
	float scaled;
	rg_vec2 direction;

	if (deadzone < 0.0f) {
		deadzone = 0.0f;
	}
	if (deadzone >= 1.0f) {
		return rg_v2(0.0f, 0.0f);
	}

	magnitude = rg_v2_length(stick);
	if (magnitude <= deadzone || magnitude <= 0.0f) {
		return rg_v2(0.0f, 0.0f);
	}

	/* Rescale what is left of the travel so the stick still reaches full speed
	   at the rim instead of topping out at 1 - deadzone. */
	scaled = (magnitude - deadzone) / (1.0f - deadzone);
	if (scaled > 1.0f) {
		scaled = 1.0f;
	}

	direction = rg_v2_scale(stick, 1.0f / magnitude);

	return rg_v2(direction.x * scaled, direction.y * scaled);
}
