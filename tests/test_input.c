#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_input.h"
#include "tests.h"

#define VK_A_TEST 0x41u
#define VK_D_TEST 0x44u
#define VK_W_TEST 0x57u
#define VK_S_TEST 0x53u

static bool near_f(float actual, float expected)
{
	return fabsf(actual - expected) < 1e-4f;
}

RG_TEST(test_input_axes)
{
	rg_input input;

	memset(&input, 0, sizeof input);
	rg_input_begin_frame(&input, 1.0);

	rg_input_key(&input, VK_A_TEST, true);
	RG_CHECK(rg_input_down(&input, VK_A_TEST));
	RG_CHECK(rg_input_pressed(&input, VK_A_TEST));
	RG_CHECK(!rg_input_released(&input, VK_A_TEST));
	RG_CHECK(near_f(rg_input_axis(&input, VK_A_TEST, VK_D_TEST), -1.0f));

	/* A repeat while already down is held state, not a second press. */
	rg_input_begin_frame(&input, 2.0);
	rg_input_key(&input, VK_A_TEST, true);
	RG_CHECK(rg_input_down(&input, VK_A_TEST));
	RG_CHECK(!rg_input_pressed(&input, VK_A_TEST));
	RG_CHECK(near_f(rg_input_axis(&input, VK_A_TEST, VK_D_TEST), -1.0f));

	/* Opposite keys cancel rather than fighting over the axis. */
	rg_input_key(&input, VK_D_TEST, true);
	RG_CHECK(near_f(rg_input_axis(&input, VK_A_TEST, VK_D_TEST), 0.0f));
	RG_CHECK(near_f(rg_input_axis(&input, VK_W_TEST, VK_S_TEST), 0.0f));

	rg_input_key(&input, VK_A_TEST, false);
	RG_CHECK(rg_input_released(&input, VK_A_TEST));
	RG_CHECK(!rg_input_down(&input, VK_A_TEST));
	RG_CHECK(near_f(rg_input_axis(&input, VK_A_TEST, VK_D_TEST), 1.0f));

	/* begin_frame keeps held state and drops the edges. */
	rg_input_begin_frame(&input, 3.0);
	RG_CHECK(!rg_input_released(&input, VK_A_TEST));
	RG_CHECK(!rg_input_pressed(&input, VK_D_TEST));
	RG_CHECK(rg_input_down(&input, VK_D_TEST));
	RG_CHECK(near_f(rg_input_axis(&input, VK_A_TEST, VK_D_TEST), 1.0f));
	RG_CHECK(input.time == 3.0);

	/* The same key on both sides of an axis is a no-op. */
	RG_CHECK(near_f(rg_input_axis(&input, VK_D_TEST, VK_D_TEST), 0.0f));
	RG_CHECK(near_f(rg_input_axis(&input, 0x200u, 0x201u), 0.0f));

	rg_input_begin_frame(&input, 4.0);
	rg_input_mouse_button(&input, RG_MOUSE_LEFT, true);
	RG_CHECK(rg_input_mouse_down(&input, RG_MOUSE_LEFT) == 1.0f);
	RG_CHECK(input.mouse_pressed[RG_MOUSE_LEFT]);
	rg_input_begin_frame(&input, 5.0);
	RG_CHECK(!input.mouse_pressed[RG_MOUSE_LEFT]);
	RG_CHECK(rg_input_mouse_down(&input, RG_MOUSE_LEFT) == 1.0f);
	rg_input_mouse_button(&input, RG_MOUSE_LEFT, false);
	RG_CHECK(input.mouse_released[RG_MOUSE_LEFT]);
	RG_CHECK(rg_input_mouse_down(&input, RG_MOUSE_LEFT) == 0.0f);
	RG_CHECK(rg_input_mouse_down(&input, RG_MOUSE_BUTTON_COUNT) == 0.0f);

	rg_input_char(&input, 'x');
	rg_input_char(&input, 'y');
	RG_CHECK_INT(input.text_length, 2);
	RG_CHECK_STR(input.text, "xy");
	rg_input_mouse_wheel(&input, 1.5f);
	rg_input_mouse_wheel(&input, -0.5f);
	RG_CHECK(near_f(input.wheel, 1.0f));
	rg_input_begin_frame(&input, 6.0);
	RG_CHECK_INT(input.text_length, 0);
	RG_CHECK(near_f(input.wheel, 0.0f));

	/* Leaving the window releases anything still held: no stuck drag. */
	rg_input_mouse_button(&input, RG_MOUSE_RIGHT, true);
	rg_input_mouse_leave(&input);
	RG_CHECK(!input.mouse_in_window);
	RG_CHECK(!input.mouse_down[RG_MOUSE_RIGHT]);
	RG_CHECK(input.mouse_released[RG_MOUSE_RIGHT]);
}

RG_TEST(test_input_deadzone)
{
	rg_vec2 out;

	/* The dead zone edge maps to zero and the rim to full scale. */
	out = rg_input_deadzone(rg_v2(0.15f, 0.0f), 0.15f);
	RG_CHECK(near_f(out.x, 0.0f));
	RG_CHECK(near_f(out.y, 0.0f));

	out = rg_input_deadzone(rg_v2(1.0f, 0.0f), 0.15f);
	RG_CHECK(near_f(out.x, 1.0f));
	RG_CHECK(near_f(out.y, 0.0f));

	out = rg_input_deadzone(rg_v2(0.0f, 0.0f), 0.15f);
	RG_CHECK(near_f(out.x, 0.0f));
	RG_CHECK(near_f(out.y, 0.0f));

	/* Halfway between dead zone and rim is half of the remaining travel. */
	out = rg_input_deadzone(rg_v2(0.575f, 0.0f), 0.15f);
	RG_CHECK(near_f(out.x, 0.5f));

	/* Direction survives: a (0.3, 0.4) stick is magnitude 0.5, so what is left of
	   the travel is (0.5 - 0.15) / 0.85 and the 3:4 direction is untouched. */
	out = rg_input_deadzone(rg_v2(0.3f, 0.4f), 0.15f);
	RG_CHECK(near_f(out.x, 0.6f * (0.35f / 0.85f)));
	RG_CHECK(near_f(out.y, 0.8f * (0.35f / 0.85f)));
	RG_CHECK(near_f(out.x * 0.8f - out.y * 0.6f, 0.0f));

	/* Inside the dead zone there is no drift at all. */
	out = rg_input_deadzone(rg_v2(0.1f, 0.05f), 0.15f);
	RG_CHECK(near_f(out.x, 0.0f));
	RG_CHECK(near_f(out.y, 0.0f));

	/* Out-of-range input clamps to the rim instead of overshooting. */
	out = rg_input_deadzone(rg_v2(2.0f, 0.0f), 0.15f);
	RG_CHECK(near_f(out.x, 1.0f));

	/* A zero dead zone is a pass-through that still clamps. */
	out = rg_input_deadzone(rg_v2(0.5f, -0.5f), 0.0f);
	RG_CHECK(near_f(out.x, 0.5f));
	RG_CHECK(near_f(out.y, -0.5f));
	out = rg_input_deadzone(rg_v2(0.5f, 0.0f), 1.0f);
	RG_CHECK(near_f(out.x, 0.0f));
}

RG_TEST(test_input_look)
{
	rg_input input;
	rg_vec2 look;

	memset(&input, 0, sizeof input);
	rg_input_begin_frame(&input, 1.0);

	/* Sensitivity is degrees per pixel: 100 px at 0.25 is 25 degrees of yaw. */
	rg_input_mouse_move(&input, 100, -40, true);
	look = rg_input_look_delta(&input, 0.25f, false);
	RG_CHECK(near_f(look.x, 25.0f));
	RG_CHECK(near_f(look.y, 10.0f));

	/* Elapsed deltas accumulate within the frame. */
	rg_input_mouse_move(&input, 4, 4, true);
	look = rg_input_look_delta(&input, 0.25f, false);
	RG_CHECK(near_f(look.x, 26.0f));
	RG_CHECK(near_f(look.y, 9.0f));

	look = rg_input_look_delta(&input, 0.25f, true);
	RG_CHECK(near_f(look.x, 26.0f));
	RG_CHECK(near_f(look.y, -9.0f));

	rg_input_begin_frame(&input, 2.0);
	look = rg_input_look_delta(&input, 0.25f, false);
	RG_CHECK(near_f(look.x, 0.0f));
	RG_CHECK(near_f(look.y, 0.0f));

	/* Absolute cursor movement produces a delta from the previous position, and
	   the first one only establishes it. */
	rg_input_mouse_move(&input, 10, 10, false);
	RG_CHECK_INT(input.mouse_x, 10);
	RG_CHECK_INT(input.mouse_y, 10);
	RG_CHECK(near_f(input.mouse_dx, 0.0f));
	rg_input_mouse_move(&input, 30, 20, false);
	RG_CHECK(near_f(input.mouse_dx, 20.0f));
	RG_CHECK(near_f(input.mouse_dy, 10.0f));

	/* Re-entering the window does not replay the gap. */
	rg_input_begin_frame(&input, 3.0);
	rg_input_mouse_leave(&input);
	rg_input_mouse_move(&input, 200, 200, false);
	RG_CHECK(near_f(input.mouse_dx, 0.0f));
}

RG_TEST(test_input_pad)
{
	rg_input input;
	rg_pad_state state;
	const rg_gamepad *pad;

	memset(&input, 0, sizeof input);
	memset(&state, 0, sizeof state);
	rg_input_begin_frame(&input, 1.0);

	state.connected = true;
	state.left_x = 0.1f;
	state.left_y = 0.1f;
	state.right_x = 1.0f;
	state.right_y = 0.0f;
	state.left_trigger = 255.0f;
	state.right_trigger = 128.0f;
	state.buttons = 0x1000 | 0x0001; /* A, dpad up */

	rg_input_set_pad(&input, 0, &state);
	RG_CHECK_INT(input.pad_count, 1);
	pad = &input.pads[0];
	RG_CHECK(pad->connected);
	/* Just inside the 0.15 stick dead zone, so the reported stick is centred. */
	RG_CHECK(near_f(pad->left_stick.x, 0.0f));
	RG_CHECK(near_f(pad->left_stick.y, 0.0f));
	RG_CHECK(near_f(pad->right_stick.x, 1.0f));
	/* Trigger bytes normalise to 0..1. */
	RG_CHECK(near_f(pad->left_trigger, 1.0f));
	RG_CHECK(near_f(pad->right_trigger, 128.0f / 255.0f));
	RG_CHECK(pad->down[RG_PAD_A]);
	RG_CHECK(pad->pressed[RG_PAD_A]);
	RG_CHECK(!pad->released[RG_PAD_A]);
	RG_CHECK(pad->down[RG_PAD_DPAD_UP]);
	RG_CHECK(!pad->down[RG_PAD_B]);

	/* Held across a frame boundary: down stays, the edge does not repeat. */
	rg_input_begin_frame(&input, 2.0);
	RG_CHECK(pad->down[RG_PAD_A]);
	RG_CHECK(!pad->pressed[RG_PAD_A]);
	rg_input_set_pad(&input, 0, &state);
	RG_CHECK(pad->down[RG_PAD_A]);
	RG_CHECK(!pad->pressed[RG_PAD_A]);
	RG_CHECK(!pad->released[RG_PAD_A]);

	/* Releasing derives one release edge. */
	state.buttons = 0x0001;
	rg_input_set_pad(&input, 0, &state);
	RG_CHECK(!pad->down[RG_PAD_A]);
	RG_CHECK(pad->released[RG_PAD_A]);
	RG_CHECK(!pad->pressed[RG_PAD_A]);
	RG_CHECK(pad->down[RG_PAD_DPAD_UP]);

	/* An analog stick beyond the dead zone keeps its direction and rescales. */
	state.right_x = 0.575f;
	state.right_y = 0.0f;
	state.left_trigger = 0.0f;
	rg_input_set_pad(&input, 0, &state);
	RG_CHECK(near_f(pad->right_stick.x, 0.5f));
	RG_CHECK(near_f(pad->left_trigger, 0.0f));

	/* Unplugging clears held buttons so nothing sticks. */
	state.connected = false;
	rg_input_set_pad(&input, 0, &state);
	RG_CHECK(!pad->connected);
	RG_CHECK(!pad->down[RG_PAD_DPAD_UP]);
	RG_CHECK(near_f(pad->right_stick.x, 0.0f));

	/* Out-of-range indices are ignored rather than writing past the table. */
	RG_CHECK_INT(input.pad_count, 1);
	state.connected = true;
	rg_input_set_pad(&input, RG_INPUT_MAX_PADS, &state);
	rg_input_set_pad(&input, 1, &state);
	RG_CHECK_INT(input.pad_count, 2);
	RG_CHECK(input.pads[1].connected);
	RG_CHECK(!input.pads[RG_INPUT_MAX_PADS - 1].connected);
}
