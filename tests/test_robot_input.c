#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_robot_input.h"
#include "rg_weapons.h"

enum {
	vk_lbutton = 0x01,
	vk_rbutton = 0x02,
	vk_tab = 0x09,
	vk_return = 0x0D,
	vk_shift = 0x10,
	vk_control = 0x11,
	vk_escape = 0x1B,
	vk_space = 0x20,
	vk_e = 0x45,
	vk_m = 0x4D,
	vk_q = 0x51,
	vk_w = 0x57,
	vk_z = 0x5A,
};

static void key_hold(rg_robot_raw_input *raw, unsigned key)
{
	raw->down[key >> 6] |= 1ull << (key & 63u);
}

static void key_release(rg_robot_raw_input *raw, unsigned key)
{
	raw->down[key >> 6] &= ~(1ull << (key & 63u));
}

static void keys_advance(rg_robot_raw_input *raw)
{
	memcpy(raw->previous, raw->down, sizeof(raw->previous));
}

static void raw_default(rg_robot_raw_input *raw)
{
	memset(raw, 0, sizeof(*raw));
}

RG_TEST(test_input_defaults_bind_every_action)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	int action;
	int other;

	for (action = 0; action < RG_ROBOT_BUTTON_COUNT; ++action)
		RG_CHECK(bindings.keys[action][0] != 0 || bindings.keys[action][1] != 0);

	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_FIRE_PRIMARY][0], vk_lbutton);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_FIRE_SECONDARY][0], vk_rbutton);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_FIRE_CANNON][0], vk_q);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_JUMP][0], vk_space);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_CROUCH][0], vk_control);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_SPRINT][0], vk_shift);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_INTERACT][0], vk_e);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_MAP][0], vk_m);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_CONFIRM][0], vk_return);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_BACK][0], vk_escape);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_NEXT][0], vk_tab);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_PREVIOUS][0], vk_tab);
	RG_CHECK_INT(bindings.modifier[RG_ROBOT_BUTTON_PREVIOUS], vk_shift);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_WEAPON_NEXT][0], 0xDD);
	RG_CHECK_INT(bindings.keys[RG_ROBOT_BUTTON_WEAPON_PREVIOUS][0], 0xDB);

	/* Two unmodified actions on one key would make one of them unreachable. */
	for (action = 0; action < RG_ROBOT_BUTTON_COUNT; ++action) {
		if (bindings.modifier[action] != 0)
			continue;
		for (other = action + 1; other < RG_ROBOT_BUTTON_COUNT; ++other) {
			int slot;

			if (bindings.modifier[other] != 0)
				continue;
			for (slot = 0; slot < 2; ++slot) {
				uint16_t key = bindings.keys[action][slot];

				if (key != 0 && (bindings.keys[other][0] == key ||
						 bindings.keys[other][1] == key))
					RG_CHECK(0 && "duplicate default binding");
			}
		}
	}
}

RG_TEST(test_input_edges_across_press_hold_release)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;
	const uint32_t cannon = 1u << RG_ROBOT_BUTTON_FIRE_CANNON;
	const uint32_t jump = 1u << RG_ROBOT_BUTTON_JUMP;

	raw_default(&raw);

	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, 0);
	RG_CHECK_INT(commands.pressed, 0);
	RG_CHECK_INT(commands.released, 0);

	/* Frame 1: both keys go down. */
	key_hold(&raw, vk_q);
	key_hold(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, cannon | jump);
	RG_CHECK_INT(commands.pressed, cannon | jump);
	RG_CHECK_INT(commands.released, 0);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_FIRE_CANNON));
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_MAP));

	/* Frame 2: held, so nothing is pressed or released. */
	keys_advance(&raw);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, cannon | jump);
	RG_CHECK_INT(commands.pressed, 0);
	RG_CHECK_INT(commands.released, 0);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_JUMP));

	/* Frame 3: Q comes up, Space stays down. */
	keys_advance(&raw);
	key_release(&raw, vk_q);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, jump);
	RG_CHECK_INT(commands.pressed, 0);
	RG_CHECK_INT(commands.released, cannon);
	RG_CHECK(rg_robot_command_released(&commands, RG_ROBOT_BUTTON_FIRE_CANNON));
	RG_CHECK(!rg_robot_command_released(&commands, RG_ROBOT_BUTTON_JUMP));

	/* Frame 4: nothing moves, so the release is not reported twice. */
	keys_advance(&raw);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.released, 0);
	RG_CHECK_INT(commands.pressed, 0);

	/* Frame 5: Space comes up. */
	keys_advance(&raw);
	key_release(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, 0);
	RG_CHECK_INT(commands.pressed, 0);
	RG_CHECK_INT(commands.released, jump);
}

RG_TEST(test_input_held_key_never_repeats_pressed)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;
	uint32_t presses = 0;
	int frame;

	raw_default(&raw);
	key_hold(&raw, vk_m);
	for (frame = 0; frame < 200; ++frame) {
		rg_robot_input_map(&raw, &bindings, &commands);
		if (rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_MAP))
			presses++;
		RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_MAP));
		keys_advance(&raw);
	}
	RG_CHECK_INT(presses, 1);

	/* A missed tick (previous not advanced) does not invent a release either. */
	raw_default(&raw);
	key_hold(&raw, vk_m);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_MAP));
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_MAP));
	RG_CHECK(!rg_robot_command_released(&commands, RG_ROBOT_BUTTON_MAP));

	/* Two keys of one action: either one alone holds it, edges only on the pair. */
	raw_default(&raw);
	key_hold(&raw, vk_tab);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_NEXT));
	keys_advance(&raw);
	key_hold(&raw, 0xDD); /* the second slot of weapon-next is a different action */
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(!rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_NEXT));
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_NEXT));
}

RG_TEST(test_input_shift_tab_cycles_backwards)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;
	const uint32_t next = 1u << RG_ROBOT_BUTTON_NEXT;
	const uint32_t previous = 1u << RG_ROBOT_BUTTON_PREVIOUS;

	/* Tab alone cycles forward and never backwards. */
	raw_default(&raw);
	key_hold(&raw, vk_tab);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.held, next);
	RG_CHECK_INT(commands.pressed, next);
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_PREVIOUS));

	/* Shift+Tab cycles backwards and never forwards. */
	raw_default(&raw);
	key_hold(&raw, vk_shift);
	key_hold(&raw, vk_tab);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_PREVIOUS));
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_PREVIOUS));
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_NEXT));
	RG_CHECK(!rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_NEXT));
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_SPRINT));

	/* Holding Shift first, then pressing Tab, is the same command. */
	raw_default(&raw);
	key_hold(&raw, vk_shift);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.pressed, 1u << RG_ROBOT_BUTTON_SPRINT);
	keys_advance(&raw);
	key_hold(&raw, vk_tab);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(commands.pressed, previous);
	RG_CHECK_INT(commands.held, previous | (1u << RG_ROBOT_BUTTON_SPRINT));

	/* Releasing Shift while Tab is held turns the command back into "next". */
	keys_advance(&raw);
	key_release(&raw, vk_shift);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_released(&commands, RG_ROBOT_BUTTON_PREVIOUS));
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_NEXT));
}

RG_TEST(test_input_rebind_takes_effect)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;

	bindings.keys[RG_ROBOT_BUTTON_JUMP][0] = vk_z;

	raw_default(&raw);
	key_hold(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK_INT(commands.held, 0);

	raw_default(&raw);
	key_hold(&raw, vk_z);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));

	/* The second slot is an alternative, not a replacement. */
	bindings.keys[RG_ROBOT_BUTTON_JUMP][1] = vk_space;
	raw_default(&raw);
	key_hold(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));

	raw_default(&raw);
	key_hold(&raw, vk_z);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));

	/* An action with two slots stays held while either one is down. */
	keys_advance(&raw);
	key_hold(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_released(&commands, RG_ROBOT_BUTTON_JUMP));

	/* Clearing both slots unbinds it again. */
	bindings.keys[RG_ROBOT_BUTTON_JUMP][0] = 0;
	bindings.keys[RG_ROBOT_BUTTON_JUMP][1] = 0;
	raw_default(&raw);
	key_hold(&raw, vk_z);
	key_hold(&raw, vk_space);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_JUMP));
}

RG_TEST(test_input_unbound_action_never_fires)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;
	unsigned key;
	int fires = 0;

	bindings.keys[RG_ROBOT_BUTTON_INTERACT][0] = 0;
	bindings.keys[RG_ROBOT_BUTTON_INTERACT][1] = 0;

	/* No single key, alone or with Shift, can wake an unbound action. */
	for (key = 1; key < RG_ROBOT_KEYS; ++key) {
		raw_default(&raw);
		key_hold(&raw, key);
		rg_robot_input_map(&raw, &bindings, &commands);
		if (rg_robot_command_held(&commands, RG_ROBOT_BUTTON_INTERACT) ||
		    rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_INTERACT))
			fires++;

		raw_default(&raw);
		key_hold(&raw, key);
		key_hold(&raw, vk_shift);
		key_hold(&raw, vk_control);
		rg_robot_input_map(&raw, &bindings, &commands);
		if (rg_robot_command_held(&commands, RG_ROBOT_BUTTON_INTERACT))
			fires++;
	}
	RG_CHECK_INT(fires, 0);

	/* The interaction it used to have is gone; nothing else changed. */
	raw_default(&raw);
	key_hold(&raw, vk_e);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_INTERACT));
	RG_CHECK(!rg_robot_command_held(&commands, RG_ROBOT_BUTTON_NEXT));
	key_hold(&raw, vk_m);
	keys_advance(&raw);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(!rg_robot_command_pressed(&commands, RG_ROBOT_BUTTON_MAP));
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_MAP));
}

RG_TEST(test_input_trigger_mask_matches_fire_buttons)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;
	uint32_t expected;

	for (expected = 0; expected < 8; ++expected) {
		uint32_t mask;

		raw_default(&raw);
		if (expected & (1u << RG_WEAPON_ARC_L))
			key_hold(&raw, vk_lbutton);
		if (expected & (1u << RG_WEAPON_PULSE_R))
			key_hold(&raw, vk_rbutton);
		if (expected & (1u << RG_WEAPON_CANNON_BACK))
			key_hold(&raw, vk_q);
		rg_robot_input_map(&raw, &bindings, &commands);
		mask = rg_robot_command_trigger_mask(&commands);
		RG_CHECK_INT(mask, expected);
	}

	/* Non-fire keys never leak into the mask. */
	raw_default(&raw);
	key_hold(&raw, vk_m);
	key_hold(&raw, vk_space);
	key_hold(&raw, vk_return);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(rg_robot_command_trigger_mask(&commands), 0);
	RG_CHECK_INT(rg_robot_command_trigger_mask(NULL), 0);

	/* A released trigger is absent from the mask on the next tick. */
	raw_default(&raw);
	key_hold(&raw, vk_lbutton);
	key_hold(&raw, vk_q);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(rg_robot_command_trigger_mask(&commands), 0x5u);
	keys_advance(&raw);
	key_release(&raw, vk_lbutton);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(rg_robot_command_trigger_mask(&commands), 0x4u);
	keys_advance(&raw);
	key_release(&raw, vk_q);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK_INT(rg_robot_command_trigger_mask(&commands), 0u);
}

RG_TEST(test_input_axes_look_and_wheel_pass_through)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands commands;

	raw_default(&raw);
	raw.move_x = -0.375f;
	raw.move_y = 0.125f;
	raw.look_x = 0.017f;
	raw.look_y = -0.0032f;
	raw.wheel = 2.0f;
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(commands.move_x == -0.375f);
	RG_CHECK(commands.move_y == 0.125f);
	RG_CHECK(commands.look_x == 0.017f);
	RG_CHECK(commands.look_y == -0.0032f);
	RG_CHECK(commands.wheel == 2.0f);

	raw_default(&raw);
	raw.move_x = 1.0f;
	raw.move_y = -1.0f;
	raw.wheel = -3.5f;
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(commands.move_x == 1.0f);
	RG_CHECK(commands.move_y == -1.0f);
	RG_CHECK(commands.wheel == -3.5f);
	RG_CHECK(commands.look_x == 0.0f);
	RG_CHECK(commands.look_y == 0.0f);

	/* The wheel is analog and never turns into a held button by itself. */
	RG_CHECK_INT(commands.held, 0);
}

RG_TEST(test_input_is_a_pure_function_of_the_frames)
{
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_raw_input raw;
	rg_robot_commands first;
	rg_robot_commands second;
	int frame;

	raw_default(&raw);
	key_hold(&raw, vk_w);
	key_hold(&raw, vk_lbutton);
	raw.move_x = 0.5f;
	raw.look_y = 0.25f;
	raw.wheel = 1.0f;

	for (frame = 0; frame < 8; ++frame) {
		rg_robot_input_map(&raw, &bindings, &first);
		rg_robot_input_map(&raw, &bindings, &second);
		RG_CHECK_INT(first.held, second.held);
		RG_CHECK_INT(first.pressed, second.pressed);
		RG_CHECK_INT(first.released, second.released);
		RG_CHECK(first.move_x == second.move_x);
		RG_CHECK(first.wheel == second.wheel);
		keys_advance(&raw);
	}
	RG_CHECK_INT(first.pressed, 0);
	RG_CHECK_INT(first.held, 1u << RG_ROBOT_BUTTON_FIRE_PRIMARY);

	/* Null arguments produce an empty command block instead of crashing. */
	rg_robot_input_map(NULL, &bindings, &second);
	RG_CHECK_INT(second.held, 0);
	rg_robot_input_map(&raw, NULL, &second);
	RG_CHECK_INT(second.held, 0);
	rg_robot_input_map(NULL, NULL, NULL);
	RG_CHECK(!rg_robot_command_held(NULL, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_pressed(NULL, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_released(NULL, RG_ROBOT_BUTTON_JUMP));
	RG_CHECK(!rg_robot_command_held(&second, RG_ROBOT_BUTTON_COUNT));
}

RG_TEST(test_robot_input_reads_the_engine_snapshot)
{
	rg_input snapshot;
	rg_robot_raw_input raw;
	rg_robot_bindings bindings = rg_robot_bindings_default();
	rg_robot_commands commands;

	memset(&snapshot, 0, sizeof(snapshot));
	rg_input_begin_frame(&snapshot, 0.0);
	snapshot.down['W'] = true;
	snapshot.down[0x01u] = true; /* left mouse */
	snapshot.mouse_down[RG_MOUSE_LEFT] = true;
	snapshot.mouse_dx = 10.0f;
	snapshot.mouse_dy = -4.0f;
	snapshot.wheel = 1.0f;

	rg_robot_input_from_snapshot(&snapshot, 0.002f, &raw);
	rg_robot_input_map(&raw, &bindings, &commands);

	RG_CHECK(raw.down[0] != 0);
	/* The mapper passes the axis through; the game reads +forward from W. */
	RG_CHECK(commands.move_y >= 0.0f);
	RG_CHECK(rg_robot_command_held(&commands, RG_ROBOT_BUTTON_FIRE_PRIMARY));
	RG_CHECK(fabsf(commands.look_x - 0.02f) < 1e-5f);
	/* Screen Y grows downward, so a mouse that moved up is a positive pitch. */
	RG_CHECK(fabsf(commands.look_y - 0.008f) < 1e-5f);
	RG_CHECK(fabsf(commands.wheel - 1.0f) < 1e-5f);

	/* A gamepad stick drives movement when it is deflected. */
	memset(&snapshot, 0, sizeof(snapshot));
	snapshot.pad_count = 1;
	snapshot.pads[0].connected = true;
	snapshot.pads[0].left_stick = rg_v2(-0.75f, 0.5f);
	rg_robot_input_from_snapshot(&snapshot, 0.002f, &raw);
	rg_robot_input_map(&raw, &bindings, &commands);
	RG_CHECK(fabsf(commands.move_x + 0.75f) < 1e-5f);
	RG_CHECK(fabsf(commands.move_y + 0.5f) < 1e-5f);
}
