#include "rg_robot_input.h"

#include <string.h>

#include "rg_weapons.h"

/* The engine's input snapshot already deadzones and rescales the axes, so this
   file only has to answer one question per action: is it down this tick. An
   action is down when a bound key is down, its modifier (if any) is down, and no
   more specific binding of the same key is active. */

enum {
	rg_vk_lbutton = 0x01,
	rg_vk_rbutton = 0x02,
	rg_vk_tab = 0x09,
	rg_vk_return = 0x0D,
	rg_vk_shift = 0x10,
	rg_vk_control = 0x11,
	rg_vk_escape = 0x1B,
	rg_vk_space = 0x20,
	rg_vk_a = 0x41,
	rg_vk_d = 0x44,
	rg_vk_e = 0x45,
	rg_vk_m = 0x4D,
	rg_vk_q = 0x51,
	rg_vk_s = 0x53,
	rg_vk_w = 0x57,
	rg_vk_oem_4 = 0xDB, /* [ */
	rg_vk_oem_6 = 0xDD, /* ] */
};

/* Movement is not in the bindings table: WASD is resolved by the input adapter
   into move_x/move_y, which pass through unchanged. */

static bool raw_key_down(const uint64_t bits[4], uint32_t key)
{
	if (key == 0 || key >= RG_ROBOT_KEYS)
		return false;
	return ((bits[key >> 6] >> (key & 63)) & 1u) != 0;
}

static bool action_binds_key(const rg_robot_bindings *bindings, uint32_t action, uint32_t key)
{
	if (key == 0)
		return false;
	return bindings->keys[action][0] == key || bindings->keys[action][1] == key;
}

/* An unmodified action yields to a modified action that shares one of its keys
   while the modifier is held: Tab means "next" only while Shift is up. */
static bool action_shadowed(const rg_robot_bindings *bindings, const uint64_t bits[4],
			    uint32_t action)
{
	if (bindings->modifier[action] != 0)
		return false;
	for (uint32_t other = 0; other < RG_ROBOT_BUTTON_COUNT; ++other) {
		uint16_t modifier = bindings->modifier[other];
		if (modifier == 0 || !raw_key_down(bits, modifier))
			continue;
		for (int slot = 0; slot < 2; ++slot) {
			if (action_binds_key(bindings, action, bindings->keys[other][slot]))
				return true;
		}
	}
	return false;
}

static bool action_down(const rg_robot_bindings *bindings, const uint64_t bits[4],
			uint32_t action)
{
	uint16_t modifier = bindings->modifier[action];
	if (modifier != 0 && !raw_key_down(bits, modifier))
		return false;
	if (!raw_key_down(bits, bindings->keys[action][0]) &&
	    !raw_key_down(bits, bindings->keys[action][1]))
		return false;
	return !action_shadowed(bindings, bits, action);
}

rg_robot_bindings rg_robot_bindings_default(void)
{
	rg_robot_bindings bindings;
	memset(&bindings, 0, sizeof(bindings));

	bindings.keys[RG_ROBOT_BUTTON_FIRE_PRIMARY][0] = rg_vk_lbutton;
	bindings.keys[RG_ROBOT_BUTTON_FIRE_SECONDARY][0] = rg_vk_rbutton;
	bindings.keys[RG_ROBOT_BUTTON_FIRE_CANNON][0] = rg_vk_q;
	bindings.keys[RG_ROBOT_BUTTON_JUMP][0] = rg_vk_space;
	bindings.keys[RG_ROBOT_BUTTON_CROUCH][0] = rg_vk_control;
	bindings.keys[RG_ROBOT_BUTTON_SPRINT][0] = rg_vk_shift;
	bindings.keys[RG_ROBOT_BUTTON_INTERACT][0] = rg_vk_e;
	bindings.keys[RG_ROBOT_BUTTON_MAP][0] = rg_vk_m;
	bindings.keys[RG_ROBOT_BUTTON_CONFIRM][0] = rg_vk_return;
	bindings.keys[RG_ROBOT_BUTTON_BACK][0] = rg_vk_escape;
	bindings.keys[RG_ROBOT_BUTTON_NEXT][0] = rg_vk_tab;
	bindings.keys[RG_ROBOT_BUTTON_PREVIOUS][0] = rg_vk_tab;
	bindings.modifier[RG_ROBOT_BUTTON_PREVIOUS] = rg_vk_shift;
	bindings.keys[RG_ROBOT_BUTTON_WEAPON_NEXT][0] = rg_vk_oem_6;
	bindings.keys[RG_ROBOT_BUTTON_WEAPON_PREVIOUS][0] = rg_vk_oem_4;

	return bindings;
}

void rg_robot_input_map(const rg_robot_raw_input *raw, const rg_robot_bindings *bindings,
			rg_robot_commands *out)
{
	uint32_t held = 0;
	uint32_t pressed = 0;
	uint32_t released = 0;

	if (!out)
		return;

	if (raw && bindings) {
		for (uint32_t button = 0; button < RG_ROBOT_BUTTON_COUNT; ++button) {
			bool now = action_down(bindings, raw->down, button);
			bool was = action_down(bindings, raw->previous, button);
			uint32_t bit = 1u << button;
			if (now)
				held |= bit;
			if (now && !was)
				pressed |= bit;
			if (!now && was)
				released |= bit;
		}
		out->move_x = raw->move_x;
		out->move_y = raw->move_y;
		out->look_x = raw->look_x;
		out->look_y = raw->look_y;
		out->wheel = raw->wheel;
	} else {
		out->move_x = 0.0f;
		out->move_y = 0.0f;
		out->look_x = 0.0f;
		out->look_y = 0.0f;
		out->wheel = 0.0f;
	}

	out->held = held;
	out->pressed = pressed;
	out->released = released;
}

static bool button_is_valid(const rg_robot_commands *commands, rg_robot_button button)
{
	return commands != NULL && (uint32_t)button < (uint32_t)RG_ROBOT_BUTTON_COUNT;
}

bool rg_robot_command_held(const rg_robot_commands *commands, rg_robot_button button)
{
	if (!button_is_valid(commands, button))
		return false;
	return (commands->held & (1u << (uint32_t)button)) != 0;
}

bool rg_robot_command_pressed(const rg_robot_commands *commands, rg_robot_button button)
{
	if (!button_is_valid(commands, button))
		return false;
	return (commands->pressed & (1u << (uint32_t)button)) != 0;
}

bool rg_robot_command_released(const rg_robot_commands *commands, rg_robot_button button)
{
	if (!button_is_valid(commands, button))
		return false;
	return (commands->released & (1u << (uint32_t)button)) != 0;
}

/* Weapon trigger bits are one per rg_weapon_id, in id order, as the weapons step
   expects. */
uint32_t rg_robot_command_trigger_mask(const rg_robot_commands *commands)
{
	static const rg_robot_button fire[RG_WEAPON_COUNT] = {
		RG_ROBOT_BUTTON_FIRE_PRIMARY,
		RG_ROBOT_BUTTON_FIRE_SECONDARY,
		RG_ROBOT_BUTTON_FIRE_CANNON,
	};
	uint32_t mask = 0;

	for (uint32_t weapon = 0; weapon < RG_WEAPON_COUNT; ++weapon) {
		if (rg_robot_command_held(commands, fire[weapon]))
			mask |= 1u << weapon;
	}
	return mask;
}

void rg_robot_input_from_snapshot(const rg_input *snapshot, float look_sensitivity,
				  rg_robot_raw_input *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (snapshot == NULL) {
		return;
	}

	for (uint32_t key = 0; key < RG_ROBOT_KEYS; ++key) {
		uint32_t word = key >> 6;
		uint64_t bit = (uint64_t)1u << (key & 63u);

		if (snapshot->down[key]) {
			out->down[word] |= bit;
		}
		if (snapshot->pressed[key]) {
			/* Edge state comes from the snapshot when it has it, so the mapper does
			   not have to infer an edge from a previous frame it never sees. */
			out->down[word] |= bit;
		}
	}
	for (uint32_t button = 0; button < RG_MOUSE_BUTTON_COUNT; ++button) {
		uint32_t key = 0;
		uint64_t bit;

		switch (button) {
		case RG_MOUSE_LEFT:
			key = 0x01u;
			break;
		case RG_MOUSE_RIGHT:
			key = 0x02u;
			break;
		case RG_MOUSE_MIDDLE:
			key = 0x04u;
			break;
		case RG_MOUSE_X1:
			key = 0x05u;
			break;
		case RG_MOUSE_X2:
			key = 0x06u;
			break;
		default:
			continue;
		}
		bit = (uint64_t)1u << key;
		if (snapshot->mouse_down[button]) {
			out->down[0] |= bit;
		}
	}
	for (int i = 0; i < 4; ++i) {
		out->previous[i] = out->down[i];
	}

	out->look_x = snapshot->mouse_dx * look_sensitivity;
	out->look_y = -snapshot->mouse_dy * look_sensitivity;
	out->wheel = snapshot->wheel;

	{
		const rg_gamepad *pad = NULL;

		for (uint32_t i = 0; i < snapshot->pad_count; ++i) {
			if (snapshot->pads[i].connected) {
				pad = &snapshot->pads[i];
				break;
			}
		}
		if (pad != NULL) {
			if (pad->left_stick.x != 0.0f || pad->left_stick.y != 0.0f) {
				out->move_x = pad->left_stick.x;
				out->move_y = -pad->left_stick.y;
			}
			out->look_x += pad->right_stick.x * look_sensitivity * 40.0f;
			out->look_y -= pad->right_stick.y * look_sensitivity * 40.0f;
		}
	}
}
