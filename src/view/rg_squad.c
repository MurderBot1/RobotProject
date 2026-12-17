#include "rg_squad.h"

#include <string.h>

/* Slot generations start at one, so a zeroed slot and a slot that has never been
   used are both distinguishable from a live one of generation one. */
#define SQUAD_FIRST_GENERATION 1u

static bool kind_in_mask(uint32_t kind, uint32_t mask)
{
	return kind < (uint32_t)RG_SQUAD_KIND_COUNT && (mask & (1u << kind)) != 0u;
}

static void clear_unit(rg_squad_unit *unit)
{
	memset(unit, 0, sizeof(*unit));
	unit->view = RG_HANDLE_NONE;
}

static void next_generation(uint32_t *generation)
{
	*generation += 1u;
	if (*generation == 0u) {
		*generation = SQUAD_FIRST_GENERATION;
	}
}

/* Lowest free slot, zeroed and marked live. The choice is deliberately the
   lowest index rather than a free list: the slot layout a given add sequence
   produces is then a property of the sequence alone. */
static uint32_t take_slot(rg_squad *squad)
{
	uint32_t index;

	for (index = 0u; index < RG_SQUAD_CAPACITY; index++) {
		if (!squad->live[index]) {
			clear_unit(&squad->units[index]);
			squad->live[index] = true;
			squad->count++;
			squad->total_added++;
			return index;
		}
	}
	return RG_SQUAD_INDEX_NONE;
}

void rg_squad_init(rg_squad *squad)
{
	uint32_t index;

	if (!squad) {
		return;
	}

	memset(squad, 0, sizeof(*squad));
	for (index = 0u; index < RG_SQUAD_CAPACITY; index++) {
		clear_unit(&squad->units[index]);
		squad->generations[index] = SQUAD_FIRST_GENERATION;
	}
}

uint32_t rg_squad_add(rg_squad *squad, const rg_squad_unit *unit)
{
	uint32_t index;

	if (!squad || !unit) {
		return RG_SQUAD_INDEX_NONE;
	}

	index = take_slot(squad);
	if (index == RG_SQUAD_INDEX_NONE) {
		return RG_SQUAD_INDEX_NONE;
	}

	squad->units[index] = *unit;
	return index;
}

bool rg_squad_set(rg_squad *squad, uint32_t index, const rg_squad_unit *unit)
{
	if (!squad || !unit || index >= RG_SQUAD_CAPACITY || !squad->live[index]) {
		return false;
	}

	squad->units[index] = *unit;
	return true;
}

uint32_t rg_squad_upsert(rg_squad *squad, uint32_t index, const rg_squad_unit *unit)
{
	uint32_t slot;

	if (!squad) {
		return RG_SQUAD_INDEX_NONE;
	}

	if (index < RG_SQUAD_CAPACITY && squad->live[index]) {
		if (unit) {
			squad->units[index] = *unit;
		}
		return index;
	}

	slot = take_slot(squad);
	if (slot == RG_SQUAD_INDEX_NONE) {
		return RG_SQUAD_INDEX_NONE;
	}
	if (unit) {
		squad->units[slot] = *unit;
	}
	return slot;
}

bool rg_squad_remove(rg_squad *squad, uint32_t index)
{
	if (!squad || index >= RG_SQUAD_CAPACITY || !squad->live[index]) {
		return false;
	}

	squad->live[index] = false;
	next_generation(&squad->generations[index]);
	clear_unit(&squad->units[index]);
	if (squad->count > 0u) {
		squad->count--;
	}
	return true;
}

const rg_squad_unit *rg_squad_get(const rg_squad *squad, uint32_t index)
{
	if (!squad || index >= RG_SQUAD_CAPACITY || !squad->live[index]) {
		return NULL;
	}
	return &squad->units[index];
}

uint32_t rg_squad_generation(const rg_squad *squad, uint32_t index)
{
	if (!squad || index >= RG_SQUAD_CAPACITY) {
		return 0u;
	}
	return squad->generations[index];
}

uint32_t rg_squad_count(const rg_squad *squad, rg_squad_kind kind)
{
	uint32_t index;
	uint32_t count = 0u;

	if (!squad || (uint32_t)kind >= (uint32_t)RG_SQUAD_KIND_COUNT) {
		return 0u;
	}

	for (index = 0u; index < RG_SQUAD_CAPACITY; index++) {
		if (squad->live[index] && squad->units[index].kind == kind) {
			count++;
		}
	}
	return count;
}

uint32_t rg_squad_nearest(const rg_squad *squad, rg_vec3 point, uint32_t kind_mask,
			  float max_distance)
{
	uint32_t index;
	uint32_t best = RG_SQUAD_INDEX_NONE;
	float best_distance_sq;

	if (!squad || !(max_distance >= 0.0f)) {
		return RG_SQUAD_INDEX_NONE;
	}

	best_distance_sq = max_distance * max_distance;
	for (index = 0u; index < RG_SQUAD_CAPACITY; index++) {
		const rg_squad_unit *unit;
		float distance_sq;

		if (!squad->live[index]) {
			continue;
		}
		unit = &squad->units[index];
		if (!kind_in_mask((uint32_t)unit->kind, kind_mask)) {
			continue;
		}
		distance_sq = rg_v3_length_sq(rg_v3_sub(unit->position, point));
		/* Strictly closer, so ties keep the lowest index and the answer is a
		   function of the data and not of the scan order's float round-off. */
		if (distance_sq <= best_distance_sq && (best == RG_SQUAD_INDEX_NONE ||
							distance_sq < best_distance_sq)) {
			best_distance_sq = distance_sq;
			best = index;
		}
	}
	return best;
}

bool rg_squad_project(rg_mat4 view_projection, rg_vec2 viewport_size, rg_vec3 world,
		      rg_vec2 *out_pixels)
{
	rg_vec4 clip;
	float inverse_w;
	rg_vec2 pixels;

	if (!out_pixels) {
		return false;
	}

	clip = rg_mat4_transform_vec4(view_projection, rg_v4_from_v3(world, 1.0f));
	if (!(clip.w > RG_EPSILON)) {
		return false;
	}
	/* Clip depth runs 0..1. An orthographic matrix carries w = 1 for every point,
	   so depth is the only thing that reports a point behind the near plane. */
	if (clip.z < 0.0f || clip.z > clip.w) {
		return false;
	}

	inverse_w = 1.0f / clip.w;
	pixels.x = (clip.x * inverse_w * 0.5f + 0.5f) * viewport_size.x;
	/* Clip space is Y-up and pixels are Y-down, so the vertical axis flips. */
	pixels.y = (0.5f - clip.y * inverse_w * 0.5f) * viewport_size.y;
	*out_pixels = pixels;
	return true;
}

uint32_t rg_squad_pick(const rg_squad *squad, rg_mat4 view_projection, rg_vec2 viewport_size,
		       rg_vec2 cursor_pixels, float max_pixels, uint32_t kind_mask)
{
	uint32_t index;
	uint32_t best = RG_SQUAD_INDEX_NONE;
	float best_distance_sq;

	if (!squad || !(max_pixels >= 0.0f)) {
		return RG_SQUAD_INDEX_NONE;
	}

	best_distance_sq = max_pixels * max_pixels;
	for (index = 0u; index < RG_SQUAD_CAPACITY; index++) {
		const rg_squad_unit *unit = &squad->units[index];
		rg_vec2 marker;
		rg_vec2 offset;
		float distance_sq;

		if (!squad->live[index]) {
			continue;
		}
		if (!kind_in_mask((uint32_t)unit->kind, kind_mask)) {
			continue;
		}
		/* Drawn but not pickable: there is nothing to switch into. */
		if (!rg_handle_valid(unit->view)) {
			continue;
		}
		if (!rg_squad_project(view_projection, viewport_size, unit->position, &marker)) {
			continue;
		}
		offset = rg_v2_sub(marker, cursor_pixels);
		distance_sq = rg_v2_dot(offset, offset);
		if (distance_sq <= best_distance_sq &&
		    (best == RG_SQUAD_INDEX_NONE || distance_sq < best_distance_sq)) {
			best_distance_sq = distance_sq;
			best = index;
		}
	}
	return best;
}

uint32_t rg_squad_cycle(const rg_squad *squad, uint32_t current, int direction,
			uint32_t kind_mask)
{
	uint32_t step;
	uint32_t start;
	uint32_t i;

	if (!squad) {
		return RG_SQUAD_INDEX_NONE;
	}

	step = direction < 0 ? RG_SQUAD_CAPACITY - 1u : 1u;
	if (current < RG_SQUAD_CAPACITY) {
		start = (current + step) % RG_SQUAD_CAPACITY;
	} else {
		start = direction < 0 ? RG_SQUAD_CAPACITY - 1u : 0u;
	}

	for (i = 0u; i < RG_SQUAD_CAPACITY; i++) {
		uint32_t index = (start + i * step) % RG_SQUAD_CAPACITY;
		const rg_squad_unit *unit;

		if (!squad->live[index]) {
			continue;
		}
		unit = &squad->units[index];
		if (!kind_in_mask((uint32_t)unit->kind, kind_mask)) {
			continue;
		}
		/* A unit with no camera cannot be switched into, so cycling skips it. */
		if (!rg_handle_valid(unit->view)) {
			continue;
		}
		return index;
	}
	return RG_SQUAD_INDEX_NONE;
}
