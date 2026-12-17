#include "rg_hud.h"

#include <math.h>
#include <string.h>

#include "rg_math.h"

/* Everything here is layout: no device, no allocation, no logging. The build
 * order is fixed and documented because it is the order the renderer submits in:
 *
 *   1 transition band  2 damage vignette
 *   3 reticle (crosshair, hit ticks, kill box) and weapon readout, or - while the
 *     map is open - the map overlay: backdrop, grid, border, then one block of
 *     quads per marker and the selection cursor
 *   4 status: the battery bar and the PWR/SPD readouts, always drawn over the
 *     overlay so the map never hides the robot's own power
 *   5 prompt and subtitle text
 *
 * A text run's `position` is its top-left for LEFT alignment, its top-centre for
 * CENTER and its top-right for RIGHT.
 *
 * The reticle carries no clock: `hit_flash` and `kill_flash` are the caller's
 * decaying values, and a value of zero draws nothing extra, so the game's decay
 * is what makes the flash go away.
 */

#define RG_HUD_DEFAULT_FOV (60.0f * RG_DEG_TO_RAD)
#define RG_HUD_MIN_FOV (5.0f * RG_DEG_TO_RAD)
#define RG_HUD_MAX_FOV (170.0f * RG_DEG_TO_RAD)
#define RG_HUD_RETICLE_MIN_GAP 6.0f
#define RG_HUD_MAX_SPREAD 1.40f /* ~80 deg; beyond this the gap saturates */
#define RG_HUD_MARKER_BANDS 5

static const rg_vec4 hud_reticle = { 0.82f, 0.94f, 1.00f, 0.90f };
static const rg_vec4 hud_reticle_hit = { 1.00f, 0.92f, 0.70f, 0.95f };
static const rg_vec4 hud_reticle_kill = { 1.00f, 0.34f, 0.26f, 0.98f };
static const rg_vec4 hud_text = { 0.88f, 0.94f, 0.99f, 0.95f };
static const rg_vec4 hud_text_dim = { 0.60f, 0.68f, 0.76f, 0.85f };
static const rg_vec4 hud_bar_bg = { 0.04f, 0.06f, 0.08f, 0.55f };
static const rg_vec4 hud_bar_bg_active = { 0.06f, 0.10f, 0.13f, 0.75f };
static const rg_vec4 hud_heat_cold = { 0.32f, 0.86f, 0.58f, 0.90f };
static const rg_vec4 hud_heat_hot = { 1.00f, 0.34f, 0.18f, 0.95f };
static const rg_vec4 hud_energy = { 0.34f, 0.72f, 1.00f, 0.90f };
static const rg_vec4 hud_charge = { 0.95f, 0.72f, 1.00f, 0.92f };
static const rg_vec4 hud_battery_ok = { 0.42f, 0.92f, 0.60f, 0.92f };
static const rg_vec4 hud_battery_low = { 1.00f, 0.34f, 0.20f, 0.95f };
static const rg_vec4 hud_warning = { 1.00f, 0.30f, 0.20f, 0.98f };
static const rg_vec4 hud_map_backdrop = { 0.02f, 0.05f, 0.07f, 0.70f };
static const rg_vec4 hud_map_grid = { 0.16f, 0.36f, 0.32f, 0.55f };
static const rg_vec4 hud_map_border = { 0.35f, 0.86f, 0.72f, 0.85f };
static const rg_vec4 hud_marker_drone = { 0.50f, 0.82f, 1.00f, 0.95f };
static const rg_vec4 hud_marker_rover = { 1.00f, 0.80f, 0.42f, 0.95f };
static const rg_vec4 hud_marker_scientist = { 0.62f, 0.98f, 0.70f, 0.95f };
static const rg_vec4 hud_marker_selected = { 1.00f, 0.98f, 0.86f, 1.00f };
static const rg_vec4 hud_damage = { 0.75f, 0.06f, 0.04f, 0.55f };

/* --- text formatting ------------------------------------------------------ */

/* A fixed buffer, so nothing formatted per frame touches the heap or stdio. The
   HUD is written to a locale-independent decimal point on purpose. */
typedef struct {
	char text[64];
	int length;
} hud_buffer;

static void buffer_reset(hud_buffer *buffer)
{
	buffer->length = 0;
	buffer->text[0] = 0;
}

static void buffer_char(hud_buffer *buffer, char c)
{
	if (buffer->length < (int)sizeof(buffer->text) - 1) {
		buffer->text[buffer->length++] = c;
		buffer->text[buffer->length] = 0;
	}
}

static void buffer_string(hud_buffer *buffer, const char *text)
{
	if (!text)
		return;
	while (*text)
		buffer_char(buffer, *text++);
}

static void buffer_uint(hud_buffer *buffer, uint32_t value)
{
	char digits[10];
	int count = 0;

	if (value == 0) {
		buffer_char(buffer, '0');
		return;
	}
	while (value > 0 && count < 10) {
		digits[count++] = (char)('0' + (int)(value % 10u));
		value /= 10u;
	}
	while (count > 0)
		buffer_char(buffer, digits[--count]);
}

static void buffer_percent(hud_buffer *buffer, float fraction)
{
	float clamped = rg_clamp01(fraction);
	buffer_uint(buffer, (uint32_t)(clamped * 100.0f + 0.5f));
	buffer_char(buffer, '%');
}

static void buffer_fixed1(hud_buffer *buffer, float value)
{
	float magnitude = value;
	uint32_t tenths;

	if (magnitude < 0.0f) {
		buffer_char(buffer, '-');
		magnitude = -magnitude;
	}
	if (!(magnitude < 1000.0f))
		magnitude = 999.9f;
	tenths = (uint32_t)(magnitude * 10.0f + 0.5f);
	buffer_uint(buffer, tenths / 10u);
	buffer_char(buffer, '.');
	buffer_char(buffer, (char)('0' + (int)(tenths % 10u)));
}

/* --- primitives ----------------------------------------------------------- */

static void push_rect(rg_hud_list *list, float x0, float y0, float x1, float y1, rg_vec4 color,
		      uint16_t icon)
{
	if (!(x1 > x0) || !(y1 > y0))
		return;
	rg_hud_quad_add(list, rg_v2(x0, y0), rg_v2(x1, y1), color, icon);
}

static void push_bar(rg_hud_list *list, float x0, float y0, float width, float height,
		     float fraction, rg_vec4 fill, rg_vec4 background)
{
	push_rect(list, x0, y0, x0 + width, y0 + height, background, 0);
	push_rect(list, x0, y0, x0 + width * rg_clamp01(fraction), y0 + height, fill, 0);
}

static void push_band(rg_hud_list *list, float centre_x, float y0, float height, float half_width,
		      rg_vec4 color)
{
	push_rect(list, centre_x - half_width, y0, centre_x + half_width, y0 + height, color, 0);
}

static void push_ring(rg_hud_list *list, rg_vec2 centre, float radius, float thickness,
		      rg_vec4 color)
{
	push_rect(list, centre.x - radius, centre.y - radius, centre.x + radius,
		  centre.y - radius + thickness, color, 0);
	push_rect(list, centre.x - radius, centre.y + radius - thickness, centre.x + radius,
		  centre.y + radius, color, 0);
	push_rect(list, centre.x - radius, centre.y - radius, centre.x - radius + thickness,
		  centre.y + radius, color, 0);
	push_rect(list, centre.x + radius - thickness, centre.y - radius, centre.x + radius,
		  centre.y + radius, color, 0);
}

static rg_vec4 dim(rg_vec4 color, float factor)
{
	return rg_v4(color.x * factor, color.y * factor, color.z * factor, color.w);
}

/* --- reticle -------------------------------------------------------------- */

float rg_hud_crosshair_gap(float spread, float fov_y, float pixels_y)
{
	float fov = fov_y > 0.0f ? fov_y : RG_HUD_DEFAULT_FOV;
	float height = pixels_y > 1.0f ? pixels_y : 1.0f;
	float cone = spread > 0.0f ? spread : 0.0f;
	float focal;
	float gap;

	if (!(fov > RG_HUD_MIN_FOV))
		fov = RG_HUD_MIN_FOV;
	if (fov > RG_HUD_MAX_FOV)
		fov = RG_HUD_MAX_FOV;
	if (cone > RG_HUD_MAX_SPREAD)
		cone = RG_HUD_MAX_SPREAD;

	/* Pixels per unit tangent at the focal plane, then the cone's own radius:
	   a shot can land anywhere inside `gap` pixels of the centre. */
	focal = (height * 0.5f) / tanf(fov * 0.5f);
	gap = RG_HUD_RETICLE_MIN_GAP + focal * tanf(cone);

	if (!(gap > RG_HUD_RETICLE_MIN_GAP))
		gap = RG_HUD_RETICLE_MIN_GAP;
	if (gap > height * 0.5f)
		gap = height * 0.5f;
	return gap;
}

static void build_reticle(rg_hud_list *list, const rg_hud_state *state, float scale, float width,
			  float height)
{
	const float cx = width * 0.5f;
	const float cy = height * 0.5f;
	const float gap = rg_hud_crosshair_gap(state->spread, state->fov_y, height);
	const float thickness = rg_max_f(2.0f * scale, 1.0f);
	const float length = 12.0f * scale;
	const float half = thickness * 0.5f;
	const float hit = rg_clamp01(state->hit_flash);
	const float kill = rg_clamp01(state->kill_flash);
	rg_vec4 color = rg_v4_lerp(hud_reticle, hud_reticle_hit, hit);

	color = rg_v4_lerp(color, hud_reticle_kill, kill);

	push_rect(list, cx - half, cy - gap - length, cx + half, cy - gap, color, 0);
	push_rect(list, cx - half, cy + gap, cx + half, cy + gap + length, color, 0);
	push_rect(list, cx - gap - length, cy - half, cx - gap, cy + half, color, 0);
	push_rect(list, cx + gap, cy - half, cx + gap + length, cy + half, color, 0);

	if (hit > 0.0f) {
		/* Four corner ticks: the impact direction is not known in screen space,
		   so the ring is symmetric. */
		const float distance = (gap + length) * 0.75f;
		const float tick = 4.0f * scale;
		rg_vec4 tick_color = rg_v4_lerp(hud_reticle_hit, hud_reticle_kill, kill);

		push_rect(list, cx - distance - tick, cy - distance - tick, cx - distance,
			  cy - distance, tick_color, 0);
		push_rect(list, cx + distance, cy - distance - tick, cx + distance + tick,
			  cy - distance, tick_color, 0);
		push_rect(list, cx - distance - tick, cy + distance, cx - distance,
			  cy + distance + tick, tick_color, 0);
		push_rect(list, cx + distance, cy + distance, cx + distance + tick,
			  cy + distance + tick, tick_color, 0);
	}

	if (kill > 0.0f) {
		/* A kill gets a hollow box outside the ticks, held longer than a hit. */
		const float radius = gap + length + 7.0f * scale;
		const float arm = 8.0f * scale;
		const float bar = rg_max_f(2.0f * scale, 1.0f);

		push_rect(list, cx - arm, cy - radius - bar * 0.5f, cx + arm, cy - radius + bar * 0.5f,
			  hud_reticle_kill, 0);
		push_rect(list, cx - arm, cy + radius - bar * 0.5f, cx + arm, cy + radius + bar * 0.5f,
			  hud_reticle_kill, 0);
		push_rect(list, cx - radius - bar * 0.5f, cy - arm, cx - radius + bar * 0.5f,
			  cy + arm, hud_reticle_kill, 0);
		push_rect(list, cx + radius - bar * 0.5f, cy - arm, cx + radius + bar * 0.5f,
			  cy + arm, hud_reticle_kill, 0);
	}
}

/* --- weapon readout ------------------------------------------------------- */

static void build_weapon(rg_hud_list *list, const rg_hud_state *state, float scale, float width,
			 float height)
{
	const float bar_width = 128.0f * scale;
	const float bar_height = rg_max_f(4.0f * scale, 1.0f);
	const float row_height = bar_height * 2.0f + 7.0f * scale;
	const float right = width - 22.0f * scale;
	const float left = right - bar_width;
	const float bottom = height - 26.0f * scale;
	const float top = bottom - (float)RG_WEAPON_COUNT * row_height;
	int active = state->weapon;
	int row;

	if (active < 0 || active >= RG_WEAPON_COUNT)
		active = 0;

	for (row = 0; row < RG_WEAPON_COUNT; ++row) {
		const float y = top + (float)row * row_height;
		const bool is_active = row == active;
		const rg_vec4 background = is_active ? hud_bar_bg_active : hud_bar_bg;
		rg_vec4 heat_fill = rg_v4_lerp(hud_heat_cold, hud_heat_hot,
					       rg_clamp01(state->heat[row]));
		rg_vec4 energy_fill = hud_energy;

		if (!state->ready[row]) {
			heat_fill = dim(heat_fill, 0.55f);
			energy_fill = dim(energy_fill, 0.55f);
		}
		push_bar(list, left, y, bar_width, bar_height, state->heat[row], heat_fill, background);
		push_bar(list, left, y + bar_height + 3.0f * scale, bar_width,
			 rg_max_f(bar_height * 0.75f, 1.0f), state->energy[row], energy_fill,
			 background);
	}

	rg_hud_text_add(list, rg_hud_weapon_name(active), rg_v2(left, top - 16.0f * scale),
			14.0f * scale, hud_text, RG_HUD_ALIGN_LEFT);

	{
		hud_buffer buffer;
		buffer_reset(&buffer);
		if (state->overheated) {
			buffer_string(&buffer, "VENTING");
		} else if (!state->ready[active]) {
			buffer_string(&buffer, "CYCLING");
		} else {
			/* READY plus the heat headroom left before a vent. */
			buffer_string(&buffer, "READY ");
			buffer_percent(&buffer, 1.0f - rg_clamp01(state->heat[active]));
		}
		rg_hud_text_add(list, buffer.text, rg_v2(right, top - 16.0f * scale),
				12.0f * scale,
				state->overheated ? hud_warning : hud_text_dim,
				RG_HUD_ALIGN_RIGHT);
	}

	if (active == RG_WEAPON_CANNON_BACK) {
		const float y = top - 30.0f * scale;
		const float gauge = 70.0f * scale;

		push_bar(list, right - gauge, y, gauge, rg_max_f(3.0f * scale, 1.0f), state->deploy,
			 dim(hud_charge, 0.8f), hud_bar_bg);
		push_bar(list, right - gauge, y + 5.0f * scale, gauge,
			 rg_max_f(3.0f * scale, 1.0f), state->charge, hud_charge, hud_bar_bg);
	}
}

/* --- status --------------------------------------------------------------- */

static void build_status(rg_hud_list *list, const rg_hud_state *state, float scale, float height)
{
	const float bar_width = 104.0f * scale;
	const float bar_height = rg_max_f(7.0f * scale, 2.0f);
	const float left = 22.0f * scale;
	const float bottom = height - 22.0f * scale;
	const float battery = rg_clamp01(state->battery);
	hud_buffer buffer;

	push_bar(list, left, bottom - bar_height, bar_width, bar_height, battery,
		 rg_v4_lerp(hud_battery_low, hud_battery_ok, rg_smoothstep_f(0.0f, 0.5f, battery)),
		 hud_bar_bg);

	buffer_reset(&buffer);
	buffer_string(&buffer, "PWR ");
	buffer_percent(&buffer, battery);
	rg_hud_text_add(list, buffer.text, rg_v2(left, bottom - bar_height - 17.0f * scale),
			13.0f * scale, hud_text, RG_HUD_ALIGN_LEFT);

	buffer_reset(&buffer);
	buffer_string(&buffer, "SPD ");
	buffer_fixed1(&buffer, state->speed);
	buffer_string(&buffer, " m/s");
	rg_hud_text_add(list, buffer.text,
			rg_v2(left + bar_width + 14.0f * scale, bottom - bar_height - 17.0f * scale),
			13.0f * scale, hud_text_dim, RG_HUD_ALIGN_LEFT);
}

static void build_damage(rg_hud_list *list, float damage, float width, float height)
{
	const float amount = rg_clamp01(damage);
	float band;
	rg_vec4 color;

	if (!(amount > 0.0f))
		return;
	color = hud_damage;
	color.w *= amount;
	band = rg_max_f(height * 0.10f, 2.0f);

	push_rect(list, 0.0f, 0.0f, width, band, color, 0);
	push_rect(list, 0.0f, height - band, width, height, color, 0);
	push_rect(list, 0.0f, 0.0f, band, height, color, 0);
	push_rect(list, width - band, 0.0f, width, height, color, 0);
}

static void build_transition(rg_hud_list *list, float transition, float width, float height)
{
	const float progress = rg_clamp01(transition);
	float amount;
	float band;
	rg_vec4 color = { 0.0f, 0.0f, 0.0f, 0.0f };

	if (!(progress > 0.0f))
		return;
	amount = 1.0f - fabsf(progress * 2.0f - 1.0f);
	band = rg_max_f(height * 0.09f, 2.0f);
	color.w = 0.85f * amount;

	push_rect(list, 0.0f, 0.0f, width, band, color, 0);
	push_rect(list, 0.0f, height - band, width, height, color, 0);
}

/* --- map overlay ---------------------------------------------------------- */

static float marker_radius(rg_squad_kind kind, float scale)
{
	switch (kind) {
	case RG_SQUAD_DRONE:
		return 10.0f * scale;
	case RG_SQUAD_ROVER:
		return 10.0f * scale;
	case RG_SQUAD_SCIENTIST:
		return 6.0f * scale;
	default:
		return 8.0f * scale;
	}
}

static rg_vec4 marker_color(rg_squad_kind kind, uint32_t flags)
{
	if (flags & RG_SQUAD_FLAG_ALERT)
		return hud_warning;
	switch (kind) {
	case RG_SQUAD_DRONE:
		return hud_marker_drone;
	case RG_SQUAD_ROVER:
		return hud_marker_rover;
	case RG_SQUAD_SCIENTIST:
		return hud_marker_scientist;
	default:
		return hud_text;
	}
}

/* A diamond of horizontal bands: the width shrinks linearly to the tips. */
static void build_diamond(rg_hud_list *list, rg_vec2 centre, float radius, rg_vec4 color)
{
	const float band_height = (2.0f * radius) / (float)RG_HUD_MARKER_BANDS;
	int band;

	for (band = 0; band < RG_HUD_MARKER_BANDS; ++band) {
		const float t = ((float)band + 0.5f) / (float)RG_HUD_MARKER_BANDS * 2.0f - 1.0f;
		push_band(list, centre.x, centre.y - radius + band_height * (float)band, band_height,
			  radius * (1.0f - fabsf(t)), color);
	}
}

/* A disc of horizontal bands, each as wide as the circle cuts it. */
static void build_circle(rg_hud_list *list, rg_vec2 centre, float radius, rg_vec4 color)
{
	const float band_height = (2.0f * radius) / (float)RG_HUD_MARKER_BANDS;
	int band;

	for (band = 0; band < RG_HUD_MARKER_BANDS; ++band) {
		const float t = ((float)band + 0.5f) / (float)RG_HUD_MARKER_BANDS * 2.0f - 1.0f;
		const float half = radius * sqrtf(rg_max_f(1.0f - t * t, 0.0f));
		push_band(list, centre.x, centre.y - radius + band_height * (float)band, band_height,
			  half, color);
	}
}

static void build_shape(rg_hud_list *list, rg_squad_kind kind, rg_vec2 centre, float radius,
			rg_vec4 color)
{
	switch (kind) {
	case RG_SQUAD_DRONE:
		build_diamond(list, centre, radius, color);
		break;
	case RG_SQUAD_ROVER:
		push_rect(list, centre.x - radius, centre.y - radius, centre.x + radius,
			  centre.y + radius, color, 0);
		break;
	case RG_SQUAD_SCIENTIST:
		build_circle(list, centre, radius, color);
		break;
	default:
		push_rect(list, centre.x - radius, centre.y - radius, centre.x + radius,
			  centre.y + radius, color, 0);
		break;
	}
}

/* An off-map unit gets a clamped arrow pointing away from the map centre. */
static void build_clamped_marker(rg_hud_list *list, const rg_hud_marker *marker, rg_vec2 centre,
				 float scale, rg_vec4 color)
{
	rg_vec2 offset = rg_v2_sub(marker->pixels, centre);
	rg_vec2 direction = rg_v2_normalize(offset);
	int step;

	if (!(rg_v2_length(offset) > 0.0f))
		direction = rg_v2(0.0f, -1.0f);

	for (step = 0; step < 3; ++step) {
		const float size = (7.0f - 1.6f * (float)step) * scale;
		const rg_vec2 at = rg_v2_add(
			marker->pixels,
			rg_v2_scale(direction, ((float)step - 1.0f) * 2.5f * scale));
		push_rect(list, at.x - size * 0.5f, at.y - size * 0.5f, at.x + size * 0.5f,
			  at.y + size * 0.5f, color, 0);
	}
}

static void build_marker(rg_hud_list *list, const rg_hud_marker *marker, rg_vec2 map_centre,
			 float scale)
{
	const rg_vec4 color = marker_color(marker->kind, marker->flags);
	const float radius = marker_radius(marker->kind, scale) * (marker->selected ? 1.7f : 1.0f);

	if (marker->clamped) {
		build_clamped_marker(list, marker, map_centre, scale, dim(color, 0.85f));
	} else {
		if (marker->selected)
			push_ring(list, marker->pixels, radius * 1.45f, rg_max_f(2.0f * scale, 1.0f),
				  hud_marker_selected);
		build_shape(list, marker->kind, marker->pixels, radius, color);
		push_bar(list, marker->pixels.x - radius * 1.2f,
			 marker->pixels.y + radius + 3.0f * scale, radius * 2.4f,
			 rg_max_f(1.5f * scale, 1.0f), marker->battery,
			 rg_v4_lerp(hud_battery_low, hud_battery_ok,
				    rg_smoothstep_f(0.0f, 0.5f, rg_clamp01(marker->battery))),
			 hud_bar_bg);
	}

	if (marker->selected && marker->label && marker->label[0]) {
		rg_hud_text_add(list, marker->label,
				rg_v2(marker->pixels.x, marker->pixels.y - radius - 14.0f * scale),
				12.0f * scale, hud_marker_selected, RG_HUD_ALIGN_CENTER);
	}
}

static void build_map(rg_hud_list *list, const rg_hud_state *state, float scale, float width,
		      float height)
{
	const rg_vec2 centre = rg_v2(width * 0.5f, height * 0.5f);
	const int divisions = 8;
	const float border = rg_max_f(2.0f * scale, 1.0f);
	uint32_t count = state->markers_count;
	int line;

	push_rect(list, 0.0f, 0.0f, width, height, hud_map_backdrop, 0);

	for (line = 1; line < divisions; ++line) {
		const float x = width * (float)line / (float)divisions;
		const float y = height * (float)line / (float)divisions;
		push_rect(list, x - 0.5f, 0.0f, x + 0.5f, height, hud_map_grid, 0);
		push_rect(list, 0.0f, y - 0.5f, width, y + 0.5f, hud_map_grid, 0);
	}

	push_rect(list, 0.0f, 0.0f, width, border, hud_map_border, 0);
	push_rect(list, 0.0f, height - border, width, height, hud_map_border, 0);
	push_rect(list, 0.0f, 0.0f, border, height, hud_map_border, 0);
	push_rect(list, width - border, 0.0f, width, height, hud_map_border, 0);

	if (count > RG_HUD_MAX_MARKERS) {
		count = RG_HUD_MAX_MARKERS;
		list->overflow = true;
	}
	for (uint32_t i = 0; i < count; ++i)
		build_marker(list, &state->markers[i], centre, scale);

	if (state->selecting) {
		const float arm = 6.0f * scale;
		const float gap = 3.0f * scale;
		const float thickness = rg_max_f(1.5f * scale, 1.0f);
		const float half = thickness * 0.5f;

		push_rect(list, centre.x - gap - arm, centre.y - half, centre.x - gap,
			  centre.y + half, hud_marker_selected, 0);
		push_rect(list, centre.x + gap, centre.y - half, centre.x + gap + arm,
			  centre.y + half, hud_marker_selected, 0);
		push_rect(list, centre.x - half, centre.y - gap - arm, centre.x + half,
			  centre.y - gap, hud_marker_selected, 0);
		push_rect(list, centre.x - half, centre.y + gap, centre.x + half,
			  centre.y + gap + arm, hud_marker_selected, 0);
	}
}

/* --- entry points --------------------------------------------------------- */

void rg_hud_reset(rg_hud_list *list)
{
	if (!list)
		return;
	list->quad_count = 0;
	list->text_count = 0;
	list->pool_used = 0;
	list->overflow = false;
	list->pool[0] = 0;
}

bool rg_hud_quad_add(rg_hud_list *list, rg_vec2 min, rg_vec2 max, rg_vec4 color, uint16_t icon)
{
	rg_hud_quad *quad;

	if (!list)
		return false;
	if (list->quad_count >= RG_HUD_MAX_QUADS) {
		list->overflow = true;
		return false;
	}
	quad = &list->quads[list->quad_count++];
	quad->min = min;
	quad->max = max;
	quad->color = color;
	quad->icon = icon;
	return true;
}

bool rg_hud_text_add(rg_hud_list *list, const char *text, rg_vec2 position, float size,
		     rg_vec4 color, uint16_t align)
{
	rg_hud_text *run;
	size_t length;
	size_t room;

	if (!list || !text)
		return false;
	if (list->text_count >= RG_HUD_MAX_TEXTS) {
		list->overflow = true;
		return false;
	}
	room = (size_t)(RG_HUD_TEXT_POOL - list->pool_used);
	if (room < 2) {
		list->overflow = true;
		return false;
	}
	length = strlen(text);
	if (length > room - 1) {
		length = room - 1;
		list->overflow = true;
	}
	memcpy(list->pool + list->pool_used, text, length);
	list->pool[list->pool_used + length] = 0;

	run = &list->texts[list->text_count++];
	run->position = position;
	run->size = size;
	run->color = color;
	run->align = align;
	run->reserved = 0;
	run->text = list->pool + list->pool_used;

	list->pool_used += (uint32_t)length + 1u;
	return true;
}

void rg_hud_build(rg_hud_list *list, const rg_hud_state *state)
{
	float width;
	float height;
	float scale;

	if (!list)
		return;
	rg_hud_reset(list);
	if (!state)
		return;

	width = state->pixels.x > 1.0f ? state->pixels.x : 1.0f;
	height = state->pixels.y > 1.0f ? state->pixels.y : 1.0f;
	scale = rg_clamp_f(height / 1080.0f, 0.5f, 3.0f);

	build_transition(list, state->transition, width, height);
	build_damage(list, state->damage, width, height);

	if (state->map_open)
		build_map(list, state, scale, width, height);
	else {
		build_reticle(list, state, scale, width, height);
		build_weapon(list, state, scale, width, height);
	}
	build_status(list, state, scale, height);

	if (state->prompt)
		rg_hud_text_add(list, state->prompt, rg_v2(width * 0.5f, height * 0.70f),
				17.0f * scale, hud_text, RG_HUD_ALIGN_CENTER);
	if (state->subtitle)
		rg_hud_text_add(list, state->subtitle, rg_v2(width * 0.5f, height * 0.76f),
				14.0f * scale, hud_text_dim, RG_HUD_ALIGN_CENTER);
}

/* The display names live in the weapon table, so the HUD and the fire logic can
   never disagree about what a weapon is called. */
const char *rg_hud_weapon_name(int weapon)
{
	static const char *const names[RG_WEAPON_COUNT] = {
		"ARC EMITTER",
		"PULSE RIFLE",
		"LINEAR CANNON",
	};

	if (weapon < 0 || weapon >= RG_WEAPON_COUNT)
		return "";
	return names[weapon];
}
