#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_hud.h"

#define TEST_W 1280.0f
#define TEST_H 720.0f

static void hud_state_default(rg_hud_state *state)
{
	int i;

	memset(state, 0, sizeof(*state));
	state->pixels = rg_v2(TEST_W, TEST_H);
	state->weapon = 0;
	state->fov_y = 60.0f * RG_DEG_TO_RAD;
	state->battery = 1.0f;
	for (i = 0; i < RG_WEAPON_COUNT; ++i) {
		state->energy[i] = 1.0f;
		state->ready[i] = true;
	}
}

static void marker_default(rg_hud_marker *marker, rg_squad_kind kind, float x, float y)
{
	memset(marker, 0, sizeof(*marker));
	marker->pixels = rg_v2(x, y);
	marker->kind = kind;
	marker->battery = 0.5f;
	marker->label = "D1";
}

/* Index of the first rect that differs: where a marker block is inserted
 * between two otherwise identical frames. */
static uint32_t first_difference(const rg_hud_list *a, const rg_hud_list *b)
{
	uint32_t count = a->quad_count < b->quad_count ? a->quad_count : b->quad_count;
	uint32_t i;

	for (i = 0; i < count; ++i) {
		if (a->quads[i].min.x != b->quads[i].min.x ||
		    a->quads[i].min.y != b->quads[i].min.y ||
		    a->quads[i].max.x != b->quads[i].max.x ||
		    a->quads[i].max.y != b->quads[i].max.y)
			return i;
	}
	return count;
}

static bool hud_has_text(const rg_hud_list *list, const char *text)
{
	uint32_t i;

	for (i = 0; i < list->text_count; ++i) {
		const char *run = list->texts[i].text;

		if (run && strcmp(run, text) == 0)
			return true;
	}
	return false;
}

static bool hud_has_text_prefix(const rg_hud_list *list, const char *prefix)
{
	uint32_t i;
	size_t length = strlen(prefix);

	for (i = 0; i < list->text_count; ++i) {
		const char *run = list->texts[i].text;

		if (run && strncmp(run, prefix, length) == 0)
			return true;
	}
	return false;
}

/* Counts the rects whose geometry differs between two builds of one state. */
static int differing_quads(const rg_hud_list *a, const rg_hud_list *b, uint32_t *out_index)
{
	uint32_t count = a->quad_count < b->quad_count ? a->quad_count : b->quad_count;
	int found = 0;
	uint32_t i;

	for (i = 0; i < count; ++i) {
		if (a->quads[i].min.x != b->quads[i].min.x || a->quads[i].min.y != b->quads[i].min.y ||
		    a->quads[i].max.x != b->quads[i].max.x || a->quads[i].max.y != b->quads[i].max.y) {
			if (out_index && found == 0)
				out_index[0] = i;
			found++;
		}
	}
	return found;
}

RG_TEST(test_hud_reset_clears_counts)
{
	static rg_hud_list list;
	rg_hud_state state;
	uint32_t quads;
	uint32_t texts;

	hud_state_default(&state);
	list.quad_count = 7;
	list.text_count = 3;
	list.pool_used = 11;
	list.overflow = true;

	rg_hud_reset(&list);
	RG_CHECK_INT(list.quad_count, 0);
	RG_CHECK_INT(list.text_count, 0);
	RG_CHECK_INT(list.pool_used, 0);
	RG_CHECK(!list.overflow);
	RG_CHECK_INT(list.pool[0], 0);

	rg_hud_build(&list, &state);
	RG_CHECK(list.quad_count > 0);
	RG_CHECK(list.text_count > 0);

	quads = list.quad_count;
	texts = list.text_count;
	rg_hud_build(&list, &state);
	RG_CHECK_INT(list.quad_count, quads);
	RG_CHECK_INT(list.text_count, texts);
	RG_CHECK(!list.overflow);

	rg_hud_build(NULL, &state);
	rg_hud_build(&list, NULL);
	RG_CHECK_INT(list.quad_count, 0);
	RG_CHECK_INT(list.text_count, 0);
}

RG_TEST(test_hud_crosshair_gap_tracks_spread)
{
	const float fov = 60.0f * RG_DEG_TO_RAD;
	const float pixels = 1000.0f;
	const float focal = 500.0f / tanf(fov * 0.5f);
	const float minimum = rg_hud_crosshair_gap(0.0f, fov, pixels);
	float previous = -1.0f;
	float gap;
	int i;

	RG_CHECK(minimum > 0.0f);
	RG_CHECK(minimum < 10.0f);

	/* Zero spread sits at the minimum gap whatever the fov or the height is. */
	for (i = 0; i < 5; ++i) {
		const float other_fov = (20.0f + 20.0f * (float)i) * RG_DEG_TO_RAD;
		const float other_pixels = 200.0f + 400.0f * (float)i;

		gap = rg_hud_crosshair_gap(0.0f, other_fov, other_pixels);
		RG_CHECK(fabsf(gap - minimum) < 1e-5f);
	}
	RG_CHECK(fabsf(rg_hud_crosshair_gap(-0.5f, fov, pixels) - minimum) < 1e-5f);

	/* Monotonic in spread over the whole usable range. */
	for (i = 0; i <= 400; ++i) {
		gap = rg_hud_crosshair_gap((float)i / 400.0f * 1.2f, fov, pixels);
		RG_CHECK(gap >= previous);
		previous = gap;
	}
	RG_CHECK(rg_hud_crosshair_gap(0.2f, fov, pixels) > rg_hud_crosshair_gap(0.1f, fov, pixels));

	/* Absolute arithmetic: the gap is the cone's own radius at the focal plane. */
	RG_CHECK(fabsf(rg_hud_crosshair_gap(0.1f, fov, pixels) - (minimum + focal * tanf(0.1f))) <
		 1e-3f);
	RG_CHECK(fabsf(rg_hud_crosshair_gap(0.35f, fov, pixels) - (minimum + focal * tanf(0.35f))) <
		 1e-2f);

	/* A wider field of view compresses one cone into fewer pixels; a taller
	 * viewport spreads it over more. */
	RG_CHECK(rg_hud_crosshair_gap(0.2f, 90.0f * RG_DEG_TO_RAD, pixels) <
		 rg_hud_crosshair_gap(0.2f, 45.0f * RG_DEG_TO_RAD, pixels));
	RG_CHECK(fabsf((rg_hud_crosshair_gap(0.2f, fov, 2000.0f) - minimum) -
		       2.0f * (rg_hud_crosshair_gap(0.2f, fov, 1000.0f) - minimum)) < 1e-2f);

	/* A missing fov falls back to the default rather than producing nonsense. */
	RG_CHECK(rg_hud_crosshair_gap(0.2f, 0.0f, pixels) ==
		 rg_hud_crosshair_gap(0.2f, 60.0f * RG_DEG_TO_RAD, pixels));
	RG_CHECK(rg_hud_crosshair_gap(0.2f, -1.0f, pixels) ==
		 rg_hud_crosshair_gap(0.2f, 60.0f * RG_DEG_TO_RAD, pixels));

	/* A wild spread saturates inside the viewport instead of exploding. */
	gap = rg_hud_crosshair_gap(4.0f, fov, pixels);
	RG_CHECK(gap > 0.0f);
	RG_CHECK(gap <= pixels * 0.5f + 1e-3f);
}

/* Canary around the list: proves nothing was written past the quad array. */
typedef struct {
	rg_hud_list list;
	uint32_t guard[64];
} guarded_hud;

RG_TEST(test_hud_quad_capacity_is_enforced)
{
	static guarded_hud guarded;
	rg_vec4 white = { 1.0f, 1.0f, 1.0f, 1.0f };
	int accepted = 0;
	int i;

	memset(&guarded, 0, sizeof(guarded));
	for (i = 0; i < 64; ++i)
		guarded.guard[i] = 0x5A5A5A5Au;

	for (i = 0; i < 2000; ++i) {
		if (rg_hud_quad_add(&guarded.list, rg_v2(0.0f, 0.0f), rg_v2(1.0f, 1.0f), white, 0))
			accepted++;
	}
	RG_CHECK_INT(accepted, RG_HUD_MAX_QUADS);
	RG_CHECK_INT(guarded.list.quad_count, RG_HUD_MAX_QUADS);
	RG_CHECK(guarded.list.overflow);
	RG_CHECK_INT(guarded.list.quads[RG_HUD_MAX_QUADS - 1].max.x, 1.0f);
	for (i = 0; i < 64; ++i)
		RG_CHECK_INT(guarded.guard[i], 0x5A5A5A5Au);

	for (i = 0; i < RG_HUD_MAX_QUADS; ++i) {
		RG_CHECK_INT(guarded.list.quads[i].min.x, 0.0f);
		RG_CHECK_INT(guarded.list.quads[i].max.y, 1.0f);
		RG_CHECK_INT(guarded.list.quads[i].icon, 0);
	}

	RG_CHECK(!rg_hud_quad_add(NULL, rg_v2(0.0f, 0.0f), rg_v2(1.0f, 1.0f), white, 0));
}

RG_TEST(test_hud_text_truncates_at_pool_limit)
{
	static char huge[4001];
	static rg_hud_list list;
	rg_vec4 white = { 1.0f, 1.0f, 1.0f, 1.0f };
	int i;

	for (i = 0; i < 4000; ++i)
		huge[i] = (char)('a' + i % 26);
	huge[4000] = 0;

	rg_hud_reset(&list);
	RG_CHECK(rg_hud_text_add(&list, huge, rg_v2(10.0f, 10.0f), 12.0f, white, RG_HUD_ALIGN_LEFT));
	RG_CHECK_INT(list.text_count, 1);
	RG_CHECK_INT(list.pool_used, RG_HUD_TEXT_POOL);
	RG_CHECK(list.overflow);
	RG_CHECK(list.texts[0].text == list.pool);
	RG_CHECK_INT(strlen(list.texts[0].text), RG_HUD_TEXT_POOL - 1);
	RG_CHECK_INT(list.pool[RG_HUD_TEXT_POOL - 1], 0);
	RG_CHECK(memcmp(list.pool, huge, RG_HUD_TEXT_POOL - 1) == 0);

	/* The pool is now full, so the next run is refused and nothing is clobbered. */
	RG_CHECK(!rg_hud_text_add(&list, "x", rg_v2(0.0f, 0.0f), 8.0f, white, RG_HUD_ALIGN_LEFT));
	RG_CHECK_INT(list.text_count, 1);
	RG_CHECK_INT(list.pool_used, RG_HUD_TEXT_POOL);
	RG_CHECK(memcmp(list.pool, huge, RG_HUD_TEXT_POOL - 1) == 0);

	/* A text that almost fits is truncated to what is left, not dropped. */
	rg_hud_reset(&list);
	RG_CHECK(rg_hud_text_add(&list, "SCAN", rg_v2(0.0f, 0.0f), 8.0f, white,
				 RG_HUD_ALIGN_LEFT));
	RG_CHECK(!list.overflow);
	RG_CHECK(rg_hud_text_add(&list, huge, rg_v2(0.0f, 0.0f), 8.0f, white, RG_HUD_ALIGN_LEFT));
	RG_CHECK(list.overflow);
	RG_CHECK_INT(list.text_count, 2);
	RG_CHECK_INT(list.pool_used, RG_HUD_TEXT_POOL);
	RG_CHECK_INT(strlen(list.texts[1].text), RG_HUD_TEXT_POOL - 6);
	RG_CHECK(!rg_hud_text_add(&list, "y", rg_v2(0.0f, 0.0f), 8.0f, white, RG_HUD_ALIGN_LEFT));

	RG_CHECK(!rg_hud_text_add(NULL, "y", rg_v2(0.0f, 0.0f), 8.0f, white, RG_HUD_ALIGN_LEFT));
	RG_CHECK(!rg_hud_text_add(&list, NULL, rg_v2(0.0f, 0.0f), 8.0f, white, RG_HUD_ALIGN_LEFT));
}

RG_TEST(test_hud_text_pool_stays_inside_its_bounds)
{
	static rg_hud_list list;
	rg_hud_state state;
	rg_vec4 white = { 1.0f, 1.0f, 1.0f, 1.0f };
	uint32_t i;
	int added = 0;
	int zeros = 0;

	rg_hud_reset(&list);
	for (i = 0; i < 200; ++i) {
		if (rg_hud_text_add(&list, "CELL", rg_v2(0.0f, 0.0f), 10.0f, white, RG_HUD_ALIGN_LEFT))
			added++;
	}
	RG_CHECK_INT(added, RG_HUD_MAX_TEXTS);
	RG_CHECK_INT(list.text_count, RG_HUD_MAX_TEXTS);
	RG_CHECK(list.overflow);
	RG_CHECK(list.pool_used <= RG_HUD_TEXT_POOL);

	for (i = 0; i < list.text_count; ++i) {
		const char *text = list.texts[i].text;
		size_t length;

		RG_CHECK(text >= list.pool && text < list.pool + RG_HUD_TEXT_POOL);
		length = strlen(text); /* would run off the pool if not terminated */
		RG_CHECK(text + length < list.pool + RG_HUD_TEXT_POOL);
		RG_CHECK_INT(length, 4);
		if (i > 0)
			RG_CHECK(text > list.texts[i - 1].text);
	}
	for (i = 0; i < list.pool_used; ++i) {
		if (list.pool[i] == 0)
			zeros++;
	}
	RG_CHECK_INT(zeros, (int)list.text_count);

	/* The same invariant holds for everything a real frame produces. */
	hud_state_default(&state);
	state.map_open = true;
	state.markers_count = 1;
	marker_default(&state.markers[0], RG_SQUAD_DRONE, 400.0f, 300.0f);
	state.markers[0].selected = true;
	state.prompt = "PRESS E";
	state.subtitle = "SCI-01 IS TRAPPED";
	rg_hud_build(&list, &state);
	/* two status runs, the selected marker's label, the prompt, the subtitle */
	RG_CHECK_INT(list.text_count, 5);
	RG_CHECK(list.pool_used <= RG_HUD_TEXT_POOL);
	for (i = 0; i < list.text_count; ++i) {
		const char *text = list.texts[i].text;

		RG_CHECK(text >= list.pool && text < list.pool + RG_HUD_TEXT_POOL);
		RG_CHECK(text + strlen(text) < list.pool + RG_HUD_TEXT_POOL);
	}
	RG_CHECK(hud_has_text(&list, "D1"));
	RG_CHECK(hud_has_text(&list, "PRESS E"));
	RG_CHECK(hud_has_text(&list, "SCI-01 IS TRAPPED"));
}

RG_TEST(test_hud_map_draws_one_group_per_marker)
{
	static rg_hud_list empty_list;
	static rg_hud_list one_list;
	static rg_hud_list three_list;
	static rg_hud_list selected_list;
	static rg_hud_list rover_list;
	static rg_hud_list scientist_list;
	static rg_hud_list alert_list;
	static rg_hud_list clamped_list;
	rg_hud_state empty;
	rg_hud_state one;
	rg_hud_state three;
	rg_hud_state selected;
	rg_hud_state rover;
	rg_hud_state scientist;
	rg_hud_state alert;
	rg_hud_state clamped;
	int per_marker;
	int selected_cost;
	uint32_t marker_start;

	hud_state_default(&empty);
	empty.map_open = true;

	one = empty;
	one.markers_count = 1;
	marker_default(&one.markers[0], RG_SQUAD_DRONE, 400.0f, 300.0f);

	three = empty;
	three.markers_count = 3;
	marker_default(&three.markers[0], RG_SQUAD_DRONE, 300.0f, 250.0f);
	marker_default(&three.markers[1], RG_SQUAD_DRONE, 600.0f, 350.0f);
	marker_default(&three.markers[2], RG_SQUAD_DRONE, 900.0f, 450.0f);

	selected = three;
	selected.markers[1].selected = true;

	rover = one;
	rover.markers[0].kind = RG_SQUAD_ROVER;
	scientist = one;
	scientist.markers[0].kind = RG_SQUAD_SCIENTIST;
	alert = one;
	alert.markers[0].flags = RG_SQUAD_FLAG_ALERT;
	clamped = one;
	clamped.markers[0].pixels = rg_v2(TEST_W - 8.0f, 300.0f);
	clamped.markers[0].clamped = true;

	rg_hud_build(&empty_list, &empty);
	rg_hud_build(&one_list, &one);
	rg_hud_build(&three_list, &three);
	rg_hud_build(&selected_list, &selected);
	rg_hud_build(&rover_list, &rover);
	rg_hud_build(&scientist_list, &scientist);
	rg_hud_build(&alert_list, &alert);
	rg_hud_build(&clamped_list, &clamped);

	per_marker = (int)one_list.quad_count - (int)empty_list.quad_count;
	RG_CHECK(per_marker > 0);
	RG_CHECK_INT((int)three_list.quad_count - (int)empty_list.quad_count, 3 * per_marker);

	selected_cost = (int)selected_list.quad_count - (int)three_list.quad_count + per_marker;
	RG_CHECK(selected_cost > per_marker);
	RG_CHECK_INT((int)selected_list.quad_count - (int)empty_list.quad_count,
		     2 * per_marker + selected_cost);

	/* The marker block really starts where the map furniture ends. */
	marker_start = first_difference(&empty_list, &one_list);
	RG_CHECK(marker_start > 0);
	RG_CHECK_INT((int)marker_start + per_marker,
		     (int)first_difference(&empty_list, &three_list) + per_marker);

	/* Kind-specific shapes have different footprints. */
	RG_CHECK((int)rover_list.quad_count != (int)one_list.quad_count);
	RG_CHECK((int)scientist_list.quad_count > (int)empty_list.quad_count);
	/* The scientist's mark is a smaller shape than a drone's at the same spot. */
	{
		float drone_span = 0.0f;
		float scientist_span = 0.0f;
		float drone_height = 0.0f;
		float scientist_height = 0.0f;
		uint32_t i;

		for (i = marker_start; i < marker_start + (uint32_t)per_marker; ++i) {
			float span = one_list.quads[i].max.x - one_list.quads[i].min.x;

			if (span > drone_span)
				drone_span = span;
			if (one_list.quads[i].max.y - one_list.quads[i].min.y > drone_height)
				drone_height = one_list.quads[i].max.y - one_list.quads[i].min.y;
		}
		for (i = marker_start; i < marker_start + (uint32_t)per_marker; ++i) {
			float span = scientist_list.quads[i].max.x - scientist_list.quads[i].min.x;

			if (span > scientist_span)
				scientist_span = span;
			if (scientist_list.quads[i].max.y - scientist_list.quads[i].min.y >
			    scientist_height)
				scientist_height =
					scientist_list.quads[i].max.y - scientist_list.quads[i].min.y;
		}
		RG_CHECK(drone_span > 0.0f);
		RG_CHECK(scientist_span < drone_span);
		RG_CHECK(scientist_height <= drone_height);
	}

	/* An alert marker paints the warning colour: red leads every shape quad. */
	{
		uint32_t i;
		int red = 0;

		RG_CHECK_INT(alert_list.quad_count, one_list.quad_count);
		for (i = marker_start; i < marker_start + (uint32_t)per_marker; ++i) {
			rg_vec4 c = alert_list.quads[i].color;

			if (c.x > c.y && c.x > c.z)
				red++;
		}
		RG_CHECK(red >= 5);
		RG_CHECK(alert_list.quads[marker_start].color.x !=
			 one_list.quads[marker_start].color.x);
	}

	/* A clamped marker becomes an arrow: fewer rects, still a marker. */
	RG_CHECK((int)clamped_list.quad_count < (int)one_list.quad_count);
	RG_CHECK((int)clamped_list.quad_count > (int)empty_list.quad_count);

	/* The selected marker's shape itself is drawn larger, not merely stack of
	 * extra rects: the second marker's first shape band is wider when selected.
	 * Selection also prepends a four-rect ring. */
	{
		const uint32_t start = marker_start + (uint32_t)per_marker;
		const float plain_band = three_list.quads[start].max.x - three_list.quads[start].min.x;
		const float selected_band = selected_list.quads[start + 4].max.x -
					    selected_list.quads[start + 4].min.x;

		RG_CHECK(plain_band > 0.0f);
		RG_CHECK(selected_band > plain_band);
	}

	/* Only the selected marker carries its label. */
	RG_CHECK(hud_has_text(&selected_list, "D1"));
	RG_CHECK(!hud_has_text(&one_list, "D1"));

	/* More markers than the array holds is clamped, never read past. */
	{
		static rg_hud_list over_list;
		rg_hud_state over = empty;
		int i;

		over.markers_count = RG_HUD_MAX_MARKERS + 4;
		for (i = 0; i < RG_HUD_MAX_MARKERS; ++i)
			marker_default(&over.markers[i], RG_SQUAD_DRONE,
				       200.0f + (float)i * 20.0f, 200.0f);
		rg_hud_build(&over_list, &over);
		RG_CHECK(over_list.overflow);
		RG_CHECK_INT((int)over_list.quad_count - (int)empty_list.quad_count,
			     RG_HUD_MAX_MARKERS * per_marker);
	}
}

RG_TEST(test_hud_flash_changes_reticle_and_decays)
{
	static rg_hud_list plain_list;
	static rg_hud_list hit_list;
	static rg_hud_list kill_list;
	static rg_hud_list both_list;
	rg_hud_state state;
	rg_vec4 plain_color;
	rg_vec4 hit_color;
	rg_vec4 kill_color;
	rg_vec4 half_color;
	float flash;
	int decays = 0;

	hud_state_default(&state);
	state.weapon = RG_WEAPON_PULSE_R;
	rg_hud_build(&plain_list, &state);
	plain_color = plain_list.quads[0].color;

	state.hit_flash = 1.0f;
	rg_hud_build(&hit_list, &state);
	state.hit_flash = 0.0f;
	state.kill_flash = 1.0f;
	rg_hud_build(&kill_list, &state);
	state.hit_flash = 1.0f;
	rg_hud_build(&both_list, &state);

	RG_CHECK_INT(hit_list.quad_count, plain_list.quad_count + 4);
	RG_CHECK_INT(kill_list.quad_count, plain_list.quad_count + 4);
	RG_CHECK_INT(both_list.quad_count, plain_list.quad_count + 8);

	hit_color = hit_list.quads[0].color;
	kill_color = kill_list.quads[0].color;
	RG_CHECK(hit_color.x != plain_color.x || hit_color.y != plain_color.y);
	RG_CHECK(kill_color.x != plain_color.x);
	RG_CHECK(kill_color.x > kill_color.y && kill_color.x > kill_color.z);

	/* The flash changes the count and the colour, not the reticle geometry. */
	RG_CHECK(hit_list.quads[0].min.x == plain_list.quads[0].min.x);
	RG_CHECK(hit_list.quads[3].max.y == plain_list.quads[3].max.y);
	RG_CHECK(hit_list.quads[0].min.y == plain_list.quads[0].min.y);

	/* Half a flash is halfway between the plain and the full-hit colour. */
	state.hit_flash = 0.5f;
	state.kill_flash = 0.0f;
	rg_hud_build(&hit_list, &state);
	half_color = hit_list.quads[0].color;
	RG_CHECK_INT(hit_list.quad_count, plain_list.quad_count + 4);
	RG_CHECK(fabsf(half_color.x - plain_color.x) < fabsf(kill_color.x - plain_color.x));

	/* Decay: the caller scales the value each frame; at zero the frame is
	 * pixel-identical to the unflashed one again. */
	flash = 1.0f;
	while (flash > 0.0f && decays < 1000) {
		flash *= 0.7f;
		if (flash < 1e-3f)
			flash = 0.0f;
		state.hit_flash = flash;
		state.kill_flash = flash;
		rg_hud_build(&hit_list, &state);
		decays++;
		RG_CHECK(hit_list.quad_count <= both_list.quad_count);
	}
	RG_CHECK(decays > 10);
	RG_CHECK(decays < 1000);
	RG_CHECK_INT(hit_list.quad_count, plain_list.quad_count);
	RG_CHECK_INT(hit_list.text_count, plain_list.text_count);
	RG_CHECK(hit_list.quads[0].color.x == plain_color.x);
	RG_CHECK(hit_list.quads[0].color.y == plain_color.y);
	RG_CHECK(hit_list.quads[0].color.w == plain_color.w);
}

RG_TEST(test_hud_map_open_hides_weapon_readout)
{
	static rg_hud_list list;
	rg_hud_state state;
	const char *name = rg_hud_weapon_name(RG_WEAPON_PULSE_R);

	hud_state_default(&state);
	state.weapon = RG_WEAPON_PULSE_R;
	state.heat[RG_WEAPON_PULSE_R] = 0.4f;

	rg_hud_build(&list, &state);
	RG_CHECK(hud_has_text(&list, name));
	RG_CHECK(hud_has_text(&list, "READY 60%"));

	state.map_open = true;
	rg_hud_build(&list, &state);
	RG_CHECK(!hud_has_text(&list, name));
	RG_CHECK(!hud_has_text_prefix(&list, "READY"));
	RG_CHECK(!hud_has_text_prefix(&list, "VENTING"));
	RG_CHECK(!hud_has_text_prefix(&list, "CYCLING"));

	/* The robot's own status stays on screen while the map is up. */
	RG_CHECK(hud_has_text_prefix(&list, "PWR"));
	RG_CHECK(hud_has_text_prefix(&list, "SPD"));

	RG_CHECK_STR(rg_hud_weapon_name(RG_WEAPON_ARC_L), "ARC EMITTER");
	RG_CHECK_STR(rg_hud_weapon_name(RG_WEAPON_PULSE_R), "PULSE RIFLE");
	RG_CHECK_STR(rg_hud_weapon_name(RG_WEAPON_CANNON_BACK), "LINEAR CANNON");
	RG_CHECK_STR(rg_hud_weapon_name(-1), "");
	RG_CHECK_STR(rg_hud_weapon_name(RG_WEAPON_COUNT), "");

	/* Overheat and cooldown replace the numeric readout with the state name. */
	state.map_open = false;
	state.overheated = true;
	rg_hud_build(&list, &state);
	RG_CHECK(hud_has_text(&list, "VENTING"));
	state.overheated = false;
	state.ready[RG_WEAPON_PULSE_R] = false;
	rg_hud_build(&list, &state);
	RG_CHECK(hud_has_text(&list, "CYCLING"));

	/* An out-of-range weapon index falls back to the first weapon. */
	state.ready[RG_WEAPON_PULSE_R] = true;
	state.weapon = 7;
	rg_hud_build(&list, &state);
	RG_CHECK(hud_has_text(&list, rg_hud_weapon_name(RG_WEAPON_ARC_L)));
}

RG_TEST(test_hud_weapon_bars_are_real_fractions)
{
	static rg_hud_list low_list;
	static rg_hud_list high_list;
	static rg_hud_list full_list;
	static rg_hud_list empty_list;
	rg_hud_state state;
	uint32_t index = 0;
	float low_width;
	float high_width;

	hud_state_default(&state);
	state.weapon = RG_WEAPON_ARC_L;
	state.heat[RG_WEAPON_ARC_L] = 0.25f;
	rg_hud_build(&low_list, &state);
	state.heat[RG_WEAPON_ARC_L] = 0.75f;
	rg_hud_build(&high_list, &state);

	/* Exactly one rect moves: the heat fill. */
	RG_CHECK_INT(differing_quads(&low_list, &high_list, &index), 1);
	if (index == 0) {
		RG_CHECK(index > 0);
		return;
	}
	low_width = low_list.quads[index].max.x - low_list.quads[index].min.x;
	high_width = high_list.quads[index].max.x - high_list.quads[index].min.x;
	RG_CHECK(low_width > 0.0f);
	RG_CHECK(fabsf(high_width / low_width - 3.0f) < 1e-3f);
	RG_CHECK(low_list.quads[index].min.x == high_list.quads[index].min.x);
	RG_CHECK(low_list.quads[index].min.y == high_list.quads[index].min.y);
	RG_CHECK(low_list.quads[index].max.y == high_list.quads[index].max.y);

	/* Full heat fills its track exactly; empty heat draws no fill at all. */
	state.heat[RG_WEAPON_ARC_L] = 1.0f;
	rg_hud_build(&full_list, &state);
	state.heat[RG_WEAPON_ARC_L] = 0.0f;
	rg_hud_build(&empty_list, &state);
	RG_CHECK_INT((int)full_list.quad_count, (int)low_list.quad_count);
	RG_CHECK_INT((int)empty_list.quad_count, (int)low_list.quad_count - 1);
	RG_CHECK(fabsf((full_list.quads[index].max.x - full_list.quads[index].min.x) / low_width -
		       4.0f) < 1e-3f);
	RG_CHECK(full_list.quads[index - 1].min.x == full_list.quads[index].min.x);
	RG_CHECK(full_list.quads[index - 1].max.x == full_list.quads[index].max.x);
	RG_CHECK(full_list.quads[index - 1].min.y == full_list.quads[index].min.y);

	/* Energy is a separate fraction on its own track. */
	{
		static rg_hud_list half_list;
		static rg_hud_list quarter_list;
		uint32_t energy_index = 0;
		float half_width;
		float quarter_width;

		hud_state_default(&state);
		state.energy[RG_WEAPON_ARC_L] = 0.5f;
		rg_hud_build(&half_list, &state);
		state.energy[RG_WEAPON_ARC_L] = 0.25f;
		rg_hud_build(&quarter_list, &state);
		RG_CHECK_INT(differing_quads(&half_list, &quarter_list, &energy_index), 1);
		half_width = half_list.quads[energy_index].max.x -
			     half_list.quads[energy_index].min.x;
		quarter_width = quarter_list.quads[energy_index].max.x -
				quarter_list.quads[energy_index].min.x;
		RG_CHECK(fabsf(half_width / quarter_width - 2.0f) < 1e-3f);
		/* The fill grows from its own track's left edge, not the heat bar's. */
		RG_CHECK(half_list.quads[energy_index].min.x ==
			 half_list.quads[energy_index - 1].min.x);
		RG_CHECK(half_list.quads[energy_index].min.y ==
			 half_list.quads[energy_index - 1].min.y);
	}

	/* The cannon's deploy and charge gauges read their own fractions. */
	{
		static rg_hud_list idle_list;
		static rg_hud_list ready_list;
		uint32_t cannon_index = 0;

		hud_state_default(&state);
		state.weapon = RG_WEAPON_CANNON_BACK;
		rg_hud_build(&idle_list, &state);
		state.charge = 0.5f;
		state.deploy = 1.0f;
		rg_hud_build(&ready_list, &state);
		RG_CHECK((int)ready_list.quad_count > (int)idle_list.quad_count);
		RG_CHECK(differing_quads(&idle_list, &ready_list, &cannon_index) >= 1);
	}
}

RG_TEST(test_hud_status_reads_battery_and_speed)
{
	static rg_hud_list low_list;
	static rg_hud_list high_list;
	static rg_hud_list flat_list;
	rg_hud_state state;
	uint32_t index = 0;
	uint32_t i;
	float low_width;
	bool found_battery_text = false;
	bool found_speed_text = false;

	hud_state_default(&state);
	state.battery = 0.25f;
	state.speed = 7.5f;
	rg_hud_build(&low_list, &state);
	state.battery = 0.75f;
	rg_hud_build(&high_list, &state);

	RG_CHECK_INT(differing_quads(&low_list, &high_list, &index), 1);
	low_width = low_list.quads[index].max.x - low_list.quads[index].min.x;
	RG_CHECK(low_width > 0.0f);
	RG_CHECK(fabsf((high_list.quads[index].max.x - high_list.quads[index].min.x) / low_width -
		       3.0f) < 1e-3f);

	/* The readout sits at the bottom of the frame and carries the numbers. */
	for (i = 0; i < low_list.text_count; ++i) {
		const rg_hud_text *run = &low_list.texts[i];

		if (strcmp(run->text, "PWR 25%") == 0) {
			found_battery_text = true;
			RG_CHECK(run->position.y > TEST_H * 0.8f);
		}
		if (strcmp(run->text, "SPD 7.5 m/s") == 0) {
			found_speed_text = true;
			RG_CHECK(run->position.y > TEST_H * 0.8f);
		}
	}
	RG_CHECK(found_battery_text);
	RG_CHECK(found_speed_text);

	/* Formatting: zero, saturation above 1, a negative speed, one decimal. */
	state.battery = 0.0f;
	state.speed = 0.0f;
	rg_hud_build(&flat_list, &state);
	RG_CHECK(hud_has_text(&flat_list, "PWR 0%"));
	RG_CHECK(hud_has_text(&flat_list, "SPD 0.0 m/s"));
	RG_CHECK_INT(flat_list.quad_count, (int)low_list.quad_count - 1);
	state.battery = 2.0f;
	state.speed = -3.25f;
	rg_hud_build(&flat_list, &state);
	RG_CHECK(hud_has_text(&flat_list, "PWR 100%"));
	RG_CHECK(hud_has_text(&flat_list, "SPD -3.3 m/s"));
	state.battery = 0.375f;
	state.speed = 1234.5f;
	rg_hud_build(&flat_list, &state);
	RG_CHECK(hud_has_text(&flat_list, "PWR 38%"));
	RG_CHECK(hud_has_text(&flat_list, "SPD 999.9 m/s"));
}

RG_TEST(test_hud_build_is_deterministic)
{
	static rg_hud_list a;
	static rg_hud_list b;
	rg_hud_state state;
	uint32_t i;

	hud_state_default(&state);
	state.weapon = RG_WEAPON_CANNON_BACK;
	state.deploy = 0.5f;
	state.charge = 0.25f;
	state.heat[RG_WEAPON_CANNON_BACK] = 0.6f;
	state.energy[RG_WEAPON_CANNON_BACK] = 0.3f;
	state.spread = 0.08f;
	state.hit_flash = 0.4f;
	state.kill_flash = 0.2f;
	state.damage = 0.3f;
	state.battery = 0.42f;
	state.speed = 12.375f;
	state.prompt = "HOLD E TO REPAIR";
	state.subtitle = "DRONE D2 OFFLINE";
	state.transition = 0.45f;

	rg_hud_build(&a, &state);
	rg_hud_build(&b, &state);

	RG_CHECK_INT(a.quad_count, b.quad_count);
	RG_CHECK_INT(a.text_count, b.text_count);
	RG_CHECK_INT(a.pool_used, b.pool_used);
	RG_CHECK_INT(a.overflow, b.overflow);
	RG_CHECK(a.quad_count > 0);
	for (i = 0; i < a.quad_count; ++i) {
		RG_CHECK(a.quads[i].min.x == b.quads[i].min.x);
		RG_CHECK(a.quads[i].min.y == b.quads[i].min.y);
		RG_CHECK(a.quads[i].max.x == b.quads[i].max.x);
		RG_CHECK(a.quads[i].max.y == b.quads[i].max.y);
		RG_CHECK(a.quads[i].color.x == b.quads[i].color.x);
		RG_CHECK(a.quads[i].color.w == b.quads[i].color.w);
	}
	RG_CHECK(memcmp(a.pool, b.pool, a.pool_used) == 0);
	for (i = 0; i < a.text_count; ++i) {
		RG_CHECK_INT(a.texts[i].size, b.texts[i].size);
		RG_CHECK_INT(a.texts[i].align, b.texts[i].align);
		RG_CHECK(a.texts[i].position.y == b.texts[i].position.y);
		RG_CHECK_STR(a.texts[i].text, b.texts[i].text);
	}

	/* Everything drawn stays inside the viewport. */
	for (i = 0; i < a.quad_count; ++i) {
		RG_CHECK(a.quads[i].min.x >= 0.0f);
		RG_CHECK(a.quads[i].max.x <= TEST_W + 1.0f);
		RG_CHECK(a.quads[i].min.y >= 0.0f);
		RG_CHECK(a.quads[i].max.y <= TEST_H + 1.0f);
		RG_CHECK(a.quads[i].min.x < a.quads[i].max.x);
		RG_CHECK(a.quads[i].min.y < a.quads[i].max.y);
	}
	for (i = 0; i < a.text_count; ++i) {
		RG_CHECK(a.texts[i].position.x >= 0.0f);
		RG_CHECK(a.texts[i].position.x <= TEST_W);
		RG_CHECK(a.texts[i].position.y >= 0.0f);
		RG_CHECK(a.texts[i].position.y <= TEST_H);
		RG_CHECK(a.texts[i].size > 0.0f);
	}

	/* Same state, different viewport: still deterministic, still in bounds. */
	state.pixels = rg_v2(1920.0f, 1080.0f);
	rg_hud_build(&a, &state);
	rg_hud_build(&b, &state);
	RG_CHECK_INT(a.quad_count, b.quad_count);
	for (i = 0; i < a.text_count; ++i)
		RG_CHECK_STR(a.texts[i].text, b.texts[i].text);
	for (i = 0; i < a.quad_count; ++i) {
		RG_CHECK(a.quads[i].max.x <= 1920.0f + 1.0f);
		RG_CHECK(a.quads[i].max.y <= 1080.0f + 1.0f);
	}
}

RG_TEST(test_hud_reticle_tracks_spread)
{
	static rg_hud_list tight_list;
	static rg_hud_list wide_list;
	rg_hud_state state;
	float tight_gap;
	float wide_gap;

	hud_state_default(&state);
	state.spread = 0.02f;
	rg_hud_build(&tight_list, &state);
	state.spread = 0.25f;
	rg_hud_build(&wide_list, &state);

	/* The top arm ends `gap` pixels above the centre, and the gap is the module's
	 * own number rather than a second copy of the formula. */
	tight_gap = TEST_H * 0.5f - tight_list.quads[0].max.y;
	wide_gap = TEST_H * 0.5f - wide_list.quads[0].max.y;
	RG_CHECK(fabsf(tight_gap - rg_hud_crosshair_gap(0.02f, state.fov_y, TEST_H)) < 1e-3f);
	RG_CHECK(fabsf(wide_gap - rg_hud_crosshair_gap(0.25f, state.fov_y, TEST_H)) < 1e-3f);
	RG_CHECK(wide_gap > tight_gap);

	/* The reticle is centred horizontally and its arms are symmetric. */
	RG_CHECK(fabsf(tight_list.quads[0].min.x + tight_list.quads[0].max.x - TEST_W) < 1e-3f);
	RG_CHECK(fabsf(tight_list.quads[0].max.y + tight_list.quads[1].min.y - TEST_H) < 1e-3f);
	RG_CHECK_INT(tight_list.quad_count, wide_list.quad_count);

	/* A state that leaves the field of view at zero uses 60 degrees. */
	{
		static rg_hud_list explicit_list;
		static rg_hud_list default_list;

		state.fov_y = 60.0f * RG_DEG_TO_RAD;
		state.spread = 0.1f;
		rg_hud_build(&explicit_list, &state);
		state.fov_y = 0.0f;
		rg_hud_build(&default_list, &state);
		RG_CHECK_INT(default_list.quad_count, explicit_list.quad_count);
		RG_CHECK(default_list.quads[0].max.y == explicit_list.quads[0].max.y);
	}
}
