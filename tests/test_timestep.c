#include "harness.h"

#include <math.h>

#include "tests.h"
#include "timestep.h"

typedef struct {
	int calls;
	double last_dt;
} counter;

static void count_tick(void *context, double dt)
{
	counter *state = context;

	state->calls++;
	state->last_dt = dt;
}

/* Every delta below is a whole multiple of the step or an exact binary fraction,
   so tick counts are deterministic rather than tolerance-based. */
RG_TEST(test_timestep_emits_one_tick_per_step)
{
	rg_clock clock;
	counter state = { 0, 0.0 };

	rg_clock_init(&clock, 0.125, 1.0);
	RG_CHECK_INT(rg_clock_advance(&clock, 0.125, count_tick, &state), 1);
	RG_CHECK_INT(state.calls, 1);
	RG_CHECK(state.last_dt == 0.125);
	RG_CHECK_INT(clock.ticks, 1);

	RG_CHECK_INT(rg_clock_advance(&clock, 0.375, count_tick, &state), 3);
	RG_CHECK_INT(clock.ticks, 4);
	RG_CHECK_INT(rg_clock_advance(&clock, 0.0, count_tick, &state), 0);
}

RG_TEST(test_timestep_keeps_the_remainder)
{
	rg_clock clock;
	counter state = { 0, 0.0 };

	rg_clock_init(&clock, 0.125, 1.0);

	RG_CHECK_INT(rg_clock_advance(&clock, 0.0625, count_tick, &state), 0);
	RG_CHECK_INT(rg_clock_advance(&clock, 0.0625, count_tick, &state), 1);
	RG_CHECK_INT(clock.ticks, 1);
}

RG_TEST(test_timestep_clamps_long_frames)
{
	rg_clock clock;
	counter state = { 0, 0.0 };

	rg_clock_init(&clock, 0.125, 0.5);
	/* A 10 s stall becomes the 0.5 s budget, so four ticks, not eighty. */
	RG_CHECK_INT(rg_clock_advance(&clock, 10.0, count_tick, &state), 4);
	RG_CHECK_INT(clock.ticks, 4);
}

RG_TEST(test_timestep_reports_alpha)
{
	rg_clock clock;
	counter state = { 0, 0.0 };

	rg_clock_init(&clock, 0.125, 1.0);
	RG_CHECK(rg_clock_alpha(&clock) == 0.0);
	rg_clock_advance(&clock, 0.0625, count_tick, &state);
	RG_CHECK(rg_clock_alpha(&clock) == 0.5);
	rg_clock_advance(&clock, 0.0625, count_tick, &state);
	RG_CHECK(rg_clock_alpha(&clock) == 0.0);
}

RG_TEST(test_timestep_ignores_bad_deltas)
{
	rg_clock clock;
	counter state = { 0, 0.0 };

	rg_clock_init(&clock, 0.125, 1.0);
	RG_CHECK_INT(rg_clock_advance(&clock, -5.0, count_tick, &state), 0);
	RG_CHECK_INT(rg_clock_advance(&clock, NAN, count_tick, &state), 0);
	RG_CHECK_INT(clock.ticks, 0);

	/* A degenerate setup must still make progress rather than spin forever. */
	rg_clock_init(&clock, 0.0, 0.0);
	RG_CHECK(clock.step > 0.0);
	RG_CHECK(clock.max_frame >= clock.step);
	RG_CHECK_INT(rg_clock_advance(&clock, 0.5, count_tick, &state), 1);
}
