#include "timestep.h"

/* Guards against a step or frame budget that would never (or endlessly) tick. */
#define RG_CLOCK_EPSILON 1e-9

void rg_clock_init(rg_clock *clock, double step, double max_frame)
{
	if (!clock) {
		return;
	}

	if (step < RG_CLOCK_EPSILON) {
		step = RG_CLOCK_EPSILON;
	}
	if (max_frame < step) {
		max_frame = step;
	}

	clock->step = step;
	clock->max_frame = max_frame;
	clock->accumulator = 0.0;
	clock->ticks = 0;
}

int rg_clock_advance(rg_clock *clock, double frame_seconds, rg_tick_fn tick, void *context)
{
	int ran = 0;

	if (!clock || !tick) {
		return 0;
	}

	if (!(frame_seconds > 0.0)) {
		frame_seconds = 0.0;
	}
	if (frame_seconds > clock->max_frame) {
		frame_seconds = clock->max_frame;
	}

	clock->accumulator += frame_seconds;

	while (clock->accumulator > 0.0 &&
	       clock->accumulator + RG_CLOCK_EPSILON >= clock->step) {
		tick(context, clock->step);
		clock->accumulator -= clock->step;
		if (clock->accumulator < 0.0) {
			/* Rounding can leave a hair below zero; anything that small is gone. */
			clock->accumulator = 0.0;
		}
		clock->ticks++;
		ran++;
	}

	return ran;
}

double rg_clock_alpha(const rg_clock *clock)
{
	double alpha;

	if (!clock || clock->step <= 0.0) {
		return 0.0;
	}

	alpha = clock->accumulator / clock->step;
	if (alpha < 0.0) {
		return 0.0;
	}
	if (alpha >= 1.0) {
		return 1.0 - RG_CLOCK_EPSILON;
	}
	return alpha;
}
