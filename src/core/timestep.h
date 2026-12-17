#ifndef RG_CORE_TIMESTEP_H
#define RG_CORE_TIMESTEP_H

/* Fixed-timestep accumulator. Simulation advances in whole multiples of the
   tick length regardless of frame rate, and a long stall (debugger, disk hitch,
   machine sleep) is absorbed instead of replayed as a burst of catch-up ticks. */

typedef void (*rg_tick_fn)(void *context, double dt);

typedef struct {
	double step;
	double max_frame;
	double accumulator;
	unsigned long long ticks;
} rg_clock;

void rg_clock_init(rg_clock *clock, double step, double max_frame);

/* Consumes one frame of wall-clock time, calls tick for every whole step it
   covers, and returns how many ticks ran. frame_seconds is clamped to
   [0, max_frame]. */
int rg_clock_advance(rg_clock *clock, double frame_seconds, rg_tick_fn tick, void *context);

/* Fraction of the current step already elapsed, in [0, 1). */
double rg_clock_alpha(const rg_clock *clock);

#endif
