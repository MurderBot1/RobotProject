#ifndef RG_ROVER_AUDIO_H
#define RG_ROVER_AUDIO_H

/* The rover's voice: six hub motors, tyres grinding across three ground types, the
 * brake, and the steering servo. Every sound is designed here as numbers — gain and
 * pitch for four continuous voices plus events for impacts — and handed to a sink.
 * The game's sink turns a voice into an `rg_synth_patch` and an event into one
 * `rg_mixer_play`; the tests' sink records what it was told. Nothing here allocates,
 * touches a device or reads a clock, so the whole sound is testable headless.
 *
 * Contract
 *  - Called once per fixed tick, after `rg_rover_step`, on the main thread.
 *  - A continuous voice is *reported every tick*, silent ones included, so a sink
 *    can keep a persistent mixer voice and update it rather than retrigger it.
 *  - An event is a transition, never a level: a rover resting on a rock makes no
 *    noise every tick, and one landing makes one thump.
 *  - Deterministic: the same state stream produces the same voice and event stream.
 */

#include <stdbool.h>

#include "rg_rover.h"

typedef enum {
	/* Hub motor whine; pitch follows wheel speed, gain follows load. */
	RG_ROVER_VOICE_MOTOR = 0,
	/* Tyres on the ground: rises with slip and with the surface's coarseness. */
	RG_ROVER_VOICE_GRAVEL,
	/* Service brake while moving. */
	RG_ROVER_VOICE_BRAKE,
	/* Steering servo: moves only while the rack is travelling. */
	RG_ROVER_VOICE_SERVO,
	RG_ROVER_VOICE_COUNT
} rg_rover_voice_kind;

typedef struct {
	float gain;	/* 0..1; 0 means silent this tick */
	float pitch;	/* multiplier on the design's base frequency, 1 = nominal */
	rg_vec3 position; /* world position of the source */
} rg_rover_voice_state;

typedef enum {
	/* Suspension hit a bump stop: strength scales with the worst wheel's impact. */
	RG_ROVER_EVENT_THUMP = 0,
	/* One-off landing or collision. */
	RG_ROVER_EVENT_IMPACT,
	RG_ROVER_EVENT_COUNT
} rg_rover_event_kind;

typedef struct {
	rg_rover_event_kind kind;
	rg_vec3 position;
	float strength; /* 0..1 */
} rg_rover_event;

typedef struct {
	void (*set_voice)(void *user, rg_rover_voice_kind kind, const rg_rover_voice_state *state);
	void (*play)(void *user, const rg_rover_event *event);
	void *user;
} rg_rover_audio_sink;

typedef struct {
	/* Last reported pitch per voice, so a sink can glide rather than step. */
	float pitch[RG_ROVER_VOICE_COUNT];
	float worst_impact;
	rg_vec3 previous_position;
	/* Cleared when a hit is reported and set again only once the suspension has
	   settled, so one landing is one thump rather than a clatter of repeats. */
	bool armed;
	bool primed;
} rg_rover_audio;

void rg_rover_audio_init(rg_rover_audio *audio);

/* Reports every voice and any event for this tick. `listener` may be NULL, in which
   case the voices are still positioned in the world. */
void rg_rover_audio_update(rg_rover_audio *audio, const rg_rover *rover,
			   const rg_rover_audio_sink *sink);

/* The design numbers, exposed so the mixer side and the tests agree on them. */
#define RG_ROVER_MOTOR_BASE_HZ 46.0f
#define RG_ROVER_GRAVEL_BASE_HZ 210.0f
#define RG_ROVER_BRAKE_BASE_HZ 900.0f
#define RG_ROVER_SERVO_BASE_HZ 320.0f
#define RG_ROVER_TOP_SPEED 15.6f

#endif
