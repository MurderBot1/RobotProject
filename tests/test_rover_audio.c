#include "harness.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "rover/rg_rover_audio.h"
#include "rover_fixture.h"

/* The rover's sound is a function of its state, so it is testable without a device:
 * a recording sink stands in for the mixer. These cases check the things a listener
 * would notice immediately — silence at rest, pitch that tracks the wheels, tyre
 * noise that tracks the ground rather than the speed, and one thump per landing
 * rather than a drone for as long as the suspension is loaded. */

typedef struct {
	rg_rover_voice_state voices[RG_ROVER_VOICE_COUNT];
	uint32_t voice_updates;
	rg_rover_event events[64];
	uint32_t event_count;
} recorder;

static void record_voice(void *user, rg_rover_voice_kind kind, const rg_rover_voice_state *state)
{
	recorder *r = user;

	if (!r || (int)kind >= RG_ROVER_VOICE_COUNT) {
		return;
	}
	r->voices[kind] = *state;
	r->voice_updates++;
}

static void record_event(void *user, const rg_rover_event *event)
{
	recorder *r = user;

	if (!r || r->event_count >= 64u) {
		return;
	}
	r->events[r->event_count] = *event;
	r->event_count++;
}

static rg_rover_audio_sink make_sink(recorder *r)
{
	rg_rover_audio_sink sink;

	sink.user = r;
	sink.set_voice = record_voice;
	sink.play = record_event;
	return sink;
}

static void run_ticks(rg_rover *rover, const rg_rover_world *world, rg_rover_controls controls,
		      rg_rover_audio *audio, rg_rover_audio_sink *sink, int ticks)
{
	for (int i = 0; i < ticks; ++i) {
		rg_rover_step(rover, world, &controls, TEST_TICK);
		rg_rover_audio_update(audio, rover, sink);
	}
}

RG_TEST(test_rover_audio_is_quiet_at_rest)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_audio audio;
	recorder rec;
	rg_rover_audio_sink sink = make_sink(&rec);
	rg_rover_controls idle = { 0.0f, 0.0f, 0.0f, false, false };

	memset(&rec, 0, sizeof(rec));
	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &adapter, idle, &audio, &sink, 180);

	RG_CHECK_INT(rec.event_count, 0);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_GRAVEL].gain < 0.02f);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_BRAKE].gain < 0.02f);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_SERVO].gain < 0.02f);
	/* The motors idle audibly even standing still: it reads as "running". */
	RG_CHECK(rec.voices[RG_ROVER_VOICE_MOTOR].gain > 0.05f);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_MOTOR].gain < 0.30f);
}

RG_TEST(test_rover_audio_pitch_follows_the_wheels)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_audio audio;
	recorder rec;
	rg_rover_audio_sink sink = make_sink(&rec);
	rg_rover_controls drive = { 1.0f, 0.0f, 0.0f, false, false };
	float resting_pitch;

	memset(&rec, 0, sizeof(rec));
	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &adapter, drive, &audio, &sink, 10);
	resting_pitch = rec.voices[RG_ROVER_VOICE_MOTOR].pitch;

	run_ticks(&rover, &adapter, drive, &audio, &sink, 300);
	RG_CHECK(rover.speed > 5.0f);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_MOTOR].pitch > resting_pitch + 0.25f);
	RG_CHECK(rec.voices[RG_ROVER_VOICE_MOTOR].gain > 0.4f);
	/* Rolling on rock at speed is loud gravel. */
	RG_CHECK(rec.voices[RG_ROVER_VOICE_GRAVEL].gain > 0.15f);
	RG_CHECK(rec.event_count < 4u);
}

RG_TEST(test_rover_audio_tyre_noise_follows_the_ground)
{
	rg_rover rover;
	rg_rover_audio audio;
	recorder dust_rec;
	recorder rock_rec;
	rg_rover_audio_sink dust_sink = make_sink(&dust_rec);
	rg_rover_audio_sink rock_sink = make_sink(&rock_rec);
	rg_rover_controls drive = { 1.0f, 0.0f, 0.0f, false, false };
	test_world dust = { 0.0f, 0.0f, 1.0f, RG_SURFACE_DUST };
	test_world rock = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world dust_adapter = make_world(&dust);
	rg_rover_world rock_adapter = make_world(&rock);

	memset(&dust_rec, 0, sizeof(dust_rec));
	memset(&rock_rec, 0, sizeof(rock_rec));

	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &dust_adapter, drive, &audio, &dust_sink, 240);

	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &rock_adapter, drive, &audio, &rock_sink, 240);

	RG_CHECK(rock_rec.voices[RG_ROVER_VOICE_GRAVEL].gain >
		 dust_rec.voices[RG_ROVER_VOICE_GRAVEL].gain + 0.05f);
	RG_CHECK(rock_rec.voices[RG_ROVER_VOICE_GRAVEL].pitch >
		 dust_rec.voices[RG_ROVER_VOICE_GRAVEL].pitch);
}

RG_TEST(test_rover_audio_thumps_once_per_landing)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_audio audio;
	recorder rec;
	rg_rover_audio_sink sink = make_sink(&rec);
	rg_rover_controls idle = { 0.0f, 0.0f, 0.0f, false, false };
	int thumps = 0;
	int impacts = 0;

	memset(&rec, 0, sizeof(rec));
	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &adapter, idle, &audio, &sink, 60);

	/* Drop it from two metres above its ride height and let it land. */
	rg_rover_place(&rover, rg_v3(0.0f, 2.75f, 0.0f), rg_quat_identity());
	rover.velocity = rg_v3(0.0f, -2.0f, 0.0f);
	run_ticks(&rover, &adapter, idle, &audio, &sink, 180);

	/* Let it settle with no further input: a loaded suspension must not drone. */
	run_ticks(&rover, &adapter, idle, &audio, &sink, 240);

	for (uint32_t i = 0; i < rec.event_count; ++i) {
		if (rec.events[i].kind == RG_ROVER_EVENT_THUMP) {
			thumps++;
		} else {
			impacts++;
		}
		RG_CHECK(rec.events[i].strength >= 0.0f && rec.events[i].strength <= 1.0f);
	}
	RG_CHECK(thumps + impacts >= 1);
	RG_CHECK(thumps + impacts <= 4);
	RG_CHECK(fabsf(rover.position.y - 0.75f) < 0.05f);
}

RG_TEST(test_rover_audio_is_deterministic)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_SCREE };
	rg_rover_world adapter = make_world(&world);
	rg_rover rover;
	rg_rover_audio audio;
	recorder first;
	recorder second;
	rg_rover_audio_sink sink_a = make_sink(&first);
	rg_rover_audio_sink sink_b = make_sink(&second);
	rg_rover_controls drive = { 0.8f, 0.0f, 0.4f, false, false };

	memset(&first, 0, sizeof(first));
	memset(&second, 0, sizeof(second));

	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &adapter, drive, &audio, &sink_a, 240);

	rg_rover_audio_init(&audio);
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	run_ticks(&rover, &adapter, drive, &audio, &sink_b, 240);

	RG_CHECK_INT(first.voice_updates, second.voice_updates);
	RG_CHECK_INT(first.event_count, second.event_count);
	for (int i = 0; i < (int)RG_ROVER_VOICE_COUNT; ++i) {
		RG_CHECK(first.voices[i].gain == second.voices[i].gain);
		RG_CHECK(first.voices[i].pitch == second.voices[i].pitch);
	}
	RG_CHECK(first.voice_updates >= 240u * (uint32_t)RG_ROVER_VOICE_COUNT);
}
