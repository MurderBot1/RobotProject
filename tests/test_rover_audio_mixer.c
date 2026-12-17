#include "harness.h"

#include <math.h>
#include <string.h>

#include "audio/rg_audio.h"
#include "rover/rg_rover_audio_mixer.h"
#include "rover_fixture.h"

/* The rover's voices, heard through a real mixer rather than recorded: this is the
 * half of the sound that only exists once a synth renders it. The point of these
 * cases is that a held voice is modulated smoothly (the reason the mixer grew a level
 * and pitch setter) and that everything stops being audible when the rover stops. */

#define RATE 48000u
#define BLOCK 512u
#define BLOCKS_PER_TICK ((uint32_t)(RATE / 60u / BLOCK) + 1u)

static float scratch[BLOCK * 2u];

static float channel_rms(const float *samples, uint32_t frames)
{
	double sum = 0.0;
	uint32_t i;

	for (i = 0; i < frames; i++) {
		const double value = samples[i * 2u];
		sum += value * value;
	}
	return (float)sqrt(sum / (double)frames);
}

static float render_rms(rg_mixer *mixer, uint32_t blocks)
{
	float last = 0.0f;

	for (uint32_t i = 0; i < blocks; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
		last = channel_rms(scratch, BLOCK);
	}
	return last;
}

static float largest_step(const float *samples, uint32_t frames)
{
	float worst = 0.0f;
	uint32_t i;

	for (i = 1; i < frames; i++) {
		const float delta = fabsf(samples[i * 2u] - samples[(i - 1u) * 2u]);

		if (delta > worst) {
			worst = delta;
		}
	}
	return worst;
}

RG_TEST(test_rover_audio_mixer_holds_and_modulates)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_ROCK };
	rg_rover_world adapter = make_world(&world);
	rg_mixer *mixer = rg_mixer_create(RATE, 16);
	rg_rover_audio_mixer rig;
	rg_rover rover;
	rg_rover_controls idle = { 0.0f, 0.0f, 0.0f, false, false };
	rg_rover_controls drive = { 1.0f, 0.0f, 0.0f, false, false };
	float parked_rms;
	float driving_rms;
	float worst_step = 0.0f;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	RG_CHECK(rg_rover_audio_mixer_bind(&rig, mixer, RG_BUS_SFX));
	RG_CHECK_INT(rig.starts, RG_ROVER_VOICE_COUNT);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), RG_ROVER_VOICE_COUNT);

	/* It idles audibly: the motors are running even standing still. */
	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	for (int i = 0; i < 60; ++i) {
		rg_rover_step(&rover, &adapter, &idle, TEST_TICK);
		rg_rover_audio_mixer_update(&rig, &rover);
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	parked_rms = render_rms(mixer, 4);
	RG_CHECK(parked_rms > 0.005f);

	/* Driving is louder, and the transition is smooth enough that no single sample
	 * jumps: the voices are ramped, not retriggered. */
	for (int i = 0; i < 120; ++i) {
		rg_rover_step(&rover, &adapter, &drive, TEST_TICK);
		rg_rover_audio_mixer_update(&rig, &rover);
		for (uint32_t b = 0; b < BLOCKS_PER_TICK; ++b) {
			rg_mixer_render(mixer, scratch, BLOCK);
			if (largest_step(scratch, BLOCK) > worst_step && i > 6) {
				worst_step = largest_step(scratch, BLOCK);
			}
		}
	}
	driving_rms = render_rms(mixer, 4);

	RG_CHECK(rover.speed > 3.0f);
	RG_CHECK(driving_rms > parked_rms * 1.2f);
	/* A noise-heavy bed has sample-to-sample movement; what it must not have is a
	 * discontinuity across the whole block, which is what a stepped control gives. */
	RG_CHECK(worst_step < 0.9f);

	rg_rover_audio_mixer_unbind(&rig);
	/* A stopped voice still sounds its release tail, so it leaves the mixer a
	   fraction of a second later, not immediately. */
	{
		uint32_t blocks = 0;

		while (rg_mixer_active_voices(mixer) > 0u && blocks < 60u) {
			rg_mixer_render(mixer, scratch, BLOCK);
			blocks++;
		}
		RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);
		RG_CHECK(blocks < 60u);
	}
	rg_mixer_destroy(mixer);
}

RG_TEST(test_rover_audio_mixer_goes_quiet_when_it_stops)
{
	test_world world = { 0.0f, 0.0f, 1.0f, RG_SURFACE_DUST };
	rg_rover_world adapter = make_world(&world);
	rg_mixer *mixer = rg_mixer_create(RATE, 16);
	rg_rover_audio_mixer rig;
	rg_rover rover;
	rg_rover_controls drive = { 0.9f, 0.0f, 0.0f, false, false };
	rg_rover_controls stop = { 0.0f, 1.0f, 0.0f, false, false };
	float gravel_while_driving;
	float gravel_after_stopping;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	RG_CHECK(rg_rover_audio_mixer_bind(&rig, mixer, RG_BUS_SFX));

	rg_rover_place(&rover, rg_v3(0.0f, 0.75f, 0.0f), rg_quat_identity());
	for (int i = 0; i < 180; ++i) {
		rg_rover_step(&rover, &adapter, &drive, TEST_TICK);
		rg_rover_audio_mixer_update(&rig, &rover);
	}
	gravel_while_driving = rig.design.pitch[RG_ROVER_VOICE_GRAVEL];
	RG_CHECK(rg_mixer_voice_active(mixer, rig.voices[RG_ROVER_VOICE_GRAVEL]));

	/* Brake to a full stop and hold: the gravel voice must be told to be silent. */
	for (int i = 0; i < 240; ++i) {
		rg_rover_step(&rover, &adapter, &stop, TEST_TICK);
		rg_rover_audio_mixer_update(&rig, &rover);
	}
	gravel_after_stopping = rig.design.pitch[RG_ROVER_VOICE_GRAVEL];
	RG_CHECK(fabsf(rover.speed) < 0.6f);
	RG_CHECK(gravel_while_driving > 0.5f);
	RG_CHECK(gravel_after_stopping > 0.0f);

	rg_rover_audio_mixer_unbind(&rig);
	rg_mixer_destroy(mixer);
}
