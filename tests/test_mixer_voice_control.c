#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_audio.h"

/* Continuous voice control: a held voice whose level and pitch can be moved while
 * it sounds. What matters is that a change is smooth (a control value that steps at
 * a block edge is heard as a zipper on a sustained note), that it actually arrives,
 * and that a voice left to run is not disturbed by the machinery. */

#define RATE 48000u
#define BLOCK 480u

static float scratch[BLOCK * 2u];
static float previous_block[BLOCK * 2u];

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

static int count_crossings(const float *samples, uint32_t frames)
{
	int crossings = 0;
	uint32_t i;

	for (i = 1; i < frames; i++) {
		const float a = samples[(i - 1u) * 2u];
		const float b = samples[i * 2u];

		if ((a <= 0.0f && b > 0.0f) || (a >= 0.0f && b < 0.0f)) {
			crossings++;
		}
	}
	return crossings;
}

/* Largest step between neighbouring samples: the number a zipper raises. */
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

static rg_synth_patch held_sine(float frequency, float amplitude)
{
	rg_synth_patch patch = rg_synth_patch_tone(frequency, amplitude, 0.0f);

	patch.waveform = RG_WAVE_SINE;
	patch.attack = 0.0f;
	patch.release = 0.0f;
	patch.noise_mix = 0.0f;
	patch.filter_cutoff = 20000.0f;
	patch.fm_index = 0.0f;
	patch.vibrato_depth = 0.0f;
	return patch;
}

RG_TEST(test_mixer_voice_level_shape)
{
	rg_mixer *mixer = rg_mixer_create(RATE, 8);
	rg_synth_patch patch = held_sine(440.0f, 0.5f);
	rg_voice voice;
	float full;
	float quiet;
	float step_at_change;
	float steady_step;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	voice = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK(voice != RG_VOICE_NONE);

	rg_mixer_render(mixer, previous_block, BLOCK);
	rg_mixer_render(mixer, scratch, BLOCK);
	full = channel_rms(scratch, BLOCK);
	steady_step = largest_step(scratch, BLOCK);
	RG_CHECK(full > 0.2f);

	/* Pull the level down to a quarter and listen to the block where it moves. */
	rg_mixer_set_voice_level(mixer, voice, 0.25f);
	rg_mixer_render(mixer, scratch, BLOCK);
	step_at_change = largest_step(scratch, BLOCK);
	RG_CHECK(step_at_change < steady_step * 1.6f);

	/* Let the ramp finish, then the level must be a quarter of what it was. */
	for (int i = 0; i < 4; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	quiet = channel_rms(scratch, BLOCK);
	RG_CHECK(quiet < full * 0.35f);
	RG_CHECK(quiet > full * 0.16f);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_voice_level_zero_is_silence)
{
	rg_mixer *mixer = rg_mixer_create(RATE, 8);
	rg_synth_patch patch = held_sine(330.0f, 0.5f);
	rg_voice voice;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	voice = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_set_voice_level(mixer, voice, 0.0f);
	for (int i = 0; i < 6; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	RG_CHECK(channel_rms(scratch, BLOCK) < 1e-4f);
	RG_CHECK(rg_mixer_voice_active(mixer, voice));

	/* And bringing it back up restores it rather than leaving it stuck. */
	rg_mixer_set_voice_level(mixer, voice, 1.0f);
	for (int i = 0; i < 6; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	RG_CHECK(channel_rms(scratch, BLOCK) > 0.2f);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_voice_pitch_shifts_the_note)
{
	rg_mixer *mixer = rg_mixer_create(RATE, 8);
	rg_synth_patch patch = held_sine(440.0f, 0.4f);
	rg_voice voice;
	int base;
	int shifted;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	voice = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, scratch, BLOCK);
	base = count_crossings(scratch, BLOCK);

	/* One octave up: twice the crossings within a block. */
	rg_mixer_set_voice_pitch(mixer, voice, 2.0f);
	for (int i = 0; i < 4; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	shifted = count_crossings(scratch, BLOCK);

	RG_CHECK(base >= 8 && base <= 10);
	RG_CHECK(shifted >= 17 && shifted <= 19);

	/* Half speed on the way back down. */
	rg_mixer_set_voice_pitch(mixer, voice, 0.5f);
	for (int i = 0; i < 4; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	shifted = count_crossings(scratch, BLOCK);
	RG_CHECK(shifted >= 4 && shifted <= 6);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_voice_control_survives_release)
{
	rg_mixer *mixer = rg_mixer_create(RATE, 8);
	rg_synth_patch patch = held_sine(300.0f, 0.4f);
	rg_voice first;
	rg_voice second;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	first = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_set_voice(mixer, first, 0.5f, 1.5f);
	rg_mixer_render(mixer, scratch, BLOCK);
	rg_mixer_stop(mixer, first);
	for (int i = 0; i < 4; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}

	/* A stale handle must not resurrect the slot or move its replacement. */
	RG_CHECK(!rg_mixer_voice_active(mixer, first));
	second = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK(second != RG_VOICE_NONE);
	rg_mixer_set_voice_level(mixer, first, 0.0f);
	rg_mixer_render(mixer, scratch, BLOCK);
	RG_CHECK(channel_rms(scratch, BLOCK) > 0.1f);

	rg_mixer_set_voice_pitch(mixer, second, 3.0f);
	rg_mixer_set_voice_level(mixer, second, 1.0f);
	for (int i = 0; i < 4; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	RG_CHECK(count_crossings(scratch, BLOCK) > 10);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_voice_control_is_bounded)
{
	rg_mixer *mixer = rg_mixer_create(RATE, 4);
	rg_synth_patch patch = held_sine(220.0f, 0.3f);
	rg_voice voice;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	voice = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);

	/* Nonsense and extremes are clamped, not trusted: a NaN level must not put a
	 * NaN in the mix, and nothing may drive the voice past the limiter's reach. */
	rg_mixer_set_voice_level(mixer, voice, NAN);
	rg_mixer_set_voice_pitch(mixer, voice, NAN);
	rg_mixer_render(mixer, scratch, BLOCK);
	for (uint32_t i = 0; i < BLOCK * 2u; ++i) {
		RG_CHECK(isfinite(scratch[i]));
	}

	rg_mixer_set_voice_level(mixer, voice, 1000.0f);
	rg_mixer_set_voice_pitch(mixer, voice, 1000.0f);
	for (int i = 0; i < 6; ++i) {
		rg_mixer_render(mixer, scratch, BLOCK);
	}
	for (uint32_t i = 0; i < BLOCK * 2u; ++i) {
		RG_CHECK(scratch[i] <= 1.0f && scratch[i] >= -1.0f);
	}

	rg_mixer_destroy(mixer);
}
