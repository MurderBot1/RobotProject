#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_audio.h"
#include "tests.h"

/* Headless audio: everything below drives the mixer and the synthesizer through
 * the same public API the game uses. No test may open an endpoint. */

#define RG_TEST_RATE 48000u
#define RG_TEST_FRAMES 48000u
#define RG_TEST_HALF_RATE (RG_TEST_RATE / 2u)
#define RG_TEST_TENTH_RATE (RG_TEST_RATE / 10u)
#define RG_TEST_STEREO (RG_TEST_FRAMES * 2u)

static float rg_scratch[RG_TEST_STEREO];
static float rg_reference[RG_TEST_STEREO];

/* A plain sine at the given amplitude: instant attack, no decay, silent stop. */
static rg_synth_patch sine_patch(float frequency, float amplitude, float release)
{
	rg_synth_patch patch = rg_synth_patch_tone(frequency, amplitude, 0.0f);

	patch.attack = 0.0f;
	patch.decay = 0.0f;
	patch.release = release;
	return patch;
}

static void listener_at_origin(rg_audio_listener *listener)
{
	memset(listener, 0, sizeof(*listener));
	listener->right[0] = 1.0f;
	listener->forward[2] = -1.0f;
}

static int count_crossings(const float *samples, uint32_t frames)
{
	int crossings = 0;
	uint32_t i;
	float previous = samples[0];

	for (i = 1; i < frames; i++) {
		float value = samples[i * 2u];

		if ((previous < 0.0f && value >= 0.0f) || (previous >= 0.0f && value < 0.0f)) {
			crossings++;
		}
		previous = value;
	}
	return crossings;
}

static float sample_difference(const float *a, const float *b, uint32_t frames)
{
	float worst = 0.0f;
	uint32_t i;

	for (i = 0; i < frames; i++) {
		float difference = fabsf(a[i * 2u] - b[i * 2u]);

		if (difference > worst) {
			worst = difference;
		}
	}
	return worst;
}

static float channel_peak(const float *samples, uint32_t frames, uint32_t channel)
{
	float peak = 0.0f;
	uint32_t i;

	for (i = 0; i < frames; i++) {
		float magnitude = fabsf(samples[i * 2u + channel]);

		if (magnitude > peak) {
			peak = magnitude;
		}
	}
	return peak;
}

static float window_peak(const float *samples, uint32_t first, uint32_t last)
{
	uint32_t i;
	float peak = 0.0f;

	for (i = first; i < last; i++) {
		float magnitude = fabsf(samples[i * 2u]);

		if (magnitude > peak) {
			peak = magnitude;
		}
	}
	return peak;
}

static float channel_rms(const float *samples, uint32_t frames)
{
	double sum = 0.0;
	uint32_t i;

	for (i = 0; i < frames; i++) {
		double value = samples[i * 2u];
		sum += value * value;
	}
	return (float)sqrt(sum / (double)frames);
}

static bool all_finite(const float *samples, uint32_t frames)
{
	uint32_t i;

	for (i = 0; i < frames * 2u; i++) {
		if (!isfinite(samples[i])) {
			return false;
		}
	}
	return true;
}

RG_TEST(test_synth_oscillators)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 0.5f, 0.05f);
	float left_gain;
	float right_gain;
	float peak = 0.0f;
	uint32_t i;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}

	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);

	/* Equal-power pan at centre: each channel carries the patch through 1/sqrt(2). */
	rg_audio_pan_gains(0.0f, &left_gain, &right_gain);
	RG_CHECK(fabsf(left_gain - right_gain) < 1e-6f);
	RG_CHECK(fabsf(left_gain - 0.70710678f) < 1e-4f);

	/* A4: 440 Hz is 880 crossings of zero per second, give or take the two that
	 * straddle the ends of the measured second. */
	{
		int crossings = count_crossings(rg_scratch, RG_TEST_FRAMES);

		RG_CHECK(crossings >= 878 && crossings <= 882);
	}
	RG_CHECK(fabsf(channel_rms(rg_scratch, RG_TEST_FRAMES) -
		       0.5f * left_gain / 1.41421356f) < 0.0025f);
	for (i = 0; i < RG_TEST_FRAMES; i++) {
		float magnitude = fabsf(rg_scratch[i * 2u]);

		if (magnitude > peak) {
			peak = magnitude;
		}
	}
	RG_CHECK(fabsf(peak - 0.5f * left_gain) < 0.002f);

	/* Every periodic waveform has the same fundamental, so the same crossings. */
	{
		rg_waveform shapes[3] = { RG_WAVE_SAW, RG_WAVE_SQUARE, RG_WAVE_TRIANGLE };
		int shape;

		for (shape = 0; shape < 3; shape++) {
			rg_synth_patch shape_patch = patch;
			int crossings;

			shape_patch.waveform = shapes[shape];
			rg_mixer_destroy(mixer);
			mixer = rg_mixer_create(RG_TEST_RATE, 16);
			RG_CHECK(mixer != NULL);
			if (!mixer) {
				return;
			}
			rg_mixer_play(mixer, &shape_patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f),
				      false);
			rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
			crossings = count_crossings(rg_scratch, RG_TEST_FRAMES);
			RG_CHECK(all_finite(rg_scratch, RG_TEST_FRAMES));
			RG_CHECK(crossings > 872 && crossings < 888);
			RG_CHECK(window_peak(rg_scratch, 0, RG_TEST_FRAMES) < 0.5f * left_gain * 1.1f);
		}
	}

	/* Noise: broad band, so far more crossings, and deterministic per voice. */
	{
		rg_synth_patch noise_patch = patch;
		int crossings;
		float noise_peak;

		noise_patch.waveform = RG_WAVE_NOISE;
		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &noise_patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		crossings = count_crossings(rg_scratch, RG_TEST_FRAMES);
		noise_peak = window_peak(rg_scratch, 0, RG_TEST_FRAMES);
		memcpy(rg_reference, rg_scratch, sizeof(rg_scratch));
		RG_CHECK_INT(crossings > 15000, 1);
		RG_CHECK(noise_peak > 0.2f * left_gain * 0.9f);
		RG_CHECK(all_finite(rg_scratch, RG_TEST_FRAMES));

		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &noise_patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		RG_CHECK(memcmp(rg_reference, rg_scratch, sizeof(rg_scratch)) == 0);
	}

	/* Two-operator FM. The index is a phase deviation, so the carrier keeps its
	 * amplitude and gains sidebands instead of being driven past Nyquist. */
	{
		rg_synth_patch fm_patch = sine_patch(440.0f, 0.5f, 0.05f);
		int plain;
		int modulated;

		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &fm_patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		plain = count_crossings(rg_scratch, RG_TEST_FRAMES);
		memcpy(rg_reference, rg_scratch, sizeof(rg_scratch));

		fm_patch.fm_ratio = 2.0f;
		fm_patch.fm_index = 1.5f;
		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &fm_patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		modulated = count_crossings(rg_scratch, RG_TEST_FRAMES);

		/* Phase modulation moves the waveform without moving its average pitch,
		 * so the sidebands show up as a different trace and the same crossing
		 * count. A modulator that multiplies the frequency instead aliases and
		 * sends the crossing count through the roof. */
		RG_CHECK(all_finite(rg_scratch, RG_TEST_FRAMES));
		RG_CHECK(modulated > plain * 0.95 && modulated < plain * 1.05);
		RG_CHECK(sample_difference(rg_scratch, rg_reference, RG_TEST_FRAMES) > 0.1f);
		RG_CHECK(fabsf(window_peak(rg_scratch, 0, RG_TEST_FRAMES) - 0.5f * left_gain) < 0.01f);
	}

	/* Exponential glide: 200 Hz to 800 Hz over the note, so the first tenth of a
	 * second is a low tone and the last tenth is four times higher. */
	{
		rg_synth_patch glide = sine_patch(200.0f, 0.5f, 0.05f);
		int early;
		int late;

		glide.frequency_end = 800.0f;
		glide.duration = 1.0f;
		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &glide, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		early = count_crossings(rg_scratch, RG_TEST_TENTH_RATE);
		late = count_crossings(&rg_scratch[(RG_TEST_FRAMES - RG_TEST_TENTH_RATE) * 2u],
				       RG_TEST_TENTH_RATE);
		RG_CHECK(early >= 38 && early <= 46);
		RG_CHECK(late >= 138 && late <= 160);
		RG_CHECK(late > early * 3);
	}

	/* Vibrato swings the instantaneous pitch yet keeps the average one, and the
	 * modulation is slow enough to see window by window. */
	{
		rg_synth_patch vibrato = sine_patch(440.0f, 0.5f, 0.05f);
		int windows[5];
		int lowest = 0x7fffffff;
		int highest = 0;
		int total = 0;
		uint32_t window;

		vibrato.vibrato_hz = 5.0f;
		vibrato.vibrato_depth = 0.05f;
		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &vibrato, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_HALF_RATE);
		for (window = 0; window < 5u; window++) {
			windows[window] = count_crossings(&rg_scratch[window * RG_TEST_TENTH_RATE * 2u],
							  RG_TEST_TENTH_RATE);
			total += windows[window];
			if (windows[window] < lowest) {
				lowest = windows[window];
			}
			if (windows[window] > highest) {
				highest = windows[window];
			}
		}
		RG_CHECK(highest - lowest >= 2);
		RG_CHECK(total >= 418 && total <= 442);	/* 440 Hz on average */
	}

	/* noise_mix fades the oscillator towards noise without changing the wave. */
	{
		rg_synth_patch mixed = sine_patch(440.0f, 0.5f, 0.05f);
		int all_noise;
		int partial;

		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		mixed.noise_mix = 1.0f;
		rg_mixer_play(mixer, &mixed, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		all_noise = count_crossings(rg_scratch, RG_TEST_FRAMES);
		RG_CHECK(all_noise > 15000);
		rg_mixer_destroy(mixer);

		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		mixed.noise_mix = 0.35f;
		rg_mixer_play(mixer, &mixed, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_FRAMES);
		partial = count_crossings(rg_scratch, RG_TEST_FRAMES);
		RG_CHECK(all_finite(rg_scratch, RG_TEST_FRAMES));
		RG_CHECK(partial > 900);
		RG_CHECK(partial < all_noise / 4);
	}

	/* The presets are patches, not magic: they scale with intensity and hold
	 * their character. */
	{
		rg_synth_patch wind_low = rg_synth_patch_wind(0.0f);
		rg_synth_patch wind_half = rg_synth_patch_wind(0.5f);
		rg_synth_patch wind_full = rg_synth_patch_wind(1.0f);
		rg_synth_patch thruster = rg_synth_patch_thruster(1.0f);
		int wind_crossings;

		RG_CHECK(wind_low.amplitude == 0.0f);
		RG_CHECK(wind_half.amplitude > 0.0f && wind_half.amplitude < wind_full.amplitude);
		RG_CHECK(wind_full.amplitude < 0.5f);
		RG_CHECK(wind_full.waveform == RG_WAVE_NOISE);
		RG_CHECK(wind_full.duration == 0.0f);	/* ambience until stopped */
		RG_CHECK(wind_full.filter_cutoff > wind_half.filter_cutoff);

		rg_mixer_destroy(mixer);
		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &wind_full, RG_BUS_AMBIENT, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_HALF_RATE);
		wind_crossings = count_crossings(rg_scratch, RG_TEST_HALF_RATE);
		RG_CHECK(all_finite(rg_scratch, RG_TEST_HALF_RATE));
		RG_CHECK(wind_crossings > 4000);
		RG_CHECK(wind_full.amplitude * 0.7071f >= window_peak(rg_scratch, 0, RG_TEST_HALF_RATE));

		RG_CHECK(thruster.waveform == RG_WAVE_SAW);
		RG_CHECK(thruster.frequency >= 60.0f && thruster.frequency <= 100.0f);
		RG_CHECK(thruster.noise_mix > 0.0f && thruster.noise_mix < 1.0f);
		rg_mixer_destroy(mixer);

		mixer = rg_mixer_create(RG_TEST_RATE, 16);
		RG_CHECK(mixer != NULL);
		if (!mixer) {
			return;
		}
		rg_mixer_play(mixer, &thruster, RG_BUS_AMBIENT, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, RG_TEST_HALF_RATE);
		RG_CHECK(all_finite(rg_scratch, RG_TEST_HALF_RATE));
		RG_CHECK(window_peak(rg_scratch, 0, RG_TEST_HALF_RATE) > 0.01f);
	}

	rg_mixer_destroy(mixer);
}

RG_TEST(test_synth_envelope)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 1.0f, 0.1f);
	float gain;
	float gain_right;
	const float *samples = rg_scratch;
	uint32_t i;
	bool silent_after_release = true;
	bool moved_during_release = false;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	patch.attack = 0.1f;	/* 4800 samples */
	patch.sustain = 1.0f;
	rg_audio_pan_gains(0.0f, &gain, &gain_right);

	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, (uint32_t)RG_TEST_HALF_RATE);	/* 0.5 s */

	/* A linear attack that lands exactly on the 4800th sample: each quarter of
	 * the ramp peaks at that quarter of the full amplitude. */
	RG_CHECK(fabsf(window_peak(samples, 0, 1200) - 0.25f * gain) < 0.03f * gain);
	RG_CHECK(fabsf(window_peak(samples, 1200, 2400) - 0.5f * gain) < 0.03f * gain);
	RG_CHECK(fabsf(window_peak(samples, 2400, 3600) - 0.75f * gain) < 0.03f * gain);
	RG_CHECK(fabsf(window_peak(samples, 3600, 4800) - 1.0f * gain) < 0.03f * gain);
	/* Sustain holds the peak from the attack boundary onwards. */
	RG_CHECK(fabsf(window_peak(samples, 4800, 24000) - gain) < 0.005f);

	rg_mixer_stop_all(mixer, RG_BUS_SFX);
	rg_mixer_render(mixer, rg_scratch, (uint32_t)RG_TEST_TENTH_RATE * 2u);	/* 0.2 s */

	for (i = 0; i < RG_TEST_TENTH_RATE * 2u; i++) {
		if (i >= 4800u) {
			if (samples[i * 2u] != 0.0f || samples[i * 2u + 1u] != 0.0f) {
				silent_after_release = false;
			}
		} else if (samples[i * 2u] != 0.0f) {
			moved_during_release = true;
		}
	}
	RG_CHECK(moved_during_release);
	RG_CHECK(silent_after_release);
	/* One sample before the end of the release the voice is still alive: the
	 * ramp is exactly 4800 samples long, not rounded off early. */
	RG_CHECK(fabsf(samples[4799 * 2u]) < 2.0e-4f);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_sum)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 0.25f, 0.05f);
	uint32_t i;
	float worst = 0.0f;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}

	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_reference, 4800);
	rg_mixer_destroy(mixer);

	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 2);
	rg_mixer_render(mixer, rg_scratch, 4800);
	RG_CHECK_INT(rg_mixer_last_stats(mixer).active_voices, 2);

	/* Two identical voices are exactly twice one voice: no gain staging drift. */
	for (i = 0; i < 4800u * 2u; i++) {
		float difference = fabsf(rg_scratch[i] - 2.0f * rg_reference[i]);

		if (difference > worst) {
			worst = difference;
		}
	}
	RG_CHECK(worst < 1e-6f);
	RG_CHECK(rg_mixer_last_stats(mixer).gain_reduction < 1e-6f);
	rg_mixer_destroy(mixer);

	/* Two voices at half bus gain are one voice: bus gains are a plain scale,
	 * and the master bus is applied once, after the mix. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_set_bus_gain(mixer, RG_BUS_SFX, 0.5f);
	RG_CHECK(fabsf(rg_mixer_bus_gain(mixer, RG_BUS_SFX) - 0.5f) < 1e-6f);
	rg_mixer_set_master_gain(mixer, 1.0f);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	worst = 0.0f;
	for (i = 0; i < 4800u * 2u; i++) {
		float difference = fabsf(rg_scratch[i] - rg_reference[i]);

		if (difference > worst) {
			worst = difference;
		}
	}
	RG_CHECK(worst < 1e-6f);
	rg_mixer_destroy(mixer);

	/* Master gain lands in front of the limiter, exactly once. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_set_master_gain(mixer, 0.5f);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	RG_CHECK(fabsf(window_peak(rg_scratch, 0, 4800) - 0.125f * 0.70710678f) < 0.002f);
	rg_mixer_destroy(mixer);

	/* Routed straight to the master bus the voice is scaled by it once, exactly
	 * like an SFX voice, because the master lands after the mix. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_set_master_gain(mixer, 0.5f);
	rg_mixer_play(mixer, &patch, RG_BUS_MASTER, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	RG_CHECK(fabsf(window_peak(rg_scratch, 0, 4800) - 0.125f * 0.70710678f) < 0.002f);
	rg_mixer_destroy(mixer);

	/* stop_all on the master bus means every bus. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_play(mixer, &patch, RG_BUS_UI, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_play(mixer, &patch, RG_BUS_MUSIC, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 3);
	rg_mixer_stop_all(mixer, RG_BUS_MASTER);
	rg_mixer_render(mixer, rg_scratch, RG_TEST_RATE);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);
	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_limiter)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 1.0f, 0.05f);
	rg_mixer_stats stats;
	uint32_t i;
	float single_peak;
	bool inside = true;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}

	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	single_peak = window_peak(rg_scratch, 0, 4800);
	rg_mixer_destroy(mixer);

	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	/* Four voices at full amplitude ask for 4x what one does. */
	for (i = 0; i < 4u; i++) {
		rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	}
	rg_mixer_render(mixer, rg_scratch, 4800);
	stats = rg_mixer_last_stats(mixer);

	for (i = 0; i < 4800u * 2u; i++) {
		if (!(rg_scratch[i] >= -1.0f && rg_scratch[i] <= 1.0f)) {
			inside = false;
		}
	}
	RG_CHECK(inside);
	RG_CHECK(stats.peak <= 1.0f);
	RG_CHECK(stats.peak > 0.98f);
	RG_CHECK(stats.gain_reduction > 0.6f);
	RG_CHECK(window_peak(rg_scratch, 0, 4800) > single_peak * 1.2f);
	RG_CHECK(all_finite(rg_scratch, 4800));
	rg_mixer_destroy(mixer);

	/* A NaN anywhere upstream must leave the endpoint silent, not poisoned: the
	 * limiter is the last thing between the graph and the device. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	{
		rg_synth_patch broken = sine_patch(440.0f, 1.0f, 0.05f);
		rg_audio_listener listener;
		rg_mixer_stats broken_stats;
		bool finite = true;
		bool silent = true;

		broken.amplitude = NAN;
		listener_at_origin(&listener);
		listener.position[0] = NAN;
		listener.right[0] = NAN;
		listener.forward[2] = NAN;
		listener.velocity[1] = NAN;
		rg_mixer_set_listener(mixer, &listener);
		rg_mixer_play(mixer, &broken, RG_BUS_SFX, rg_v3(NAN, NAN, NAN), true);
		rg_mixer_render(mixer, rg_scratch, 4800);
		broken_stats = rg_mixer_last_stats(mixer);

		for (i = 0; i < 4800u * 2u; i++) {
			if (!isfinite(rg_scratch[i])) {
				finite = false;
			}
			if (rg_scratch[i] != 0.0f) {
				silent = false;
			}
		}
		RG_CHECK(finite);
		RG_CHECK(silent);
		RG_CHECK(isfinite(broken_stats.peak) && broken_stats.peak == 0.0f);
		RG_CHECK(isfinite(broken_stats.rms) && broken_stats.rms == 0.0f);
		RG_CHECK(isfinite(broken_stats.gain_reduction));
	}

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_pan)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 0.5f, 0.05f);
	float left;
	float right;
	float left_value;
	float right_value;
	uint32_t i;
	bool equal_power = true;

	for (i = 0; i <= 20u; i++) {
		float pan = -1.0f + (float)i * 0.1f;

		rg_audio_pan_gains(pan, &left, &right);
		if (fabsf(left * left + right * right - 1.0f) > 1e-5f) {
			equal_power = false;
		}
	}
	RG_CHECK(equal_power);
	rg_audio_pan_gains(0.0f, &left, &right);
	RG_CHECK(fabsf(left - 0.70710678f) < 1e-6f && fabsf(right - 0.70710678f) < 1e-6f);
	rg_audio_pan_gains(2.0f, &left, &right);
	RG_CHECK(fabsf(right - 1.0f) < 1e-6f);

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}

	patch.pan = 1.0f;
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	left_value = channel_peak(rg_scratch, 4800, 0);
	right_value = channel_peak(rg_scratch, 4800, 1);
	RG_CHECK(left_value < 1e-4f);
	RG_CHECK(fabsf(right_value - 0.5f) < 0.003f);
	rg_mixer_destroy(mixer);

	/* Hard left mirrors it. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	patch.pan = -1.0f;
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	rg_mixer_render(mixer, rg_scratch, 4800);
	left_value = channel_peak(rg_scratch, 4800, 0);
	right_value = channel_peak(rg_scratch, 4800, 1);
	RG_CHECK(right_value < 1e-4f);
	RG_CHECK(fabsf(left_value - 0.5f) < 0.003f);
	rg_mixer_destroy(mixer);

	/* A positional source to the listener's right pans right without touching
	 * the patch's own pan. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	{
		rg_audio_listener listener;

		listener_at_origin(&listener);
		rg_mixer_set_listener(mixer, &listener);
	}
	patch.pan = -1.0f;
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(2.0f, 0.0f, 0.0f), true);
	rg_mixer_render(mixer, rg_scratch, 4800);
	left_value = channel_peak(rg_scratch, 4800, 0);
	right_value = channel_peak(rg_scratch, 4800, 1);
	RG_CHECK(right_value > 0.45f);
	RG_CHECK(left_value < right_value * 0.05f);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_distance)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 0.5f, 0.05f);
	rg_audio_listener listener;
	uint32_t i;
	float near_peak;
	float far_peak;
	float previous;
	bool monotonic = true;

	/* The pure curve first: unity inside the near field, inverse square beyond,
	 * and strictly non-increasing out to the cull distance. */
	RG_CHECK(fabsf(rg_audio_distance_gain(0.0f, 2.0f, 250.0f) - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(rg_audio_distance_gain(1.0f, 2.0f, 250.0f) - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(rg_audio_distance_gain(4.0f, 2.0f, 250.0f) - 0.25f) < 1e-4f);
	RG_CHECK(fabsf(rg_audio_distance_gain(8.0f, 2.0f, 250.0f) - 0.0625f) < 1e-4f);
	RG_CHECK(rg_audio_distance_gain(250.0f, 2.0f, 250.0f) == 0.0f);
	previous = rg_audio_distance_gain(0.0f, 2.0f, 250.0f);
	for (i = 1; i <= 400u; i++) {
		float gain = rg_audio_distance_gain((float)i * 0.5f, 2.0f, 250.0f);

		if (gain > previous) {
			monotonic = false;
		}
		previous = gain;
	}
	RG_CHECK(monotonic);

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	listener_at_origin(&listener);
	rg_mixer_set_listener(mixer, &listener);

	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, -2.0f), true);
	rg_mixer_render(mixer, rg_scratch, 4800);
	near_peak = window_peak(rg_scratch, 0, 4800);
	rg_mixer_destroy(mixer);

	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_set_listener(mixer, &listener);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, -4.0f), true);
	rg_mixer_render(mixer, rg_scratch, 4800);
	far_peak = window_peak(rg_scratch, 0, 4800);

	/* Twice the distance is a quarter of the level, and quieter than unity. */
	RG_CHECK(far_peak < near_peak);
	RG_CHECK(fabsf(near_peak - 0.5f * 0.70710678f) < 0.003f);
	RG_CHECK(fabsf(far_peak - near_peak * 0.25f) < 0.003f);
	rg_mixer_destroy(mixer);

	/* A moving voice follows its new position: 2 m to 8 m is a sixteenth. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	rg_mixer_set_listener(mixer, &listener);
	{
		rg_vec3 near_position = rg_v3(0.0f, 0.0f, -2.0f);
		rg_voice moving = rg_mixer_play(mixer, &patch, RG_BUS_SFX, near_position, true);

		rg_mixer_render(mixer, rg_scratch, 4800);
		near_peak = window_peak(rg_scratch, 0, 4800);
		rg_mixer_move_voice(mixer, moving, rg_v3(0.0f, 0.0f, -8.0f),
				    rg_v3(0.0f, 0.0f, -1.0f));
		RG_CHECK(rg_mixer_voice_active(mixer, moving));
		rg_mixer_render(mixer, rg_scratch, 4800);
		far_peak = window_peak(rg_scratch, 0, 4800);
		RG_CHECK(fabsf(far_peak - near_peak / 16.0f) < near_peak * 0.02f);
		/* A stale handle is ignored rather than corrupting a live voice. */
		rg_mixer_move_voice(mixer, RG_VOICE_NONE, rg_v3(0.0f, 0.0f, 0.0f),
				    rg_v3(0.0f, 0.0f, 0.0f));
		RG_CHECK(rg_mixer_voice_active(mixer, moving));
	}

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_doppler)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 16);
	rg_synth_patch patch = sine_patch(440.0f, 0.5f, 0.05f);
	rg_audio_listener listener;
	int resting;
	int receding;
	int approaching;

	RG_CHECK(fabsf(rg_audio_doppler(0.0f, 343.0f) - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(rg_audio_doppler(40.0f, 343.0f) - 343.0f / 383.0f) < 1e-5f);
	RG_CHECK(fabsf(rg_audio_doppler(-40.0f, 343.0f) - 343.0f / 303.0f) < 1e-5f);
	RG_CHECK(fabsf(rg_audio_doppler(-100000.0f, 343.0f) - 2.0f) < 1e-6f);
	RG_CHECK(fabsf(rg_audio_doppler(100000.0f, 343.0f) - 0.5f) < 1e-6f);

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	listener_at_origin(&listener);
	rg_mixer_set_listener(mixer, &listener);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, -10.0f), true);
	rg_mixer_render(mixer, rg_scratch, RG_TEST_TENTH_RATE);
	resting = count_crossings(rg_scratch, RG_TEST_TENTH_RATE);
	rg_mixer_destroy(mixer);

	/* The listener drives away from the source: the tone drops in pitch. */
	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	listener_at_origin(&listener);
	listener.velocity[2] = 40.0f;
	rg_mixer_set_listener(mixer, &listener);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, -10.0f), true);
	rg_mixer_render(mixer, rg_scratch, RG_TEST_TENTH_RATE);
	receding = count_crossings(rg_scratch, RG_TEST_TENTH_RATE);
	rg_mixer_destroy(mixer);

	mixer = rg_mixer_create(RG_TEST_RATE, 16);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	listener_at_origin(&listener);
	listener.velocity[2] = -40.0f;
	rg_mixer_set_listener(mixer, &listener);
	rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, -10.0f), true);
	rg_mixer_render(mixer, rg_scratch, RG_TEST_TENTH_RATE);
	approaching = count_crossings(rg_scratch, RG_TEST_TENTH_RATE);

	/* 0.1 s of A4 is 88 crossings; the shifted tones land near 79 and 100. */
	RG_CHECK(resting >= 86 && resting <= 90);
	RG_CHECK(receding < resting - 3);
	RG_CHECK(approaching > resting + 3);

	rg_mixer_destroy(mixer);
}

RG_TEST(test_mixer_voice_lifetime)
{
	rg_mixer *mixer = rg_mixer_create(RG_TEST_RATE, 4);
	rg_synth_patch patch = sine_patch(440.0f, 0.2f, 0.05f);
	rg_voice first;
	rg_voice extra;
	uint32_t i;
	uint32_t rendered;

	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}

	first = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK(first != RG_VOICE_NONE);
	RG_CHECK(rg_mixer_voice_active(mixer, first));
	for (i = 1; i < 4u; i++) {
		rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	}
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 4);

	/* The pool is full: the oldest voice loses its slot rather than the play
	 * being dropped, and its handle stops naming a live voice. */
	extra = rg_mixer_play(mixer, &patch, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
	RG_CHECK(extra != RG_VOICE_NONE);
	RG_CHECK(!rg_mixer_voice_active(mixer, first));
	RG_CHECK(rg_mixer_voice_active(mixer, extra));
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 4);

	rg_mixer_render(mixer, rg_scratch, 480);
	RG_CHECK_INT(rg_mixer_last_stats(mixer).stolen_voices, 1);
	RG_CHECK_INT(rg_mixer_last_stats(mixer).active_voices, 4);

	rg_mixer_stop_all(mixer, RG_BUS_SFX);
	for (rendered = 0; rendered < RG_TEST_RATE; rendered += 480u) {
		rg_mixer_render(mixer, rg_scratch, 480);
	}
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);
	RG_CHECK(!rg_mixer_voice_active(mixer, extra));
	rg_mixer_render(mixer, rg_scratch, 480);
	RG_CHECK(window_peak(rg_scratch, 0, 480) == 0.0f);
	rg_mixer_destroy(mixer);

	/* Stealing ranks by the level the render thread measured, not by the patch
	 * amplitude: a loud patch held at a whisper is the cheaper slot to take. */
	mixer = rg_mixer_create(RG_TEST_RATE, 2);
	RG_CHECK(mixer != NULL);
	if (!mixer) {
		return;
	}
	{
		rg_synth_patch whisper = sine_patch(440.0f, 1.0f, 0.3f);
		rg_synth_patch steady = sine_patch(440.0f, 0.2f, 0.3f);
		rg_voice quiet;
		rg_voice loud;

		whisper.decay = 0.01f;
		whisper.sustain = 0.02f;
		quiet = rg_mixer_play(mixer, &whisper, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		loud = rg_mixer_play(mixer, &steady, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		rg_mixer_render(mixer, rg_scratch, 480);

		rg_mixer_stop(mixer, quiet);
		rg_mixer_stop(mixer, loud);
		rg_mixer_render(mixer, rg_scratch, 480);

		rg_mixer_play(mixer, &steady, RG_BUS_SFX, rg_v3(0.0f, 0.0f, 0.0f), false);
		RG_CHECK(!rg_mixer_voice_active(mixer, quiet));
		RG_CHECK(rg_mixer_voice_active(mixer, loud));
	}

	rg_mixer_destroy(mixer);
}
