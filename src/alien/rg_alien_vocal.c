/* Voices: every vocal is synthesised, never played back.
 *
 * A vocal is a pitched carrier with a contour for the state, a noise grit layer
 * for the species' texture, a one-pole formant sweep that opens and closes with
 * the mouth, and an amplitude envelope that fits the state (an attack screech
 * rises and cuts, a hit is a falling shriek, a death is a gurgle). Footsteps are
 * the same machinery with a shorter envelope and no pitch.
 *
 * This is pure DSP in rgcore: no device, no allocation, deterministic in the
 * event seed, so it runs in the tests and in the mixer alike.
 */

#include <math.h>
#include <string.h>

#include "rg_alien.h"

#define VOCAL_POLE ((float)(RG_TAU))

typedef struct {
	float magnitude;
	float noise_mix;
	float ring_ratio;
	float ring_depth;
	float vibrato_hz;
	float vibrato_depth;
	float sub;
	float formant_low;
	float formant_high;
	float attack;
	float release;
	float seconds;
} voice_recipe;

typedef struct {
	uint32_t state;
} noise_source;

static float noise_next(noise_source *source)
{
	source->state += 0x9E3779B97F4A7C15ull * 1u;
	{
		uint32_t z = rg_hash_u32(source->state);
		return (float)z * (2.0f / 4294967296.0f) - 1.0f;
	}
}

static voice_recipe recipe_for(uint8_t species, uint8_t kind, float pitch)
{
	voice_recipe recipe;
	(void)pitch;
	memset(&recipe, 0, sizeof(recipe));
	recipe.magnitude = 1.0f;
	recipe.ring_ratio = 1.41f;
	recipe.ring_depth = 0.25f;
	recipe.vibrato_hz = 6.0f;
	recipe.vibrato_depth = 0.02f;
	recipe.sub = 0.15f;
	recipe.formant_low = 420.0f;
	recipe.formant_high = 1500.0f;
	recipe.attack = 0.04f;
	recipe.release = 0.12f;
	recipe.seconds = 0.6f;
	recipe.noise_mix = 0.25f;

	switch (species) {
	case RG_ALIEN_SPECIES_STALKER:
		recipe.ring_ratio = 1.73f;
		recipe.ring_depth = 0.45f;
		recipe.noise_mix = 0.32f;
		recipe.sub = 0.35f;
		recipe.formant_low = 280.0f;
		recipe.formant_high = 1100.0f;
		recipe.seconds = 0.85f;
		break;
	case RG_ALIEN_SPECIES_SWARMER:
		recipe.ring_ratio = 2.37f;
		recipe.ring_depth = 0.20f;
		recipe.noise_mix = 0.18f;
		recipe.sub = 0.05f;
		recipe.formant_low = 900.0f;
		recipe.formant_high = 3200.0f;
		recipe.attack = 0.012f;
		recipe.release = 0.06f;
		recipe.seconds = 0.22f;
		break;
	case RG_ALIEN_SPECIES_BURROWER:
		recipe.ring_ratio = 1.19f;
		recipe.ring_depth = 0.35f;
		recipe.noise_mix = 0.45f;
		recipe.sub = 0.30f;
		recipe.formant_low = 200.0f;
		recipe.formant_high = 800.0f;
		recipe.seconds = 0.55f;
		break;
	case RG_ALIEN_SPECIES_SERPENT:
		recipe.noise_mix = 0.82f;
		recipe.ring_depth = 0.10f;
		recipe.sub = 0.0f;
		recipe.formant_low = 1200.0f;
		recipe.formant_high = 4200.0f;
		recipe.attack = 0.06f;
		recipe.release = 0.25f;
		recipe.seconds = 0.9f;
		break;
	case RG_ALIEN_SPECIES_WINGED:
		recipe.noise_mix = 0.30f;
		recipe.ring_ratio = 3.11f;
		recipe.ring_depth = 0.30f;
		recipe.vibrato_hz = 9.5f;
		recipe.vibrato_depth = 0.05f;
		recipe.formant_low = 1400.0f;
		recipe.formant_high = 5200.0f;
		recipe.attack = 0.02f;
		recipe.release = 0.10f;
		recipe.seconds = 0.45f;
		break;
	case RG_ALIEN_SPECIES_GRAZER:
		recipe.noise_mix = 0.22f;
		recipe.ring_ratio = 1.57f;
		recipe.ring_depth = 0.15f;
		recipe.vibrato_hz = 7.5f;
		recipe.vibrato_depth = 0.06f;
		recipe.formant_low = 380.0f;
		recipe.formant_high = 1600.0f;
		recipe.sub = 0.25f;
		recipe.seconds = 0.5f;
		break;
	case RG_ALIEN_SPECIES_TITAN:
		recipe.ring_ratio = 1.11f;
		recipe.ring_depth = 0.55f;
		recipe.noise_mix = 0.40f;
		recipe.sub = 0.55f;
		recipe.formant_low = 90.0f;
		recipe.formant_high = 620.0f;
		recipe.vibrato_hz = 3.5f;
		recipe.vibrato_depth = 0.03f;
		recipe.attack = 0.18f;
		recipe.release = 0.45f;
		recipe.seconds = 1.6f;
		break;
	default:
		break;
	}

	switch (kind) {
	case RG_ALIEN_VOCAL_IDLE:
		recipe.magnitude = 0.35f;
		recipe.seconds *= 0.7f;
		break;
	case RG_ALIEN_VOCAL_ALERT:
		recipe.magnitude = 0.75f;
		recipe.attack *= 0.6f;
		break;
	case RG_ALIEN_VOCAL_ATTACK:
		recipe.magnitude = 1.0f;
		recipe.seconds *= 1.15f;
		recipe.noise_mix += 0.10f;
		break;
	case RG_ALIEN_VOCAL_HIT:
		recipe.magnitude = 0.9f;
		recipe.seconds *= 0.45f;
		recipe.attack = 0.004f;
		break;
	case RG_ALIEN_VOCAL_DEATH:
		recipe.magnitude = 0.9f;
		recipe.seconds *= 1.5f;
		recipe.release *= 2.0f;
		recipe.noise_mix += 0.15f;
		break;
	default:
		break;
	}
	return recipe;
}

/* Pitch multiplier over the life of the call, by state. */
static float pitch_contour(uint8_t kind, float u)
{
	switch (kind) {
	case RG_ALIEN_VOCAL_IDLE:
		return 0.9f + 0.2f * sinf(u * RG_PI);
	case RG_ALIEN_VOCAL_ALERT:
		return 0.85f + 0.55f * u;
	case RG_ALIEN_VOCAL_ATTACK:
		return 1.25f - 0.35f * u - 0.10f * u * u;
	case RG_ALIEN_VOCAL_HIT:
		return 1.35f - 0.55f * u;
	case RG_ALIEN_VOCAL_DEATH:
		return 0.9f - 0.55f * u + 0.06f * sinf(u * 40.0f);
	default:
		return 1.0f;
	}
}

static float envelope(const voice_recipe *recipe, float u, float seconds)
{
	float attack = recipe->attack / seconds;
	float release = recipe->release / seconds;
	float value;

	if (attack < 0.001f) {
		attack = 0.001f;
	}
	if (release < 0.001f) {
		release = 0.001f;
	}
	if (u < attack) {
		value = u / attack;
	} else if (u > 1.0f - release) {
		value = (1.0f - u) / release;
	} else {
		/* Slow decay through the body, so a long call is not a flat tone. */
		float body = (u - attack) / rg_max_f(1.0f - attack - release, 0.001f);
		value = 1.0f - 0.25f * body;
	}
	return rg_clamp01(value);
}

void rg_alien_voice_render(const rg_alien_vocal_event *event, uint32_t sample_rate,
			   float *samples, uint32_t frames)
{
	voice_recipe recipe;
	noise_source noise;
	uint32_t total;
	float seconds;
	float step;
	float phase = 0.0f;
	float sub_phase = 0.0f;
	float ring_phase = 0.0f;
	float lowpass = 0.0f;
	float coefficient;
	float peak = 0.0f;

	if (!event || !samples || frames == 0 || sample_rate == 0) {
		return;
	}
	recipe = recipe_for(event->species, event->kind, event->pitch);
	seconds = recipe.seconds > 0.05f ? recipe.seconds : 0.05f;
	total = (uint32_t)(seconds * (float)sample_rate);
	if (total == 0) {
		total = 1;
	}
	step = 1.0f / (float)sample_rate;
	noise.state = event->seed | 1u;
	memset(samples, 0, (size_t)frames * sizeof(float));

	for (uint32_t i = 0; i < frames && i < total; i++) {
		float u = (float)i / (float)total;
		float t = (float)i * step;
		float pitch = event->pitch * pitch_contour(event->kind, u);
		float vibrato = 1.0f + recipe.vibrato_depth * sinf(RG_TAU * recipe.vibrato_hz * t);
		float frequency = pitch * vibrato;
		float ring = 1.0f - recipe.ring_depth * 0.5f *
					     (1.0f - cosf(ring_phase));
		float tone;
		float grit;
		float value;
		float cutoff;

		phase += RG_TAU * frequency * step;
		if (phase > RG_TAU) {
			phase -= RG_TAU;
		}
		sub_phase += RG_TAU * frequency * 0.5f * step;
		if (sub_phase > RG_TAU) {
			sub_phase -= RG_TAU;
		}
		ring_phase += RG_TAU * frequency * recipe.ring_ratio * step;
		if (ring_phase > RG_TAU) {
			ring_phase -= RG_TAU;
		}

		tone = sinf(phase) + 0.35f * sinf(phase * 2.0f + 0.6f) +
		       recipe.sub * sinf(sub_phase);
		grit = noise_next(&noise);
		value = tone * (1.0f - recipe.noise_mix) + grit * recipe.noise_mix;
		value *= ring;

		/* One-pole formant sweeping with the mouth. */
		cutoff = rg_lerp_f(recipe.formant_low, recipe.formant_high,
				   sinf(rg_clamp01(u) * RG_PI));
		coefficient = 1.0f - expf(-VOCAL_POLE * cutoff * step);
		lowpass += (value - lowpass) * rg_clamp01(coefficient);
		value = lowpass * envelope(&recipe, u, seconds);

		if (fabsf(value) > peak) {
			peak = fabsf(value);
		}
		samples[i] = value;
	}

	if (peak > 1e-4f) {
		float loudness = event->volume <= 0.0f ? 0.5f : event->volume;
		float gain = loudness * recipe.magnitude / peak;

		/* Normalised, not soft-clipped: the mixer needs the peak it was promised,
		 * and tanh pulled every call 2-7 dB below its nominal level. */
		for (uint32_t i = 0; i < frames && i < total; i++) {
			samples[i] = rg_clamp_f(samples[i] * gain, -1.0f, 1.0f);
		}
	}
}

void rg_alien_step_render(uint32_t species, uint32_t seed, uint32_t sample_rate, float *samples,
			  uint32_t frames)
{
	noise_source noise;
	float seconds = 0.09f;
	float thump_hz = 120.0f;
	float lowpass = 0.0f;
	float coefficient;
	float peak = 0.0f;
	uint32_t total;

	if (!samples || frames == 0 || sample_rate == 0) {
		return;
	}
	switch (species) {
	case RG_ALIEN_SPECIES_TITAN:
		seconds = 0.22f;
		thump_hz = 46.0f;
		break;
	case RG_ALIEN_SPECIES_BURROWER:
		seconds = 0.12f;
		thump_hz = 80.0f;
		break;
	case RG_ALIEN_SPECIES_SWARMER:
		seconds = 0.05f;
		thump_hz = 260.0f;
		break;
	case RG_ALIEN_SPECIES_WINGED:
		seconds = 0.07f;
		thump_hz = 180.0f;
		break;
	default:
		break;
	}
	total = (uint32_t)(seconds * (float)sample_rate);
	if (total == 0) {
		total = 1;
	}
	coefficient = 1.0f - expf(-VOCAL_POLE * (900.0f + (float)(species * 260u)) / (float)sample_rate);
	noise.state = seed | 1u;
	memset(samples, 0, (size_t)frames * sizeof(float));

	for (uint32_t i = 0; i < frames && i < total; i++) {
		float t = (float)i / (float)sample_rate;
		float u = (float)i / (float)total;
		float envelope = (1.0f - u) * (1.0f - u);
		float click = noise_next(&noise);
		float thump = sinf(RG_TAU * thump_hz * t) * expf(-t * 28.0f);
		float value;

		lowpass += (click - lowpass) * coefficient;
		value = (lowpass * 0.55f + thump * 0.85f) * envelope;
		if (fabsf(value) > peak) {
			peak = fabsf(value);
		}
		samples[i] = value;
	}
	if (peak > 1e-4f) {
		for (uint32_t i = 0; i < frames && i < total; i++) {
			samples[i] = tanhf(samples[i] / peak * 0.7f);
		}
	}
}
