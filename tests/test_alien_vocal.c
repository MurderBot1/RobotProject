#include <math.h>
#include <string.h>

#include "harness.h"
#include "rg_alien.h"

#define SAMPLE_RATE 48000u
#define BUFFER_FRAMES 96000u

static float buffer[BUFFER_FRAMES];
static float comparison[BUFFER_FRAMES];

static float zero_crossing_rate(const float *samples, uint32_t frames)
{
	uint32_t crossings = 0;

	for (uint32_t i = 1; i < frames; i++) {
		if ((samples[i - 1] < 0.0f) != (samples[i] < 0.0f)) {
			crossings++;
		}
	}
	return frames > 1 ? (float)crossings / ((float)frames / (float)SAMPLE_RATE) : 0.0f;
}

static float energy(const float *samples, uint32_t frames)
{
	float sum = 0.0f;

	for (uint32_t i = 0; i < frames; i++) {
		sum += samples[i] * samples[i];
	}
	return frames ? sum / (float)frames : 0.0f;
}

static float peak(const float *samples, uint32_t frames)
{
	float maximum = 0.0f;

	for (uint32_t i = 0; i < frames; i++) {
		float value = fabsf(samples[i]);

		if (value > maximum) {
			maximum = value;
		}
	}
	return maximum;
}

RG_TEST(test_alien_voice_is_deterministic_and_bounded)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_vocal_event event;

		memset(&event, 0, sizeof(event));
		event.species = (uint8_t)species;
		event.kind = RG_ALIEN_VOCAL_ATTACK;
		event.seed = 777u + species;
		event.pitch = rg_alien_species_info(species)->pitch_min * 1.1f;
		event.volume = 0.8f;

		memset(buffer, 0, sizeof(buffer));
		rg_alien_voice_render(&event, SAMPLE_RATE, buffer, BUFFER_FRAMES);
		memcpy(comparison, buffer, sizeof(buffer));
		rg_alien_voice_render(&event, SAMPLE_RATE, buffer, BUFFER_FRAMES);
		RG_CHECK(memcmp(buffer, comparison, (size_t)BUFFER_FRAMES * sizeof(float)) == 0);
		RG_CHECK(peak(buffer, BUFFER_FRAMES) <= 1.001f);
		RG_CHECK(energy(buffer, 8000u) > 1e-5f);
		for (uint32_t i = 0; i < BUFFER_FRAMES; i++) {
			if (!rg_isfinite_f(buffer[i])) {
				RG_CHECK(false);
				break;
			}
		}
		/* The call actually ends inside two seconds: the tail is silent. */
		RG_CHECK(peak(buffer + BUFFER_FRAMES - 4000u, 4000u) < 0.02f);
	}
}

RG_TEST(test_alien_species_sound_different)
{
	float rates[RG_ALIEN_SPECIES_COUNT];

	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		rg_alien_vocal_event event;

		memset(&event, 0, sizeof(event));
		event.species = (uint8_t)species;
		event.kind = RG_ALIEN_VOCAL_ALERT;
		event.seed = 31u;
		event.pitch = rg_alien_species_info(species)->pitch_min;
		event.volume = 0.9f;
		rg_alien_voice_render(&event, SAMPLE_RATE, buffer, 48000u);
		rates[species] = zero_crossing_rate(buffer, 20000u);
		RG_CHECK(rates[species] > 5.0f);
	}

	/* Body size decides the register: the titan is the lowest voice of the set and
	 * the winged one the highest, and no two species share a texture. */
	RG_CHECK(rates[RG_ALIEN_SPECIES_TITAN] < rates[RG_ALIEN_SPECIES_WINGED]);
	RG_CHECK(rates[RG_ALIEN_SPECIES_TITAN] < rates[RG_ALIEN_SPECIES_SWARMER]);
	RG_CHECK(rates[RG_ALIEN_SPECIES_TITAN] < rates[RG_ALIEN_SPECIES_SERPENT]);
	for (uint32_t a = 0; a < RG_ALIEN_SPECIES_COUNT; a++) {
		for (uint32_t b = a + 1u; b < RG_ALIEN_SPECIES_COUNT; b++) {
			float difference = fabsf(rates[a] - rates[b]);

			RG_CHECK(difference > 20.0f);
		}
	}
	RG_CHECK(rates[RG_ALIEN_SPECIES_WINGED] > rates[RG_ALIEN_SPECIES_STALKER]);
}

RG_TEST(test_alien_states_have_different_calls)
{
	rg_alien_vocal_event idle;
	rg_alien_vocal_event attack;
	float idle_energy;
	float attack_energy;

	memset(&idle, 0, sizeof(idle));
	idle.species = RG_ALIEN_SPECIES_STALKER;
	idle.kind = RG_ALIEN_VOCAL_IDLE;
	idle.pitch = 90.0f;
	idle.volume = 0.5f;
	rg_alien_voice_render(&idle, SAMPLE_RATE, buffer, 48000u);
	idle_energy = energy(buffer, 12000u);

	memset(&attack, 0, sizeof(attack));
	attack.species = RG_ALIEN_SPECIES_STALKER;
	attack.kind = RG_ALIEN_VOCAL_ATTACK;
	attack.pitch = 90.0f;
	attack.volume = 0.5f;
	rg_alien_voice_render(&attack, SAMPLE_RATE, buffer, 48000u);
	attack_energy = energy(buffer, 12000u);

	RG_CHECK(idle_energy > 0.0f);
	RG_CHECK(attack_energy > idle_energy);
}

RG_TEST(test_alien_footsteps_sound_per_species)
{
	float titan_rms = 0.0f;
	float swarmer_rms = 0.0f;

	rg_alien_step_render(RG_ALIEN_SPECIES_TITAN, 5u, SAMPLE_RATE, buffer, 24000u);
	titan_rms = sqrtf(energy(buffer, 24000u));
	RG_CHECK(titan_rms > 0.01f);
	RG_CHECK(peak(buffer, 24000u) <= 1.0f);

	rg_alien_step_render(RG_ALIEN_SPECIES_SWARMER, 5u, SAMPLE_RATE, buffer, 24000u);
	swarmer_rms = sqrtf(energy(buffer, 24000u));
	RG_CHECK(swarmer_rms > 0.01f);
	RG_CHECK(fabsf(titan_rms - swarmer_rms) > 1e-4f);

	rg_alien_step_render(RG_ALIEN_SPECIES_SWARMER, 5u, SAMPLE_RATE, comparison, 24000u);
	rg_alien_step_render(RG_ALIEN_SPECIES_SWARMER, 5u, SAMPLE_RATE, buffer, 24000u);
	RG_CHECK(memcmp(buffer, comparison, 24000u * sizeof(float)) == 0);
}
