#include <math.h>
#include <string.h>

#include "harness.h"
#include "tests.h"

#include "audio/rg_audio.h"
#include "drone/rg_drone.h"
#include "drone/rg_drone_voices.h"

/* The rotor rig driven through the real mixer, headless: no test opens an
 * endpoint, every voice is rendered into a scratch buffer here. */

#define RG_DRONE_TEST_RATE 48000u
#define RG_DRONE_TEST_BLOCK 480u
#define RG_DRONE_TEST_BUFFER (RG_DRONE_TEST_BLOCK * 2u)

static float rg_drone_test_samples[RG_DRONE_TEST_BUFFER];
static float rg_drone_test_reference[RG_DRONE_TEST_BUFFER];

static void drone_test_listener(rg_mixer *mixer, rg_vec3 position)
{
	rg_audio_listener listener;

	memset(&listener, 0, sizeof(listener));
	listener.position[0] = position.x;
	listener.position[1] = position.y;
	listener.position[2] = position.z;
	listener.right[0] = 1.0f;
	listener.forward[2] = -1.0f;
	rg_mixer_set_listener(mixer, &listener);
}

static float drone_test_peak(const float *samples, uint32_t frames)
{
	float peak = 0.0f;
	uint32_t index;

	for (index = 0; index < frames * 2u; ++index) {
		peak = rg_max_f(peak, fabsf(samples[index]));
	}
	return peak;
}

static float drone_test_rms(const float *samples, uint32_t frames)
{
	float total = 0.0f;
	uint32_t index;

	for (index = 0; index < frames * 2u; ++index) {
		total += samples[index] * samples[index];
	}
	return sqrtf(total / (float)(frames * 2u));
}

static bool drone_test_finite(const float *samples, uint32_t frames)
{
	uint32_t index;

	for (index = 0; index < frames * 2u; ++index) {
		if (!isfinite(samples[index])) {
			return false;
		}
	}
	return true;
}

/* Renders `blocks` mixer periods, returning the RMS of the last one. */
static float drone_test_render(rg_mixer *mixer, uint32_t blocks)
{
	uint32_t block;

	for (block = 0; block < blocks; ++block) {
		rg_mixer_render(mixer, rg_drone_test_samples, RG_DRONE_TEST_BLOCK);
	}
	return drone_test_rms(rg_drone_test_samples, RG_DRONE_TEST_BLOCK);
}

/* Spins the rotors to `throttle` without moving the airframe, so the rig sees a
   steady level. The lag state is the only thing the rig reads. */
static void drone_test_rotors(rg_drone *drone, float throttle)
{
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		drone->state.rotor[index] = throttle;
	}
}

void test_drone_audio_level_tracks_rotor_speed(void)
{
	int previous = 0;
	int index;
	int steps = 0;

	RG_CHECK_INT(rg_drone_voice_level(0.0f), 0);
	RG_CHECK_INT(rg_drone_voice_level(RG_DRONE_VOICES_SILENT), 0);
	RG_CHECK_INT(rg_drone_voice_level(-1.0f), 0);
	RG_CHECK_INT(rg_drone_voice_level(NAN), 0);
	RG_CHECK_INT(rg_drone_voice_level(1.0f), RG_DRONE_VOICES_LEVELS);
	RG_CHECK_INT(rg_drone_voice_level(4.0f), RG_DRONE_VOICES_LEVELS);

	/* Monotone and covering every bucket as the rotors spin up. */
	for (index = 0; index <= 400; ++index) {
		float mean = (float)index / 400.0f;
		int level = rg_drone_voice_level(mean);

		RG_CHECK(level >= previous);
		RG_CHECK(level <= RG_DRONE_VOICES_LEVELS);
		if (level > previous) {
			steps += 1;
		}
		previous = level;
	}
	RG_CHECK_INT(steps, RG_DRONE_VOICES_LEVELS);

	/* Hover sits in the middle of the range, not at either end. */
	{
		rg_drone drone;
		rg_drone_config config = rg_drone_config_default();
		float hover;

		memset(&drone, 0, sizeof(drone));
		rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
		hover = rg_drone_hover_throttle(&drone);
		RG_CHECK(rg_drone_voice_level(hover) > 0);
		RG_CHECK(rg_drone_voice_level(hover) < RG_DRONE_VOICES_LEVELS);
	}
}

void test_drone_audio_is_silent_with_rotors_stopped(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);

	RG_CHECK(mixer != NULL);

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));
	drone_test_rotors(&drone, 0.0f);

	rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);
	rg_drone_voices_update(&rig, &drone);

	RG_CHECK_INT(rg_drone_voices_tracking(&rig), 1);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);
	RG_CHECK(drone_test_render(mixer, 2) < 1e-5f);

	rg_drone_voices_shutdown(&rig);
	rg_mixer_destroy(mixer);
}

void test_drone_audio_speaks_when_the_rotors_spin(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);
	float rms;

	RG_CHECK(mixer != NULL);

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));
	drone_test_rotors(&drone, 0.75f);

	rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);
	drone_test_render(mixer, 1);
	rg_drone_voices_update(&rig, &drone);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 1);
	RG_CHECK_INT(rig.starts, 1);

	rms = drone_test_render(mixer, 20);
	RG_CHECK(rms > 0.01f);
	RG_CHECK(drone_test_peak(rg_drone_test_samples, RG_DRONE_TEST_BLOCK) < 1.0f);
	RG_CHECK(drone_test_finite(rg_drone_test_samples, RG_DRONE_TEST_BLOCK));

	rg_drone_voices_shutdown(&rig);
	rg_mixer_destroy(mixer);
}

void test_drone_audio_gets_quieter_with_distance(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices near_rig;
	rg_drone_voices far_rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);
	float near_rms;
	float far_rms;

	RG_CHECK(mixer != NULL);

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));
	drone_test_rotors(&drone, 0.75f);

	drone.state.position = rg_v3(0.0f, 0.0f, -4.0f);
	rg_drone_voices_init(&near_rig, mixer, RG_BUS_SFX);
	rg_drone_voices_update(&near_rig, &drone);
	near_rms = drone_test_render(mixer, 30);

	rg_drone_voices_shutdown(&near_rig);
	drone_test_render(mixer, 40);

	drone.state.position = rg_v3(0.0f, 0.0f, -60.0f);
	rg_drone_voices_init(&far_rig, mixer, RG_BUS_SFX);
	rg_drone_voices_update(&far_rig, &drone);
	far_rms = drone_test_render(mixer, 30);

	RG_CHECK(near_rms > 0.01f);
	RG_CHECK(far_rms < near_rms * 0.5f);

	rg_drone_voices_shutdown(&far_rig);
	rg_mixer_destroy(mixer);
}

/* The rig used to quantise the rotor level into eight buckets and start a new voice
   each time the bucket changed. It now holds one voice per drone and modulates it
   through rg_mixer_set_voice, so what used to be "exactly one restart per bucket" is
   now "exactly one voice, held, rising smoothly with the rotors". */
void test_drone_audio_holds_one_voice_while_spinning_up(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);
	float first_rms = 0.0f;
	float last_rms = 0.0f;
	float previous_level = 0.0f;
	uint32_t level_drops = 0;
	int step;

	RG_CHECK(mixer != NULL);

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));

	rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);

	/* Start above the silent threshold: below it the rig is correctly silent. */
	for (step = 0; step <= 60; ++step) {
		const float throttle = 0.06f + 0.94f * (float)step / 60.0f;
		float rms;

		drone_test_rotors(&drone, throttle);
		rg_drone_voices_update(&rig, &drone);
		rms = drone_test_render(mixer, 2);

		/* One voice, held, for the whole spin-up: no retriggering at all. */
		RG_CHECK_INT((int)rig.starts, 1);

		/* The level asked of the voice tracks thrust without stepping backwards. */
		if (rig.slots[0].level + 1e-6f < previous_level) {
			level_drops++;
		}
		previous_level = rig.slots[0].level;

		if (step == 1) {
			first_rms = rms;
		}
		last_rms = rms;
	}

	/* A real swell: the rotor sound at full throttle is clearly louder than at the
	   bottom of the usable range, and the level never went backwards on the way. */
	RG_CHECK(first_rms > 1e-5f);
	RG_CHECK(last_rms > first_rms * 2.0f);
	RG_CHECK_INT((int)level_drops, 0);

	/* Rotors stopped: the voice is released and the mixer goes quiet. */
	drone_test_rotors(&drone, 0.0f);
	rg_drone_voices_update(&rig, &drone);
	drone_test_render(mixer, 40);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);
	RG_CHECK(drone_test_rms(rg_drone_test_samples, RG_DRONE_TEST_BLOCK) < 1e-5f);

	rg_drone_voices_shutdown(&rig);
	rg_mixer_destroy(mixer);
}

void test_drone_audio_shutdown_and_detach_release_the_voice(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);

	RG_CHECK(mixer != NULL);

	memset(&drone, 0, sizeof(drone));
	rg_drone_init(&drone, &config, rg_v3(0.0f, 0.0f, 0.0f), 0.0f);
	drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));
	drone_test_rotors(&drone, 0.9f);

	rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);
	rg_drone_voices_update(&rig, &drone);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 1);

	rg_drone_voices_detach(&rig, &drone);
	RG_CHECK_INT(rg_drone_voices_tracking(&rig), 0);
	drone_test_render(mixer, 40);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);

	/* Updating a detached drone starts it again; shutdown clears the table. */
	rg_drone_voices_update(&rig, &drone);
	RG_CHECK_INT(rg_drone_voices_tracking(&rig), 1);
	rg_drone_voices_shutdown(&rig);
	RG_CHECK_INT(rg_drone_voices_tracking(&rig), 0);
	drone_test_render(mixer, 40);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);

	rg_mixer_destroy(mixer);
}

void test_drone_audio_caps_the_number_of_drones(void)
{
	rg_drone drones[RG_DRONE_VOICES_MAX + 2];
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 32);
	int index;

	RG_CHECK(mixer != NULL);
	rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);

	for (index = 0; index < (int)(RG_DRONE_VOICES_MAX + 2); ++index) {
		memset(&drones[index], 0, sizeof(drones[index]));
		rg_drone_init(&drones[index], &config,
			      rg_v3((float)index * 3.0f, 8.0f, 0.0f), 0.0f);
		drone_test_rotors(&drones[index], 0.7f);
		rg_drone_voices_update(&rig, &drones[index]);
	}

	RG_CHECK_INT((int)rg_drone_voices_tracking(&rig), RG_DRONE_VOICES_MAX);
	RG_CHECK_INT((int)rig.dropped, 2);
	RG_CHECK_INT((int)rg_mixer_active_voices(mixer), RG_DRONE_VOICES_MAX);

	rg_drone_voices_shutdown(&rig);
	drone_test_render(mixer, 40);
	RG_CHECK_INT(rg_mixer_active_voices(mixer), 0);

	rg_mixer_destroy(mixer);
}

void test_drone_audio_is_deterministic(void)
{
	rg_drone drone;
	rg_drone_config config = rg_drone_config_default();
	rg_drone_voices rig;
	rg_mixer *mixer;
	int pass;

	for (pass = 0; pass < 2; ++pass) {
		/* A fresh mixer each pass: the synth's noise source advances as it renders,
		   so a reused mixer is expected to differ and would prove nothing. */
		mixer = rg_mixer_create(RG_DRONE_TEST_RATE, 16);

		RG_CHECK(mixer != NULL);
		memset(&drone, 0, sizeof(drone));
		rg_drone_init(&drone, &config, rg_v3(0.0f, 4.0f, 0.0f), 0.4f);
		drone_test_listener(mixer, rg_v3(0.0f, 0.0f, 0.0f));
		rg_drone_voices_init(&rig, mixer, RG_BUS_SFX);

		drone_test_rotors(&drone, 0.5f);
		rg_drone_voices_update(&rig, &drone);
		drone_test_render(mixer, 10);
		drone.state.position = rg_v3(0.0f, 4.0f, -12.0f);
		drone.state.velocity = rg_v3(0.0f, 0.0f, -9.0f);
		drone_test_rotors(&drone, 0.8f);
		rg_drone_voices_update(&rig, &drone);
		drone_test_render(mixer, 10);

		if (pass == 0) {
			memcpy(rg_drone_test_reference, rg_drone_test_samples,
			       sizeof(rg_drone_test_reference));
		} else {
			RG_CHECK(memcmp(rg_drone_test_reference, rg_drone_test_samples,
					sizeof(rg_drone_test_reference)) == 0);
		}

		rg_drone_voices_shutdown(&rig);
		drone_test_render(mixer, 60);
		rg_mixer_destroy(mixer);
	}
}
