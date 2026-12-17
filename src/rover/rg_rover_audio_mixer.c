#include "rover/rg_rover_audio_mixer.h"

#include <string.h>

/* Patch design. The motor is two saws a few cents apart, filtered dark, so the beat
 * between them reads as six motors rather than one; the tyres are band-limited noise;
 * the brake is a narrow high squeal; the servo a small bright whine. All amplitudes
 * are deliberately low: the mixer's level control does the mixing, and the limiter is
 * for peaks, not for headroom that should never have been asked for. */

#define MOTOR_CENTS 0.07f
#define MOTOR_AMPLITUDE 0.26f
#define GRAVEL_AMPLITUDE 0.20f
#define BRAKE_AMPLITUDE 0.10f
#define SERVO_AMPLITUDE 0.08f

typedef struct {
	rg_rover_audio_mixer *rig;
	bool active;
} play_user;

static rg_synth_patch motor_patch(void)
{
	rg_synth_patch patch = rg_synth_patch_tone(RG_ROVER_MOTOR_BASE_HZ, MOTOR_AMPLITUDE, 0.0f);

	patch.waveform = RG_WAVE_SAW;
	/* A detuned partner: the synth's FM index at a small ratio is the cheapest way to
	   put a second, slightly sharp partial on the fundamental. */
	patch.fm_ratio = 1.0f + MOTOR_CENTS * 0.01f;
	patch.fm_index = 0.35f;
	patch.attack = 0.05f;
	patch.release = 0.12f;
	patch.filter_cutoff = 1800.0f;
	patch.noise_mix = 0.06f;
	patch.vibrato_hz = 3.5f;
	patch.vibrato_depth = 0.004f;
	return patch;
}

static rg_synth_patch gravel_patch(void)
{
	rg_synth_patch patch = rg_synth_patch_tone(RG_ROVER_GRAVEL_BASE_HZ, GRAVEL_AMPLITUDE, 0.0f);

	patch.waveform = RG_WAVE_NOISE;
	patch.noise_mix = 1.0f;
	patch.attack = 0.02f;
	patch.release = 0.08f;
	patch.filter_cutoff = 2600.0f;
	patch.fm_index = 0.0f;
	patch.vibrato_depth = 0.0f;
	return patch;
}

static rg_synth_patch brake_patch(void)
{
	rg_synth_patch patch = rg_synth_patch_tone(RG_ROVER_BRAKE_BASE_HZ, BRAKE_AMPLITUDE, 0.0f);

	patch.waveform = RG_WAVE_SQUARE;
	patch.attack = 0.03f;
	patch.release = 0.10f;
	patch.filter_cutoff = 4200.0f;
	patch.noise_mix = 0.15f;
	patch.fm_index = 0.0f;
	patch.vibrato_hz = 6.0f;
	patch.vibrato_depth = 0.01f;
	return patch;
}

static rg_synth_patch servo_patch(void)
{
	rg_synth_patch patch = rg_synth_patch_tone(RG_ROVER_SERVO_BASE_HZ, SERVO_AMPLITUDE, 0.0f);

	patch.waveform = RG_WAVE_TRIANGLE;
	patch.attack = 0.02f;
	patch.release = 0.06f;
	patch.filter_cutoff = 5200.0f;
	patch.noise_mix = 0.0f;
	patch.fm_index = 0.0f;
	patch.vibrato_depth = 0.0f;
	return patch;
}

static rg_synth_patch patch_for(rg_rover_voice_kind kind)
{
	switch (kind) {
	case RG_ROVER_VOICE_MOTOR:
		return motor_patch();
	case RG_ROVER_VOICE_GRAVEL:
		return gravel_patch();
	case RG_ROVER_VOICE_BRAKE:
		return brake_patch();
	case RG_ROVER_VOICE_SERVO:
	default:
		return servo_patch();
	}
}

static void rig_set_voice(void *user, rg_rover_voice_kind kind, const rg_rover_voice_state *state)
{
	rg_rover_audio_mixer *rig = ((play_user *)user)->rig;

	if (!rig || !state || (int)kind >= RG_ROVER_VOICE_COUNT) {
		return;
	}
	if (rig->voices[kind] == RG_VOICE_NONE) {
		return;
	}
	rg_mixer_set_voice(rig->mixer, rig->voices[kind], state->gain, state->pitch);
	rg_mixer_move_voice(rig->mixer, rig->voices[kind], state->position, rg_v3(0.0f, 0.0f, 0.0f));
}

static void rig_play(void *user, const rg_rover_event *event)
{
	rg_rover_audio_mixer *rig = ((play_user *)user)->rig;
	rg_synth_patch patch;
	float strength;

	if (!rig || !rig->mixer || !event) {
		return;
	}
	strength = event->strength < 0.0f ? 0.0f : (event->strength > 1.0f ? 1.0f : event->strength);
	if (event->kind == RG_ROVER_EVENT_IMPACT) {
		patch = rg_synth_patch_wind(0.4f + 0.6f * strength);
		patch.duration = 0.35f;
		patch.frequency = 70.0f;
		patch.frequency_end = 42.0f;
		patch.filter_cutoff = 900.0f;
	} else {
		patch = rg_synth_patch_tone(120.0f, 0.30f * (0.4f + 0.6f * strength), 0.16f);
		patch.waveform = RG_WAVE_NOISE;
		patch.frequency_end = 60.0f;
		patch.filter_cutoff = 1500.0f;
	}
	rg_mixer_play(rig->mixer, &patch, rig->bus, event->position, true);
}

bool rg_rover_audio_mixer_bind(rg_rover_audio_mixer *rig, rg_mixer *mixer, rg_audio_bus bus)
{
	if (!rig || !mixer) {
		return false;
	}
	memset(rig, 0, sizeof(*rig));
	rig->mixer = mixer;
	rig->bus = bus;
	rg_rover_audio_init(&rig->design);

	/* A sink whose only job is to start a voice that is then held and modulated. */
	for (rg_rover_voice_kind kind = RG_ROVER_VOICE_MOTOR; kind < RG_ROVER_VOICE_COUNT; ++kind) {
		rg_synth_patch patch = patch_for(kind);

		rig->voices[kind] = rg_mixer_play(mixer, &patch, bus, rg_v3(0.0f, 0.0f, 0.0f), false);
		if (rig->voices[kind] == RG_VOICE_NONE) {
			rg_rover_audio_mixer_unbind(rig);
			return false;
		}
		rg_mixer_set_voice_level(mixer, rig->voices[kind], 0.0f);
		rig->starts += 1u;
	}
	return true;
}

void rg_rover_audio_mixer_unbind(rg_rover_audio_mixer *rig)
{
	if (!rig) {
		return;
	}
	for (rg_rover_voice_kind kind = RG_ROVER_VOICE_MOTOR; kind < RG_ROVER_VOICE_COUNT; ++kind) {
		if (rig->mixer && rig->voices[kind] != RG_VOICE_NONE) {
			rg_mixer_stop(rig->mixer, rig->voices[kind]);
		}
		rig->voices[kind] = RG_VOICE_NONE;
	}
	rig->mixer = NULL;
}

void rg_rover_audio_mixer_update(rg_rover_audio_mixer *rig, const rg_rover *rover)
{
	play_user user;
	rg_rover_audio_sink sink;

	if (!rig || !rig->mixer || !rover) {
		return;
	}
	user.rig = rig;
	user.active = true;
	sink.user = &user;
	sink.set_voice = rig_set_voice;
	sink.play = rig_play;
	rg_rover_audio_update(&rig->design, rover, &sink);
}
