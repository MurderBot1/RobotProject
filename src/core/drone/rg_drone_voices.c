#include "rg_drone_voices.h"

#include <string.h>

static rg_drone_voice_slot *slot_for_drone(rg_drone_voices *rig, const rg_drone *drone)
{
	uint32_t index;

	for (index = 0; index < rig->used; ++index) {
		if (rig->slots[index].drone == drone) {
			return &rig->slots[index];
		}
	}
	return NULL;
}

int rg_drone_voice_level(float rotor_mean)
{
	float clamped;

	if (!(rotor_mean > RG_DRONE_VOICES_SILENT)) {
		return 0;
	}
	clamped = rg_clamp01(rotor_mean);
	if (clamped >= 1.0f) {
		return RG_DRONE_VOICES_LEVELS;
	}
	return 1 + (int)(clamped * (float)RG_DRONE_VOICES_LEVELS);
}

void rg_drone_voices_init(rg_drone_voices *rig, rg_mixer *mixer, rg_audio_bus bus)
{
	memset(rig, 0, sizeof(*rig));
	rig->mixer = mixer;
	rig->bus = bus;
}

void rg_drone_voices_detach(rg_drone_voices *rig, const rg_drone *drone)
{
	uint32_t index;

	for (index = 0; index < rig->used; ++index) {
		if (rig->slots[index].drone != drone) {
			continue;
		}
		if (rig->mixer && rig->slots[index].voice != RG_VOICE_NONE) {
			rg_mixer_stop(rig->mixer, rig->slots[index].voice);
		}
		rig->slots[index] = rig->slots[rig->used - 1u];
		rig->used -= 1u;
		return;
	}
}

void rg_drone_voices_shutdown(rg_drone_voices *rig)
{
	while (rig->used > 0u) {
		rg_drone_voices_detach(rig, rig->slots[rig->used - 1u].drone);
	}
	rig->starts = 0u;
	rig->dropped = 0u;
}

static void silence_slot(rg_drone_voices *rig, rg_drone_voice_slot *slot)
{
	if (rig->mixer && slot->voice != RG_VOICE_NONE) {
		rg_mixer_stop(rig->mixer, slot->voice);
	}
	slot->voice = RG_VOICE_NONE;
	slot->level = 0.0f;
}

static void start_voice(rg_drone_voices *rig, rg_drone_voice_slot *slot,
			const rg_drone_audio *params)
{
	rg_synth_patch patch;

	slot->voice = RG_VOICE_NONE;
	if (!rig->mixer) {
		return;
	}

	/* The patch is authored once, at full thrust, and the per-tick level control does
	   the rest: a voice whose patch amplitude changed would need a restart, which is
	   exactly what the continuous control exists to avoid. */
	patch = rg_synth_patch_thruster(1.0f);
	/* The rotor's own fundamental and roughness carry the pitch and the grit; the
	   thruster preset supplies the envelope, the bed of noise and the wobble. */
	patch.frequency = rg_clamp_f(params->fundamental, 30.0f, 400.0f);
	patch.frequency_end = patch.frequency;
	patch.noise_mix = rg_clamp01(0.25f + 0.6f * params->roughness);
	patch.filter_cutoff = patch.filter_cutoff * (1.0f + 0.5f * params->roughness);

	slot->voice = rg_mixer_play(rig->mixer, &patch, rig->bus, params->position, true);
	if (slot->voice == RG_VOICE_NONE) {
		return;
	}
	rg_mixer_set_voice(rig->mixer, slot->voice, 0.0f, 1.0f);
	rg_mixer_move_voice(rig->mixer, slot->voice, params->position, params->velocity);
	rig->starts += 1u;
}

void rg_drone_voices_update(rg_drone_voices *rig, const rg_drone *drone)
{
	rg_drone_audio params;
	rg_drone_voice_slot *slot;

	if (!drone) {
		return;
	}

	slot = slot_for_drone(rig, drone);
	if (!slot) {
		if (rig->used >= RG_DRONE_VOICES_MAX) {
			rig->dropped += 1u;
			return;
		}
		slot = &rig->slots[rig->used];
		memset(slot, 0, sizeof(*slot));
		slot->drone = drone;
		rig->used += 1u;
	}

	rg_drone_audio_params(drone, &params);

	/* Silent rotors: release the voice rather than holding an inaudible one. */
	if (!(params.rotor_mean > RG_DRONE_VOICES_SILENT)) {
		silence_slot(rig, slot);
		return;
	}

	if (slot->voice == RG_VOICE_NONE) {
		start_voice(rig, slot, &params);
		if (slot->voice == RG_VOICE_NONE) {
			return;
		}
	}

	/* Continuous control: level tracks thrust, pitch tracks the rotor's fundamental.
	   The mixer ramps both over 20 ms inside the block, so a spin-up is a swell
	   rather than a staircase of eight retriggered voices. */
	slot->level = params.amplitude;
	rg_mixer_set_voice(rig->mixer, slot->voice, params.amplitude * params.amplitude,
			   params.fundamental / RG_DRONE_VOICES_BASE_HZ);
	rg_mixer_move_voice(rig->mixer, slot->voice, params.position, params.velocity);
}

uint32_t rg_drone_voices_tracking(const rg_drone_voices *rig)
{
	return rig->used;
}
