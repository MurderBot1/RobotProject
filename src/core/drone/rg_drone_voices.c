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
	slot->level = 0;
}

static void start_voice(rg_drone_voices *rig, rg_drone_voice_slot *slot,
			const rg_drone_audio *params, int level)
{
	rg_synth_patch patch;
	float level_norm = (float)level / (float)RG_DRONE_VOICES_LEVELS;

	slot->level = level;
	slot->voice = RG_VOICE_NONE;
	if (!rig->mixer) {
		return;
	}

	patch = rg_synth_patch_thruster(level_norm);
	/* The rotor's own fundamental and roughness carry the pitch and the grit; the
	   thruster preset supplies the envelope, the bed of noise and the wobble. */
	patch.frequency = rg_clamp_f(params->fundamental, 30.0f, 400.0f);
	patch.frequency_end = patch.frequency;
	/* Stays inside the amplitude rg_synth_patch_thruster itself uses (0.3), so the
	   drone sits in the mix the way the audio thread tuned its thruster: the rig
	   supplies pitch and grit, not loudness. */
	patch.amplitude = 0.3f * level_norm * (0.6f + 0.4f * rg_clamp01(params->amplitude));
	patch.noise_mix = rg_clamp01(0.25f + 0.6f * params->roughness);
	patch.filter_cutoff = patch.filter_cutoff * (1.0f + 0.5f * params->roughness);

	slot->voice = rg_mixer_play(rig->mixer, &patch, rig->bus, params->position, true);
	if (slot->voice == RG_VOICE_NONE) {
		/* A mixer with no voices to give: forget the level so the next update asks
		   again instead of believing this level is already sounding. */
		slot->level = 0;
		return;
	}
	rg_mixer_move_voice(rig->mixer, slot->voice, params->position, params->velocity);
	rig->starts += 1u;
}

void rg_drone_voices_update(rg_drone_voices *rig, const rg_drone *drone)
{
	rg_drone_audio params;
	rg_drone_voice_slot *slot;
	int level;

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
	level = rg_drone_voice_level(params.rotor_mean);

	if (level == 0) {
		silence_slot(rig, slot);
		return;
	}

	if (level != slot->level) {
		if (slot->voice != RG_VOICE_NONE && rig->mixer) {
			/* Stop runs the release envelope while the replacement attacks. */
			rg_mixer_stop(rig->mixer, slot->voice);
			slot->voice = RG_VOICE_NONE;
		}
		start_voice(rig, slot, &params, level);
	} else if (rig->mixer && slot->voice != RG_VOICE_NONE) {
		rg_mixer_move_voice(rig->mixer, slot->voice, params.position, params.velocity);
	}
}

uint32_t rg_drone_voices_tracking(const rg_drone_voices *rig)
{
	return rig->used;
}
