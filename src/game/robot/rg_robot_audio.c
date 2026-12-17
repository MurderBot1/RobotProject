#include "rg_robot_audio.h"

#include <string.h>

static void emit(const rg_robot_audio_sink *sink, rg_robot_sound sound, rg_vec3 position,
		 float gain, float pitch)
{
	rg_robot_sound_event event;

	if (!sink || !sink->play) {
		return;
	}
	event.sound = sound;
	event.position = position;
	event.gain = rg_clamp01(gain);
	event.pitch = rg_clamp_f(pitch, 0.25f, 4.0f);
	sink->play(sink->user, &event);
}

void rg_robot_audio_reset(rg_robot_audio_state *state)
{
	if (!state) {
		return;
	}
	memset(state, 0, sizeof(*state));
	state->was_grounded = true;
}

void rg_robot_audio_tick(rg_robot_audio_state *state, const rg_robot_audio_sink *sink, float dt,
			 const rg_rig_anim_state *anim, const rg_rig_anim_input *motion,
			 const rg_weapons *weapons, rg_vec3 foot_l, rg_vec3 foot_r, int mode)
{
	if (!state || !(dt > 0.0f)) {
		return;
	}
	state->time += dt;

	/* Feet: a step is the moment a foot arrives on the ground, and its weight is
	   how hard the servo is working. */
	if (anim && !state->primed) {
		state->foot_l_down = anim->foot_planted_l;
		state->foot_r_down = anim->foot_planted_r;
	}
	if (anim) {
		bool left_down = anim->foot_planted_l;
		bool right_down = anim->foot_planted_r;
		float weight = 0.35f + 0.55f * rg_clamp01(anim->step_energy);

		if (left_down && !state->foot_l_down) {
			emit(sink, RG_ROBOT_SOUND_STEP_L, foot_l, weight, 0.95f + 0.1f * anim->speed);
		}
		if (right_down && !state->foot_r_down) {
			emit(sink, RG_ROBOT_SOUND_STEP_R, foot_r, weight, 0.95f + 0.1f * anim->speed);
		}
		state->foot_l_down = left_down;
		state->foot_r_down = right_down;
	}
	if (motion) {
		if (motion->grounded && !state->was_grounded) {
			float impact = rg_clamp01(-motion->velocity_y / 9.0f);

			emit(sink, RG_ROBOT_SOUND_LAND, motion->position, 0.4f + 0.6f * impact,
			     1.0f - 0.25f * impact);
		} else if (!motion->grounded && state->was_grounded) {
			emit(sink, RG_ROBOT_SOUND_JUMP, motion->position, 0.5f, 1.15f);
		}
		state->was_grounded = motion->grounded;
	}

	/* Weapons: one event per shot, counted off the weapon's own shot counter so a
	   missed tick cannot invent or swallow a sound. */
	if (weapons) {
		for (int i = 0; i < (int)RG_WEAPON_COUNT; ++i) {
			const rg_weapon_def *def = &rg_weapon_table()[i];
			uint32_t fired = weapons->shots_fired[i] - state->shots_seen[i];

			if (fired > 0u) {
				rg_robot_sound sound = i == (int)RG_WEAPON_ARC_L
								? RG_ROBOT_SOUND_FIRE_ARC
								: (i == (int)RG_WEAPON_PULSE_R
									   ? RG_ROBOT_SOUND_FIRE_PULSE
									   : RG_ROBOT_SOUND_FIRE_CANNON);

				emit(sink, sound, weapons->weapons[i].muzzle, 0.55f + 0.45f * def->camera_recovery,
				     def->sound_pitch);
			}
			state->shots_seen[i] = weapons->shots_fired[i];

			/* Venting starts when a weapon latches into overheat. */
			if (weapons->weapons[i].overheated && !state->was_overheated[i]) {
				emit(sink, RG_ROBOT_SOUND_VENT, weapons->weapons[i].muzzle, 0.45f,
				     1.0f);
			}
			state->was_overheated[i] = weapons->weapons[i].overheated;
		}

		/* The cannon's yoke locks when deployment completes and whines while it
		   charges; neither repeats while the state holds. */
		{
			bool deployed = rg_weapons_deploy_fraction(weapons) >= 0.999f;
			bool charging = deployed && weapons->weapons[RG_WEAPON_CANNON_BACK].charge > 0.0f;

			if (deployed && !state->cannon_deployed) {
				emit(sink, RG_ROBOT_SOUND_CANNON_DEPLOY, weapons->weapons[RG_WEAPON_CANNON_BACK].muzzle,
				     0.6f, 1.0f);
			}
			if (charging && !state->cannon_charging) {
				emit(sink, RG_ROBOT_SOUND_CANNON_CHARGE, weapons->weapons[RG_WEAPON_CANNON_BACK].muzzle,
				     0.5f, 1.0f);
			}
			state->cannon_deployed = deployed;
			state->cannon_charging = charging;
		}
	}

	/* A view switch clicks once, at the listener, so it is heard wherever the
	   player is looking from. */
	state->primed = true;

	if (mode >= 0) {
		uint32_t now = (uint32_t)mode;

		if (state->mode_valid && now != state->mode_seen) {
			emit(sink, RG_ROBOT_SOUND_MODE_SWITCH, rg_v3(0.0f, 0.0f, 0.0f), 0.35f, 1.0f);
		}
		state->mode_seen = now;
		state->mode_valid = true;
	}
}

rg_synth_patch rg_robot_sound_patch(rg_robot_sound sound, float pitch)
{
	rg_synth_patch patch;

	memset(&patch, 0, sizeof(patch));
	patch.frequency_end = 0.0f;
	patch.waveform = RG_WAVE_SINE;
	patch.amplitude = 0.5f;
	patch.attack = 0.002f;
	patch.decay = 0.08f;
	patch.sustain = 0.0f;
	patch.release = 0.06f;
	patch.duration = 0.18f;
	patch.filter_cutoff = 6000.0f;
	patch.noise_mix = 0.0f;
	patch.fm_ratio = 1.0f;
	patch.fm_index = 0.0f;

	switch (sound) {
	case RG_ROBOT_SOUND_STEP_L:
	case RG_ROBOT_SOUND_STEP_R:
		/* A servo whine with a mechanical click under it. */
		patch.waveform = RG_WAVE_SAW;
		patch.frequency = 180.0f;
		patch.frequency_end = 120.0f;
		patch.amplitude = 0.34f;
		patch.decay = 0.05f;
		patch.release = 0.04f;
		patch.duration = 0.13f;
		patch.filter_cutoff = 1500.0f;
		patch.noise_mix = 0.35f;
		break;
	case RG_ROBOT_SOUND_JUMP:
		patch.waveform = RG_WAVE_TRIANGLE;
		patch.frequency = 150.0f;
		patch.frequency_end = 320.0f;
		patch.amplitude = 0.3f;
		patch.duration = 0.22f;
		patch.filter_cutoff = 2600.0f;
		break;
	case RG_ROBOT_SOUND_LAND:
		patch.waveform = RG_WAVE_NOISE;
		patch.frequency = 90.0f;
		patch.frequency_end = 55.0f;
		patch.amplitude = 0.55f;
		patch.decay = 0.12f;
		patch.duration = 0.3f;
		patch.filter_cutoff = 700.0f;
		patch.noise_mix = 0.8f;
		break;
	case RG_ROBOT_SOUND_FIRE_ARC:
		/* Mid buzz with a bright edge: a capacitor discharging. */
		patch.waveform = RG_WAVE_SQUARE;
		patch.frequency = 620.0f;
		patch.frequency_end = 380.0f;
		patch.amplitude = 0.4f;
		patch.decay = 0.045f;
		patch.duration = 0.09f;
		patch.filter_cutoff = 5200.0f;
		patch.noise_mix = 0.15f;
		patch.fm_ratio = 2.0f;
		patch.fm_index = 0.4f;
		break;
	case RG_ROBOT_SOUND_FIRE_PULSE:
		/* Short, bright, tight. */
		patch.waveform = RG_WAVE_SQUARE;
		patch.frequency = 1100.0f;
		patch.frequency_end = 700.0f;
		patch.amplitude = 0.46f;
		patch.decay = 0.03f;
		patch.duration = 0.07f;
		patch.filter_cutoff = 8000.0f;
		patch.noise_mix = 0.2f;
		break;
	case RG_ROBOT_SOUND_FIRE_CANNON:
		/* Low thud with a noise crack and a long tail: the biggest sound in the
		   game. */
		patch.waveform = RG_WAVE_NOISE;
		patch.frequency = 70.0f;
		patch.frequency_end = 38.0f;
		patch.amplitude = 0.95f;
		patch.attack = 0.004f;
		patch.decay = 0.35f;
		patch.release = 0.5f;
		patch.duration = 1.1f;
		patch.filter_cutoff = 900.0f;
		patch.noise_mix = 0.65f;
		patch.fm_ratio = 0.5f;
		patch.fm_index = 0.8f;
		break;
	case RG_ROBOT_SOUND_CANNON_DEPLOY:
		patch.waveform = RG_WAVE_SAW;
		patch.frequency = 220.0f;
		patch.frequency_end = 140.0f;
		patch.amplitude = 0.4f;
		patch.decay = 0.1f;
		patch.duration = 0.35f;
		patch.filter_cutoff = 2200.0f;
		patch.noise_mix = 0.15f;
		break;
	case RG_ROBOT_SOUND_CANNON_CHARGE:
		/* Rising whine while the capacitor fills. */
		patch.waveform = RG_WAVE_SINE;
		patch.frequency = 320.0f;
		patch.frequency_end = 1250.0f;
		patch.amplitude = 0.3f;
		patch.attack = 0.06f;
		patch.decay = 0.0f;
		patch.sustain = 0.8f;
		patch.release = 0.1f;
		patch.duration = 0.55f;
		patch.filter_cutoff = 9000.0f;
		patch.vibrato_hz = 14.0f;
		patch.vibrato_depth = 0.04f;
		break;
	case RG_ROBOT_SOUND_VENT:
		patch.waveform = RG_WAVE_NOISE;
		patch.frequency = 260.0f;
		patch.frequency_end = 180.0f;
		patch.amplitude = 0.32f;
		patch.attack = 0.02f;
		patch.duration = 0.4f;
		patch.filter_cutoff = 3500.0f;
		patch.noise_mix = 1.0f;
		break;
	case RG_ROBOT_SOUND_HIT:
		/* The reticle's blip, non-positional and always the same. */
		patch.waveform = RG_WAVE_SINE;
		patch.frequency = 2300.0f;
		patch.frequency_end = 2600.0f;
		patch.amplitude = 0.25f;
		patch.decay = 0.02f;
		patch.duration = 0.05f;
		patch.filter_cutoff = 12000.0f;
		break;
	case RG_ROBOT_SOUND_MODE_SWITCH:
		patch.waveform = RG_WAVE_TRIANGLE;
		patch.frequency = 900.0f;
		patch.frequency_end = 500.0f;
		patch.amplitude = 0.22f;
		patch.duration = 0.12f;
		patch.filter_cutoff = 6000.0f;
		break;
	default:
		break;
	}

	patch.frequency *= rg_clamp_f(pitch, 0.25f, 4.0f);
	if (patch.frequency_end > 0.0f) {
		patch.frequency_end *= rg_clamp_f(pitch, 0.25f, 4.0f);
	}
	return patch;
}
