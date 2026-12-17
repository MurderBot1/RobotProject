#include "rg_robot_audio_mixer.h"

static bool sound_is_ui(rg_robot_sound sound)
{
	return sound == RG_ROBOT_SOUND_HIT || sound == RG_ROBOT_SOUND_MODE_SWITCH;
}

static void play_through_mixer(void *user, const rg_robot_sound_event *event)
{
	(void)rg_robot_audio_play((rg_mixer *)user, event);
}

rg_voice rg_robot_audio_play(rg_mixer *mixer, const rg_robot_sound_event *event)
{
	rg_synth_patch patch;

	if (mixer == NULL || event == NULL) {
		return RG_VOICE_NONE;
	}
	patch = rg_robot_sound_patch(event->sound, event->pitch);
	patch.amplitude *= rg_clamp01(event->gain);
	/* The reticle and the mode click are the player's own interface, so they are
	   heard at a fixed level from everywhere; everything else is in the world. */
	if (sound_is_ui(event->sound)) {
		patch.pan = 0.0f;
		return rg_mixer_play(mixer, &patch, RG_BUS_UI, event->position, false);
	}
	return rg_mixer_play(mixer, &patch, RG_BUS_SFX, event->position, true);
}

rg_robot_audio_sink rg_robot_audio_mixer_sink(rg_mixer *mixer)
{
	rg_robot_audio_sink sink;

	sink.play = play_through_mixer;
	sink.user = mixer;
	return sink;
}
