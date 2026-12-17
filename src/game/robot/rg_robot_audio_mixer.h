#ifndef RG_GAME_ROBOT_AUDIO_MIXER_H
#define RG_GAME_ROBOT_AUDIO_MIXER_H

/* The bridge from the robot's sound events to the engine's mixer.
 *
 * `rg_robot_audio` decides what should be heard and hands out events; this turns
 * one event into a `rg_synth_patch`, picks the bus and calls `rg_mixer_play`.
 * It is the only part of the robot's audio that mentions the mixer at all, so the
 * timing and the sound design stay testable with a recording sink.
 *
 * Contract
 *  - Main thread, no allocation, no device access. The mixer owns the voices.
 *  - Positional sounds (steps, weapon fire, vent, deploy) carry the event's world
 *    position; the reticle blip and the view-switch click are 2D and go to the UI
 *    bus so a distant cannon never swallows them.
 */

#include <stdbool.h>

#include "rg_audio.h"
#include "rg_robot_audio.h"

/* Builds the patch for an event, plays it, and returns the voice (RG_VOICE_NONE
   when the mixer refused or the argument was NULL). */
rg_voice rg_robot_audio_play(rg_mixer *mixer, const rg_robot_sound_event *event);

/* Convenience sink for `rg_robot_audio_tick`. */
rg_robot_audio_sink rg_robot_audio_mixer_sink(rg_mixer *mixer);

#endif
