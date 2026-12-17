#ifndef RG_ROVER_AUDIO_MIXER_H
#define RG_ROVER_AUDIO_MIXER_H

/* The mixer side of the rover's voice: it holds one long-lived mixer voice per
 * continuous sound (motor, tyres, brake, servo) and moves that voice's level and
 * pitch every tick with `rg_mixer_set_voice`, so a held note is modulated rather than
 * retriggered. Impact events are one-shot plays. Nothing here allocates after bind,
 * and it is device-free: a mixer can be rendered into a buffer without an audio
 * device, which is how the tests hear it.
 *
 * Voices are started at level 0 and stopped when their design says silent for long
 * enough to matter, so a parked rover costs nothing to the mixer.
 */

#include <stdbool.h>
#include <stdint.h>

#include "audio/rg_audio.h"
#include "rover/rg_rover_audio.h"

typedef struct {
	rg_mixer *mixer; /* borrowed */
	rg_voice voices[RG_ROVER_VOICE_COUNT];
	rg_rover_audio design;
	rg_audio_bus bus;
	uint32_t starts;
	uint32_t dropped;
} rg_rover_audio_mixer;

/* Starts the continuous voices. Returns false if the mixer has no slots to give. */
bool rg_rover_audio_mixer_bind(rg_rover_audio_mixer *rig, rg_mixer *mixer, rg_audio_bus bus);

/* Stops every voice the rig owns. Safe on an unbound rig. */
void rg_rover_audio_mixer_unbind(rg_rover_audio_mixer *rig);

/* One tick: advances the design and pushes it at the mixer. */
void rg_rover_audio_mixer_update(rg_rover_audio_mixer *rig, const rg_rover *rover);

#endif
