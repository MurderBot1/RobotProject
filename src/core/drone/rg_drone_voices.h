#ifndef RG_DRONE_VOICES_H
#define RG_DRONE_VOICES_H

/* Drives a drone's rotor sound on the real mixer.
 *
 * rg_drone_audio_params gives the numbers a rotor makes (fundamental, amplitude,
 * roughness) but the mixer has no per-voice parameter automation: a voice's patch
 * is fixed when it starts. So this layer quantises the rotor level into buckets
 * and starts a new voice only when the bucket changes. The old voice is stopped,
 * which runs the synth's release (0.12 s) while the new one attacks (0.03 s), so a
 * level change is a crossfade rather than a click.
 *
 * One voice per drone, not one per rotor: four rotors inside 0.34 m cannot be
 * resolved as separate sources at any range a player hears them from, and the
 * rotor differential already reaches the patch as roughness.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../../audio/rg_audio.h"
#include "rg_drone.h"

#define RG_DRONE_VOICES_MAX 8
#define RG_DRONE_VOICES_LEVELS 8
/* Below this mean throttle the rotors are idling down and the drone is silent. */
#define RG_DRONE_VOICES_SILENT 0.04f

typedef struct {
	const rg_drone *drone;
	rg_voice voice;
	int level; /* bucket the sounding voice was started at, 0 = silent */
} rg_drone_voice_slot;

typedef struct {
	rg_mixer *mixer;
	rg_audio_bus bus;
	rg_drone_voice_slot slots[RG_DRONE_VOICES_MAX];
	uint32_t used;
	uint32_t starts; /* voices started since init, for tests and the HUD */
	uint32_t dropped; /* drones refused because every slot was taken */
} rg_drone_voices;

/* `mixer` stays owned by the caller; pass NULL to run the rig dark (it then only
   tracks levels, which is what a headless test of the level mapping wants). */
void rg_drone_voices_init(rg_drone_voices *rig, rg_mixer *mixer, rg_audio_bus bus);
void rg_drone_voices_shutdown(rg_drone_voices *rig);

/* Rotor level 0..RG_DRONE_VOICES_LEVELS. Pure: monotone in rotor_mean, and 0
   below RG_DRONE_VOICES_SILENT. */
int rg_drone_voice_level(float rotor_mean);

/* Follows one drone: starts, retunes by restart, moves positionally for panning
   and doppler, and silences it when the rotors stop. Call once per frame. */
void rg_drone_voices_update(rg_drone_voices *rig, const rg_drone *drone);

/* Stops following the drone and releases its voice. */
void rg_drone_voices_detach(rg_drone_voices *rig, const rg_drone *drone);

/* Slots currently holding a drone. */
uint32_t rg_drone_voices_tracking(const rg_drone_voices *rig);

#endif
