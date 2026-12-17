#ifndef RG_DRONE_VOICES_H
#define RG_DRONE_VOICES_H

/* Drives a drone's rotor sound on the real mixer.
 *
 * rg_drone_audio_params gives the numbers a rotor makes (fundamental, amplitude,
 * roughness). One voice is started per drone and then *modulated* every frame through
 * `rg_mixer_set_voice`: level follows thrust, pitch follows the rotor fundamental, and
 * the mixer ramps both over 20 ms inside the block. There is no level quantisation and
 * no retriggering: the eight-bucket crossfade this module used to do is gone, because
 * a retrigger is audible as a staircase on a spin-up and costs a mixer slot each time.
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
/* Pitch reference: a rotor at this fundamental sounds at ratio 1.0. */
#define RG_DRONE_VOICES_BASE_HZ 90.0f
/* Below this mean throttle the rotors are idling down and the drone is silent. */
#define RG_DRONE_VOICES_SILENT 0.04f

typedef struct {
	const rg_drone *drone;
	rg_voice voice;
	float level; /* 0..1 rotor amplitude being asked of the voice, 0 = silent */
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

/* Bucketed rotor level 0..RG_DRONE_VOICES_LEVELS. Kept for the HUD and for the level
   mapping's own test; the mixer path no longer drives voices from it. Pure: monotone
   in rotor_mean, and 0 below RG_DRONE_VOICES_SILENT. */
int rg_drone_voice_level(float rotor_mean);

/* Follows one drone: starts its voice, modulates level and pitch, moves it for panning
   and doppler, and releases it when the rotors stop. Call once per frame. */
void rg_drone_voices_update(rg_drone_voices *rig, const rg_drone *drone);

/* Stops following the drone and releases its voice. */
void rg_drone_voices_detach(rg_drone_voices *rig, const rg_drone *drone);

/* Slots currently holding a drone. */
uint32_t rg_drone_voices_tracking(const rg_drone_voices *rig);

#endif
