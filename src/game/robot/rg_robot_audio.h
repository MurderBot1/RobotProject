#ifndef RG_GAME_ROBOT_AUDIO_H
#define RG_GAME_ROBOT_AUDIO_H

/* The robot's voice: servo steps, weapon fire, the cannon's deploy and vent, and
 * the view switch click. Every sound is synthesised from a patch built in code;
 * there are no samples.
 *
 * This module is the sound *design*: it watches the rig and the weapons, decides
 * when something should be heard, where, and with what pitch and gain, and hands
 * the result to a sink. The game's sink builds the `rg_synth_patch` from
 * `rg_robot_sound_patch` and calls `rg_mixer_play`; the tests' sink records
 * events. That split keeps the whole thing headless.
 *
 * Contract
 *  - Fixed 1/60 s step, called once per tick on the main thread after the
 *    animator and the weapons have run.
 *  - No allocation, no device, no logging. The sink is called synchronously and
 *    must not re-enter this module.
 *  - A sound is a function of a *transition*, never of a level, so a held trigger
 *    produces one event per shot and standing still produces none.
 *  - Deterministic: the same state stream produces the same event stream.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_audio.h"
#include "rg_math.h"
#include "rg_rig_anim.h"
#include "rg_weapons.h"

typedef enum {
	RG_ROBOT_SOUND_STEP_L = 0,
	RG_ROBOT_SOUND_STEP_R,
	RG_ROBOT_SOUND_JUMP,
	RG_ROBOT_SOUND_LAND,
	RG_ROBOT_SOUND_FIRE_ARC,
	RG_ROBOT_SOUND_FIRE_PULSE,
	RG_ROBOT_SOUND_FIRE_CANNON,
	RG_ROBOT_SOUND_CANNON_DEPLOY,
	RG_ROBOT_SOUND_CANNON_CHARGE,
	RG_ROBOT_SOUND_VENT,
	RG_ROBOT_SOUND_HIT,
	RG_ROBOT_SOUND_MODE_SWITCH,
	RG_ROBOT_SOUND_COUNT
} rg_robot_sound;

typedef struct {
	rg_robot_sound sound;
	/* World position, or the listener position for non-positional sounds. */
	rg_vec3 position;
	float gain;
	/* Pitch multiplier on the patch's own base frequency. */
	float pitch;
} rg_robot_sound_event;

typedef struct {
	void (*play)(void *user, const rg_robot_sound_event *event);
	void *user;
} rg_robot_audio_sink;

typedef struct {
	float time;
	bool was_grounded;
	bool foot_l_down;
	bool foot_r_down;
	bool cannon_deployed;
	bool cannon_charging;
	bool was_overheated[RG_WEAPON_COUNT];
	uint32_t shots_seen[RG_WEAPON_COUNT];
	uint32_t mode_seen;
	bool mode_valid;
	/* The first tick latches the current state without sounding it, so starting
	   the game with a foot already down does not play a step. */
	bool primed;
} rg_robot_audio_state;

void rg_robot_audio_reset(rg_robot_audio_state *state);

/* Advances the voice. `foot_l`/`foot_r` are the world positions of the two feet,
   `mode` is the active viewport mode (0 first person, 1 map, 2 unit) so a switch
   can click. Any argument may be NULL and is then treated as absent. */
void rg_robot_audio_tick(rg_robot_audio_state *state, const rg_robot_audio_sink *sink, float dt,
			 const rg_rig_anim_state *anim, const rg_rig_anim_input *motion,
			 const rg_weapons *weapons, rg_vec3 foot_l, rg_vec3 foot_r, int mode);

/* The patch for a sound, built in code. Base frequency, envelope, filter and
   noise mix carry the character: the cannon is a low thud with a noise crack,
   the rifle a short bright tick, the emitter a mid buzz, servos a filtered
   whine. `pitch` scales the base frequency. */
rg_synth_patch rg_robot_sound_patch(rg_robot_sound sound, float pitch);

#endif
