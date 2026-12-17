#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_rig_anim.h"
#include "rg_robot_audio.h"
#include "rg_weapons.h"

/* The voice's claims: a transition makes one sound and a steady state makes none,
   the shot count is exact, and the patches built in code are ordered the way the
   weapons sound. */

typedef struct {
	rg_robot_sound_event events[128];
	uint32_t count;
} capture;

static void capture_play(void *user, const rg_robot_sound_event *event)
{
	capture *box = (capture *)user;

	if (box->count < 128) {
		box->events[box->count++] = *event;
	}
}

static uint32_t count_of(const capture *box, rg_robot_sound sound)
{
	uint32_t count = 0;

	for (uint32_t i = 0; i < box->count; ++i) {
		if (box->events[i].sound == sound) {
			count++;
		}
	}
	return count;
}

RG_TEST(test_audio_steps_are_one_event_per_arrival)
{
	rg_robot_audio_state state;
	capture box;
	rg_robot_audio_sink sink = { capture_play, &box };
	rg_rig_anim_state anim;
	rg_rig_anim_input motion;
	rg_vec3 foot_l = rg_v3(-0.12f, 0.05f, 0.0f);
	rg_vec3 foot_r = rg_v3(0.12f, 0.05f, 0.0f);

	memset(&box, 0, sizeof(box));
	rg_robot_audio_reset(&state);
	rg_rig_anim_reset(&anim);

	motion.position = rg_v3(0.0f, 0.0f, 0.0f);
	motion.yaw = 0.0f;
	motion.velocity_x = 0.0f;
	motion.velocity_z = -4.0f;
	motion.crouch = 0.0f;
	motion.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);
	motion.recoil[0] = 0.0f;
	motion.recoil[1] = 0.0f;
	motion.recoil[2] = 0.0f;
	motion.cannon_deploy = 0.0f;
	motion.grounded = true;
	motion.velocity_y = 0.0f;

	/* One full gait cycle at 6 Hz step: two arrivals per cycle, one per foot. */
	anim.foot_planted_l = false;
	anim.foot_planted_r = true;
	anim.step_energy = 0.7f;
	anim.speed = 4.0f;

	for (int tick = 0; tick < 120; ++tick) {
		/* Left foot swings for 30 ticks then plants for 30; right does the reverse. */
		int phase = tick % 60;

		anim.foot_planted_l = phase >= 30;
		anim.foot_planted_r = phase < 30;
		rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, &anim, &motion, NULL, foot_l, foot_r,
				    0);
	}

	/* The right foot starts on the ground, so in 120 ticks it lifts and arrives
	   once while the left arrives twice: three steps, no more and no fewer. */
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_STEP_L), 2);
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_STEP_R), 1);
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_STEP_L) +
			     count_of(&box, RG_ROBOT_SOUND_STEP_R),
		     3u);
	for (uint32_t i = 0; i < box.count; ++i) {
		RG_CHECK(box.events[i].gain > 0.0f && box.events[i].gain <= 1.0f);
		RG_CHECK(box.events[i].pitch > 0.5f && box.events[i].pitch < 2.0f);
	}
}

RG_TEST(test_audio_silent_when_nothing_changes)
{
	rg_robot_audio_state state;
	capture box;
	rg_robot_audio_sink sink = { capture_play, &box };
	rg_rig_anim_state anim;
	rg_rig_anim_input motion;
	rg_weapons weapons;

	memset(&box, 0, sizeof(box));
	rg_robot_audio_reset(&state);
	rg_rig_anim_reset(&anim);
	rg_weapons_init(&weapons);

	memset(&motion, 0, sizeof(motion));
	motion.grounded = true;
	motion.aim_forward = rg_v3(0.0f, 0.0f, -1.0f);

	anim.foot_planted_l = true;
	anim.foot_planted_r = true;
	anim.speed = 0.0f;
	anim.step_energy = 0.1f;

	for (int tick = 0; tick < 240; ++tick) {
		rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, &anim, &motion, &weapons,
				    rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f), 0);
	}

	/* Standing still with nothing firing is silence, once the initial foot-down
	   state has settled. */
	RG_CHECK(box.count <= 1u);
}

RG_TEST(test_audio_one_fire_event_per_shot)
{
	rg_robot_audio_state state;
	capture box;
	rg_robot_audio_sink sink = { capture_play, &box };
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t shot_count = 0;

	memset(&box, 0, sizeof(box));
	rg_robot_audio_reset(&state);
	rg_weapons_init(&weapons);
	rg_weapons_set_muzzle(&weapons, RG_WEAPON_ARC_L, rg_v3(0.2f, 1.0f, -0.4f),
			      rg_quat_identity());

	for (int tick = 0; tick < 180; ++tick) {
		rg_weapons_step(&weapons, 1.0f / 60.0f, 1u << RG_WEAPON_ARC_L, rg_v3(0.0f, 0.0f, -1.0f),
				NULL, shots, 4, &shot_count);
		rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, NULL, NULL, &weapons,
				    rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f), 0);
	}

	/* Three seconds of held trigger at six shots a second. */
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_FIRE_ARC), weapons.shots_fired[RG_WEAPON_ARC_L]);
	RG_CHECK(weapons.shots_fired[RG_WEAPON_ARC_L] >= 18u);
	for (uint32_t i = 0; i < box.count; ++i) {
		if (box.events[i].sound == RG_ROBOT_SOUND_FIRE_ARC) {
			RG_CHECK(box.events[i].position.y > 0.5f);
		}
	}
}

RG_TEST(test_audio_cannon_deploy_and_charge_once)
{
	rg_robot_audio_state state;
	capture box;
	rg_robot_audio_sink sink = { capture_play, &box };
	rg_weapons weapons;
	rg_shot shots[4];
	uint32_t shot_count = 0;

	memset(&box, 0, sizeof(box));
	rg_robot_audio_reset(&state);
	rg_weapons_init(&weapons);
	rg_weapons_set_muzzle(&weapons, RG_WEAPON_CANNON_BACK, rg_v3(0.3f, 1.8f, 0.2f),
			      rg_quat_identity());

	for (int tick = 0; tick < 40; ++tick) {
		rg_weapons_step(&weapons, 1.0f / 60.0f, 1u << RG_WEAPON_CANNON_BACK,
				rg_v3(0.0f, 0.0f, -1.0f), NULL, shots, 4, &shot_count);
		rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, NULL, NULL, &weapons,
				    rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 0.0f), 0);
	}

	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_CANNON_DEPLOY), 1);
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_CANNON_CHARGE), 1);
	/* Nothing has fired yet: the charge is still winding. */
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_FIRE_CANNON), 0);
}

RG_TEST(test_audio_mode_switch_clicks_once)
{
	rg_robot_audio_state state;
	capture box;
	rg_robot_audio_sink sink = { capture_play, &box };

	memset(&box, 0, sizeof(box));
	rg_robot_audio_reset(&state);

	rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, NULL, NULL, NULL, rg_v3(0, 0, 0),
			    rg_v3(0, 0, 0), 0);
	RG_CHECK_INT(box.count, 0u);
	rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, NULL, NULL, NULL, rg_v3(0, 0, 0),
			    rg_v3(0, 0, 0), 1);
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_MODE_SWITCH), 1);
	for (int i = 0; i < 30; ++i) {
		rg_robot_audio_tick(&state, &sink, 1.0f / 60.0f, NULL, NULL, NULL, rg_v3(0, 0, 0),
				    rg_v3(0, 0, 0), 1);
	}
	RG_CHECK_INT(count_of(&box, RG_ROBOT_SOUND_MODE_SWITCH), 1);
}

RG_TEST(test_audio_patches_are_ordered_and_sane)
{
	rg_synth_patch cannon = rg_robot_sound_patch(RG_ROBOT_SOUND_FIRE_CANNON, 1.0f);
	rg_synth_patch arc = rg_robot_sound_patch(RG_ROBOT_SOUND_FIRE_ARC, 1.0f);
	rg_synth_patch pulse = rg_robot_sound_patch(RG_ROBOT_SOUND_FIRE_PULSE, 1.0f);
	rg_synth_patch step = rg_robot_sound_patch(RG_ROBOT_SOUND_STEP_L, 1.0f);

	/* Heaviest is lowest and longest: the cannon outguns both hands. */
	RG_CHECK(cannon.frequency < arc.frequency);
	RG_CHECK(arc.frequency < pulse.frequency);
	RG_CHECK(cannon.duration > arc.duration);
	RG_CHECK(cannon.amplitude > pulse.amplitude);
	RG_CHECK(cannon.noise_mix > 0.5f);
	RG_CHECK(step.noise_mix > 0.0f);

	for (int sound = 0; sound < (int)RG_ROBOT_SOUND_COUNT; ++sound) {
		rg_synth_patch patch = rg_robot_sound_patch((rg_robot_sound)sound, 1.0f);

		RG_CHECK(patch.frequency > 20.0f);
		RG_CHECK(patch.amplitude > 0.0f && patch.amplitude <= 1.0f);
		RG_CHECK(patch.duration > 0.0f);
		RG_CHECK(patch.noise_mix >= 0.0f && patch.noise_mix <= 1.0f);
		RG_CHECK(patch.filter_cutoff > 0.0f);
		RG_CHECK(patch.sustain >= 0.0f && patch.sustain <= 1.0f);
	}

	/* Pitch scales the whole patch, and is clamped so a caller cannot ask for a
	   frequency the synth cannot render. */
	{
		rg_synth_patch high = rg_robot_sound_patch(RG_ROBOT_SOUND_FIRE_PULSE, 2.0f);
		rg_synth_patch absurd = rg_robot_sound_patch(RG_ROBOT_SOUND_FIRE_PULSE, 100.0f);

		RG_CHECK(fabsf(high.frequency - 2.0f * pulse.frequency) < 1.0f);
		RG_CHECK(absurd.frequency <= 4.0f * pulse.frequency + 1.0f);
	}
}

/* --- through the real mixer ------------------------------------------------- */

#include "rg_audio.h"
#include "rg_robot_audio_mixer.h"

static void listener_at_origin(rg_mixer *mixer)
{
	rg_audio_listener listener;

	memset(&listener, 0, sizeof(listener));
	listener.position[2] = 0.0f;
	listener.forward[2] = -1.0f;
	listener.right[0] = 1.0f;
	listener.forward[1] = 0.0f;
	rg_mixer_set_listener(mixer, &listener);
}

RG_TEST(test_audio_mixer_plays_every_sound)
{
	for (int sound = 0; sound < (int)RG_ROBOT_SOUND_COUNT; ++sound) {
		rg_mixer *mixer = rg_mixer_create(48000, 32);
		rg_robot_sound_event event;
		float block[960];
		float peak = 0.0f;
		double energy = 0.0;
		int frames = 0;
		bool finite = true;
		int block_index;

		RG_CHECK(mixer != NULL);
		if (!mixer) {
			continue;
		}
		listener_at_origin(mixer);

		event.sound = (rg_robot_sound)sound;
		event.position = rg_v3(0.0f, 0.0f, -1.0f);
		event.gain = 0.8f;
		event.pitch = 1.0f;
		RG_CHECK(rg_robot_audio_play(mixer, &event) != RG_VOICE_NONE);

		/* A second and a half: long enough for the cannon's tail. */
		for (block_index = 0; block_index < 150; ++block_index) {
			rg_mixer_render(mixer, block, 480);

			for (int i = 0; i < 960; ++i) {
				float v = block[i];

				if (!(v == v) || v > 1.0e6f || v < -1.0e6f) {
					finite = false;
				}
				if (fabsf(v) > peak) {
					peak = fabsf(v);
				}
				energy += (double)v * (double)v;
			}
			frames += 480;
		}

		/* Every sound is audible, never clips the mix, and lands back at silence. */
		RG_CHECK(finite);
		RG_CHECK(peak > 0.0005f);
		RG_CHECK(peak <= 1.0f);
		RG_CHECK(energy > 0.0);
		RG_CHECK(frames == 72000);

		/* And it has stopped by the end: the tail of the longest sound is inside
		   1.5 s, so the last block is silent. */
		{
			float tail = 0.0f;

			for (int i = 0; i < 960; ++i) {
				if (fabsf(block[i]) > tail) {
					tail = fabsf(block[i]);
				}
			}
			RG_CHECK(tail < 0.02f);
		}
		rg_mixer_destroy(mixer);
	}
}

RG_TEST(test_audio_mixer_cannon_is_the_biggest_sound)
{
	float peak[RG_ROBOT_SOUND_COUNT];

	for (int sound = 0; sound < (int)RG_ROBOT_SOUND_COUNT; ++sound) {
		rg_mixer *mixer = rg_mixer_create(48000, 32);
		rg_robot_sound_event event;
		float block[960];
		float loudest = 0.0f;
		double energy = 0.0;

		mixer = mixer;
		if (!mixer) {
			RG_CHECK(false);
			return;
		}
		listener_at_origin(mixer);
		event.sound = (rg_robot_sound)sound;
		event.position = rg_v3(0.0f, 0.0f, -1.0f);
		event.gain = 1.0f;
		event.pitch = 1.0f;
		(void)rg_robot_audio_play(mixer, &event);

		for (int i = 0; i < 40; ++i) {
			rg_mixer_render(mixer, block, 480);
			for (int f = 0; f < 960; ++f) {
				if (fabsf(block[f]) > loudest) {
					loudest = fabsf(block[f]);
				}
				energy += (double)block[f] * (double)block[f];
			}
		}
		(void)loudest;
		peak[sound] = (float)sqrt(energy / (40.0 * 960.0));
		rg_mixer_destroy(mixer);
	}

	/* The ordering that makes the weapons read as different things: the cannon is
	   louder than either hand, and a servo step is quieter than a shot. */
	RG_CHECK(peak[RG_ROBOT_SOUND_FIRE_CANNON] > peak[RG_ROBOT_SOUND_FIRE_PULSE]);
	RG_CHECK(peak[RG_ROBOT_SOUND_FIRE_CANNON] > peak[RG_ROBOT_SOUND_FIRE_ARC]);
	RG_CHECK(peak[RG_ROBOT_SOUND_FIRE_PULSE] > peak[RG_ROBOT_SOUND_STEP_L]);
}
