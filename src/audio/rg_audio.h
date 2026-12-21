#ifndef RG_AUDIO_H
#define RG_AUDIO_H

/* Audio: WASAPI shared-mode device + our own mixer graph + procedural synthesis.
 *
 * No audio files exist in this project and none ever will. Every sound is
 * synthesized: oscillators, noise, envelopes and filters, driven by
 * rg_synth_patch. The mixer is pure DSP and runs headless in the tests; the
 * device layer only moves finished float samples into the WASAPI buffer on its
 * own thread.
 *
 * Graph:  voices -> bus (SFX / AMBIENT / MUSIC / UI) -> master -> limiter -> device
 *
 * Threading: rg_audio_* functions are main-thread only. rg_mixer_* is called by
 * the device thread through rg_audio's render callback, so the mixer guards its
 * own voice table with a spin lock and never allocates.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"

typedef struct rg_audio rg_audio;
typedef struct rg_mixer rg_mixer;

typedef enum {
	RG_BUS_MASTER = 0,
	RG_BUS_SFX,
	RG_BUS_AMBIENT,
	RG_BUS_MUSIC,
	RG_BUS_UI,
	RG_BUS_COUNT
} rg_audio_bus;

typedef struct {
	uint32_t sample_rate;  /* 48000 default */
	uint32_t channels;     /* 2 only: the mixer output is stereo */
	uint32_t buffer_frames; /* device period target, 480 default (10 ms) */
	bool mute;
} rg_audio_config;

typedef struct {
	float position[3];
	/* Right and forward, unit length. Panning reads `right`, doppler reads the
	   relative velocity; `forward` is the listener's facing, for callers (view,
	   HUD, future occlusion) that need it and for nothing this mixer does. */
	float right[3];
	float forward[3];
	float velocity[3];
} rg_audio_listener;

/* --- waveforms and voices (headless, tested) --- */
typedef enum {
	RG_WAVE_SINE = 0,
	RG_WAVE_SAW,
	RG_WAVE_SQUARE,
	RG_WAVE_TRIANGLE,
	RG_WAVE_NOISE
} rg_waveform;

typedef struct {
	rg_waveform waveform;
	float frequency;	/* Hz at note start */
	float frequency_end;	/* Hz at note end; equal to frequency for no glide */
	float amplitude;	/* peak, 0..1 */
	float attack;		/* seconds */
	float decay;
	float sustain;		/* 0..1 of amplitude held during sustain */
	float release;
	float duration;		/* seconds; 0 means "until stopped" */
	float pan;		/* -1 left .. +1 right, ignored for positional voices */
	float filter_cutoff;	/* Hz, one-pole lowpass; 20000 = open */
	float noise_mix;	/* 0 = oscillator only, 1 = noise only */
	float vibrato_hz;
	float vibrato_depth;	/* fraction of frequency */
	float fm_ratio;
	float fm_index;		/* 0 disables FM */
} rg_synth_patch;

typedef uint32_t rg_voice;

#define RG_VOICE_NONE ((rg_voice)0)

typedef struct {
	float peak;	/* highest absolute sample seen, drove the limiter */
	float rms;
	float gain_reduction;
	uint32_t active_voices;
	uint32_t stolen_voices;
} rg_mixer_stats;

rg_mixer *rg_mixer_create(uint32_t sample_rate, uint32_t max_voices);
void rg_mixer_destroy(rg_mixer *mixer);
void rg_mixer_set_bus_gain(rg_mixer *mixer, rg_audio_bus bus, float gain);
float rg_mixer_bus_gain(const rg_mixer *mixer, rg_audio_bus bus);
void rg_mixer_set_master_gain(rg_mixer *mixer, float gain);
/* Mutes the master bus for good: later rg_mixer_set_master_gain calls are ignored. */
void rg_mixer_lock_mute(rg_mixer *mixer);
/* Retunes the mixer, e.g. when the device turns out to run at another rate.
   Voices already queued are rebuilt at the new rate on the next block, so call
   it before the first block rather than mid-stream. */
void rg_mixer_set_sample_rate(rg_mixer *mixer, uint32_t sample_rate);

/* Positional voices attenuate with distance and pan against the listener. */
rg_voice rg_mixer_play(rg_mixer *mixer, const rg_synth_patch *patch, rg_audio_bus bus,
		       rg_vec3 position, bool positional);
void rg_mixer_stop(rg_mixer *mixer, rg_voice voice);
/* Moves a live voice; velocity in world units per second drives its doppler. */
void rg_mixer_move_voice(rg_mixer *mixer, rg_voice voice, rg_vec3 position, rg_vec3 velocity);
/* Continuous control for a voice that is held rather than retriggered: a level
   multiplier on the patch's own amplitude (1 = as authored, 0 = silent) and a pitch
   ratio on top of the patch's frequency and the doppler. Both ramp over
   RG_MIXER_CONTROL_RAMP_SECONDS, inside the block rather than at its edge, so a
   steady engine note does not acquire a zipper. Values outside the documented range
   are clamped, not rejected. */
#define RG_MIXER_CONTROL_RAMP_SECONDS 0.02f
#define RG_MIXER_LEVEL_MAX 4.0f
#define RG_MIXER_PITCH_MIN 0.25f
#define RG_MIXER_PITCH_MAX 4.0f
void rg_mixer_set_voice_level(rg_mixer *mixer, rg_voice voice, float level);
void rg_mixer_set_voice_pitch(rg_mixer *mixer, rg_voice voice, float ratio);
/* Convenience for the two above; either one alone leaves the other untouched. */
void rg_mixer_set_voice(rg_mixer *mixer, rg_voice voice, float level, float ratio);
/* Stops one bus, or every voice when handed RG_BUS_MASTER. */
void rg_mixer_stop_all(rg_mixer *mixer, rg_audio_bus bus);
bool rg_mixer_voice_active(const rg_mixer *mixer, rg_voice voice);
void rg_mixer_set_listener(rg_mixer *mixer, const rg_audio_listener *listener);
uint32_t rg_mixer_active_voices(const rg_mixer *mixer);
rg_mixer_stats rg_mixer_last_stats(const rg_mixer *mixer);

/* Renders `frames` interleaved stereo float samples into `out`. Allocation-free. */
void rg_mixer_render(rg_mixer *mixer, float *out, uint32_t frames);

/* --- presets and helpers (pure, tested) --- */
rg_synth_patch rg_synth_patch_tone(float frequency, float amplitude, float duration);
rg_synth_patch rg_synth_patch_wind(float intensity);
rg_synth_patch rg_synth_patch_thruster(float intensity);
/* Equal-power pan: fills left/right gains for a pan in [-1, 1]. */
void rg_audio_pan_gains(float pan, float *out_left, float *out_right);
/* Inverse-square distance attenuation with a near-field rolloff, clamped to 0..1. */
float rg_audio_distance_gain(float distance, float reference_distance, float max_distance);
/* Pitch multiplier from radial velocity (positive receding). */
float rg_audio_doppler(float relative_radial_velocity, float speed_of_sound);

/* --- device ---
 *
 * rg_audio_create makes the mixer at the configured rate. rg_audio_start may
 * retune that same mixer to the endpoint's rate before the first block, so a
 * pointer from rg_audio_mixer() taken before start stays valid and a voice
 * played before start keeps playing. */
bool rg_audio_create(rg_audio **out_audio, const rg_audio_config *config);
void rg_audio_destroy(rg_audio *audio);
bool rg_audio_start(rg_audio *audio);
void rg_audio_stop(rg_audio *audio);
/* Feeds the mixer listener once per frame, from the active view. */
void rg_audio_update(rg_audio *audio, const rg_audio_listener *listener);
rg_mixer *rg_audio_mixer(rg_audio *audio);
uint32_t rg_audio_sample_rate(const rg_audio *audio);
/* True once the device is running; false when audio was unavailable (headless,
   no endpoint, exclusive mode) and the game should carry on silently. */
bool rg_audio_running(const rg_audio *audio);
uint32_t rg_audio_underruns(const rg_audio *audio);

#endif
