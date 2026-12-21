#include "rg_audio.h"

#include <windows.h>

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "rg_mem.h"

/* The synthesizer's per-voice state is private to rg_synth.c; the mixer owns
 * blocks of those states and only passes pointers to them back. */
struct rg_synth_voice;
size_t rg_synth_voice_size(void);
void rg_synth_voice_init(void *storage, const rg_synth_patch *patch, uint32_t sample_rate,
			 uint32_t seed);
void rg_synth_voice_release(void *storage);
bool rg_synth_voice_done(const void *storage);
float rg_synth_voice_level(const void *storage);
void rg_synth_voice_render(void *storage, float pitch_scale, float gain_left, float gain_right,
			   float *out, uint32_t frames);

/* Voice handles pack the slot index in the low 16 bits and a generation in the
 * high 16, so a stale handle can never address a recycled slot. */
#define RG_MIXER_INDEX_BITS 16u
#define RG_MIXER_INDEX_MASK ((uint32_t)((1u << RG_MIXER_INDEX_BITS) - 1u))
#define RG_MIXER_GENERATION_MASK RG_MIXER_INDEX_MASK

/* World units. Two metres is a person at arm's length; past a couple of hundred
 * metres a battlefield sound is inaudible anyway. */
#define RG_MIXER_REFERENCE_DISTANCE 2.0f
#define RG_MIXER_MAX_DISTANCE 250.0f
#define RG_MIXER_SPEED_OF_SOUND 343.0f
#define RG_MIXER_LIMITER_RELEASE 0.12f
/* Control ramps advance in grains of this many frames: small enough that the ramp is
   smooth, large enough that a 480-frame block is a handful of calls. */
#define RG_MIXER_CONTROL_GRAIN 16u

typedef struct {
	rg_synth_patch patch;
	struct rg_synth_voice *state;
	rg_vec3 position;
	rg_vec3 velocity;
	float amplitude;
	float level;	/* published by the render thread: amplitude * envelope */
	/* Continuous control, ramped inside the block (see rg_mixer_set_voice_level). */
	float level_current;
	float level_target;
	float level_rate;	/* per sample, set when the target moves: a linear ramp */
	float pitch_current;
	float pitch_target;
	float pitch_rate;
	uint32_t generation;
	uint32_t serial;
	rg_audio_bus bus;
	bool active;
	bool positional;
	bool releasing;
	bool pending_init;
	bool pending_release;
} rg_mixer_voice;

typedef struct {
	struct rg_synth_voice *state;
	float left;
	float right;
	float pitch;
	float level_current;
	float level_target;
	float level_rate;	/* per sample, set when the target moves: a linear ramp */
	float pitch_current;
	float pitch_target;
	float pitch_rate;
	uint32_t ramp_samples;
	uint32_t index;
	uint32_t generation;
} rg_render_entry;

struct rg_mixer {
	uint32_t sample_rate;
	uint32_t max_voices;
	rg_mixer_voice *voices;
	unsigned char *state_memory;
	size_t state_stride;
	rg_render_entry *render_list;
	rg_audio_listener listener;
	float bus_gain[RG_BUS_COUNT];	/* index 0 is the master bus */
	float limiter_gain;
	float limiter_release_coef;
	uint32_t ramp_samples;	/* RG_MIXER_CONTROL_RAMP_SECONDS in samples, at least 1 */
	uint32_t next_serial;
	bool muted;	/* set by rg_mixer_lock_mute, never cleared */
	uint32_t stolen_total;
	rg_mixer_stats stats;
	SRWLOCK lock;
};

static rg_vec3 vec3_read(const float values[3])
{
	return rg_v3(values[0], values[1], values[2]);
}

static void vec3_write(float values[3], rg_vec3 vector)
{
	values[0] = vector.x;
	values[1] = vector.y;
	values[2] = vector.z;
}

static rg_voice make_handle(const rg_mixer_voice *voice, uint32_t index)
{
	return (rg_voice)((voice->generation << RG_MIXER_INDEX_BITS) |
			  ((index + 1u) & RG_MIXER_INDEX_MASK));
}

/* The lock is only ever held for table surgery and for copying the block's
 * render list, never across sample generation, so the main thread cannot be
 * blocked behind a render. */
static rg_mixer_voice *slot_for_handle(rg_mixer *mixer, rg_voice handle)
{
	uint32_t packed = (uint32_t)handle;
	uint32_t index = (packed & RG_MIXER_INDEX_MASK);
	uint32_t generation = (packed >> RG_MIXER_INDEX_BITS) & RG_MIXER_GENERATION_MASK;
	rg_mixer_voice *voice;

	if (index == 0u || index > mixer->max_voices) {
		return NULL;
	}
	voice = &mixer->voices[index - 1u];
	if (!voice->active || voice->generation != generation) {
		return NULL;
	}
	return voice;
}

/* A free slot if there is one, otherwise the voice we can afford to lose: the
 * quietest one already releasing, else the oldest. Quiet is the level the render
 * thread published last block, not the patch amplitude, so a released tail that
 * has all but died is preferred over one that is still sounding. */
static uint32_t acquire_slot(rg_mixer *mixer)
{
	uint32_t i;
	uint32_t best_released = UINT32_MAX;
	uint32_t oldest = 0;
	float quietest = 0.0f;
	uint32_t oldest_serial = UINT32_MAX;

	for (i = 0; i < mixer->max_voices; i++) {
		if (!mixer->voices[i].active) {
			return i;
		}
	}

	for (i = 0; i < mixer->max_voices; i++) {
		const rg_mixer_voice *voice = &mixer->voices[i];

		if (voice->serial < oldest_serial) {
			oldest_serial = voice->serial;
			oldest = i;
		}
		if (voice->releasing && (best_released == UINT32_MAX || voice->level < quietest)) {
			quietest = voice->level;
			best_released = i;
		}
	}

	mixer->stolen_total++;
	return best_released != UINT32_MAX ? best_released : oldest;
}

static void assign_slot(rg_mixer *mixer, uint32_t index, const rg_synth_patch *patch,
			rg_audio_bus bus, rg_vec3 position, bool positional)
{
	rg_mixer_voice *voice = &mixer->voices[index];

	voice->generation = (voice->generation + 1u) & RG_MIXER_GENERATION_MASK;
	if (voice->generation == 0u) {
		voice->generation = 1u;
	}
	voice->patch = *patch;
	voice->state = (struct rg_synth_voice *)(void *)(mixer->state_memory +
							 (size_t)index * mixer->state_stride);
	voice->position = position;
	voice->velocity = rg_v3(0.0f, 0.0f, 0.0f);
	voice->amplitude = rg_clamp01(patch->amplitude);
	voice->level_current = 1.0f;
	voice->level_target = 1.0f;
	voice->level_rate = 0.0f;
	voice->pitch_current = 1.0f;
	voice->pitch_target = 1.0f;
	voice->pitch_rate = 0.0f;
	/* Until the first block measures it, assume a fresh note is at its peak. */
	voice->level = voice->amplitude;
	voice->bus = bus;
	voice->serial = mixer->next_serial++;
	voice->active = true;
	voice->positional = positional;
	voice->releasing = false;
	voice->pending_init = true;
	voice->pending_release = false;
}

rg_mixer *rg_mixer_create(uint32_t sample_rate, uint32_t max_voices)
{
	rg_mixer *mixer;

	if (sample_rate == 0u) {
		sample_rate = 48000u;
	}
	if (max_voices == 0u) {
		max_voices = 1u;
	}
	if (max_voices > RG_MIXER_INDEX_MASK) {
		max_voices = RG_MIXER_INDEX_MASK;
	}

	mixer = rg_calloc(1, sizeof(*mixer));
	if (!mixer) {
		return NULL;
	}
	mixer->voices = rg_calloc(max_voices, sizeof(*mixer->voices));
	mixer->render_list = rg_calloc(max_voices, sizeof(*mixer->render_list));
	mixer->state_stride = (rg_synth_voice_size() + 15u) & ~(size_t)15u;
	mixer->state_memory = rg_calloc(max_voices, mixer->state_stride);
	if (!mixer->voices || !mixer->render_list || !mixer->state_memory) {
		rg_mixer_destroy(mixer);
		return NULL;
	}

	mixer->sample_rate = sample_rate;
	mixer->max_voices = max_voices;
	mixer->limiter_gain = 1.0f;
	mixer->limiter_release_coef =
		1.0f - expf(-1.0f / (RG_MIXER_LIMITER_RELEASE * (float)sample_rate));
	mixer->ramp_samples = (uint32_t)(RG_MIXER_CONTROL_RAMP_SECONDS * (float)sample_rate);
	if (mixer->ramp_samples == 0u) {
		mixer->ramp_samples = 1u;
	}
	vec3_write(mixer->listener.position, rg_v3(0.0f, 0.0f, 0.0f));
	vec3_write(mixer->listener.right, rg_v3(1.0f, 0.0f, 0.0f));
	vec3_write(mixer->listener.forward, rg_v3(0.0f, 0.0f, -1.0f));
	vec3_write(mixer->listener.velocity, rg_v3(0.0f, 0.0f, 0.0f));
	for (uint32_t bus = 0; bus < RG_BUS_COUNT; bus++) {
		mixer->bus_gain[bus] = 1.0f;
	}
	InitializeSRWLock(&mixer->lock);

	return mixer;
}

void rg_mixer_destroy(rg_mixer *mixer)
{
	if (!mixer) {
		return;
	}
	rg_free(mixer->state_memory);
	rg_free(mixer->render_list);
	rg_free(mixer->voices);
	rg_free(mixer);
}

void rg_mixer_set_bus_gain(rg_mixer *mixer, rg_audio_bus bus, float gain)
{
	if (!mixer || bus >= RG_BUS_COUNT) {
		return;
	}
	AcquireSRWLockExclusive(&mixer->lock);
	mixer->bus_gain[bus] = rg_isfinite_f(gain) ? rg_max_f(gain, 0.0f) : 0.0f;
	ReleaseSRWLockExclusive(&mixer->lock);
}

float rg_mixer_bus_gain(const rg_mixer *mixer, rg_audio_bus bus)
{
	float gain;

	if (!mixer || bus >= RG_BUS_COUNT) {
		return 0.0f;
	}
	AcquireSRWLockShared((SRWLOCK *)(void *)&mixer->lock);
	gain = mixer->bus_gain[bus];
	ReleaseSRWLockShared((SRWLOCK *)(void *)&mixer->lock);

	return gain;
}

void rg_mixer_set_master_gain(rg_mixer *mixer, float gain)
{
	if (!mixer) {
		return;
	}
	/* A locked mute wins: once the mixer is muted for a capture or a crew run,
	   no scene, event or automation can raise the master again. That is the
	   difference between "silent now" and "silent until something sets a gain". */
	if (mixer->muted) {
		return;
	}
	rg_mixer_set_bus_gain(mixer, RG_BUS_MASTER, gain);
}

void rg_mixer_lock_mute(rg_mixer *mixer)
{
	if (!mixer) {
		return;
	}
	mixer->muted = true;
	rg_mixer_set_bus_gain(mixer, RG_BUS_MASTER, 0.0f);
}

void rg_mixer_set_sample_rate(rg_mixer *mixer, uint32_t sample_rate)
{
	uint32_t i;

	if (!mixer || sample_rate == 0u || sample_rate == mixer->sample_rate) {
		return;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	mixer->sample_rate = sample_rate;
	mixer->limiter_release_coef =
		1.0f - expf(-1.0f / (RG_MIXER_LIMITER_RELEASE * (float)sample_rate));
	mixer->ramp_samples = (uint32_t)(RG_MIXER_CONTROL_RAMP_SECONDS * (float)sample_rate);
	if (mixer->ramp_samples == 0u) {
		mixer->ramp_samples = 1u;
	}
	for (i = 0; i < mixer->max_voices; i++) {
		/* Every voice is rebuilt at the new rate on the next block, which is
		 * exact when this happens before the device has rendered anything. */
		if (mixer->voices[i].active) {
			mixer->voices[i].pending_init = true;
		}
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

rg_voice rg_mixer_play(rg_mixer *mixer, const rg_synth_patch *patch, rg_audio_bus bus,
		       rg_vec3 position, bool positional)
{
	rg_voice handle = RG_VOICE_NONE;
	uint32_t index;

	if (!mixer || !patch) {
		return RG_VOICE_NONE;
	}
	if (bus >= RG_BUS_COUNT) {
		bus = RG_BUS_SFX;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	index = acquire_slot(mixer);
	if (index != UINT32_MAX) {
		assign_slot(mixer, index, patch, bus, position, positional);
		handle = make_handle(&mixer->voices[index], index);
	}
	ReleaseSRWLockExclusive(&mixer->lock);

	return handle;
}

void rg_mixer_stop(rg_mixer *mixer, rg_voice voice_handle)
{
	rg_mixer_voice *voice;

	if (!mixer) {
		return;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	voice = slot_for_handle(mixer, voice_handle);
	if (voice) {
		/* The render thread owns the DSP state, so the release is requested
		 * here and started at the next block boundary. */
		voice->pending_release = true;
		voice->releasing = true;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

void rg_mixer_stop_all(rg_mixer *mixer, rg_audio_bus bus)
{
	uint32_t i;

	if (!mixer) {
		return;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	for (i = 0; i < mixer->max_voices; i++) {
		rg_mixer_voice *voice = &mixer->voices[i];

		if (!voice->active || (bus != RG_BUS_MASTER && voice->bus != bus)) {
			continue;
		}
		voice->pending_release = true;
		voice->releasing = true;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

bool rg_mixer_voice_active(const rg_mixer *mixer, rg_voice voice_handle)
{
	bool active;

	if (!mixer) {
		return false;
	}

	AcquireSRWLockShared((SRWLOCK *)(void *)&mixer->lock);
	active = slot_for_handle((rg_mixer *)(void *)mixer, voice_handle) != NULL;
	ReleaseSRWLockShared((SRWLOCK *)(void *)&mixer->lock);

	return active;
}

void rg_mixer_move_voice(rg_mixer *mixer, rg_voice voice_handle, rg_vec3 position, rg_vec3 velocity)
{
	rg_mixer_voice *voice;

	if (!mixer) {
		return;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	voice = slot_for_handle(mixer, voice_handle);
	if (voice) {
		voice->position = position;
		voice->velocity = velocity;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

void rg_mixer_set_voice_level(rg_mixer *mixer, rg_voice voice_handle, float level)
{
	rg_mixer_voice *voice;

	if (!mixer) {
		return;
	}
	if (!rg_isfinite_f(level)) {
		level = 0.0f;
	}
	level = rg_clamp_f(level, 0.0f, RG_MIXER_LEVEL_MAX);

	AcquireSRWLockExclusive(&mixer->lock);
	voice = slot_for_handle(mixer, voice_handle);
	if (voice) {
		voice->level_target = level;
		voice->level_rate =
			(level - voice->level_current) / (float)mixer->ramp_samples;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

void rg_mixer_set_voice_pitch(rg_mixer *mixer, rg_voice voice_handle, float ratio)
{
	rg_mixer_voice *voice;

	if (!mixer) {
		return;
	}
	if (!rg_isfinite_f(ratio)) {
		ratio = 1.0f;
	}
	ratio = rg_clamp_f(ratio, RG_MIXER_PITCH_MIN, RG_MIXER_PITCH_MAX);

	AcquireSRWLockExclusive(&mixer->lock);
	voice = slot_for_handle(mixer, voice_handle);
	if (voice) {
		voice->pitch_target = ratio;
		voice->pitch_rate =
			(ratio - voice->pitch_current) / (float)mixer->ramp_samples;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

void rg_mixer_set_voice(rg_mixer *mixer, rg_voice voice_handle, float level, float ratio)
{
	rg_mixer_voice *voice;

	if (!mixer) {
		return;
	}
	if (!rg_isfinite_f(level)) {
		level = 0.0f;
	}
	if (!rg_isfinite_f(ratio)) {
		ratio = 1.0f;
	}
	level = rg_clamp_f(level, 0.0f, RG_MIXER_LEVEL_MAX);
	ratio = rg_clamp_f(ratio, RG_MIXER_PITCH_MIN, RG_MIXER_PITCH_MAX);

	AcquireSRWLockExclusive(&mixer->lock);
	voice = slot_for_handle(mixer, voice_handle);
	if (voice) {
		voice->level_target = level;
		voice->level_rate =
			(level - voice->level_current) / (float)mixer->ramp_samples;
		voice->pitch_target = ratio;
		voice->pitch_rate =
			(ratio - voice->pitch_current) / (float)mixer->ramp_samples;
	}
	ReleaseSRWLockExclusive(&mixer->lock);
}

void rg_mixer_set_listener(rg_mixer *mixer, const rg_audio_listener *listener)
{
	if (!mixer || !listener) {
		return;
	}

	AcquireSRWLockExclusive(&mixer->lock);
	mixer->listener = *listener;
	ReleaseSRWLockExclusive(&mixer->lock);
}

static uint32_t count_active(const rg_mixer *mixer)
{
	uint32_t i;
	uint32_t count = 0;

	for (i = 0; i < mixer->max_voices; i++) {
		if (mixer->voices[i].active) {
			count++;
		}
	}

	return count;
}

uint32_t rg_mixer_active_voices(const rg_mixer *mixer)
{
	uint32_t count;

	if (!mixer) {
		return 0;
	}

	AcquireSRWLockShared((SRWLOCK *)(void *)&mixer->lock);
	count = count_active(mixer);
	ReleaseSRWLockShared((SRWLOCK *)(void *)&mixer->lock);

	return count;
}

rg_mixer_stats rg_mixer_last_stats(const rg_mixer *mixer)
{
	rg_mixer_stats stats = { 0.0f, 0.0f, 0.0f, 0u, 0u };

	if (!mixer) {
		return stats;
	}

	AcquireSRWLockShared((SRWLOCK *)(void *)&mixer->lock);
	stats = mixer->stats;
	ReleaseSRWLockShared((SRWLOCK *)(void *)&mixer->lock);

	return stats;
}

/* Snapshot one slot into the block's render list: pan, distance and doppler are
 * resolved here, once per block, against the listener as it stands. */
static void build_render_entry(rg_mixer *mixer, uint32_t index, rg_render_entry *entry)
{
	const rg_mixer_voice *voice = &mixer->voices[index];
	const rg_audio_listener *listener = &mixer->listener;
	/* The master bus is applied once, after the mix, in front of the limiter, so
	 * a voice routed straight to it must not pick the gain up a second time. */
	float bus_gain = voice->bus == RG_BUS_MASTER ? 1.0f : mixer->bus_gain[voice->bus];
	float pan = voice->patch.pan;
	float distance_gain = 1.0f;
	float pitch = 1.0f;
	float left;
	float right;

	if (voice->positional) {
		rg_vec3 offset = rg_v3_sub(voice->position, vec3_read(listener->position));
		float distance = rg_v3_length(offset);
		rg_vec3 direction = distance > RG_EPSILON ? rg_v3_scale(offset, 1.0f / distance)
							  : rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 relative = rg_v3_sub(voice->velocity, vec3_read(listener->velocity));

		/* Only the lateral component sets the pan; forward decides nothing
		 * that equal-power panning can express. */
		pan = rg_v3_dot(direction, vec3_read(listener->right));
		distance_gain = rg_audio_distance_gain(distance, RG_MIXER_REFERENCE_DISTANCE,
						       RG_MIXER_MAX_DISTANCE);
		pitch = rg_audio_doppler(rg_v3_dot(relative, direction), RG_MIXER_SPEED_OF_SOUND);
	}

	rg_audio_pan_gains(pan, &left, &right);
	entry->state = voice->state;
	entry->left = left * distance_gain * bus_gain;
	entry->right = right * distance_gain * bus_gain;
	entry->pitch = pitch;
	entry->level_current = voice->level_current;
	entry->level_target = voice->level_target;
	entry->level_rate = voice->level_rate;
	entry->pitch_current = voice->pitch_current;
	entry->pitch_target = voice->pitch_target;
	entry->pitch_rate = voice->pitch_rate;
	entry->ramp_samples = mixer->ramp_samples;
	entry->index = index;
	entry->generation = voice->generation;
}

/* Master limiter: instant attack from the peak of the current sample pair, slow
 * release. Because the gain is derived from a peak that includes the sample it
 * is applied to, the output cannot leave [-1, 1] without a hard clip anywhere. */
static void master_limit(rg_mixer *mixer, float *out, uint32_t frames, float master_gain,
			 rg_mixer_stats *stats)
{
	float gain = mixer->limiter_gain;
	float lowest = gain;
	float peak = 0.0f;
	float sum = 0.0f;
	uint32_t i;

	for (i = 0; i < frames; i++) {
		float left = out[i * 2u] * master_gain;
		float right = out[i * 2u + 1u] * master_gain;
		float magnitude;

		/* A NaN from a broken patch or listener must never reach the endpoint,
		 * and a comparison against NaN is false, so the peak test cannot catch
		 * it: replace it here, at the last point before the device. */
		if (!rg_isfinite_f(left)) {
			left = 0.0f;
		}
		if (!rg_isfinite_f(right)) {
			right = 0.0f;
		}
		magnitude = rg_max_f(fabsf(left), fabsf(right));

		if (magnitude > 1.0f) {
			gain = 1.0f / magnitude;
		} else if (gain < 1.0f) {
			gain += (1.0f - gain) * mixer->limiter_release_coef;
			if (gain > 1.0f) {
				gain = 1.0f;
			}
		}

		left *= gain;
		right *= gain;
		out[i * 2u] = left;
		out[i * 2u + 1u] = right;

		magnitude = rg_max_f(fabsf(left), fabsf(right));
		if (magnitude > peak) {
			peak = magnitude;
		}
		sum += left * left + right * right;
		if (gain < lowest) {
			lowest = gain;
		}
	}

	mixer->limiter_gain = gain;
	stats->peak = peak;
	stats->rms = sqrtf(sum / (float)(frames * 2u));
	stats->gain_reduction = 1.0f - lowest;
}

void rg_mixer_render(rg_mixer *mixer, float *out, uint32_t frames)
{
	rg_mixer_stats stats;
	uint32_t i;
	uint32_t count;
	float master_gain;

	if (!mixer || !out || frames == 0u) {
		return;
	}

	memset(out, 0, (size_t)frames * 2u * sizeof(float));

	AcquireSRWLockExclusive(&mixer->lock);
	count = 0;
	for (i = 0; i < mixer->max_voices; i++) {
		rg_mixer_voice *voice = &mixer->voices[i];

		if (!voice->active) {
			continue;
		}
		if (voice->pending_init) {
			/* The synth seeds its noise from a mix of slot and generation so
			 * two simultaneous voices never share a noise sequence. */
			uint32_t seed = (i + 1u) * 2654435761u ^ voice->generation;
			rg_synth_voice_init(voice->state, &voice->patch, mixer->sample_rate, seed);
			voice->pending_init = false;
		}
		if (voice->pending_release) {
			rg_synth_voice_release(voice->state);
			voice->pending_release = false;
		}
		build_render_entry(mixer, i, &mixer->render_list[count]);
		count++;
	}
	master_gain = mixer->bus_gain[RG_BUS_MASTER];
	ReleaseSRWLockExclusive(&mixer->lock);

	for (i = 0; i < count; i++) {
		rg_render_entry *entry = &mixer->render_list[i];
		uint32_t offset = 0;

		/* The level and pitch ramps are advanced here, in grains, rather than once
		   per block: a control value that steps at a block edge is audible as a
		   zipper on a held note, which is exactly what a rover engine under a
		   steady throttle is. */
		while (offset < frames) {
			const uint32_t grain = (frames - offset) < RG_MIXER_CONTROL_GRAIN
						       ? (frames - offset)
						       : RG_MIXER_CONTROL_GRAIN;

			/* A linear ramp, so a level asked for in RG_MIXER_CONTROL_RAMP_SECONDS
			   arrives in exactly that time: an exponential approach never quite
			   reaches zero, and "silent" has to mean silent. */
			entry->level_current += entry->level_rate * (float)grain;
			if (entry->level_rate > 0.0f ? entry->level_current >= entry->level_target
						    : entry->level_current <= entry->level_target) {
				entry->level_current = entry->level_target;
			}
			entry->pitch_current += entry->pitch_rate * (float)grain;
			if (entry->pitch_rate > 0.0f ? entry->pitch_current >= entry->pitch_target
						    : entry->pitch_current <= entry->pitch_target) {
				entry->pitch_current = entry->pitch_target;
			}
			rg_synth_voice_render(entry->state, entry->pitch * entry->pitch_current,
					      entry->left * entry->level_current,
					      entry->right * entry->level_current, out + offset * 2u,
					      grain);
			offset += grain;
		}
	}

	AcquireSRWLockExclusive(&mixer->lock);
	for (i = 0; i < count; i++) {
		const rg_render_entry *entry = &mixer->render_list[i];
		rg_mixer_voice *voice = &mixer->voices[entry->index];

		if (voice->generation != entry->generation) {
			continue;
		}
		voice->level = rg_synth_voice_level(entry->state);
		voice->level_current = entry->level_current;
		voice->pitch_current = entry->pitch_current;
		if (rg_synth_voice_done(entry->state)) {
			voice->active = false;
		}
	}
	ReleaseSRWLockExclusive(&mixer->lock);

	master_limit(mixer, out, frames, master_gain, &stats);
	stats.active_voices = 0;
	stats.stolen_voices = 0;

	/* Published as one struct so a reader never sees half of two blocks. */
	AcquireSRWLockExclusive(&mixer->lock);
	stats.active_voices = count_active(mixer);
	stats.stolen_voices = mixer->stolen_total;
	mixer->stats = stats;
	ReleaseSRWLockExclusive(&mixer->lock);
}
