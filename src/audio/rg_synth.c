#include "rg_audio.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Procedural voice: one patch, one phase pair, one envelope. The mixer places
 * these in a block it owns at create time, so everything here is plain data and
 * nothing allocates.
 *
 * Design notes:
 *  - phase is kept in cycles in [0, 1) as a double. A float accumulator drifts
 *    audibly over a held note; a double plus one conditional subtraction per
 *    sample is exact enough that a wrap never lands out of range.
 *  - saw and square get PolyBLEP edges because a naive edge at 48 kHz folds a
 *    full band of aliases back down into the audible range; the triangle's
 *    harmonics fall off as 1/n^2 and need nothing.
 *  - the envelope counts samples rather than accumulating a per-sample delta so
 *    "exactly one release after stop" is a bit-exact statement, not a tolerance.
 */

/* Above this fraction of the sample rate a one-pole cannot resolve anything and
 * the PolyBLEP width collapses; both are clamped here instead of ringing. */
#define RG_SYNTH_MAX_FREQ_RATIO 0.45f

typedef enum {
	RG_ENV_ATTACK = 0,
	RG_ENV_DECAY,
	RG_ENV_SUSTAIN,
	RG_ENV_RELEASE,
	RG_ENV_DONE
} rg_env_stage;

struct rg_synth_voice {
	rg_synth_patch patch;
	uint32_t sample_rate;
	double phase;		/* carrier phase in cycles, [0, 1) */
	double fm_phase;	/* modulator phase in cycles, [0, 1) */
	double glide_ratio;	/* per-sample frequency multiplier while gliding */
	float frequency;	/* base frequency after glide, before vibrato */
	float vibrato_phase;
	float pitch_scale;	/* doppler, applied per block */
	float filter_coef;
	float filter_state;
	float release_level;	/* envelope level at the moment release began */
	uint32_t rng;
	uint32_t elapsed;	/* samples since the note started */
	uint32_t attack_samples;
	uint32_t decay_samples;
	uint32_t release_samples;
	uint32_t duration_samples;
	uint32_t stage_samples;
	rg_env_stage stage;
	bool gliding;
};

/* The audio area is exactly three translation units, so the synth's voice API is
 * declared here for rg_mixer.c instead of in a private header. The mixer only
 * ever holds pointers to these states and asks for their stride. */
size_t rg_synth_voice_size(void);
void rg_synth_voice_init(void *storage, const rg_synth_patch *patch, uint32_t sample_rate,
			 uint32_t seed);
void rg_synth_voice_release(void *storage);
bool rg_synth_voice_done(const void *storage);
/* Current output level of the voice, amplitude and envelope included. Read by the
 * mixer to rank voices for stealing; it does not disturb the phase or the PRNG. */
float rg_synth_voice_level(const void *storage);
void rg_synth_voice_render(void *storage, float pitch_scale, float gain_left, float gain_right,
			   float *out, uint32_t frames);

/* PolyBLEP correction for a unit step at phase 0. t is the phase in cycles and
 * dt the phase increment of the current sample, so the correction spans the two
 * samples that straddle the step. */
static float poly_blep(double t, double dt)
{
	if (t < dt) {
		t /= dt;
		return (float)(t + t - t * t - 1.0);
	}
	if (t > 1.0 - dt) {
		t = (t - 1.0) / dt;
		return (float)(t * t + t + t + 1.0);
	}
	return 0.0f;
}

static float wave_value(rg_waveform wave, double p, double dt, float noise)
{
	double half;

	switch (wave) {
	case RG_WAVE_SINE:
		return sinf((float)(RG_TAU * p));
	case RG_WAVE_SAW:
		return (float)(2.0 * p - 1.0) - poly_blep(p, dt);
	case RG_WAVE_SQUARE:
		half = p + 0.5;
		if (half >= 1.0) {
			half -= 1.0;
		}
		return (p < 0.5 ? 1.0f : -1.0f) + poly_blep(p, dt) - poly_blep(half, dt);
	case RG_WAVE_TRIANGLE:
		return (float)(4.0 * fabs(p - 0.5) - 1.0);
	case RG_WAVE_NOISE:
	default:
		return noise;
	}
}

/* Envelope level for the current sample. Every stage but DONE is guaranteed a
 * non-zero length by rg_synth_voice_init, so the divisions are safe. */
static float envelope_level(const struct rg_synth_voice *voice)
{
	float level;

	switch (voice->stage) {
	case RG_ENV_ATTACK:
		level = (float)voice->stage_samples / (float)voice->attack_samples;
		break;
	case RG_ENV_DECAY:
		level = 1.0f + (voice->patch.sustain - 1.0f) *
				       ((float)voice->stage_samples /
					(float)voice->decay_samples);
		break;
	case RG_ENV_SUSTAIN:
		level = voice->patch.sustain;
		break;
	case RG_ENV_RELEASE:
		level = voice->release_level *
			(1.0f - (float)voice->stage_samples / (float)voice->release_samples);
		break;
	case RG_ENV_DONE:
	default:
		level = 0.0f;
		break;
	}

	return level > 0.0f ? level : 0.0f;
}

static void envelope_advance(struct rg_synth_voice *voice)
{
	voice->stage_samples++;

	switch (voice->stage) {
	case RG_ENV_ATTACK:
		if (voice->stage_samples >= voice->attack_samples) {
			voice->stage = RG_ENV_DECAY;
			voice->stage_samples = 0;
		}
		break;
	case RG_ENV_DECAY:
		if (voice->stage_samples >= voice->decay_samples) {
			voice->stage = RG_ENV_SUSTAIN;
			voice->stage_samples = 0;
		}
		break;
	case RG_ENV_RELEASE:
		if (voice->stage_samples >= voice->release_samples) {
			voice->stage = RG_ENV_DONE;
			voice->stage_samples = 0;
		}
		break;
	default:
		break;
	}
}

/* Next mono sample, envelope and amplitude included. Exactly zero once done. */
static float synth_next_sample(struct rg_synth_voice *voice)
{
	const rg_synth_patch *patch = &voice->patch;
	float limit = RG_SYNTH_MAX_FREQ_RATIO * (float)voice->sample_rate;
	float frequency;
	float dt;
	float osc;
	float noise = 0.0f;
	double carrier;

	if (voice->stage == RG_ENV_DONE) {
		return 0.0f;
	}

	if (voice->duration_samples != 0 && voice->elapsed >= voice->duration_samples) {
		rg_synth_voice_release(voice);
	}

	if (voice->gliding) {
		if (voice->duration_samples != 0 &&
		    voice->elapsed >= voice->duration_samples) {
			voice->gliding = false;
			voice->frequency = patch->frequency_end;
		} else {
			voice->frequency *= (float)voice->glide_ratio;
		}
	}

	frequency = voice->frequency * voice->pitch_scale;
	if (patch->vibrato_depth != 0.0f && patch->vibrato_hz != 0.0f) {
		voice->vibrato_phase += patch->vibrato_hz / (float)voice->sample_rate;
		if (voice->vibrato_phase >= 1.0f) {
			voice->vibrato_phase -= 1.0f;
		}
		frequency *= 1.0f + patch->vibrato_depth * sinf(RG_TAU * voice->vibrato_phase);
	}
	if (!(frequency > 0.0f)) {
		frequency = 0.0f;
	}
	if (frequency > limit) {
		frequency = limit;
	}

	dt = frequency / (float)voice->sample_rate;
	voice->phase += (double)dt;
	if (voice->phase >= 1.0) {
		voice->phase -= 1.0;
	}

	carrier = voice->phase;
	if (patch->fm_index > 0.0f) {
		voice->fm_phase += (double)dt * (double)patch->fm_ratio;
		if (voice->fm_phase >= 1.0) {
			voice->fm_phase -= 1.0;
		}
		/* The index is in radians of carrier phase, so a modulator at ratio r
		 * deviates the carrier by fm_index * r * frequency, not by 2*pi that. */
		carrier += (double)(patch->fm_index * sinf(RG_TAU * (float)voice->fm_phase)) /
			   (double)RG_TAU;
		carrier -= floor(carrier);
	}

	if (patch->waveform == RG_WAVE_NOISE || patch->noise_mix > 0.0f) {
		voice->rng ^= voice->rng << 13;
		voice->rng ^= voice->rng >> 17;
		voice->rng ^= voice->rng << 5;
		noise = (float)(int32_t)voice->rng * (1.0f / 2147483648.0f);
	}

	osc = wave_value(patch->waveform, carrier, (double)dt, noise);
	if (patch->waveform != RG_WAVE_NOISE && patch->noise_mix > 0.0f) {
		osc = osc * (1.0f - patch->noise_mix) + noise * patch->noise_mix;
	}

	voice->filter_state += voice->filter_coef * (osc - voice->filter_state);
	osc = voice->filter_state * envelope_level(voice) * patch->amplitude;

	envelope_advance(voice);
	voice->elapsed++;

	return osc;
}

size_t rg_synth_voice_size(void)
{
	return sizeof(struct rg_synth_voice);
}

void rg_synth_voice_init(void *storage, const rg_synth_patch *patch, uint32_t sample_rate,
			 uint32_t seed)
{
	struct rg_synth_voice *voice = storage;
	float rate;

	if (!voice || !patch || sample_rate == 0) {
		return;
	}

	memset(voice, 0, sizeof(*voice));
	voice->patch = *patch;
	voice->patch.amplitude = rg_clamp01(patch->amplitude);
	voice->patch.sustain = rg_clamp01(patch->sustain);
	voice->patch.noise_mix = rg_clamp01(patch->noise_mix);
	voice->sample_rate = sample_rate;
	voice->pitch_scale = 1.0f;
	voice->rng = seed | 1u;

	rate = (float)sample_rate;
	voice->attack_samples = (uint32_t)lroundf(rg_max_f(patch->attack, 0.0f) * rate);
	voice->decay_samples = (uint32_t)lroundf(rg_max_f(patch->decay, 0.0f) * rate);
	voice->release_samples = (uint32_t)lroundf(rg_max_f(patch->release, 0.0f) * rate);
	voice->duration_samples = (uint32_t)lroundf(rg_max_f(patch->duration, 0.0f) * rate);
	/* A one sample release is inaudible but keeps the envelope division exact. */
	if (voice->release_samples == 0) {
		voice->release_samples = 1;
	}

	voice->stage = RG_ENV_ATTACK;
	if (voice->attack_samples == 0) {
		voice->stage = RG_ENV_DECAY;
	}
	if (voice->stage == RG_ENV_DECAY && voice->decay_samples == 0) {
		voice->stage = RG_ENV_SUSTAIN;
	}

	voice->frequency = rg_clamp_f(patch->frequency, 0.0f,
				      RG_SYNTH_MAX_FREQ_RATIO * rate);
	/* A constant ratio per sample is an exponential sweep by construction, and
	 * it lands on frequency_end exactly when the note expires. */
	if (voice->duration_samples != 0 && patch->frequency > 0.0f &&
	    patch->frequency_end > 0.0f && patch->frequency_end != patch->frequency) {
		voice->gliding = true;
		voice->glide_ratio = pow((double)patch->frequency_end / (double)patch->frequency,
					 1.0 / (double)voice->duration_samples);
	}

	voice->filter_coef = 1.0f - expf(-RG_TAU * rg_max_f(patch->filter_cutoff, 0.0f) / rate);
	if (voice->filter_coef > 1.0f) {
		voice->filter_coef = 1.0f;
	}
}

void rg_synth_voice_release(void *storage)
{
	struct rg_synth_voice *voice = storage;

	if (!voice || voice->stage == RG_ENV_RELEASE || voice->stage == RG_ENV_DONE) {
		return;
	}

	voice->release_level = envelope_level(voice);
	voice->stage = RG_ENV_RELEASE;
	voice->stage_samples = 0;
}

bool rg_synth_voice_done(const void *storage)
{
	const struct rg_synth_voice *voice = storage;

	return !voice || voice->stage == RG_ENV_DONE;
}

float rg_synth_voice_level(const void *storage)
{
	const struct rg_synth_voice *voice = storage;

	if (!voice || voice->stage == RG_ENV_DONE) {
		return 0.0f;
	}
	return voice->patch.amplitude * envelope_level(voice);
}

void rg_synth_voice_render(void *storage, float pitch_scale, float gain_left, float gain_right,
			   float *out, uint32_t frames)
{
	struct rg_synth_voice *voice = storage;
	uint32_t i;

	if (!voice || !out || frames == 0) {
		return;
	}

	voice->pitch_scale = pitch_scale > 0.0f ? pitch_scale : 1.0f;

	for (i = 0; i < frames; i++) {
		float sample;

		if (voice->stage == RG_ENV_DONE) {
			/* Exact silence: the filter keeps memory, so stop touching it. */
			break;
		}
		sample = synth_next_sample(voice);
		out[i * 2u] += sample * gain_left;
		out[i * 2u + 1u] += sample * gain_right;
	}
}

void rg_audio_pan_gains(float pan, float *out_left, float *out_right)
{
	/* A corrupt listener basis must not put NaN into the mix: a NaN pan lands
	 * dead centre instead. */
	float angle = ((rg_isfinite_f(pan) ? rg_clamp_f(pan, -1.0f, 1.0f) : 0.0f) + 1.0f) *
		      0.25f * RG_PI;

	if (out_left) {
		*out_left = cosf(angle);
	}
	if (out_right) {
		*out_right = sinf(angle);
	}
}

float rg_audio_distance_gain(float distance, float reference_distance, float max_distance)
{
	float near_distance;
	float gain;
	float fade;

	if (!(reference_distance > 0.0f)) {
		reference_distance = 1.0f;
	}
	/* An unusable position silences the voice; it must not read as "on top of
	 * the listener", which would be the loudest thing in the game. */
	if (!rg_isfinite_f(distance)) {
		return 0.0f;
	}
	if (!(distance > 0.0f)) {
		distance = 0.0f;
	}
	if (max_distance > 0.0f && distance >= max_distance) {
		return 0.0f;
	}

	/* The near-field clamp keeps a source that sits on the listener from
	 * exploding to infinity as the distance approaches zero. */
	near_distance = rg_max_f(distance, reference_distance);
	gain = (reference_distance / near_distance) * (reference_distance / near_distance);

	if (max_distance > reference_distance) {
		/* A square law alone leaves a discontinuity at the cull distance; taper
		 * only the last tenth of its reach so the audible curve stays exact. */
		float fade_start = max_distance * 0.9f;

		if (distance > fade_start) {
			fade = (max_distance - distance) / (max_distance - fade_start);
			gain *= rg_clamp01(fade);
		}
	}

	return rg_clamp01(gain);
}

float rg_audio_doppler(float relative_radial_velocity, float speed_of_sound)
{
	float denominator;
	float pitch;

	if (!(speed_of_sound > 1.0f)) {
		speed_of_sound = 343.0f;
	}

	denominator = speed_of_sound + relative_radial_velocity;
	if (denominator < 1.0f) {
		denominator = 1.0f;
	}
	pitch = speed_of_sound / denominator;
	if (!rg_isfinite_f(pitch)) {
		return 1.0f;
	}

	/* Beyond an octave of shift the artefact is a wrong note, not a doppler. */
	return rg_clamp_f(pitch, 0.5f, 2.0f);
}

rg_synth_patch rg_synth_patch_tone(float frequency, float amplitude, float duration)
{
	rg_synth_patch patch;

	memset(&patch, 0, sizeof(patch));
	patch.waveform = RG_WAVE_SINE;
	patch.frequency = rg_max_f(frequency, 0.0f);
	patch.frequency_end = patch.frequency;
	patch.amplitude = rg_clamp01(amplitude);
	patch.attack = 0.005f;
	patch.decay = 0.02f;
	patch.sustain = 1.0f;
	patch.release = 0.15f;
	patch.duration = rg_max_f(duration, 0.0f);
	patch.filter_cutoff = 20000.0f;
	return patch;
}

rg_synth_patch rg_synth_patch_wind(float intensity)
{
	rg_synth_patch patch;
	float level = rg_clamp01(intensity);

	memset(&patch, 0, sizeof(patch));
	patch.waveform = RG_WAVE_NOISE;
	patch.frequency = 220.0f;
	patch.frequency_end = 220.0f;
	patch.amplitude = 0.35f * level;
	/* Slow swell: wind is a body of air, not a percussive hit. */
	patch.attack = 1.2f;
	patch.decay = 0.6f;
	patch.sustain = 0.85f;
	patch.release = 1.8f;
	patch.duration = 0.0f;
	patch.noise_mix = 1.0f;
	patch.filter_cutoff = 400.0f + 1600.0f * level;
	return patch;
}

rg_synth_patch rg_synth_patch_thruster(float intensity)
{
	rg_synth_patch patch;
	float level = rg_clamp01(intensity);

	memset(&patch, 0, sizeof(patch));
	patch.waveform = RG_WAVE_SAW;
	patch.frequency = 62.0f + 26.0f * level;
	patch.frequency_end = patch.frequency;
	patch.amplitude = 0.3f * level;
	patch.attack = 0.03f;
	patch.decay = 0.1f;
	patch.sustain = 0.9f;
	patch.release = 0.12f;
	patch.duration = 0.0f;
	/* A pulse train through noise reads as combustion; the saw alone buzzes. */
	patch.noise_mix = 0.45f;
	patch.filter_cutoff = 260.0f + 900.0f * level;
	patch.vibrato_hz = 21.0f;
	patch.vibrato_depth = 0.04f;
	return patch;
}
