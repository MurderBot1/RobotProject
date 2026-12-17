#include "rover/rg_rover_audio.h"

#include <string.h>

#include "math/rg_math.h"

/* Design notes, because these numbers are the sound.
 *
 * The motors are the only continuous tonal source. Six of them at once would beat
 * against each other if they were six voices, so they are one voice whose pitch is
 * the *mean* wheel spin and whose detune the sink can add; what makes it read as
 * six motors is the beat in the patch, not six mixer voices.
 *
 * Tyre noise is broadband and tracks the ground rather than the speed: a rover at
 * walking pace on dust is nearly silent, the same speed on scree is the loudest
 * thing in the frame.
 *
 * The thump is deliberately not on the compression level. Compression is high all
 * the time when the rover is loaded, and a level-driven thump would drone; it fires
 * on the rising edge of a hard impact only.
 */

#define MOTOR_IDLE_GAIN 0.25f
#define MOTOR_LOAD_GAIN 0.55f
#define GRAVEL_GAIN 0.75f
#define BRAKE_GAIN 0.35f
#define SERVO_GAIN 0.22f
#define SERVO_MOVING_RATE 0.6f
#define THUMP_THRESHOLD 0.32f
#define IMPACT_THRESHOLD 0.85f

static float clamp01(float v)
{
	if (!rg_isfinite_f(v)) {
		return 0.0f;
	}
	return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

void rg_rover_audio_init(rg_rover_audio *audio)
{
	if (!audio) {
		return;
	}
	memset(audio, 0, sizeof(*audio));
	for (int i = 0; i < RG_ROVER_VOICE_COUNT; ++i) {
		audio->pitch[i] = 1.0f;
	}
}

/* Mean spin of the loaded wheels, in radians per second. Unloaded wheels spin up
   freely and would drag the pitch with them, which is the wrong story: what is
   heard is the wheels doing work. */
static float driven_spin(const rg_rover *rover)
{
	float sum = 0.0f;
	int count = 0;

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const rg_rover_wheel *wheel = &rover->wheels[i];
		float spin = wheel->spin;

		if (!rg_isfinite_f(spin)) {
			continue;
		}
		if (wheel->normal_load > 1.0f) {
			sum += spin < 0.0f ? -spin : spin;
			count += 1;
		}
	}
	return count > 0 ? sum / (float)count : 0.0f;
}

/* Coarseness of the ground the tyres are on: 0 on dust, 1 on rock. */
static float ground_coarseness(const rg_rover *rover)
{
	float worst = 0.0f;

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const rg_rover_wheel *wheel = &rover->wheels[i];

		if (wheel->normal_load <= 1.0f) {
			continue;
		}
		/* The tyre model's grip is the cleanest available proxy for the surface:
		   rock grips, dust does not. */
		if (wheel->surface_mu > worst) {
			worst = wheel->surface_mu;
		}
	}
	/* 0.35 is dust, 0.9 is rock, so this maps the useful band onto 0..1. */
	return clamp01((worst - 0.35f) / 0.55f);
}

static float total_slip(const rg_rover *rover)
{
	float sum = 0.0f;
	int count = 0;

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		if (rover->wheels[i].normal_load <= 1.0f) {
			continue;
		}
		sum += clamp01(rover->wheels[i].slip_speed / 3.0f);
		count += 1;
	}
	return count > 0 ? sum / (float)count : 0.0f;
}

static float worst_impact(const rg_rover *rover)
{
	float worst = 0.0f;

	for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
		const float rate = rover->wheels[i].compression_rate;

		if (rg_isfinite_f(rate) && rate > worst) {
			worst = rate;
		}
	}
	/* Metres per second of compression: 6 m/s is a hard landing. */
	return clamp01(worst / 6.0f);
}

static void report(const rg_rover_audio_sink *sink, rg_rover_voice_kind kind, float gain,
		   float pitch, rg_vec3 position)
{
	rg_rover_voice_state state;

	state.gain = clamp01(gain);
	state.pitch = pitch > 0.25f ? (pitch < 4.0f ? pitch : 4.0f) : 0.25f;
	state.position = position;
	sink->set_voice(sink->user, kind, &state);
}

void rg_rover_audio_update(rg_rover_audio *audio, const rg_rover *rover,
			   const rg_rover_audio_sink *sink)
{
	float speed;
	float spin;
	float pitch_ratio;
	float impact;
	rg_vec3 position;

	if (!audio || !rover || !sink || !sink->set_voice) {
		return;
	}

	speed = rg_v3_length(rover->velocity);
	if (!rg_isfinite_f(speed)) {
		speed = 0.0f;
	}
	spin = driven_spin(rover);
	pitch_ratio = clamp01(spin * 0.15f); /* 0..1 across the useful spin range */
	position = rover->position;

	/* Motors: audible at idle, loud and higher under load. */
	report(sink, RG_ROVER_VOICE_MOTOR,
	       MOTOR_IDLE_GAIN + MOTOR_LOAD_GAIN * clamp01(rover->throttle) + 0.18f * pitch_ratio,
	       0.55f + 1.15f * pitch_ratio, position);

	/* Tyres: ground and slip, not speed. */
	report(sink, RG_ROVER_VOICE_GRAVEL,
	       GRAVEL_GAIN * (0.15f + 0.85f * total_slip(rover)) *
		       (0.20f + 0.80f * ground_coarseness(rover)) *
		       clamp01(speed / 1.2f),
	       0.70f + 0.75f * ground_coarseness(rover), position);

	/* Brake: only while it is actually slowing the rover. */
	report(sink, RG_ROVER_VOICE_BRAKE,
	       BRAKE_GAIN * clamp01(rover->brake) * clamp01((speed - 0.8f) / 3.0f),
	       0.85f + 0.30f * clamp01(speed / RG_ROVER_TOP_SPEED), position);

	/* Servo: audible only while the rack is travelling. */
	{
		float bend = 0.0f;

		for (int i = 0; i < RG_ROVER_WHEEL_COUNT; ++i) {
			const float angle = rover->wheels[i].steer_angle;
			const float magnitude = angle < 0.0f ? -angle : angle;

			if (rg_isfinite_f(magnitude) && magnitude > bend) {
				bend = magnitude;
			}
		}
		report(sink, RG_ROVER_VOICE_SERVO,
		       SERVO_GAIN * clamp01((bend - 0.8f * SERVO_MOVING_RATE) / 0.35f),
		       0.9f + 0.4f * clamp01(bend), position);
	}

	/* Impacts: one event per hit. The threshold is re-armed only once the suspension
	   has settled well below it, because a landing rings for several ticks and each
	   of those peaks is the same thump to a listener. */
	impact = worst_impact(rover);
	if (!audio->primed) {
		audio->armed = impact < THUMP_THRESHOLD * 0.5f;
	}
	if (impact < THUMP_THRESHOLD * 0.5f) {
		audio->armed = true;
	}
	if (audio->primed && audio->armed && impact > THUMP_THRESHOLD) {
		rg_rover_event event;

		event.kind = impact > IMPACT_THRESHOLD ? RG_ROVER_EVENT_IMPACT : RG_ROVER_EVENT_THUMP;
		event.position = position;
		event.strength = clamp01((impact - THUMP_THRESHOLD) / (1.0f - THUMP_THRESHOLD));
		if (sink->play) {
			sink->play(sink->user, &event);
		}
		audio->armed = false;
	}
	audio->worst_impact = impact;
	audio->previous_position = rover->position;
	audio->primed = true;
}
