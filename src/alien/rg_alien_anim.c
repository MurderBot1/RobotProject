/* Procedural animation: gaits, terrain-following feet, reactions and death.
 *
 * There are no clips and no keyframes. A creature's pose is a function of its
 * gait phase, its speed, its hit reaction and how dead it is, solved every time
 * it is asked for. Feet are placed on the ground the planet thread generates, so
 * what the player sees standing on the rocks is standing on the rocks, and the
 * footstep events the audio and dust systems consume come from the same solve.
 *
 * Everything here is pure maths over the skeleton and the anim state: no
 * allocation, no device, deterministic given the same inputs.
 */

#include <math.h>
#include <string.h>

#include "rg_alien.h"

#define ANIM_REACH 0.995f
#define ANIM_UP ((rg_vec3){ 0.0f, 1.0f, 0.0f })

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap01(float v)
{
	float wrapped = v - floorf(v);
	return wrapped < 0.0f ? wrapped + 1.0f : wrapped;
}

static float smooth(float t)
{
	float c = clampf(t, 0.0f, 1.0f);
	return c * c * (3.0f - 2.0f * c);
}

static float cycle_seconds(const rg_alien_genome *genome)
{
	switch (genome->locomotion) {
	case RG_ALIEN_LOCOMOTION_CRAWL: return 0.98f;
	case RG_ALIEN_LOCOMOTION_SLITHER: return 1.15f;
	case RG_ALIEN_LOCOMOTION_FLY: return 0.17f;
	case RG_ALIEN_LOCOMOTION_WALK:
	default: return 0.62f;
	}
}

/* How far the body travels in one gait cycle at this speed. The phase advances
 * with distance, not with time, which is what stops a foot from skating. */
static float stride_at_speed(const rg_alien_genome *genome, float speed)
{
	float cycle = cycle_seconds(genome);
	float leg = genome->limb_length * genome->scale;
	float stride = speed * cycle;
	float floor_stride = leg * 0.35f;
	/* A leg cannot reach further than it is long: past this the phase advances
	 * faster instead of the foot asking for a stride the body cannot deliver. */
	float reach_limit = leg * 0.80f;

	if (stride < floor_stride) {
		stride = floor_stride;
	}
	if (reach_limit > 0.05f && stride > reach_limit) {
		stride = reach_limit;
	}
	return stride > 0.02f ? stride : 0.02f;
}

/* ------------------------------------------------------------ state ticks -- */

void rg_alien_anim_init(const rg_alien_genome *genome, uint32_t seed, rg_alien_anim *out)
{
	memset(out, 0, sizeof(*out));
	/* A population that all breathes and steps in lockstep reads as a machine.
	 * The seed scatters the starting phase. */
	out->gait_phase = (float)(rg_hash_u32(seed ^ genome->seed) % 1000u) * 0.001f;
	out->breathe = (float)(rg_hash_u32(seed * 31u + 7u) % 628u) * 0.01f;
	out->planar_speed = 0.0f;
	out->reaction = 0.0f;
	out->death = 0.0f;
	out->jaw_open = 0.0f;
	out->look_active = false;
	out->airborne = genome->locomotion == RG_ALIEN_LOCOMOTION_FLY;
}

void rg_alien_anim_tick(const rg_alien_genome *genome, rg_alien_anim *anim, float dt,
			float planar_speed, float turn_rate)
{
	if (dt <= 0.0f) {
		return;
	}
	anim->planar_speed = planar_speed < 0.0f ? 0.0f : planar_speed;
	anim->turn_rate = turn_rate;

	if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
		/* One wave per body length, so a long serpent does not look like a fish. */
		float wavelength = genome->body_length * genome->scale * 0.9f;
		anim->gait_phase =
			wrap01(anim->gait_phase + anim->planar_speed * dt / (wavelength + 0.01f));
	} else if (genome->locomotion == RG_ALIEN_LOCOMOTION_FLY) {
		float rate = (1.0f / cycle_seconds(genome)) *
			     (0.75f + clampf(anim->planar_speed / 12.0f, 0.0f, 1.0f) * 0.8f);
		anim->fly_glide = clampf(1.0f - anim->planar_speed / 6.0f, 0.0f, 1.0f) * 0.8f;
		anim->gait_phase = wrap01(anim->gait_phase + rate * dt);
	} else {
		float stride = stride_at_speed(genome, anim->planar_speed);
		anim->gait_phase = wrap01(anim->gait_phase + anim->planar_speed * dt / stride);
	}

	anim->breathe += dt * (1.1f + 0.6f * clampf(1.0f - anim->planar_speed * 0.2f, 0.0f, 1.0f));
	if (anim->breathe > RG_TAU) {
		anim->breathe -= RG_TAU;
	}

	/* The hit reaction decays exponentially; the pose adds the wobble. */
	anim->reaction *= expf(-dt * 6.0f);
	if (anim->reaction < 0.002f) {
		anim->reaction = 0.0f;
	}
	anim->stagger *= expf(-dt * 4.0f);
	anim->jaw_open = clampf(anim->jaw_open - dt * 4.0f, 0.0f, 1.0f);
	anim->vocal = clampf(anim->vocal - dt * 2.5f, 0.0f, 1.0f);
	anim->startled = anim->startled && anim->reaction > 0.01f;

	if (anim->death > 0.0f) {
		anim->death = clampf(anim->death + dt / 1.2f, 0.0f, 1.0f);
		anim->planar_speed = 0.0f;
	}
}

void rg_alien_anim_react(const rg_alien_genome *genome, rg_alien_anim *anim, rg_vec3 world_dir,
			 float strength)
{
	(void)genome;
	anim->reaction = clampf(strength, 0.0f, 1.5f);
	anim->reaction_dir = rg_v3_normalize(world_dir);
	anim->stagger = clampf(strength, -1.0f, 1.0f) * 0.6f;
	anim->startled = true;
	anim->jaw_open = clampf(anim->jaw_open + strength * 0.6f, 0.0f, 1.0f);
	anim->vocal = clampf(anim->vocal + strength * 0.8f, 0.0f, 1.0f);
}

void rg_alien_anim_look(const rg_alien_genome *genome, rg_alien_anim *anim, rg_vec3 world_point)
{
	(void)genome;
	anim->look_target = world_point;
	anim->look_active = true;
}

void rg_alien_anim_die(const rg_alien_genome *genome, rg_alien_anim *anim)
{
	(void)genome;
	if (anim->death <= 0.0f) {
		anim->death = 0.0001f;
		anim->jaw_open = 1.0f;
		anim->vocal = 1.0f;
	}
}

/* ------------------------------------------------------------------- pose -- */

static void rest_positions(const rg_alien_skeleton *skeleton, rg_vec3 *out)
{
	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		const rg_alien_joint *joint = &skeleton->joints[i];
		out[i] = i == 0 ? joint->offset : rg_v3_add(out[joint->parent], joint->offset);
	}
}

/* Two-bone analytic IK. The knee lands on the circle of solutions closest to the
 * preferred bend direction, which for a leg is what makes it bend the way its
 * species bends rather than flipping through the body. */
static rg_vec3 solve_two_bone(rg_vec3 hip, rg_vec3 target, float upper_length,
			      float lower_length, rg_vec3 bend_hint, rg_vec3 *out_ankle,
			      float *out_distance)
{
	rg_vec3 to_target = rg_v3_sub(target, hip);
	float distance = rg_v3_length(to_target);
	float minimum = fabsf(upper_length - lower_length) + 1e-3f;
	float maximum = (upper_length + lower_length) * ANIM_REACH;
	rg_vec3 direction;
	rg_vec3 bend;
	float along;
	float height;

	if (distance < 1e-5f) {
		direction = rg_v3(0.0f, -1.0f, 0.0f);
		distance = 1e-5f;
	} else {
		direction = rg_v3_scale(to_target, 1.0f / distance);
	}
	distance = maximum > minimum ? clampf(distance, minimum, maximum) : minimum;
	*out_ankle = rg_v3_add(hip, rg_v3_scale(direction, distance));
	*out_distance = distance;

	along = (upper_length * upper_length - lower_length * lower_length + distance * distance) /
		(2.0f * distance);
	height = upper_length * upper_length - along * along;
	height = height > 0.0f ? sqrtf(height) : 0.0f;

	bend = rg_v3_sub(bend_hint, rg_v3_scale(direction, rg_v3_dot(bend_hint, direction)));
	if (rg_v3_length_sq(bend) < 1e-8f) {
		bend = rg_v3_orthogonal(direction);
	}
	bend = rg_v3_normalize(bend);
	return rg_v3_add(rg_v3_add(hip, rg_v3_scale(direction, along)),
			 rg_v3_scale(bend, height));
}

/* The pose solver's working set: model-space joint frames, one forward pass. */
typedef struct {
	rg_vec3 position[RG_ALIEN_MAX_JOINTS];
	rg_quat rotation[RG_ALIEN_MAX_JOINTS];
	rg_vec3 scale[RG_ALIEN_MAX_JOINTS];
	float scale_uniform;
	rg_transform root;
	rg_vec3 model_up;
	const rg_alien_ground *ground;
	bool grounded;
} pose_context;

static rg_vec3 to_model(const pose_context *context, rg_vec3 world)
{
	rg_vec3 local = rg_v3_sub(world, context->root.position);
	local = rg_quat_rotate_vec3(rg_quat_conjugate(context->root.rotation), local);
	return rg_v3_scale(local, 1.0f / context->scale_uniform);
}

static rg_vec3 to_world(const pose_context *context, rg_vec3 model)
{
	rg_vec3 scaled = rg_v3_scale(model, context->scale_uniform);
	return rg_v3_add(context->root.position,
			 rg_quat_rotate_vec3(context->root.rotation, scaled));
}

static float ground_height(const pose_context *context, rg_vec3 world)
{
	if (!context->ground || !context->ground->height) {
		return 0.0f;
	}
	return context->ground->height(context->ground->user, world.x, world.z);
}

static rg_vec3 ground_normal(const pose_context *context, rg_vec3 world)
{
	if (!context->ground || !context->ground->normal) {
		return ANIM_UP;
	}
	rg_vec3 normal = context->ground->normal(context->ground->user, world.x, world.z);
	if (rg_v3_length_sq(normal) < 1e-8f) {
		return ANIM_UP;
	}
	return rg_v3_normalize(normal);
}

/* Foot placement for one leg: the contact schedule decides stance or swing, the
 * terrain decides where the standing foot actually is. */
static void leg_target(const rg_alien_genome *genome, const rg_alien_skeleton *skeleton,
		       const rg_alien_limb *limb, const rg_alien_anim *anim, pose_context *context,
		       rg_vec3 *out_target, float *out_lift, bool *out_planted)
{
	float speed = anim->planar_speed;
	float stride = stride_at_speed(genome, speed);
	float normalized = clampf(speed / (genome->speed > 0.1f ? genome->speed : 1.0f), 0.0f, 1.0f);
	float duty = clampf(0.64f - normalized * 0.24f, 0.36f, 0.68f);
	float phase = wrap01(anim->gait_phase + limb->phase);
	float stride_scale = stride;
	float offset_z;
	float lift = 0.0f;
	bool stance;
	rg_vec3 model = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 world;
	float height;

	stance = phase < duty;
	if (stance) {
		float t = phase / duty;
		/* Planted: the foot travels backwards through the body's frame. */
		offset_z = rg_lerp_f(-stride_scale * 0.5f, stride_scale * 0.5f, t);
	} else {
		float t = (phase - duty) / (1.0f - duty);
		offset_z = rg_lerp_f(stride_scale * 0.5f, -stride_scale * 0.5f, smooth(t));
		lift = powf(sinf(t * RG_PI), 0.7f) * genome->limb_length * genome->scale * 0.22f;
	}
	/* Idle feet creep back to their rest station instead of freezing mid-stride. */
	if (speed < 0.15f) {
		float idle = 1.0f - clampf(speed / 0.15f, 0.0f, 1.0f);
		offset_z *= idle;
		lift *= idle;
	}

	{
		rg_vec3 splayed = rg_quat_rotate_vec3(
			rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), limb->splay),
			rg_v3(limb->anchor_offset.x * (1.0f + normalized * 0.05f), 0.0f, 0.0f));

		model.x = splayed.x;
		model.z = splayed.z;
	}
	model.y = -skeleton->hip_height;
	model.z += offset_z;

	world = to_world(context, model);

	if (context->grounded) {
		height = ground_height(context, world);
		/* Model-space height that puts the foot on the ground at this spot. */
		model.y = (height - context->root.position.y) / context->scale_uniform + 0.012f;
		*out_planted = stance;
	} else {
		*out_planted = false;
	}
	*out_lift = lift;
	*out_target = rg_v3(model.x, model.y + lift, model.z);
}

/* Slither: a travelling lateral wave down the spine and tail. */
static void serpent_wave(const rg_alien_skeleton *skeleton, const rg_alien_anim *anim,
			 uint32_t joint_index, float along, rg_quat *out)
{
	float amplitude = 0.10f + 0.22f * clampf(anim->planar_speed / 8.0f, 0.0f, 1.0f);
	float phase = anim->gait_phase * RG_TAU - along * 4.2f;
	float angle = sinf(phase) * amplitude;
	float yaw = cosf(phase) * amplitude * 0.55f;

	*out = rg_quat_yaw_pitch_roll(yaw, 0.0f, angle * 0.35f);
	(void)skeleton;
	(void)joint_index;
}

void rg_alien_pose_solve(const rg_alien_genome *genome, const rg_alien_skeleton *skeleton,
			 const rg_alien_anim *anim, const rg_alien_ground *ground,
			 rg_transform root, rg_alien_pose *out)
{
	rg_vec3 rest[RG_ALIEN_MAX_JOINTS];
	rg_quat local[RG_ALIEN_MAX_JOINTS];
	pose_context context;
	float death = clampf(anim->death, 0.0f, 1.0f);
	float speed = anim->planar_speed;
	float normalized = clampf(speed / (genome->speed > 0.1f ? genome->speed : 1.0f), 0.0f, 1.0f);
	float cycle = anim->gait_phase * RG_TAU;
	float bob;
	float sway;
	bool flying = genome->locomotion == RG_ALIEN_LOCOMOTION_FLY;
	rg_quat body;
	rg_vec3 ground_up;

	if (!out) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (!genome || !skeleton || !anim) {
		return;
	}
	memset(&context, 0, sizeof(context));
	context.root = root;
	context.scale_uniform = root.scale.y > 0.001f ? root.scale.y : 1.0f;
	context.ground = ground;
	context.grounded = ground && ground->height && !flying;
	rest_positions(skeleton, rest);

	ground_up = flying ? ANIM_UP : to_model(&context, rg_v3_add(
		root.position, ground_normal(&context, root.position)));
	if (rg_v3_length_sq(ground_up) < 1e-8f) {
		ground_up = ANIM_UP;
	}
	ground_up = rg_v3_normalize(ground_up);
	context.model_up = rg_v3_normalize(rg_v3_lerp(ANIM_UP, ground_up, 0.75f));

	bob = sinf(cycle * 2.0f) * genome->hip_height * genome->scale * 0.022f * (0.4f + normalized);
	sway = sinf(cycle) * genome->body_radius * genome->scale * 0.06f * (0.3f + normalized);

	/* Body attitude: lean into speed, bank into a turn, ride the ground normal. */
	{
		rg_quat align = rg_quat_from_to(ANIM_UP, context.model_up);
		float pitch = -normalized * 0.12f;
		float roll = clampf(anim->turn_rate * 0.16f, -0.30f, 0.30f);
		rg_quat attitude;

		if (flying) {
			pitch = clampf(-anim->turn_rate * 0.06f, -0.25f, 0.25f) -
				clampf(speed * 0.006f, 0.0f, 0.18f);
			roll = clampf(anim->turn_rate * 0.35f, -0.75f, 0.75f);
		}
		attitude = rg_quat_yaw_pitch_roll(0.0f, pitch + anim->reaction * 0.18f,
						  roll + anim->stagger * 0.25f +
							  death * 0.9f);
		body = rg_quat_mul(align, attitude);
	}
	{
		rg_vec3 forward = rg_quat_forward(body);
		out->body_pitch = asinf(clampf(-forward.y, -1.0f, 1.0f));
	}

	/* Head look: whatever the creature is paying attention to, clamped to what a
	 * neck can do, with the eye line kept level against the body's pitch. */
	{
		float neck_yaw = 0.0f;
		float neck_pitch = 0.0f;
		float head_yaw = 0.0f;
		float head_pitch = 0.0f;

		if (anim->look_active) {
			rg_vec3 head_world = to_world(&context, rest[skeleton->head_joint]);
			rg_vec3 to_target = rg_v3_sub(anim->look_target, head_world);
			rg_vec3 head_forward = rg_quat_forward(body);

			if (rg_v3_length_sq(to_target) > 0.0004f) {
				rg_vec3 direction = rg_v3_normalize(to_target);
				rg_vec3 right = rg_quat_right(body);
				float yaw = atan2f(rg_v3_dot(direction, right),
						   rg_v3_dot(direction, head_forward));
				float pitch = asinf(clampf(-direction.y, -1.0f, 1.0f));
				float limit = anim->death > 0.2f ? 0.0f : 1.0f;

				neck_yaw = clampf(yaw, -0.8f, 0.8f) * 0.45f * limit;
				head_yaw = clampf(yaw - neck_yaw, -0.7f, 0.7f) * limit;
				neck_pitch = clampf(pitch, -0.5f, 0.7f) * 0.4f * limit;
				head_pitch = clampf(pitch - neck_pitch, -0.5f, 0.6f) * limit;
			}
		}
		for (uint32_t i = 0; i < skeleton->joint_count; i++) {
			const rg_alien_joint *joint = &skeleton->joints[i];
			rg_quat rotation = rg_quat_identity();

			switch (joint->kind) {
			case RG_ALIEN_JOINT_ROOT: {
				float offset_index = 0.0f;
				if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
					serpent_wave(skeleton, anim, i, 0.0f, &rotation);
				} else {
					rotation = rg_quat_yaw_pitch_roll(0.0f, 0.0f,
									 sinf(cycle) * 0.02f);
				}
				(void)offset_index;
				rotation = rg_quat_mul(rotation, body);
				break;
			}
			case RG_ALIEN_JOINT_SPINE: {
				float along = (float)(i - skeleton->root_joint) /
					      (float)(skeleton->spine_count + 1u);
				float wave = sinf(cycle + along * 2.4f) * 0.03f * (0.4f + normalized);
				float curl = -death * (0.28f + 0.25f * along);
				float breathe = sinf(anim->breathe) * 0.012f;

				if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
					serpent_wave(skeleton, anim, i, along, &rotation);
				} else if (genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL) {
					/* Plate ripple: the back flexes in a wave while it drags itself. */
					rotation = rg_quat_yaw_pitch_roll(
						wave * 0.8f,
						sinf(cycle + along * 3.0f) * 0.05f + curl,
						wave * 0.5f);
				} else {
					rotation = rg_quat_yaw_pitch_roll(wave, breathe + curl,
									 wave * 0.4f);
				}
				rotation = rg_quat_mul(rotation,
						       rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f),
									  -anim->reaction *
										  0.10f * along));
				break;
			}
			case RG_ALIEN_JOINT_NECK:
				rotation = rg_quat_yaw_pitch_roll(neck_yaw, neck_pitch, 0.0f);
				break;
			case RG_ALIEN_JOINT_HEAD: {
				float alive = 1.0f - death;
				rg_quat nod = rg_quat_yaw_pitch_roll(head_yaw,
								     head_pitch - death * 0.5f,
								     -anim->stagger * 0.2f);
				rotation = rg_quat_slerp(rg_quat_identity(), nod, clampf(alive, 0.0f, 1.0f));
				rotation = rg_quat_mul(
					rotation, rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f),
								     anim->reaction * 0.30f));
				break;
			}
			case RG_ALIEN_JOINT_JAW:
				rotation = rg_quat_axis_angle(
					rg_v3(1.0f, 0.0f, 0.0f),
					-(anim->jaw_open * 0.55f + anim->vocal * 0.25f));
				break;
			default:
				rotation = rg_quat_identity();
				break;
			}
			local[i] = rotation;
		}
	}

	/* Wings: a two-bone flap with a lag on the outer bone. */
	for (uint32_t wing = 0; wing < 2; wing++) {
		uint8_t limb_index = skeleton->wing_limb[wing];
		const rg_alien_limb *limb;
		float sign;

		if (limb_index == RG_ALIEN_NO_JOINT) {
			continue;
		}
		limb = &skeleton->limbs[limb_index];
		sign = limb->side == 0 ? -1.0f : 1.0f;
		{
			float flap = sinf(cycle * RG_TAU + (limb->side == 0 ? 0.0f : RG_PI));
			float amplitude = 0.85f * (1.0f - anim->fly_glide * 0.7f);
			float axis = 1.0f - death;

			local[limb->upper] = rg_quat_axis_angle(
				rg_v3(0.0f, 0.0f, 1.0f), -sign * flap * amplitude * axis);
			local[limb->lower] = rg_quat_axis_angle(
				rg_v3(0.0f, 0.0f, 1.0f),
				-sign * sinf(cycle * RG_TAU - 0.7f + (limb->side == 0 ? 0.0f : RG_PI)) *
					amplitude * 0.55f * axis);
			local[limb->tip] = rg_quat_axis_angle(
				rg_v3(0.0f, 0.0f, 1.0f),
				-sign * sinf(cycle * RG_TAU - 1.3f + (limb->side == 0 ? 0.0f : RG_PI)) *
					amplitude * 0.35f * axis);
		}
	}

	/* Tail: a lagging wave for walkers, the body's own rhythm for a serpent, and a
	 * droop as it dies. */
	if (skeleton->tail_first != RG_ALIEN_NO_JOINT) {
		for (uint32_t i = 0; i < skeleton->tail_count; i++) {
			uint32_t joint = skeleton->tail_first + i;
			float along = (float)(i + 1);
			float wave = sinf(cycle - along * 0.8f) * 0.16f * (0.3f + normalized);

			if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
				serpent_wave(skeleton, anim, joint, 0.6f + along * 0.25f, &local[joint]);
			} else {
				local[joint] = rg_quat_yaw_pitch_roll(
					wave, death * 0.35f + sinf(cycle + along) * 0.03f, wave * 0.4f);
			}
		}
	}

	/* Forward kinematics in model space, with each leg solved on the way past. */
	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		const rg_alien_joint *joint = &skeleton->joints[i];
		rg_vec3 parent_position = rg_v3(0.0f, 0.0f, 0.0f);
		rg_quat parent_rotation = rg_quat_identity();

		if (joint->kind == RG_ALIEN_JOINT_ROOT) {
			context.rotation[i] = local[i];
			context.position[i] = rg_v3_add(
				joint->offset,
				rg_v3(0.0f, bob - death * skeleton->hip_height * 0.55f, 0.0f));
			context.position[i].x += sway;
			context.scale[i] = rg_v3(1.0f, 1.0f, 1.0f);
			continue;
		}
		parent_rotation = context.rotation[joint->parent];
		parent_position = context.position[joint->parent];

		if (joint->kind == RG_ALIEN_JOINT_LIMB_UPPER) {
			const rg_alien_limb *limb = &skeleton->limbs[joint->limb];
			rg_vec3 target;
			float lift;
			bool planted;
			rg_vec3 hip = rg_v3_add(
				parent_position, rg_quat_rotate_vec3(parent_rotation, joint->offset));
			rg_vec3 ankle;
			float distance;
			rg_vec3 knee;
			rg_vec3 upper_direction;
			rg_vec3 lower_direction;
			rg_vec3 bend_hint =
				rg_quat_rotate_vec3(parent_rotation, rg_v3(0.0f, 0.2f, -1.0f));
			rg_quat upper_local;
			rg_quat lower_local;

			leg_target(genome, skeleton, limb, anim, &context, &target, &lift, &planted);
			knee = solve_two_bone(hip, target, limb->upper_length, limb->lower_length,
					      bend_hint, &ankle, &distance);
			/* A foot only counts as planted when the leg actually reached the
			 * ground. Overreaching on a steep step is a stretched leg, not a
			 * footstep, and must not play a footstep or kick up dust. */
			if (planted && rg_v3_distance(ankle, target) > 0.03f) {
				planted = false;
			}
			upper_direction = rg_v3_normalize(rg_v3_sub(knee, hip));
			lower_direction = rg_v3_normalize(rg_v3_sub(ankle, knee));

			/* Local rotations are expressed in the parent's frame, so the spine's
			 * bend carries the leg instead of being fought by it. */
			upper_local = rg_quat_from_to(
				rg_v3(0.0f, -1.0f, 0.0f),
				rg_quat_rotate_vec3(rg_quat_conjugate(parent_rotation),
						    upper_direction));
			local[i] = upper_local;
			context.rotation[i] = rg_quat_mul(parent_rotation, upper_local);
			context.position[i] = hip;
			context.scale[i] = rg_v3(1.0f, 1.0f, 1.0f);

			lower_local = rg_quat_from_to(
				rg_v3(0.0f, -1.0f, 0.0f),
				rg_quat_rotate_vec3(rg_quat_conjugate(context.rotation[i]),
						    lower_direction));
			context.rotation[i + 1u] = rg_quat_mul(context.rotation[i], lower_local);
			context.position[i + 1u] = knee;
			context.scale[i + 1u] = rg_v3(1.0f, 1.0f, 1.0f);

			/* Foot: rolls onto the ground normal while it bears weight. */
			{
				rg_vec3 foot_up_in_parent = rg_quat_rotate_vec3(
					rg_quat_conjugate(context.rotation[i + 1u]),
					context.model_up);
				rg_quat foot_local = rg_quat_from_to(ANIM_UP, foot_up_in_parent);

				if (lift > 0.0f) {
					foot_local = rg_quat_slerp(
						foot_local, rg_quat_identity(),
						clampf(lift / (genome->limb_length * 0.25f + 0.01f),
						       0.0f, 1.0f));
				}
				context.rotation[i + 2u] =
					rg_quat_mul(context.rotation[i + 1u], foot_local);
				context.position[i + 2u] = rg_v3_add(
					context.position[i + 1u],
					rg_quat_rotate_vec3(context.rotation[i + 1u],
							    skeleton->joints[i + 2u].offset));
				context.scale[i + 2u] = rg_v3(1.0f, 1.0f, 1.0f);
			}

			{
				uint32_t index = joint->limb;
				out->foot_local[index] = context.position[i + 2u];
				out->foot_planted[index] = planted && death < 0.5f;
				out->foot_height[index] = lift;
			}
			local[i + 1u] = lower_local;
			local[i + 2u] = rg_quat_mul(
				rg_quat_conjugate(context.rotation[i + 1u]),
				context.rotation[i + 2u]);
			i += 2u;
			continue;
		}

		if (joint->kind == RG_ALIEN_JOINT_WING_UPPER) {
			const rg_alien_limb *limb = &skeleton->limbs[joint->limb];

			context.rotation[i] = rg_quat_mul(parent_rotation, local[i]);
			context.position[i] = rg_v3_add(
				parent_position, rg_quat_rotate_vec3(parent_rotation, joint->offset));
			context.scale[i] = rg_v3(1.0f, 1.0f, 1.0f);
			for (uint32_t k = 1; k <= 2; k++) {
				context.rotation[i + k] =
					rg_quat_mul(context.rotation[i + k - 1u], local[i + k]);
				context.position[i + k] = rg_v3_add(
					context.position[i + k - 1u],
					rg_quat_rotate_vec3(context.rotation[i + k - 1u],
							    skeleton->joints[i + k].offset));
				context.scale[i + k] = rg_v3(1.0f, 1.0f, 1.0f);
			}
			(void)limb;
			i += 2u;
			continue;
		}

		context.rotation[i] = rg_quat_mul(parent_rotation, local[i]);
		context.position[i] = rg_v3_add(
			parent_position, rg_quat_rotate_vec3(parent_rotation, joint->offset));
		context.scale[i] = rg_v3(1.0f, 1.0f, 1.0f);
	}

	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		out->rotation[i] = local[i];
		out->scale[i] = context.scale[i];
	}
	out->root_offset = rg_v3_sub(context.position[0], skeleton->joints[0].offset);
	out->head_forward = rg_quat_forward(context.rotation[skeleton->head_joint]);
}

void rg_alien_pose_palette(const rg_alien_skeleton *skeleton, const rg_alien_pose *pose,
			   rg_mat4 *out_matrices)
{
	rg_vec3 position[RG_ALIEN_MAX_JOINTS];
	rg_quat rotation[RG_ALIEN_MAX_JOINTS];
	rg_vec3 rest[RG_ALIEN_MAX_JOINTS];

	if (!skeleton || !pose || !out_matrices) {
		return;
	}
	/* The mesh is generated in the rest pose, so the skinning matrix has to take
	 * the rest transform back out: M = world * inverse(rest). Without that the
	 * joints' own rest offsets are applied a second time and every creature is
	 * stretched to twice its size. */
	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		const rg_alien_joint *joint = &skeleton->joints[i];

		rest[i] = i == 0 ? joint->offset
				 : rg_v3_add(rest[joint->parent], joint->offset);
	}
	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		const rg_alien_joint *joint = &skeleton->joints[i];
		rg_mat4 matrix;

		if (i == 0) {
			rotation[i] = pose->rotation[i];
			position[i] = rg_v3_add(joint->offset, pose->root_offset);
		} else {
			rotation[i] = rg_quat_mul(rotation[joint->parent], pose->rotation[i]);
			position[i] = rg_v3_add(position[joint->parent],
						rg_quat_rotate_vec3(rotation[joint->parent],
								    joint->offset));
		}
		matrix = rg_mat4_mul(rg_mat4_translate(position[i]), rg_quat_to_mat4(rotation[i]));
		matrix = rg_mat4_mul(matrix, rg_mat4_scale(pose->scale[i]));
		matrix = rg_mat4_mul(matrix, rg_mat4_translate(rg_v3_neg(rest[i])));
		out_matrices[i] = matrix;
	}
}

void rg_alien_skin_cpu(const rg_alien_mesh *mesh, const rg_mat4 *palette,
		       rg_alien_vertex *out_vertices)
{
	if (!mesh || !palette || !out_vertices) {
		return;
	}
	for (uint32_t i = 0; i < mesh->vertex_count; i++) {
		const rg_alien_skin *skin = &mesh->skin[i];
		rg_vec3 position = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 normal = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 tangent = rg_v3(0.0f, 0.0f, 0.0f);
		float weight_sum = 0.0f;

		for (uint32_t k = 0; k < 4; k++) {
			const rg_mat4 *matrix;
			float weight = skin->weight[k];

			if (weight <= 0.0f) {
				continue;
			}
			matrix = &palette[skin->joint[k]];
			position = rg_v3_add(
				position,
				rg_v3_scale(rg_mat4_transform_point(*matrix, mesh->vertices[i].position),
					    weight));
			normal = rg_v3_add(
				normal,
				rg_v3_scale(rg_mat4_transform_direction(*matrix,
									mesh->vertices[i].normal),
					    weight));
			tangent = rg_v3_add(
				tangent,
				rg_v3_scale(
					rg_mat4_transform_direction(
						*matrix, rg_v4_xyz(mesh->vertices[i].tangent)),
					weight));
			weight_sum += weight;
		}
		if (weight_sum <= 0.0001f) {
			position = mesh->vertices[i].position;
			normal = mesh->vertices[i].normal;
			tangent = rg_v4_xyz(mesh->vertices[i].tangent);
		}
		out_vertices[i].position = position;
		out_vertices[i].normal = rg_v3_length_sq(normal) > 1e-12f ? rg_v3_normalize(normal)
									  : mesh->vertices[i].normal;
		out_vertices[i].uv = mesh->vertices[i].uv;
		out_vertices[i].tangent =
			rg_v4(tangent.x, tangent.y, tangent.z, mesh->vertices[i].tangent.w);
	}
}
