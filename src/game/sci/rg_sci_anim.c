#include <string.h>

#include "rg_sci_anim.h"

#include <math.h>

/* A pose here is never stored: it is solved from state every call. That is why the
 * gait phase is advanced by distance in `update` and the feet are kept as world
 * points in the state - the pose solver can then be re-run at any interpolation
 * point without the person sliding.
 *
 * The rig is posed through two mechanisms only:
 *   - `bone_aim` rotates a bone's -Y axis onto a direction. Every limb, foot and
 *     head bone goes through it, so the solve does not care how the rest pose was
 *     twisted when the skeleton was built.
 *   - `bone_bend` layers an extra rotation on top of whatever the bone already
 *     carries, expressed in the body's own frame. The spine, the flinch and the
 *     collapse are all bends, which is why a flinch stacks on a run and a collapse
 *     starts from whatever pose the person died in.
 */

/* Stride lengths are what a cycle covers of ground, so the phase reads in metres and
 * a walk keeps its cadence whatever speed the route asks for. They are set against
 * the rig rather than copied from anatomy: this skeleton stands with its knees
 * straight, so a step costs pelvis height - half the stance travel squared over the
 * leg - and a stride over about 1.1 m turns that bill into a duck walk. */
#define WALK_STRIDE 1.05f
#define RUN_STRIDE 1.85f
#define WALK_DUTY 0.56f
#define RUN_DUTY 0.40f

/* Baked-in walk crouch: the average pelvis of a walking person sits below their
 * standing height, which flattens the vertical ripple the reach limit would
 * otherwise impose at every double support. */
#define GAIT_CROUCH 0.035f

/* Below this the gait phase stops advancing, because it is fed by distance. */
#define IDLE_SPEED 0.14f

#define HIT_DURATION 0.55f
#define HIT_DEATH_SEVERITY 0.75f
#define DEATH_DURATION 1.10f

#define TELL_COUNT 5u
#define SCAN_STEPS 5u
#define WORK_PERIOD 4.6f

/* Idle rhythm classes. The state carries the *phase* of each slow signal and nothing
 * else, so a person's periods travel with the tell the genome picked: five rhythms
 * spanning a 6-11 s weight shift and a 3-5 s breath, each with its own seeded
 * offsets inside them. Two people standing together therefore drift in and out of
 * step even before their tells differ. */
typedef struct {
	float sway_period;
	float breath_period;
	float scan_period;
	float tell_period;
	float stance_width;
	float swing_scale;
} idle_rhythm;

static const idle_rhythm rhythms[TELL_COUNT] = {
	{ 6.3f, 3.05f, 8.9f, 12.4f, 0.105f, 1.00f },
	{ 7.9f, 4.35f, 7.1f, 15.1f, 0.130f, 0.85f },
	{ 9.4f, 3.70f, 11.2f, 10.6f, 0.115f, 1.10f },
	{ 10.6f, 4.70f, 8.2f, 13.6f, 0.100f, 0.93f },
	{ 7.1f, 3.45f, 12.4f, 9.3f, 0.145f, 1.06f }
};

/* Head saccade holds, as a fraction of the scan's maximum yaw. The scan is a train
 * of holds with quick moves between them, so the head reads as looking at things
 * rather than as a pendulum. */
static const float scan_holds[SCAN_STEPS] = { -0.55f, 0.30f, -0.12f, 0.62f, 0.06f };
static const float scan_pitches[SCAN_STEPS] = { 0.05f, -0.10f, 0.14f, -0.02f, 0.09f };

/* Curl per phalanx, from thumb to little finger, as a fraction of the grip. The
 * thumb folds the other way, so it gets a smaller share. */
static const float finger_curl[14] = { 0.30f, 0.40f, 0.85f, 1.00f, 0.72f, 0.92f, 1.10f,
				       0.80f, 0.88f, 1.06f, 0.78f, 0.82f, 0.96f, 0.66f };

typedef struct {
	float thigh;
	float shin;
	float leg;
	float ankle_height;
	float foot_length;
	float upperarm;
	float forearm;
	float arm;
	float shoulder_half;
	float hip_half;
	float arm_min;
	float arm_max;
	float pelvis_height;
	float head_height;
} rig_metrics;

/* Everything one pose solve needs. `world` is the rig's live forward kinematics,
 * rewritten as bones are aimed. */
typedef struct {
	const rg_skeleton *skeleton;
	const rg_sci_appearance *look;
	const rg_sci_anim_state *state;
	const rg_sci_anim_input *in;
	const rg_sci_ground *ground;
	rg_pose *pose;
	rg_transform world[RG_SKELETON_MAX_BONES];
	rig_metrics rig;
	rg_quat body;
	rg_vec3 forward;
	rg_vec3 right;
	rg_vec3 up;
	float ground_y;
	float speed01;
	float idle;
	rg_vec3 pelvis;
	rg_vec3 hand_from[2];
} anim_ctx;

/* Where both wrists and their elbows should go, in world space. */
typedef struct {
	rg_vec3 wrist[2];
	rg_vec3 pole[2];
	float grip[2]; /* per hand: one fist can be closed round a tool while the other hangs */
} arm_pose;

/* The spine is driven as angles rather than quaternions, because the idle, gait,
 * work and flinch layers all want to add "a bit more bend here". */
typedef struct {
	float pelvis_pitch;
	float pelvis_roll;
	float pelvis_yaw;
	float low;
	float mid;
	float high;
	float side;
	float neck_pitch;
	float neck_yaw;
	float head_pitch;
	float head_yaw;
	float clavicle_lift;
	float clavicle_forward;
	float clavicle_skew; /* + forward on one side and back on the other: one shoulder
				dropped, which is a silhouette nobody else in the row has */
} spine_pose;

/* --- small maths --------------------------------------------------------- */

static float wrap01(float value)
{
	value -= floorf(value);
	return value < 0.0f ? value + 1.0f : value;
}

static float ease01(float u)
{
	u = rg_clamp01(u);
	return u * u * (3.0f - 2.0f * u);
}

/* Rises over [0, ramp_in], holds, falls over [1 - ramp_out, 1]. */
static float window01(float u, float ramp_in, float ramp_out)
{
	return ease01(u / ramp_in) * ease01((1.0f - u) / ramp_out);
}

static float approach(float current, float target, float rate, float dt)
{
	return rg_move_toward(current, target, rate * dt);
}

static float angle_wrap(float value)
{
	while (value > RG_PI) {
		value -= RG_TAU;
	}
	while (value < -RG_PI) {
		value += RG_TAU;
	}
	return value;
}

static float ground_at(const rg_sci_ground *ground, float x, float z)
{
	if (ground && ground->height) {
		return ground->height(ground->user, x, z);
	}
	return 0.0f;
}

static rg_vec3 flat(rg_vec3 v)
{
	return rg_v3(v.x, 0.0f, v.z);
}

/* --- forward kinematics -------------------------------------------------- */

static void world_bone(anim_ctx *c, uint32_t bone)
{
	const rg_skeleton_bone *source = &c->skeleton->bones[bone];
	rg_transform local;

	local.position = source->rest.position;
	local.rotation = rg_quat_normalize(rg_quat_mul(source->rest.rotation, c->pose->rotation[bone]));
	local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	if (source->parent == RG_SKELETON_NONE) {
		local.position = rg_v3_add(local.position, c->pose->root_position);
		c->world[bone] = local;
	} else {
		c->world[bone] = rg_transform_mul(c->world[source->parent], local);
	}
}

static void world_refresh(anim_ctx *c)
{
	uint32_t i;

	for (i = 0; i < c->skeleton->count; i++) {
		world_bone(c, i);
	}
}

/* A bone's rotation with its own pose delta removed: the frame its next delta is
 * expressed against. */
static rg_quat bone_base(const anim_ctx *c, uint32_t bone)
{
	const rg_skeleton_bone *source = &c->skeleton->bones[bone];

	if (source->parent == RG_SKELETON_NONE) {
		return source->rest.rotation;
	}
	return rg_quat_normalize(rg_quat_mul(c->world[source->parent].rotation, source->rest.rotation));
}

static void bone_aim(anim_ctx *c, uint32_t bone, rg_vec3 direction)
{
	rg_vec3 wanted = rg_v3_normalize(direction);
	rg_vec3 local;
	rg_quat base;

	if (rg_v3_length_sq(wanted) < 0.5f) {
		return;
	}
	base = bone_base(c, bone);
	local = rg_quat_rotate_vec3(rg_quat_conjugate(base), wanted);
	c->pose->rotation[bone] = rg_quat_from_to(rg_v3(0.0f, -1.0f, 0.0f), local);
	world_bone(c, bone);
}

/* Premultiplies a rotation, expressed in the body's frame, onto whatever the bone
 * already carries. This is how the flinch and the collapse stack on top of a pose
 * instead of replacing it. */
static void bone_bend(anim_ctx *c, uint32_t bone, rg_quat body_delta)
{
	rg_quat base = bone_base(c, bone);
	rg_quat delta = rg_quat_mul(rg_quat_conjugate(base), rg_quat_mul(body_delta, base));

	c->pose->rotation[bone] = rg_quat_normalize(rg_quat_mul(delta, c->pose->rotation[bone]));
	world_bone(c, bone);
}

/* How close and how far a two-bone chain can reach, taken from the skeleton's own
 * joint limits rather than from its segment lengths: a knee that may swing 2.5 rad
 * folds its foot almost to the hip, an elbow allowed 0.2 rad keeps the arm nearly
 * straight, and the pose has to know which rig it is posing. */
static void limb_reach(const rg_skeleton *skeleton, uint32_t upper, uint32_t lower, float *out_min,
		       float *out_max)
{
	float l1 = skeleton->bones[upper].length;
	float l2 = skeleton->bones[lower].length;
	float bend = skeleton->bones[lower].limit_swing;

	*out_max = (l1 + l2) * 0.995f;
	*out_min = fabsf(l1 - l2) * 1.02f;
	if (bend > 0.0f && bend < RG_PI) {
		float closed = sqrtf(rg_max_f(0.0f, l1 * l1 + l2 * l2 + 2.0f * l1 * l2 * cosf(bend)));

		*out_min = rg_max_f(*out_min, closed * 1.02f);
	}
}

/* Two bones, one joint: places the bone at `upper` so the chain reaches `target`,
 * with the knee or elbow toward `pole`. Both lengths come from the skeleton, so the
 * solve is independent of the rest pose and of the person's build. */
static void limb_solve(anim_ctx *c, uint32_t upper, uint32_t lower, rg_vec3 target, rg_vec3 pole)
{
	rg_vec3 hip = c->world[upper].position;
	rg_vec3 to = rg_v3_sub(target, hip);
	rg_vec3 axis;
	rg_vec3 across;
	rg_vec3 joint_dir;
	float l1 = c->skeleton->bones[upper].length;
	float l2 = c->skeleton->bones[lower].length;
	float reach;
	float shortest;
	float distance = rg_v3_length(to);
	float cosine;
	float angle;

	if (l1 <= 1e-4f || l2 <= 1e-4f || distance <= 1e-4f) {
		return;
	}
	limb_reach(c->skeleton, upper, lower, &shortest, &reach);
	if (distance > reach) {
		to = rg_v3_scale(to, reach / distance);
		distance = reach;
	}
	if (distance < shortest) {
		to = rg_v3_scale(to, shortest / distance);
		distance = shortest;
	}
	axis = rg_v3_scale(to, 1.0f / distance);
	across = rg_v3_sub(pole, rg_v3_scale(axis, rg_v3_dot(pole, axis)));
	if (rg_v3_length_sq(across) < 1e-8f) {
		across = rg_v3_orthogonal(axis);
	}
	across = rg_v3_normalize(across);

	cosine = (l1 * l1 + distance * distance - l2 * l2) / (2.0f * l1 * distance);
	angle = acosf(rg_clamp_f(cosine, -1.0f, 1.0f));
	joint_dir = rg_v3_add(rg_v3_scale(axis, cosf(angle)), rg_v3_scale(across, sinf(angle)));

	bone_aim(c, upper, joint_dir);
	world_bone(c, lower);
	bone_aim(c, lower, rg_v3_sub(rg_v3_add(hip, to), c->world[lower].position));
}

/* --- measurements -------------------------------------------------------- */

static void rig_measure(anim_ctx *c)
{
	const rg_skeleton *skeleton = c->skeleton;
	rg_vec3 pelvis = rg_skeleton_rest_position(skeleton, RG_SCI_BONE_PELVIS);
	rg_vec3 hip = rg_skeleton_rest_position(skeleton, RG_SCI_BONE_THIGH_L);
	rg_vec3 ankle = rg_skeleton_rest_position(skeleton, RG_SCI_BONE_FOOT_L);
	rg_vec3 shoulder = rg_skeleton_rest_position(skeleton, RG_SCI_BONE_UPPERARM_L);
	rg_vec3 head = rg_skeleton_rest_position(skeleton, RG_SCI_BONE_HEAD);

	c->rig.thigh = skeleton->bones[RG_SCI_BONE_THIGH_L].length;
	c->rig.shin = skeleton->bones[RG_SCI_BONE_SHIN_L].length;
	c->rig.leg = c->rig.thigh + c->rig.shin;
	c->rig.ankle_height = rg_max_f(ankle.y, 0.03f);
	c->rig.foot_length = rg_max_f(skeleton->bones[RG_SCI_BONE_FOOT_L].length, 0.08f);
	c->rig.upperarm = skeleton->bones[RG_SCI_BONE_UPPERARM_L].length;
	c->rig.forearm = skeleton->bones[RG_SCI_BONE_FOREARM_L].length;
	c->rig.arm = c->rig.upperarm + c->rig.forearm;
	c->rig.shoulder_half = rg_max_f(fabsf(shoulder.x), 0.12f);
	c->rig.hip_half = rg_max_f(fabsf(hip.x - pelvis.x), 0.06f);
	/* Height of the hip joint above the floor in the rest pose, not above the ankle:
	   every standing pose is measured from where the pelvis actually sits. */
	c->rig.pelvis_height = rg_max_f(pelvis.y, 0.6f);
	limb_reach(skeleton, RG_SCI_BONE_UPPERARM_L, RG_SCI_BONE_FOREARM_L, &c->rig.arm_min,
		   &c->rig.arm_max);
	c->rig.head_height = rg_max_f(head.y, 1.2f);
}

/* --- spine --------------------------------------------------------------- */

/* Applies a spine parameter set to the identity spine. Each bone's bend is measured
 * against its own pre-bend frame, so the angles add down the chain the way a real
 * spine does and the pelvis carries the whole upper body with it. */
static void spine_apply(anim_ctx *c, const spine_pose *s)
{
	rg_quat base[RG_SKELETON_MAX_BONES];
	uint32_t i;

	for (i = 0; i < c->skeleton->count; i++) {
		base[i] = bone_base(c, i);
	}

#define BEND(bone, pitch, yaw, roll)                                                              \
	c->pose->rotation[bone] = rg_quat_mul(                                                     \
		rg_quat_conjugate(base[bone]),                                                      \
		rg_quat_mul(rg_quat_yaw_pitch_roll(yaw, pitch, roll), base[bone]))

	BEND(RG_SCI_BONE_PELVIS, s->pelvis_pitch, s->pelvis_yaw, s->pelvis_roll);
	BEND(RG_SCI_BONE_SPINE_LOW, s->low, 0.0f, s->side * 0.35f);
	BEND(RG_SCI_BONE_SPINE_MID, s->mid, 0.0f, s->side * 0.35f);
	BEND(RG_SCI_BONE_SPINE_HIGH, s->high, s->head_yaw * 0.22f, s->side * 0.30f);
	BEND(RG_SCI_BONE_NECK, s->neck_pitch, s->neck_yaw, 0.0f);
	BEND(RG_SCI_BONE_HEAD, s->head_pitch * 0.75f, s->head_yaw * 0.68f, 0.0f);
	BEND(RG_SCI_BONE_CLAVICLE_L, s->clavicle_forward + s->clavicle_skew, 0.0f, s->clavicle_lift);
	BEND(RG_SCI_BONE_CLAVICLE_R, s->clavicle_forward - s->clavicle_skew, 0.0f, -s->clavicle_lift);

#undef BEND

	world_refresh(c);
}

/* --- limbs --------------------------------------------------------------- */

static rg_vec3 shoulder_position(anim_ctx *c, uint32_t side)
{
	return c->world[side == 0 ? RG_SCI_BONE_UPPERARM_L : RG_SCI_BONE_UPPERARM_R].position;
}

/* World point of a foot target's ankle, lifted by the swing arc and by the heel rise
 * of a toe-off. The horizontal placement is the state's target and never moves while
 * the foot is planted; the contact height is sampled here because only the pose path
 * is handed the ground, so a body walks a slope and a step through one solve. */
static rg_vec3 ankle_of(anim_ctx *c, uint32_t side)
{
	rg_vec3 target = side == 0 ? c->state->foot_l : c->state->foot_r;
	float lift = side == 0 ? c->state->foot_lift_l : c->state->foot_lift_r;

	return rg_v3(target.x, ground_at(c->ground, target.x, target.z) + c->rig.ankle_height + lift,
		     target.z);
}

/* Foot pitch: positive points the toes down. Heel strike on touchdown, flat through
 * mid-stance, heel rising into toe-off, and toes up again through the swing. */
static float foot_pitch(const rg_sci_anim_state *state, uint32_t side, float duty, float strike,
			float push)
{
	float p = side == 0 ? state->phase : wrap01(state->phase + 0.5f);
	bool planted = side == 0 ? state->planted_l : state->planted_r;

	if (planted) {
		float u = rg_clamp01(p / duty);
		return -strike * (1.0f - ease01(u / 0.25f)) + push * ease01((u - 0.62f) / 0.38f);
	}
	{
		float u = rg_clamp01((p - duty) / rg_max_f(1.0f - duty, 0.01f));
		return push * (1.0f - ease01(u / 0.35f)) - strike * ease01((u - 0.55f) / 0.45f);
	}
}

static void legs_solve(anim_ctx *c, float duty, float strike, float push)
{
	uint32_t i;

	for (i = 0; i < 2; i++) {
		uint32_t side = i;
		uint32_t thigh = side == 0 ? RG_SCI_BONE_THIGH_L : RG_SCI_BONE_THIGH_R;
		uint32_t shin = side == 0 ? RG_SCI_BONE_SHIN_L : RG_SCI_BONE_SHIN_R;
		uint32_t foot = side == 0 ? RG_SCI_BONE_FOOT_L : RG_SCI_BONE_FOOT_R;
		rg_vec3 ankle = ankle_of(c, side);
		rg_vec3 pole;
		float pitch = foot_pitch(c->state, side, duty, strike, push);
		float lateral = side == 0 ? 1.0f : -1.0f;
		rg_vec3 toe_dir;

		/* Knees track over the toes and splay a little with build, which is what
		   keeps them from crossing on a narrow stance. */
		pole = rg_v3_add(c->forward, rg_v3_scale(c->right, lateral * (0.18f + c->look->hip_tilt)));
		ankle.y += sinf(rg_max_f(pitch, 0.0f)) * c->rig.foot_length * 0.7f;

		limb_solve(c, thigh, shin, ankle, pole);

		toe_dir = rg_v3_add(rg_v3_scale(c->forward, cosf(pitch)),
				    rg_v3_scale(c->up, -sinf(pitch)));
		bone_aim(c, foot, toe_dir);
		bone_aim(c, side == 0 ? RG_SCI_BONE_TOE_L : RG_SCI_BONE_TOE_R, toe_dir);
	}
}

static void hand_curl(anim_ctx *c, uint32_t side, float grip)
{
	uint32_t base = side == 0 ? RG_SCI_BONE_THUMB_1_L : RG_SCI_BONE_THUMB_1_R;
	uint32_t i;

	for (i = 0; i < 14; i++) {
		float angle = finger_curl[i] * grip * 1.25f;

		c->pose->rotation[base + i] = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), -angle);
	}
}

static void arms_solve(anim_ctx *c, const arm_pose *arms)
{
	uint32_t side;

	for (side = 0; side < 2; side++) {
		uint32_t upper = side == 0 ? RG_SCI_BONE_UPPERARM_L : RG_SCI_BONE_UPPERARM_R;
		uint32_t lower = side == 0 ? RG_SCI_BONE_FOREARM_L : RG_SCI_BONE_FOREARM_R;
		uint32_t hand = side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R;
		rg_vec3 along;

		limb_solve(c, upper, lower, arms->wrist[side], arms->pole[side]);


		/* The hand carries on the way the forearm points, dropped a little so the
		   wrist reads as relaxed rather than as a straight stick. */
		along = rg_v3_sub(arms->wrist[side], c->world[lower].position);
		bone_aim(c, hand, rg_v3_add(along, rg_v3_scale(c->up, -c->rig.forearm * 0.12f)));
		hand_curl(c, side, arms->grip[side]);
	}
}

/* The wrist a relaxed arm hangs at: nearly straight down, just outside the hip. The
 * outboard clamp is what stops a hanging arm from cutting into the thigh or the
 * belt on a narrow build. How far it reaches down is personal: a person whose
 * elbows carry more flex hangs their hands higher and further forward, which is
 * the difference between a loose stand and a squared-away one. */
static rg_vec3 relaxed_wrist(anim_ctx *c, uint32_t side)
{
	float lateral = side == 0 ? 1.0f : -1.0f;
	rg_vec3 wrist = shoulder_position(c, side);
	float outboard;
	float needed = c->rig.hip_half + 0.05f;
	float flex = c->state->elbow_flex;
	float hang = 0.885f + 0.075f * flex;

	wrist = rg_v3_add(wrist, rg_v3_scale(c->up, -c->rig.arm * hang));
	wrist = rg_v3_add(wrist, rg_v3_scale(c->right, lateral * -0.03f));
	wrist = rg_v3_add(wrist, rg_v3_scale(c->forward, 0.015f + 0.075f * flex));

	outboard = rg_v3_dot(flat(rg_v3_sub(wrist, c->state->position)), c->right) * lateral;
	if (outboard < needed) {
		wrist = rg_v3_add(wrist, rg_v3_scale(c->right, lateral * (needed - outboard)));
	}
	return wrist;
}

static void relaxed_poles(anim_ctx *c, arm_pose *arms)
{
	uint32_t side;

	for (side = 0; side < 2; side++) {
		float lateral = side == 0 ? 1.0f : -1.0f;
		float flare = 0.28f + 0.34f * c->state->elbow_flex;

		arms->pole[side] = rg_v3_add(rg_v3_add(shoulder_position(c, side),
						       rg_v3_scale(c->right, lateral * flare)),
					     rg_v3_scale(c->forward, -0.25f));
	}
}

/* --- stances ------------------------------------------------------------- */

/* The field crew's ways of standing still. Each is a pair of wrist targets and
 * elbow poles in world space, held for as long as the person is idle rather than
 * performed once every few seconds: eight people in a line should read as eight
 * silhouettes from the first frame, not only after their idle cycles drift into
 * a flourish. What motion they have comes from the breath and the weight shift
 * underneath, so a held stance never freezes.
 *
 * Hand targets stay outside the torso envelope or clearly in front of it, which
 * is what keeps the arms from cutting through the chest. */
static void stance_targets(anim_ctx *c)
{
	const rg_sci_anim_state *state = c->state;
	uint32_t stance = state->stance % RG_SCI_STANCE_COUNT;
	uint32_t side = state->stance_side & 1u;
	uint32_t other = 1u - side;
	float bias = rg_clamp01(state->stance_bias);
	float breath = sinf(RG_TAU * state->breath_phase);
	float lateral = side == 0 ? 1.0f : -1.0f;
	float depth = c->look->chest_depth * 0.5f;
	arm_pose arms;
	/* The shoulder line, not a spine bone: every hand a stance places is measured
	   from the shoulders, so a long-torsoed person and a short one put their hands
	   in the same place relative to their own body. */
	rg_vec3 shoulders = rg_v3_scale(rg_v3_add(shoulder_position(c, 0), shoulder_position(c, 1)),
					0.5f);

	arms.wrist[0] = relaxed_wrist(c, 0);
	arms.wrist[1] = relaxed_wrist(c, 1);
	arms.grip[0] = 0.22f + 0.10f * bias;
	arms.grip[1] = 0.22f + 0.10f * (1.0f - bias);
	relaxed_poles(c, &arms);

	if (stance == RG_SCI_STANCE_RELAXED) {
		arms_solve(c, &arms);
		return;
	}

	/* Every stance but the relaxed one folds an elbow. On a rig whose arm cannot
	   fold - a forearm limited to a few degrees of flex - asking for clasped hands
	   would drive the hand through the chest, so the person simply keeps standing
	   with their arms down instead of posing something the skeleton cannot
	   represent. */
	{
		float folded = c->rig.arm_max - c->rig.arm_min;

		if (folded < c->rig.arm * 0.10f) {
			arms_solve(c, &arms);
			return;
		}
	}

	switch (stance) {
	case RG_SCI_STANCE_HAND_ON_HIP: {
		/* The hand rests on the crest with the elbow flared out and back, which
		   opens a triangular gap between arm and torso at the waist. */
		rg_vec3 hip = rg_v3_add(c->pelvis, rg_v3_scale(c->right, lateral *
									   (c->rig.hip_half + 0.030f)));

		/* Height of the crest above the hip joint, as a share of the torso: a
		   fixed offset puts the hand at the hip joint, not on the hip, on a
		   long-legged build. */
		hip.y = c->pelvis.y + (shoulders.y - c->pelvis.y) * (0.33f + 0.06f * bias) +
			breath * 0.003f;
		hip = rg_v3_add(hip, rg_v3_scale(c->forward, -0.02f));
		arms.wrist[side] = hip;
		arms.grip[side] = 0.70f;
		arms.pole[side] =
			rg_v3_add(arms.pole[side], rg_v3_scale(c->right, lateral * 0.85f));
		arms.pole[side] = rg_v3_add(arms.pole[side], rg_v3_scale(c->forward, -0.55f));
		break;
	}
	case RG_SCI_STANCE_ARMS_FOLDED: {
		/* Both forearms lie across the chest, the top hand on the far biceps and
		   the other tucked under it. The elbows stay at the sides and low. */
		rg_vec3 top = rg_v3_add(shoulders, rg_v3_scale(c->right, -lateral * (0.075f + 0.045f * bias)));
		rg_vec3 under = rg_v3_add(shoulders, rg_v3_scale(c->right, lateral * (0.090f + 0.035f * bias)));

		top = rg_v3_add(top, rg_v3_scale(c->up, -0.215f + breath * 0.004f));
		top = rg_v3_add(top, rg_v3_scale(c->forward, depth + 0.095f));
		under = rg_v3_add(under, rg_v3_scale(c->up, -0.290f + breath * 0.004f));
		under = rg_v3_add(under, rg_v3_scale(c->forward, depth * 0.85f + 0.065f));
		arms.wrist[side] = top;
		arms.wrist[other] = under;
		arms.grip[side] = 0.10f;
		arms.grip[other] = 0.10f;
		arms.pole[side] = rg_v3_add(arms.pole[side], rg_v3_scale(c->right, lateral * 0.60f));
		arms.pole[side] = rg_v3_add(arms.pole[side], rg_v3_scale(c->forward, -0.55f));
		arms.pole[other] = rg_v3_add(arms.pole[other], rg_v3_scale(c->right, -lateral * 0.60f));
		arms.pole[other] = rg_v3_add(arms.pole[other], rg_v3_scale(c->forward, -0.55f));
		break;
	}
	case RG_SCI_STANCE_HOLDING_INSTRUMENT: {
		/* One hand up in front with the fist closed round a tool: low and close
		   reads as a sample case, high and forward as a reader held up to be
		   looked at. At the top of the bias the other hand comes up to steady it,
		   so the two-handed readers and the one-handed ones are different people.
		   The raised elbow is what carries the silhouette from any angle. */
		rg_vec3 hold = rg_v3_add(shoulders, rg_v3_scale(c->forward, depth + 0.14f + 0.10f * bias));

		hold = rg_v3_add(hold, rg_v3_scale(c->right, lateral * (0.045f + 0.045f * bias)));
		hold = rg_v3_add(hold, rg_v3_scale(c->up, -0.100f + 0.240f * bias + breath * 0.004f));
		arms.wrist[side] = hold;
		arms.grip[side] = 0.88f;
		/* The elbow hangs low and forward so the forearm comes up in front of the
		   chest: a raised hand reads as holding something, an elbow out to the side
		   reads as a wave. */
		arms.pole[side] = rg_v3_add(arms.pole[side], rg_v3_scale(c->forward, 0.30f));
		arms.pole[side] = rg_v3_add(arms.pole[side], rg_v3_scale(c->up, -0.55f));
		if (bias > 0.55f) {
			rg_vec3 steady = rg_v3_add(hold, rg_v3_scale(c->right, -lateral * 0.115f));
			steady = rg_v3_add(steady, rg_v3_scale(c->up, -0.045f));
			steady = rg_v3_add(steady, rg_v3_scale(c->forward, -0.055f));
			arms.wrist[other] = steady;
			arms.grip[other] = 0.62f;
			arms.pole[other] =
				rg_v3_add(arms.pole[other], rg_v3_scale(c->forward, 0.30f));
			arms.pole[other] = rg_v3_add(arms.pole[other], rg_v3_scale(c->up, -0.55f));
		}
		break;
	}
	default: {
		/* Hands clasped at the small of the back, shoulders drawn back with them:
		   the one stance that makes a chest read wider than the shoulders. */
		rg_vec3 back = rg_v3_add(c->pelvis, rg_v3_scale(c->forward, -(depth * 0.5f + 0.06f + 0.03f * bias)));

		back.y = c->pelvis.y + (shoulders.y - c->pelvis.y) * (0.30f + 0.04f * bias) +
			 breath * 0.003f;
		arms.wrist[0] = rg_v3_add(back, rg_v3_scale(c->right, 0.055f));
		arms.wrist[1] = rg_v3_add(back, rg_v3_scale(c->right, -0.055f));
		arms.grip[0] = 0.55f;
		arms.grip[1] = 0.55f;
		arms.pole[0] = rg_v3_add(arms.pole[0], rg_v3_scale(c->right, 0.55f));
		arms.pole[0] = rg_v3_add(arms.pole[0], rg_v3_scale(c->forward, -0.45f));
		arms.pole[1] = rg_v3_add(arms.pole[1], rg_v3_scale(c->right, -0.55f));
		arms.pole[1] = rg_v3_add(arms.pole[1], rg_v3_scale(c->forward, -0.45f));
		break;
	}
	}

	arms_solve(c, &arms);
}

/* The shoulders carry the stance as much as the arms do: a person with their arms
 * folded rounds forward over them, one with their hands behind their back opens
 * the chest, and the working shoulder of a raised hand comes with it. */
static float stance_shoulder_forward(const rg_sci_anim_state *state)
{
	switch (state->stance % RG_SCI_STANCE_COUNT) {
	case RG_SCI_STANCE_ARMS_FOLDED:
		return 0.06f;
	case RG_SCI_STANCE_HANDS_BEHIND_BACK:
		return -0.05f;
	case RG_SCI_STANCE_HOLDING_INSTRUMENT:
		return 0.03f;
	default:
		return 0.0f;
	}
}

static float stance_shoulder_skew(const rg_sci_anim_state *state)
{
	float skew = state->shoulder_roll * 0.030f;

	if (state->stance % RG_SCI_STANCE_COUNT == RG_SCI_STANCE_HOLDING_INSTRUMENT) {
		skew += (state->stance_side & 1u) ? -0.025f : 0.025f;
	}
	return skew;
}


/* --- idle ---------------------------------------------------------------- */

static void pose_idle(anim_ctx *c)
{
	const rg_sci_anim_state *state = c->state;
	const rg_sci_appearance *look = c->look;
	float breath = sinf(RG_TAU * state->breath_phase);
	float sway = sinf(RG_TAU * state->sway_phase);
	float stand = (look->weight_shift - 0.5f) * 2.0f;
	float shift = rg_clamp_f(sway * 0.65f + stand * 0.35f, -1.0f, 1.0f);
	/* A couple of centimetres of standing knee bend keeps the legs short enough that
	   the weight shift never has to drag a planted foot: a straight leg has no slack
	   to give when the pelvis sways over it. */
	float crouch = 0.042f + look->knee_bend * 0.08f;
	spine_pose spine;
	float height;

	spine.pelvis_pitch = 0.0f;
	spine.pelvis_roll = shift * (0.035f + look->hip_tilt * 0.03f);
	spine.pelvis_yaw = shift * 0.03f;
	spine.low = look->stoop * 0.16f - breath * 0.004f;
	spine.mid = look->stoop * 0.10f + breath * 0.006f;
	spine.high = look->stoop * 0.06f - breath * 0.012f;
	spine.side = -shift * 0.035f;
	spine.neck_pitch = look->head_forward * 0.16f - c->state->head_pitch * 0.25f;
	spine.neck_yaw = c->state->head_yaw * 0.22f;
	spine.head_pitch = c->state->head_pitch;
	spine.head_yaw = c->state->head_yaw;
	spine.clavicle_lift = breath * 0.022f + 0.010f;
	spine.clavicle_forward = look->shoulder_roll * 0.18f + breath * 0.006f +
				 stance_shoulder_forward(state);
	spine.clavicle_skew = stance_shoulder_skew(state);

	height = c->ground_y + c->rig.pelvis_height * (1.0f - crouch) - 0.006f * (1.0f + breath);
	c->pelvis = rg_v3_add(c->state->position, rg_v3_scale(c->right, shift * 0.036f));
	c->pelvis.y = height;
	c->pose->root_position =
		rg_v3_sub(c->pelvis, c->skeleton->bones[RG_SCI_BONE_PELVIS].rest.position);

	spine_apply(c, &spine);

	legs_solve(c, 1.0f, 0.02f, 0.04f);
	stance_targets(c);
}

/* --- gait ---------------------------------------------------------------- */

static void pose_gait(anim_ctx *c, uint32_t mode)
{
	const rg_sci_anim_state *state = c->state;
	const rg_sci_appearance *look = c->look;
	bool run = mode == RG_SCI_ANIM_RUN;
	float duty = run ? RUN_DUTY : WALK_DUTY;
	float cycle = RG_TAU * state->phase;
	float swing = state->arm_swing;
	float amp = (run ? 0.85f : 0.45f) * swing;
	float lead = -cosf(cycle);
	float hip_yaw = lead * (run ? 0.11f : 0.07f);
	float lean = state->lean;
	float bob = state->bob;
	spine_pose spine;
	arm_pose arms;
	float height;
	uint32_t side;

	spine.pelvis_pitch = lean * 0.15f;
	spine.pelvis_roll = -sinf(cycle) * (run ? 0.055f : 0.030f);
	spine.pelvis_yaw = hip_yaw;
	spine.low = lean * 0.30f + look->stoop * 0.10f;
	spine.mid = lean * 0.34f - hip_yaw * 0.55f;
	spine.high = lean * 0.36f - hip_yaw * 0.45f;
	spine.side = sinf(cycle) * (run ? 0.03f : 0.018f);
	spine.neck_pitch = lean * -0.25f + look->head_forward * 0.10f;
	spine.neck_yaw = state->head_yaw * 0.22f;
	spine.head_pitch = state->head_pitch - lean * 0.35f;
	spine.head_yaw = state->head_yaw;
	spine.clavicle_lift = 0.012f;
	spine.clavicle_forward = look->shoulder_roll * 0.12f + hip_yaw * 0.35f;
	spine.clavicle_skew = state->shoulder_roll * 0.020f;

	height = c->ground_y + c->rig.pelvis_height * (1.0f - state->crouch * 0.12f) - GAIT_CROUCH +
		 bob;
	c->pelvis = rg_v3_add(c->state->position, rg_v3_scale(c->right, sinf(cycle) * 0.02f));
	c->pelvis.y = height;

	/* The pelvis is the rig's root, so its height is decided by how far the planted
	   foot is from the hip: no pose may ask for a leg longer than it is. */
	{
		float limit = 1e9f;

		for (side = 0; side < 2; side++) {
			rg_vec3 ankle = ankle_of(c, side);
			rg_vec3 hip = rg_v3_add(c->pelvis, rg_v3_scale(c->right, (side == 0 ? 1.0f : -1.0f) *
										       c->rig.hip_half));
			float span = rg_v3_length_sq(flat(rg_v3_sub(ankle, hip)));
			float reach = c->rig.leg * 0.972f;
			float room = sqrtf(rg_max_f(0.0f, reach * reach - span));

			limit = rg_min_f(limit, ankle.y + room);
		}
		c->pelvis.y = rg_min_f(c->pelvis.y, limit);
	}

	c->pose->root_position =
		rg_v3_sub(c->pelvis, c->skeleton->bones[RG_SCI_BONE_PELVIS].rest.position);

	spine_apply(c, &spine);
	legs_solve(c, duty, run ? 0.16f : 0.12f, run ? 0.55f : 0.42f);

	for (side = 0; side < 2; side++) {
		float lateral = side == 0 ? 1.0f : -1.0f;
		float phase_swing = side == 0 ? -cosf(cycle) : cosf(cycle);
		/* The same personal elbow carries into the walk: a person whose arms
		   hang folded swings them folded. */
		float bend = (run ? 0.62f : 0.90f) + 0.08f * (state->elbow_flex - 0.5f);
		rg_vec3 dir;

		dir = rg_v3_add(rg_v3_scale(c->up, -cosf(phase_swing * amp)),
				rg_v3_scale(c->forward, sinf(phase_swing * amp)));
		dir = rg_v3_add(dir, rg_v3_scale(c->right, lateral * (0.16f + look->shoulder_roll * 0.06f)));
		dir = rg_v3_normalize(dir);

		arms.wrist[side] =
			rg_v3_add(shoulder_position(c, side), rg_v3_scale(dir, c->rig.arm * bend));
		arms.pole[side] = rg_v3_add(shoulder_position(c, side),
					    rg_v3_add(rg_v3_scale(c->right, lateral * 0.55f),
						      rg_v3_scale(c->forward, -0.30f)));
	}
	arms.grip[0] = run ? 0.55f : 0.28f;
	arms.grip[1] = arms.grip[0];
	arms_solve(c, &arms);
}

/* --- work ---------------------------------------------------------------- */

static void pose_work(anim_ctx *c)
{
	const rg_sci_anim_state *state = c->state;
	const rg_sci_appearance *look = c->look;
	uint32_t style = c->in->work_style & 3u;
	/* Which hand does the work follows the loop, not the rig: the roles that carry a
	   tool in their right hand get style 0 and 2, the ones that write get 1 and 3. */
	uint32_t lead = (style & 1u) ? 0u : 1u;
	float raise = c->state->work_lean;
	float stage = state->work_phase;
	float repeat = 0.0f;
	spine_pose spine;
	arm_pose arms;
	rg_vec3 station;
	rg_vec3 lift_amount;
	float height;

	/* The loop: lean in, reach, do the small action, straighten, look down. */
	if (stage > 0.40f && stage < 0.80f) {
		float u = (stage - 0.40f) / 0.40f;
		repeat = sinf(RG_TAU * 3.0f * u);
	}

	spine.pelvis_pitch = 0.0f;
	spine.pelvis_roll = 0.0f;
	spine.pelvis_yaw = 0.0f;
	spine.low = look->stoop * 0.14f + raise * 0.16f;
	spine.mid = look->stoop * 0.10f + raise * 0.20f;
	spine.high = look->stoop * 0.06f + raise * 0.16f;
	spine.side = 0.0f;
	spine.neck_pitch = look->head_forward * 0.12f + raise * 0.42f;
	spine.neck_yaw = state->head_yaw * 0.18f;
	spine.head_pitch = state->head_pitch - raise * 0.55f;
	spine.head_yaw = state->head_yaw;
	spine.clavicle_lift = 0.010f;
	spine.clavicle_forward = look->shoulder_roll * 0.16f + raise * 0.10f;
	spine.clavicle_skew = state->shoulder_roll * 0.020f;

	height = c->ground_y + c->rig.pelvis_height * (1.0f - 0.06f - raise * 0.05f);
	c->pelvis = rg_v3(c->state->position.x, height, c->state->position.z);
	c->pose->root_position =
		rg_v3_sub(c->pelvis, c->skeleton->bones[RG_SCI_BONE_PELVIS].rest.position);

	spine_apply(c, &spine);
	legs_solve(c, 1.0f, 0.02f, 0.04f);

	/* The station sits in front at bench height, so reaching for it is what pulls
	   the person forward over their feet. */
	station = rg_v3_add(c->state->position, rg_v3_scale(c->forward, 0.34f + 0.10f * raise));
	station.y = c->ground_y + 0.92f;
	lift_amount = rg_v3(0.0f, 0.0f, 0.0f);

	switch (style) {
	case 0: /* tap: a short vertical knock */
		lift_amount = rg_v3_scale(c->up, 0.035f * repeat * raise);
		break;
	case 1: /* scan: sweep the tool across the sample */
		lift_amount = rg_v3_scale(c->right, 0.055f * repeat * raise);
		break;
	case 2: /* adjust: a small circular turn of the wrist */
		lift_amount = rg_v3_add(rg_v3_scale(c->right, 0.025f * repeat * raise),
					rg_v3_scale(c->up, 0.020f * cosf(RG_TAU * 3.0f * stage) * raise));
		break;
	default: /* lift: both hands raise the tray a few centimetres */
		lift_amount = rg_v3_scale(c->up, 0.05f * raise);
		break;
	}

	for (uint32_t i = 0; i < 2; i++) {
		float lateral = i == 0 ? 1.0f : -1.0f;
		float reach_out = i == lead ? 0.0f : 0.06f;
		rg_vec3 target = rg_v3_add(station, lift_amount);
		target = rg_v3_add(target, rg_v3_scale(c->right, lateral * (0.02f + reach_out)));
		if (style == 3) {
			target = rg_v3_add(target, rg_v3_scale(c->right, lateral * 0.12f));
		}
		arms.wrist[i] = rg_v3_lerp(relaxed_wrist(c, i), target, 0.35f + 0.65f * raise);
		arms.pole[i] = rg_v3_add(shoulder_position(c, i),
					rg_v3_add(rg_v3_scale(c->right, lateral * 0.7f),
						  rg_v3_scale(c->up, -0.25f)));
	}
	arms.grip[0] = 0.75f;
	arms.grip[1] = 0.75f;
	arms_solve(c, &arms);
}

/* --- hit ----------------------------------------------------------------- */

/* An additive flinch over whatever the body was doing: the torso is pushed along
 * the impact, the head snaps after it, the arms come up to shield and one knee
 * gives. Severity and the decay both scale the whole layer. */
static void hit_layer(anim_ctx *c)
{
	const rg_sci_anim_state *state = c->state;
	float weight = state->hit_severity * rg_clamp01(state->hit_time / 0.05f);
	rg_vec3 push = flat(state->hit_dir);
	float along;
	float across;
	uint32_t give;
	rg_quat delta;

	if (weight <= 0.002f) {
		return;
	}
	if (rg_v3_length_sq(push) < 1e-6f) {
		push = c->forward;
	}
	push = rg_v3_normalize(push);
	along = rg_v3_dot(push, c->forward);
	across = rg_v3_dot(push, c->right);

	/* Spine recoils away from the blow: the pelvis is driven forward by the hit and
	   the chest lags behind it. */
	delta = rg_quat_yaw_pitch_roll(across * 0.10f * weight, -along * 0.16f * weight,
				       across * 0.06f * weight);
	bone_bend(c, RG_SCI_BONE_PELVIS, delta);
	bone_bend(c, RG_SCI_BONE_SPINE_LOW,
		  rg_quat_yaw_pitch_roll(across * 0.16f * weight, -along * 0.30f * weight, 0.0f));
	bone_bend(c, RG_SCI_BONE_SPINE_MID,
		  rg_quat_yaw_pitch_roll(across * 0.22f * weight, -along * 0.26f * weight, 0.0f));
	bone_bend(c, RG_SCI_BONE_SPINE_HIGH,
		  rg_quat_yaw_pitch_roll(across * 0.20f * weight, -along * 0.16f * weight, 0.0f));

	/* The head snaps toward the impact before the neck can catch up. */
	bone_bend(c, RG_SCI_BONE_NECK, rg_quat_yaw_pitch_roll(across * 0.30f * weight, 0.22f * weight, 0.0f));
	bone_bend(c, RG_SCI_BONE_HEAD, rg_quat_yaw_pitch_roll(across * 0.45f * weight, 0.30f * weight, 0.0f));

	/* Arms up to shield the face, elbows folding in. */
	bone_bend(c, RG_SCI_BONE_UPPERARM_L,
		  rg_quat_yaw_pitch_roll(0.0f, -0.85f * weight, -0.30f * weight));
	bone_bend(c, RG_SCI_BONE_UPPERARM_R,
		  rg_quat_yaw_pitch_roll(0.0f, -0.85f * weight, 0.30f * weight));
	bone_bend(c, RG_SCI_BONE_FOREARM_L, rg_quat_yaw_pitch_roll(0.0f, -0.9f * weight, 0.0f));
	bone_bend(c, RG_SCI_BONE_FOREARM_R, rg_quat_yaw_pitch_roll(0.0f, -0.9f * weight, 0.0f));

	/* The knee on the side the blow came from buckles. */
	give = across > 0.0f ? RG_SCI_BONE_SHIN_L : RG_SCI_BONE_SHIN_R;
	bone_bend(c, give, rg_quat_yaw_pitch_roll(0.0f, 0.38f * weight, 0.0f));

	/* Stagger: the whole body gives a little ground where it was pushed, and keeps
	   giving it after the flinch itself has snapped back. */
	c->pose->root_position = rg_v3_add(
		c->pose->root_position,
		rg_v3_add(rg_v3_scale(push, 0.05f * weight + 0.07f * state->stagger),
			  rg_v3_scale(c->right, state->stagger * 0.07f * rg_sign_f(across))));
	world_refresh(c);
}

/* --- death --------------------------------------------------------------- */

/* Lifts the whole body by however far its worst joint or bone tip is under the
 * ground. Only the collapse needs it, and only because a floor is unforgiving: a
 * body that ends a centimetre low is a bug you can see from orbit. */
static void ground_guard(anim_ctx *c)
{
	float lowest = 1e9f;
	uint32_t bone;

	world_refresh(c);
	for (bone = 0; bone < c->skeleton->count; bone++) {
		rg_vec3 point = c->world[bone].position;
		rg_vec3 tip = rg_v3_add(point, rg_v3_scale(rg_quat_rotate_vec3(c->world[bone].rotation,
									       rg_v3(0.0f, -1.0f, 0.0f)),
							   c->skeleton->bones[bone].length));

		lowest = rg_min_f(lowest, point.y - ground_at(c->ground, point.x, point.z));
		lowest = rg_min_f(lowest, tip.y - ground_at(c->ground, tip.x, tip.z));
	}
	if (lowest < 0.0f) {
		c->pose->root_position.y -= lowest;
		world_refresh(c);
	}
}

/* The collapse, from whatever the body was doing to flat on the ground in 1.1 s:
 * knees fold, the pelvis drops, the torso tips about the axis perpendicular to the
 * fall, and every limb is solved onto the floor rather than lerped there, so nothing
 * ends up inside the ground. */
static void pose_collapse(anim_ctx *c, float t)
{
	const rg_sci_anim_state *state = c->state;
	rg_vec3 fall = flat(state->fall_dir);
	rg_vec3 tip_axis;
	rg_vec3 sprawl[2];
	rg_vec3 fold[2];
	float fold_w = ease01(t / 0.52f);
	float lay = ease01((t - 0.10f) / 0.72f);
	float sag = ease01((t - 0.80f) / 0.20f);
	float stand = c->ground_y + c->rig.pelvis_height * 0.96f;
	float floor_hip = c->ground_y + 0.095f;
	spine_pose spine;
	uint32_t side;

	if (rg_v3_length_sq(fall) < 1e-6f) {
		fall = c->forward;
	}
	fall = rg_v3_normalize(fall);
	tip_axis = rg_v3_normalize(rg_v3_cross(c->up, fall));

	c->pelvis = rg_v3_add(c->state->position, rg_v3_scale(fall, -0.06f));
	c->pelvis.y = rg_lerp_f(stand, floor_hip, lay);
	c->pose->root_position =
		rg_v3_sub(c->pelvis, c->skeleton->bones[RG_SCI_BONE_PELVIS].rest.position);
	world_refresh(c);

	/* The spine folds forward as the knees go, then straightens out along the floor
	   so the chest and head finish resting on it. */
	spine.pelvis_pitch = 0.0f;
	spine.pelvis_roll = 0.0f;
	spine.pelvis_yaw = 0.0f;
	spine.low = fold_w * 0.5f - lay * 0.5f + sag * 0.05f;
	spine.mid = fold_w * 0.4f - lay * 0.4f + sag * 0.04f;
	spine.high = fold_w * 0.3f - lay * 0.3f + sag * 0.03f;
	spine.side = fold_w * 0.10f * rg_sign_f(rg_v3_dot(fall, c->right));
	spine.neck_pitch = -fold_w * 0.25f - lay * 0.10f;
	spine.neck_yaw = 0.0f;
	spine.head_pitch = -lay * 0.30f;
	spine.head_yaw = 0.0f;
	spine.clavicle_lift = 0.0f;
	spine.clavicle_forward = 0.0f;
	spine.clavicle_skew = 0.0f;
	spine_apply(c, &spine);

	/* The whole body tips about the horizontal axis across the fall, after the spine
	   has been posed, so the fold and the tip compose instead of replacing one
	   another. The rotation is spread from the pelvis up the spine because no single
	   joint may carry it: the pelvis is limited to 20 degrees, and a body that only
	   dipped its hip would kneel in the air instead of lying down. */
	{
		static const uint32_t chain[5] = { RG_SCI_BONE_PELVIS, RG_SCI_BONE_SPINE_LOW,
						   RG_SCI_BONE_SPINE_MID, RG_SCI_BONE_SPINE_HIGH,
						   RG_SCI_BONE_NECK };
		float remaining = lay * 1.90f;
		uint32_t link;

		for (link = 0; link < 5 && remaining > 1e-4f; link++) {
			float limit = c->skeleton->bones[chain[link]].limit_swing;
			float take;

			if (limit <= 0.0f) {
				limit = RG_PI;
			}
			limit *= 0.96f;
			take = rg_min_f(remaining, limit);
			bone_bend(c, chain[link], rg_quat_axis_angle(tip_axis, take));
			remaining -= take;
		}
	}

	for (side = 0; side < 2; side++) {
		float lateral = side == 0 ? 1.0f : -1.0f;
		rg_vec3 stand_foot = ankle_of(c, side);
		rg_vec3 pole = rg_v3_add(c->forward, rg_v3_scale(c->right, lateral * 0.3f));

		fold[side] = rg_v3_add(c->pelvis, rg_v3_scale(fall, -c->rig.leg * 0.30f));
		fold[side] = rg_v3_add(fold[side], rg_v3_scale(c->right, lateral * 0.14f));
		fold[side].y = c->ground_y + c->rig.ankle_height + 0.06f;

		sprawl[side] = rg_v3_add(c->pelvis, rg_v3_scale(fall, -c->rig.leg * 0.62f));
		sprawl[side] = rg_v3_add(sprawl[side], rg_v3_scale(c->right, lateral * 0.17f));
		sprawl[side].y = c->ground_y + c->rig.ankle_height + 0.02f;

		{
			rg_vec3 target = rg_v3_lerp(stand_foot, fold[side], fold_w);
			uint32_t thigh = side == 0 ? RG_SCI_BONE_THIGH_L : RG_SCI_BONE_THIGH_R;
			uint32_t shin = side == 0 ? RG_SCI_BONE_SHIN_L : RG_SCI_BONE_SHIN_R;
			uint32_t foot = side == 0 ? RG_SCI_BONE_FOOT_L : RG_SCI_BONE_FOOT_R;

			target = rg_v3_lerp(target, sprawl[side], lay);
			limb_solve(c, thigh, shin, target, pole);

			/* A body on the floor has its feet turned down out of the ankle and
			   trailing behind it, so the toes stay on the ground rather than under
			   it. */
			bone_aim(c, foot, rg_v3_add(rg_v3_scale(fall, -0.92f), rg_v3_scale(c->up, 0.14f)));
			bone_aim(c, side == 0 ? RG_SCI_BONE_TOE_L : RG_SCI_BONE_TOE_R,
				 rg_v3_add(rg_v3_scale(fall, -0.95f), rg_v3_scale(c->up, 0.10f)));
		}
	}

	/* Arms follow the torso rather than being driven onto world targets: a shoulder
	   that may only swing half a radian cannot reach the floor from a chest lying
	   down, and asking it to would clamp the arm into the ground. Aiming along the
	   body keeps the whole arm above the floor whatever the chest does. */
	for (side = 0; side < 2; side++) {
		float lateral = side == 0 ? 1.0f : -1.0f;
		uint32_t upper = side == 0 ? RG_SCI_BONE_UPPERARM_L : RG_SCI_BONE_UPPERARM_R;
		uint32_t lower = side == 0 ? RG_SCI_BONE_FOREARM_L : RG_SCI_BONE_FOREARM_R;
		uint32_t hand = side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R;
		rg_vec3 along = rg_v3_add(rg_v3_scale(fall, -0.92f),
					  rg_v3_scale(c->right, lateral * (0.30f + 0.20f * lay)));
		rg_vec3 settle = rg_v3_add(along, rg_v3_scale(c->up, -0.10f * lay));

		bone_aim(c, upper, rg_v3_lerp(rg_v3_scale(c->up, -1.0f), along, lay));
		bone_aim(c, lower, rg_v3_lerp(rg_v3_scale(c->up, -1.0f), settle, fold_w * lay));
		bone_aim(c, hand, rg_v3_lerp(rg_v3_scale(c->up, -1.0f), settle, lay));
		hand_curl(c, side, 0.12f + 0.25f * sag);
	}

	ground_guard(c);
}

/* --- public -------------------------------------------------------------- */

void rg_sci_anim_reset(rg_sci_anim_state *state, const rg_sci_genome *genome)
{
	if (!state) {
		return;
	}
	*state = (rg_sci_anim_state){ 0 };
	state->mode = RG_SCI_ANIM_IDLE;
	state->hit_time = 1e3f;
	state->death_time = 0.0f;
	state->fall_dir = rg_v3(0.0f, 0.0f, -1.0f);
	state->hit_dir = rg_v3(0.0f, 0.0f, -1.0f);

	if (genome) {
		const idle_rhythm *rhythm;

		state->breath_phase = rg_sci_genome_hash01(genome, 0x21u, 0);
		state->scan_phase = rg_sci_genome_hash01(genome, 0x22u, 0);
		state->sway_phase = rg_sci_genome_hash01(genome, 0x23u, 0);
		state->tell_phase = rg_sci_genome_hash01(genome, 0x24u, 0);
		state->work_phase = rg_sci_genome_hash01(genome, 0x26u, 0);
		state->tell = (uint32_t)(rg_sci_genome_hash01(genome, 0x25u, 1) * (float)TELL_COUNT);
		if (state->tell >= TELL_COUNT) {
			state->tell = TELL_COUNT - 1u;
		}
		/* Starting mid-stride keeps eight people from stepping in unison. */
		state->phase = rg_sci_genome_hash01(genome, 0x27u, 0);

		/* How this person stands. The slot shifts where in the cycle a draw lands,
		   so neighbours in a roster are never the same stance by accident: eight
		   people in a line cover all five, which is what makes the row read as a
		   row of individuals rather than eight copies of one pose. */
		{
			uint32_t stance =
				(uint32_t)(rg_sci_genome_hash01(genome, 0x2Au, 0) * (float)RG_SCI_STANCE_COUNT);

			if (stance >= RG_SCI_STANCE_COUNT) {
				stance = RG_SCI_STANCE_COUNT - 1u;
			}
			state->stance = (stance + genome->slot) % RG_SCI_STANCE_COUNT;
		}
		state->stance_side = rg_sci_genome_hash01(genome, 0x2Bu, 0) > 0.5f ? 0u : 1u;
		state->stance_bias = rg_sci_genome_hash01(genome, 0x2Cu, 0);
		state->elbow_flex = rg_sci_genome_hash01(genome, 0x2Du, 0);
		state->shoulder_roll = rg_sci_genome_hash01(genome, 0x2Eu, 0) * 2.0f - 1.0f;
		rhythm = &rhythms[state->tell % TELL_COUNT];
		state->stance_width = rhythm->stance_width * (0.85f + 0.70f *
							      rg_sci_genome_hash01(genome, 0x2Fu, 0));
	}
}

void rg_sci_anim_hit(rg_sci_anim_state *state, rg_vec3 world_direction, float severity)
{
	rg_vec3 push;

	if (!state || state->mode == RG_SCI_ANIM_DEATH) {
		return;
	}
	severity = rg_clamp01(severity);
	push = flat(world_direction);
	if (rg_v3_length_sq(push) < 1e-6f) {
		push = rg_v3(0.0f, 0.0f, -1.0f);
	}
	push = rg_v3_normalize(push);

	state->hit_dir = push;
	state->hit_severity = severity;
	state->hit_time = 0.0f;

	/* The stagger is a shove the body gives way to: strongest when the hit comes from
	   the side, but a head-on blow still rocks them back. It decays on its own. */
	{
		float across = fabsf(rg_v3_dot(push, rg_v3(cosf(state->yaw), 0.0f, -sinf(state->yaw))));

		state->stagger = severity * (0.40f + 0.60f * across);
	}

	if (severity > HIT_DEATH_SEVERITY) {
		state->mode = RG_SCI_ANIM_DEATH;
		state->death_time = 0.0f;
		state->death_settle = 0.0f;
		state->fall_dir = push;
		state->mode_time = 0.0f;
		return;
	}
	if (state->mode != RG_SCI_ANIM_HIT) {
		state->mode = RG_SCI_ANIM_HIT;
		state->mode_time = 0.0f;
	}
}

void rg_sci_anim_update(rg_sci_anim_state *state, const rg_sci_anim_input *in, float dt)
{
	const idle_rhythm *rhythm;
	rg_vec3 moved;
	float distance;
	float stride;
	float duty;
	uint32_t wanted;

	if (!state || !in) {
		return;
	}
	if (!(dt > 0.0f)) {
		return;
	}
	if (dt > 0.1f) {
		dt = 0.1f;
	}
	rhythm = &rhythms[state->tell % TELL_COUNT];
	/* A state built without a reset still has to stand on two feet, not one. */
	if (!(state->stance_width > 0.0f)) {
		state->stance_width = rhythm->stance_width;
	}

	moved = flat(rg_v3_sub(in->position, state->position));
	distance = rg_v3_length(moved);

	/* A state that has never been updated has its feet at the origin; put them under
	   the body before the first step decides anything. */
	if (state->foot_prev_l.x == 0.0f && state->foot_prev_l.y == 0.0f && state->foot_prev_l.z == 0.0f &&
	    state->foot_prev_r.x == 0.0f && state->foot_prev_r.y == 0.0f && state->foot_prev_r.z == 0.0f) {
		float lateral = state->stance_width;

		state->foot_prev_l = rg_v3(in->position.x + cosf(state->yaw) * lateral, 0.0f,
					   in->position.z - sinf(state->yaw) * lateral);
		state->foot_prev_r = rg_v3(in->position.x - cosf(state->yaw) * lateral, 0.0f,
					   in->position.z + sinf(state->yaw) * lateral);
		state->foot_l = state->foot_prev_l;
		state->foot_r = state->foot_prev_r;
		/* Left unplanted so the first stance places the anchor where the stride says
		   the foot already is: a spawned body has no history to be continuous with. */
		state->planted_l = false;
		state->planted_r = false;
	}

	state->position = in->position;
	state->time += dt;
	state->mode_time += dt;
	state->hit_time += dt;
	state->stagger = approach(state->stagger, 0.0f, 1.2f, dt);

	/* The flinch fades on the same 0.55 s window the pose uses, so the HUD and the
	   body never disagree about whether the person is still reeling. */
	if (state->hit_time < HIT_DURATION) {
		state->hit_severity *= rg_clamp01(1.0f - state->hit_time / HIT_DURATION) /
				       rg_max_f(rg_clamp01(1.0f - (state->hit_time - dt) / HIT_DURATION), 1e-3f);
	} else {
		state->hit_severity = 0.0f;
	}

	state->speed = approach(state->speed, rg_max_f(in->velocity, 0.0f), 6.0f, dt);

	{
		float turn = angle_wrap(in->yaw - state->yaw);
		float limited = rg_move_toward(0.0f, turn, 7.0f * dt);

		state->yaw = angle_wrap(state->yaw + limited);
		state->yaw_rate = limited / dt;
	}

	/* Death ends everything else: the body only settles from here on. */
	if (state->mode == RG_SCI_ANIM_DEATH) {
		state->death_time = rg_min_f(1.0f, state->death_time + dt / DEATH_DURATION);
		if (state->death_time > 0.9f) {
			state->death_settle = rg_clamp01(state->death_settle + dt);
		}
		state->speed = approach(state->speed, 0.0f, 6.0f, dt);
		return;
	}

	wanted = in->wanted;
	if (wanted >= RG_SCI_ANIM_COUNT || wanted == RG_SCI_ANIM_HIT) {
		wanted = RG_SCI_ANIM_IDLE;
	}
	if (wanted == RG_SCI_ANIM_DEATH) {
		state->mode = RG_SCI_ANIM_DEATH;
		state->mode_time = 0.0f;
		state->death_time = 0.0f;
		state->fall_dir = flat(in->look_at);
		if (rg_v3_length_sq(rg_v3_sub(state->fall_dir, state->position)) < 1e-4f) {
			state->fall_dir = rg_v3(0.0f, 0.0f, -1.0f);
		}
		state->fall_dir = rg_v3_normalize(
			rg_v3_add(rg_v3_scale(rg_v3_normalize(flat(
					   rg_v3_sub(in->look_at, state->position))), 1.0f),
				  rg_v3_scale(rg_v3(cosf(state->yaw + RG_HALF_PI), 0.0f,
						    -sinf(state->yaw + RG_HALF_PI)),
					      in->death_roll)));
		return;
	}

	/* A flinch is reported as its own mode so the HUD can see it, but the body keeps
	   walking underneath: the pose layer stacks the flinch on whatever wanted says. */
	{
		uint32_t shown = (state->hit_time < HIT_DURATION && state->hit_severity > 0.01f)
					 ? RG_SCI_ANIM_HIT
					 : wanted;

		if (shown != state->mode) {
			state->mode = shown;
			state->mode_time = 0.0f;
		}
	}

	stride = (wanted == RG_SCI_ANIM_RUN) ? RUN_STRIDE : WALK_STRIDE;
	duty = (wanted == RG_SCI_ANIM_RUN) ? RUN_DUTY : WALK_DUTY;

	if (distance > 0.75f) {
		/* A teleport is not a step: replant both feet under the new position. */
		state->phase = 0.0f;
		state->foot_prev_l = rg_v3(in->position.x + cosf(state->yaw) * state->stance_width, 0.0f,
					   in->position.z - sinf(state->yaw) * state->stance_width);
		state->foot_prev_r = rg_v3(in->position.x - cosf(state->yaw) * state->stance_width, 0.0f,
					   in->position.z + sinf(state->yaw) * state->stance_width);
		state->foot_l = state->foot_prev_l;
		state->foot_r = state->foot_prev_r;
		state->planted_l = false;
		state->planted_r = false;
	} else {
		state->phase = wrap01(state->phase + distance / stride);
	}

	/* Feet. The stance anchor is a world point and the phase does not touch it while
	   the foot is down, which is the whole no-skate guarantee. */
	{
		rg_vec3 forward = rg_v3(-sinf(state->yaw), 0.0f, -cosf(state->yaw));
		rg_vec3 right = rg_v3(cosf(state->yaw), 0.0f, -sinf(state->yaw));
		uint32_t side;

		for (side = 0; side < 2; side++) {
			rg_vec3 *prev = side == 0 ? &state->foot_prev_l : &state->foot_prev_r;
			rg_vec3 *target = side == 0 ? &state->foot_l : &state->foot_r;
			bool *planted = side == 0 ? &state->planted_l : &state->planted_r;
			float *lift = side == 0 ? &state->foot_lift_l : &state->foot_lift_r;
			float lateral = side == 0 ? 1.0f : -1.0f;
			float p = side == 0 ? state->phase : wrap01(state->phase + 0.5f);
			float swing = state->speed / stride;

			if (p < duty) {
				if (!*planted) {
					/* Touchdown: the swing's landing becomes the anchor and stays
					   there, in world space, until the foot lifts again. A stance
					   entered mid-phase - after a spawn or a teleport - is backed up
					   so the foot is where the stride says it should already be,
					   instead of waiting a whole cycle to catch up. */
					float ahead = 0.5f * duty * stride;
					rg_vec3 ideal = rg_v3_add(
						state->position,
						rg_v3_add(rg_v3_scale(forward,
								      ahead - duty * stride *
										      rg_clamp01(p / duty)),
							  rg_v3_scale(right, lateral * state->stance_width)));

					*planted = true;
					*prev = rg_v3_distance(*target, ideal) < 0.06f ? *target : ideal;
				}
				*target = *prev;
				*lift = 0.0f;
			} else {
				float u = rg_clamp01((p - duty) / rg_max_f(1.0f - duty, 0.01f));
				float ahead = 0.5f * duty * stride;
				float remaining = stride * (1.0f - duty) * (1.0f - u);
				rg_vec3 landing = rg_v3_add(
					state->position,
					rg_v3_add(rg_v3_scale(forward, ahead + remaining),
						  rg_v3_scale(right, lateral * state->stance_width)));
				float arc = sinf(RG_PI * ease01(u));

				if (*planted) {
					*planted = false;
				}
				*target = rg_v3_lerp(*prev, landing, ease01(u));
				*lift = arc * (0.075f + 0.10f * rg_clamp01(swing * 2.0f));
			}
		}
	}

	/* Idle rhythm. The scan moves in holds rather than as a sine, because a head that
	   sweeps smoothly reads as a machine. */
	state->breath_phase = wrap01(state->breath_phase + dt / rhythm->breath_period);
	state->scan_phase = wrap01(state->scan_phase + dt / rhythm->scan_period);
	state->sway_phase = wrap01(state->sway_phase + dt / rhythm->sway_period);
	state->tell_phase = wrap01(state->tell_phase + dt / rhythm->tell_period);
	state->work_phase = wrap01(state->work_phase + dt / WORK_PERIOD);

	{
		float scaled = state->scan_phase * (float)SCAN_STEPS;
		uint32_t index = (uint32_t)scaled;

		if (index >= SCAN_STEPS) {
			index = SCAN_STEPS - 1u;
		}
		{
			float u = rg_clamp01(scaled - (float)index);
			float move = ease01(u / 0.16f);
			uint32_t previous = (index + SCAN_STEPS - 1u) % SCAN_STEPS;
			float yaw_target = rg_lerp_f(scan_holds[previous], scan_holds[index], move) * 0.62f;
			float pitch_target =
				rg_lerp_f(scan_pitches[previous], scan_pitches[index], move) * 0.5f;
			float rate = 9.0f;

			if (in->tracking) {
				/* Look-at: measured from the head, clamped well inside the neck's own
				   limits, and driven slowly enough that a target flick does not snap. */
				rg_vec3 eye = rg_v3_add(state->position, rg_v3(0.0f, 1.58f, 0.0f));
				rg_vec3 to = rg_v3_sub(in->look_at, eye);
				rg_vec3 forward = rg_v3(-sinf(state->yaw), 0.0f, -cosf(state->yaw));
				rg_vec3 right = rg_v3(cosf(state->yaw), 0.0f, -sinf(state->yaw));
				float planar = rg_v3_length(flat(to));

				if (planar > 0.05f) {
					yaw_target = rg_clamp_f(
						-atan2f(rg_v3_dot(to, right), rg_v3_dot(to, forward)), -1.15f,
						1.15f);
					pitch_target = rg_clamp_f(atan2f(to.y, planar), -0.6f, 0.6f);
					rate = 4.5f;
				}
			}
			state->head_yaw = approach(state->head_yaw, yaw_target, rate, dt);
			state->head_pitch = approach(state->head_pitch, pitch_target, rate, dt);
		}
	}

	/* Gait-derived channels the pose reads back. */
	{
		float speed01 = rg_clamp01(state->speed / 4.2f);
		float lean_target = 0.0f;

		if (wanted == RG_SCI_ANIM_RUN) {
			lean_target = 0.05f + 0.22f * speed01;
		} else if (wanted == RG_SCI_ANIM_WALK) {
			lean_target = 0.02f + 0.05f * speed01;
		}
		if (state->hit_time < HIT_DURATION) {
			lean_target += 0.10f * state->hit_severity;
		}

		state->lean = approach(state->lean, lean_target, 3.5f, dt);
		state->crouch = approach(state->crouch, wanted == RG_SCI_ANIM_RUN ? 0.45f : 0.0f, 3.0f, dt);
		state->arm_swing = approach(state->arm_swing,
					    (wanted == RG_SCI_ANIM_WALK || wanted == RG_SCI_ANIM_RUN)
						    ? rg_clamp01(state->speed / 1.2f) * rhythm->swing_scale
						    : 0.0f,
					    3.0f, dt);
		state->bob = sinf(RG_TAU * 2.0f * state->phase) * (wanted == RG_SCI_ANIM_RUN ? 0.030f
												     : 0.010f) *
			     rg_clamp01(state->speed / 1.0f);

		{
			float work_target = 0.0f;

			if (wanted == RG_SCI_ANIM_WORK) {
				work_target = window01(state->work_phase, 0.16f, 0.22f);
			}
			state->work_lean = approach(state->work_lean, work_target, 2.2f, dt);
		}
	}
}

void rg_sci_anim_pose(const rg_skeleton *skeleton, const rg_sci_appearance *appearance,
		      const rg_sci_anim_state *state, const rg_sci_anim_input *in,
		      const rg_sci_ground *ground, rg_pose *out_pose)
{
	anim_ctx context;
	anim_ctx *c = &context;
	rg_sci_appearance neutral;
	uint32_t wanted;

	if (!skeleton || !state || !out_pose) {
		return;
	}
	{
		rg_pose rest;

		rg_skeleton_pose_rest(skeleton, &rest);
		*out_pose = rest;
	}
	if (!in) {
		return;
	}

	/* A caller with no appearance still gets a body: the neutral stand-in has to be
	   fully defined, because every pose reads stoop, head_forward, shoulder_roll,
	   knee_bend, hip_tilt and weight_shift off it. */
	memset(&neutral, 0, sizeof(neutral));
	neutral.height = 1.75f;
	neutral.shoulder_width = 0.42f;

	c->skeleton = skeleton;
	c->look = appearance ? appearance : &neutral;
	c->state = state;
	c->in = in;
	c->ground = ground;
	c->pose = out_pose;
	c->up = rg_v3(0.0f, 1.0f, 0.0f);
	c->forward = rg_v3(-sinf(state->yaw), 0.0f, -cosf(state->yaw));
	c->right = rg_v3(cosf(state->yaw), 0.0f, -sinf(state->yaw));
	c->body = rg_quat_axis_angle(c->up, state->yaw);
	c->ground_y = ground_at(ground, state->position.x, state->position.z);
	c->speed01 = rg_clamp01(state->speed / 4.2f);
	c->idle = 1.0f - rg_clamp01(state->speed / IDLE_SPEED);
	c->pelvis = rg_v3(state->position.x, c->ground_y + 0.9f, state->position.z);
	c->hand_from[0] = c->pelvis;
	c->hand_from[1] = c->pelvis;

	c->pose->root_position = rg_v3_sub(c->pelvis, skeleton->bones[RG_SCI_BONE_PELVIS].rest.position);
	rig_measure(c);
	world_refresh(c);

	wanted = in->wanted;
	if (wanted >= RG_SCI_ANIM_COUNT || wanted == RG_SCI_ANIM_HIT || wanted == RG_SCI_ANIM_DEATH) {
		wanted = state->speed > 0.35f ? RG_SCI_ANIM_WALK : RG_SCI_ANIM_IDLE;
	}

	switch (wanted) {
	case RG_SCI_ANIM_WALK:
	case RG_SCI_ANIM_RUN:
		pose_gait(c, wanted);
		break;
	case RG_SCI_ANIM_WORK:
		pose_work(c);
		break;
	default:
		pose_idle(c);
		break;
	}

	c->hand_from[0] = c->world[RG_SCI_BONE_HAND_L].position;
	c->hand_from[1] = c->world[RG_SCI_BONE_HAND_R].position;

	if (state->hit_time < HIT_DURATION && state->hit_severity > 0.01f) {
		c->forward = rg_v3(-sinf(state->yaw), 0.0f, -cosf(state->yaw));
		c->right = rg_v3(cosf(state->yaw), 0.0f, -sinf(state->yaw));
		world_refresh(c);
		hit_layer(c);
	}

	if (state->mode == RG_SCI_ANIM_DEATH) {
		rg_pose fallen;
		rg_pose standing;
		float weight = ease01(state->death_time / 0.22f);
		uint32_t i;

		standing = *c->pose;
		rg_skeleton_pose_rest(skeleton, &fallen);
		c->pose = &fallen;
		pose_collapse(c, state->death_time);
		for (i = 0; i < skeleton->count; i++) {
			fallen.rotation[i] = rg_quat_slerp(standing.rotation[i], fallen.rotation[i], weight);
		}
		fallen.root_position = rg_v3_lerp(standing.root_position, fallen.root_position, weight);
		*out_pose = fallen;
		c->pose = out_pose;
		world_refresh(c);
	}

	rg_skeleton_clamp_pose(skeleton, out_pose);

	/* The clamp can rotate a bone past where the collapse put it, so the floor is
	   checked once more against the pose that is about to be drawn. */
	if (state->mode == RG_SCI_ANIM_DEATH) {
		ground_guard(c);
	}
}

bool rg_sci_anim_is_dead(const rg_sci_anim_state *state)
{
	return state && state->mode == RG_SCI_ANIM_DEATH;
}
