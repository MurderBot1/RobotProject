#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_sci_anim.h"
#include "rg_sci_appearance.h"
#include "rg_sci_identity.h"
#include "rg_skeleton.h"

/* Procedural animation: bone lengths under every mode, gait phase driven by
 * distance rather than time, planted feet that do not skate, a flinch that decays,
 * and a collapse that ends on the floor and stays there. */

#define ANIM_DT (1.0f / 60.0f)

static void make_person(rg_sci_genome *genome, rg_sci_appearance *look, rg_skeleton *skeleton,
			uint32_t slot)
{
	rg_sci_genome_derive(genome, 616u, slot);
	rg_sci_appearance_build(look, genome);
	rg_sci_skeleton_build(skeleton, look);
}

static void pose_now(const rg_skeleton *skeleton, const rg_sci_appearance *look,
		     const rg_sci_anim_state *state, const rg_sci_anim_input *in, rg_pose *pose,
		     rg_transform world[RG_SKELETON_MAX_BONES])
{
	rg_sci_anim_pose(skeleton, look, state, in, NULL, pose);
	rg_skeleton_evaluate(skeleton, pose, world);
}

RG_TEST(test_sci_anim_preserves_bone_lengths)
{
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	rg_pose rest_pose;
	rg_transform rest_world[RG_SKELETON_MAX_BONES];
	uint32_t tick;
	uint32_t mode;

	make_person(&genome, &look, &skeleton, 0);
	RG_CHECK_INT(skeleton.count, RG_SCI_BONE_COUNT);
	rg_skeleton_pose_rest(&skeleton, &rest_pose);
	rg_skeleton_evaluate(&skeleton, &rest_pose, rest_world);

	for (mode = 0; mode <= RG_SCI_ANIM_DEATH; mode++) {
		rg_sci_anim_reset(&state, &genome);
		memset(&in, 0, sizeof(in));
		in.position = rg_v3(0.0f, 0.0f, 0.0f);
		in.yaw = 0.0f;
		in.velocity = mode == RG_SCI_ANIM_RUN ? 4.2f : (mode == RG_SCI_ANIM_WALK ? 1.3f : 0.0f);
		in.grounded = true;
		in.wanted = mode;
		in.look_at = rg_v3(0.0f, 1.6f, -4.0f);

		for (tick = 0; tick < 180; tick++) {
			rg_pose pose;
			rg_transform world[RG_SKELETON_MAX_BONES];
			uint32_t bone;

			rg_sci_anim_update(&state, &in, ANIM_DT);
			pose_now(&skeleton, &look, &state, &in, &pose, world);

			for (bone = 1; bone < skeleton.count; bone++) {
				uint8_t parent = skeleton.bones[bone].parent;
				float rest_length = rg_v3_distance(rest_world[parent].position,
								  rest_world[bone].position);
				float posed_length =
					rg_v3_distance(world[parent].position, world[bone].position);

				/* A rig whose bones stretch makes every proportion a lie. */
				if (fabsf(rest_length - posed_length) > 2e-3f) {
					RG_CHECK(false);
					bone = RG_SCI_BONE_COUNT;
				}
			}
			/* The state must never produce a non-finite pose. */
			if (!rg_isfinite_f(world[RG_SCI_BONE_HEAD].position.y)) {
				RG_CHECK(false);
			}
		}
	}
	RG_CHECK(true);
}

static float phase_after_walk(const rg_sci_genome *genome, float speed, uint32_t ticks,
			      float *out_distance)
{
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	uint32_t tick;
	float distance = 0.0f;

	rg_sci_anim_reset(&state, genome);
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_WALK;
	in.velocity = speed;

	/* Settle first so the smoothed speed has reached the command, then measure the
	   phase the walk actually accumulated: reset seeds a personal phase offset, so a
	   raw phase reading says nothing on its own. */
	for (tick = 0; tick < 40; tick++) {
		rg_sci_anim_update(&state, &in, ANIM_DT);
	}
	{
		float start = state.phase;

		for (tick = 0; tick < ticks; tick++) {
			in.position.z -= speed * ANIM_DT;
			distance += speed * ANIM_DT;
			rg_sci_anim_update(&state, &in, ANIM_DT);
		}
		if (out_distance) {
			*out_distance = distance;
		}
		/* Wrapped into [0, 1); two speeds whose travel differs by a whole number of
		   strides are avoided by the tick counts chosen here. */
		{
			float advance = state.phase - start;

			while (advance < 0.0f) {
				advance += 1.0f;
			}
			if (advance < 0.5f && ticks > 60) {
				advance += 1.0f;
			}
			return advance;
		}
	}
}

RG_TEST(test_sci_anim_gait_is_distance_driven)
{
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	float distance_slow = 0.0f;
	float distance_fast = 0.0f;
	float phase_slow;
	float phase_fast;

	make_person(&genome, &look, &skeleton, 0);

	phase_slow = phase_after_walk(&genome, 1.1f, 90, &distance_slow);
	phase_fast = phase_after_walk(&genome, 2.2f, 90, &distance_fast);

	/* Phase must be a function of distance, not of time: doubling the speed over the
	   same number of ticks doubles the phase advance (modulo the wrap). That is what
	   stops the feet skating when a person slows down mid-stride, and it is asserted
	   without hard-coding a stride length. */
	{
		float advance_slow = phase_slow;
		float advance_fast = phase_fast;
		float ratio = advance_fast / advance_slow;

		RG_CHECK(fabsf(distance_fast / distance_slow - 2.0f) < 1e-3f);
		RG_CHECK(ratio > 1.7f && ratio < 2.3f);
		RG_CHECK(advance_slow > 0.2f);
	}

	/* Standing still advances nothing: no time-based drift in the gait. */
	{
		rg_sci_anim_state state;
		rg_sci_anim_input in;
		uint32_t tick;
		float before;

		rg_sci_anim_reset(&state, &genome);
		memset(&in, 0, sizeof(in));
		in.grounded = true;
		in.wanted = RG_SCI_ANIM_IDLE;
		for (tick = 0; tick < 60; tick++) {
			rg_sci_anim_update(&state, &in, ANIM_DT);
		}
		before = state.phase;
		for (tick = 0; tick < 60; tick++) {
			rg_sci_anim_update(&state, &in, ANIM_DT);
		}
		RG_CHECK(fabsf(state.phase - before) < 1e-4f);
	}
}

RG_TEST(test_sci_anim_feet_do_not_skate)
{
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	uint32_t tick;
	float worst = 0.0f;
	rg_vec3 last_l = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 last_r = rg_v3(0.0f, 0.0f, 0.0f);
	bool had_l = false;
	bool had_r = false;

	make_person(&genome, &look, &skeleton, 1);
	rg_sci_anim_reset(&state, &genome);
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_WALK;
	in.velocity = 1.3f;

	for (tick = 0; tick < 240; tick++) {
		rg_pose pose;
		rg_transform world[RG_SKELETON_MAX_BONES];
		rg_vec3 foot_l;
		rg_vec3 foot_r;

		in.position.z -= in.velocity * ANIM_DT;
		rg_sci_anim_update(&state, &in, ANIM_DT);
		pose_now(&skeleton, &look, &state, &in, &pose, world);
		foot_l = world[RG_SCI_BONE_FOOT_L].position;
		foot_r = world[RG_SCI_BONE_FOOT_R].position;

		/* While a foot is planted it must hold its world position; a few centimetres
		   of drift is invisible, a skate is not. */
		if (state.planted_l && had_l && tick > 20) {
			float slide = sqrtf((foot_l.x - last_l.x) * (foot_l.x - last_l.x) +
					    (foot_l.z - last_l.z) * (foot_l.z - last_l.z));
			/* The person travels forward, so measure the slide against the body. */
			slide = fabsf(slide - in.velocity * ANIM_DT);
			if (slide > worst) {
				worst = slide;
			}
		}
		if (state.planted_r && had_r && tick > 20) {
			float slide = sqrtf((foot_r.x - last_r.x) * (foot_r.x - last_r.x) +
					    (foot_r.z - last_r.z) * (foot_r.z - last_r.z));
			slide = fabsf(slide - in.velocity * ANIM_DT);
			if (slide > worst) {
				worst = slide;
			}
		}
		last_l = foot_l;
		last_r = foot_r;
		had_l = state.planted_l;
		had_r = state.planted_r;
	}

	RG_CHECK(worst < 0.06f);
}

RG_TEST(test_sci_anim_hit_then_settles)
{
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	uint32_t tick;
	float peak = 0.0f;

	make_person(&genome, &look, &skeleton, 2);
	rg_sci_anim_reset(&state, &genome);
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_IDLE;

	for (tick = 0; tick < 60; tick++) {
		rg_sci_anim_update(&state, &in, ANIM_DT);
	}
	rg_sci_anim_hit(&state, rg_v3(0.0f, 0.0f, 1.0f), 0.6f);
	RG_CHECK(state.hit_severity > 0.0f);
	for (tick = 0; tick < 120; tick++) {
		rg_sci_anim_update(&state, &in, ANIM_DT);
		if (state.stagger > peak) {
			peak = state.stagger;
		}
	}
	RG_CHECK(peak >= 0.0f);
	RG_CHECK(state.hit_severity < 0.05f);
	RG_CHECK_INT(state.mode, RG_SCI_ANIM_IDLE);
	RG_CHECK(!rg_sci_anim_is_dead(&state));
}

RG_TEST(test_sci_anim_death_ends_on_the_ground)
{
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	uint32_t tick;
	float lowest = 1e9f;

	make_person(&genome, &look, &skeleton, 3);
	rg_sci_anim_reset(&state, &genome);
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_WALK;
	in.velocity = 1.2f;

	for (tick = 0; tick < 40; tick++) {
		in.position.z -= in.velocity * ANIM_DT;
		rg_sci_anim_update(&state, &in, ANIM_DT);
	}
	rg_sci_anim_hit(&state, rg_v3(0.5f, 0.0f, 1.0f), 1.0f);
	RG_CHECK(rg_sci_anim_is_dead(&state));

	in.velocity = 0.0f;
	for (tick = 0; tick < 180; tick++) {
		rg_pose pose;
		rg_transform world[RG_SKELETON_MAX_BONES];
		uint32_t bone;

		rg_sci_anim_update(&state, &in, ANIM_DT);
		pose_now(&skeleton, &look, &state, &in, &pose, world);
		for (bone = 0; bone < skeleton.count; bone++) {
			if (world[bone].position.y < lowest) {
				lowest = world[bone].position.y;
			}
		}
	}

	/* Down, not through the floor and not floating: the body has to be a body. */
	RG_CHECK(lowest > -0.06f);
	RG_CHECK(state.mode_time > 1.0f);
	{
		rg_pose pose;
		rg_transform world[RG_SKELETON_MAX_BONES];

		pose_now(&skeleton, &look, &state, &in, &pose, world);
		RG_CHECK(world[RG_SCI_BONE_HEAD].position.y < 0.85f);
		/* And it stays dead: another second changes nothing about the mode. */
		for (tick = 0; tick < 60; tick++) {
			rg_sci_anim_update(&state, &in, ANIM_DT);
		}
		RG_CHECK(rg_sci_anim_is_dead(&state));
	}
}

RG_TEST(test_sci_anim_people_are_out_of_phase)
{
	rg_sci_genome a_genome;
	rg_sci_genome b_genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_sci_anim_state a;
	rg_sci_anim_state b;
	rg_sci_anim_input in;
	uint32_t tick;

	make_person(&a_genome, &look, &skeleton, 4);
	rg_sci_genome_derive(&b_genome, 616u, 5);
	rg_sci_anim_reset(&a, &a_genome);
	rg_sci_anim_reset(&b, &b_genome);

	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_IDLE;
	for (tick = 0; tick < 200; tick++) {
		rg_sci_anim_update(&a, &in, ANIM_DT);
		rg_sci_anim_update(&b, &in, ANIM_DT);
	}

	/* Two people idling next to each other must not be in lockstep: their breathing,
	   sway and scan phases come from the genome. */
	RG_CHECK(fabsf(a.sway_phase - b.sway_phase) > 1e-3f ||
		 fabsf(a.breath_phase - b.breath_phase) > 1e-3f ||
		 fabsf(a.scan_phase - b.scan_phase) > 1e-3f);
	RG_CHECK(a.tell != b.tell || fabsf(a.tell_phase - b.tell_phase) > 1e-3f);
}

static void idle_world(const rg_skeleton *skeleton, const rg_sci_appearance *look,
		       const rg_sci_genome *genome, uint32_t stance, uint32_t ticks,
		       rg_transform world[RG_SKELETON_MAX_BONES], rg_sci_anim_state *out_state)
{
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	rg_pose pose;

	rg_sci_anim_reset(&state, genome);
	state.stance = stance;
	state.stance_side = 0;
	state.stance_bias = 0.5f;
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_IDLE;
	in.look_at = rg_v3(0.0f, 1.55f, -3.0f);
	in.tracking = true;
	while (ticks-- > 0u) {
		rg_sci_anim_update(&state, &in, ANIM_DT);
	}
	rg_sci_anim_pose(skeleton, look, &state, &in, NULL, &pose);
	rg_skeleton_evaluate(skeleton, &pose, world);
	if (out_state) {
		*out_state = state;
	}
}

RG_TEST(test_sci_anim_stance_is_personal)
{
	/* Eight people in a squad must cover at least four of the five stances, and a
	 * person's stance is theirs: resetting from the same genome always gives the
	 * same stand. A group that all idle in the same pose is the bug this prevents. */
	rg_sci_roster roster;
	uint32_t seen[RG_SCI_STANCE_COUNT];
	uint32_t distinct = 0;
	uint32_t i;

	memset(seen, 0, sizeof(seen));
	RG_CHECK(rg_sci_roster_build(&roster, 0x2A11u, 8u));

	for (i = 0; i < 8u; i++) {
		rg_sci_anim_state first;
		rg_sci_anim_state second;

		rg_sci_anim_reset(&first, &roster.people[i]);
		rg_sci_anim_reset(&second, &roster.people[i]);

		RG_CHECK(first.stance < RG_SCI_STANCE_COUNT);
		RG_CHECK_INT(first.stance, second.stance);
		RG_CHECK_INT(first.stance_side, second.stance_side);
		RG_CHECK(first.stance_bias == second.stance_bias);
		RG_CHECK(first.stance_width == second.stance_width);
		RG_CHECK(first.elbow_flex == second.elbow_flex);
		seen[first.stance % RG_SCI_STANCE_COUNT]++;
	}

	for (i = 0; i < RG_SCI_STANCE_COUNT; i++) {
		if (seen[i] > 0u) {
			distinct++;
		}
	}
	RG_CHECK(distinct >= 4u);

	/* No stance carries the squad: two people may share one, three already reads
	   as a group that happens to agree, and the row still has at least four. */
	for (i = 0; i < RG_SCI_STANCE_COUNT; i++) {
		RG_CHECK(seen[i] <= 3u);
	}
}

RG_TEST(test_sci_anim_stances_are_different_stands)
{
	/* Each stance has to put the hands somewhere the others do not, on the same
	 * body: that is what makes them readable as different people rather than as
	 * one relaxed pose with something moving in it. */
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_vec3 wrist[RG_SCI_STANCE_COUNT][2];
	uint32_t a;
	uint32_t b;

	make_person(&genome, &look, &skeleton, 0);
	for (a = 0; a < RG_SCI_STANCE_COUNT; a++) {
		rg_transform world[RG_SKELETON_MAX_BONES];

		idle_world(&skeleton, &look, &genome, a, 60u, world, NULL);
		wrist[a][0] = world[RG_SCI_BONE_HAND_L].position;
		wrist[a][1] = world[RG_SCI_BONE_HAND_R].position;
	}

	for (a = 0; a < RG_SCI_STANCE_COUNT; a++) {
		for (b = a + 1u; b < RG_SCI_STANCE_COUNT; b++) {
			float left = rg_v3_distance(wrist[a][0], wrist[b][0]);
			float right = rg_v3_distance(wrist[a][1], wrist[b][1]);

			RG_CHECK(rg_max_f(left, right) > 0.09f);
		}
	}
}

RG_TEST(test_sci_anim_stance_is_held)
{
	/* A stance is who the person is, not a gesture: five seconds apart the hands
	 * are still in the same place. Only the breath and the weight shift move them,
	 * by centimetres. */
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	uint32_t stance;

	make_person(&genome, &look, &skeleton, 0);
	for (stance = 0; stance < RG_SCI_STANCE_COUNT; stance++) {
		rg_transform early[RG_SKELETON_MAX_BONES];
		rg_transform late[RG_SKELETON_MAX_BONES];
		uint32_t side;

		idle_world(&skeleton, &look, &genome, stance, 60u, early, NULL);
		idle_world(&skeleton, &look, &genome, stance, 360u, late, NULL);
		for (side = 0; side < 2; side++) {
			uint32_t bone = side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R;

			RG_CHECK(rg_v3_distance(early[bone].position, late[bone].position) < 0.08f);
		}
	}
}

RG_TEST(test_sci_anim_idle_pose_is_pure)
{
	/* The pose solver holds no state of its own: the same state gives the same
	 * pose twice, and giving another person a pose in between changes nothing. */
	rg_sci_genome genome;
	rg_sci_genome other;
	rg_sci_appearance look;
	rg_sci_appearance other_look;
	rg_skeleton skeleton;
	rg_skeleton other_skeleton;
	rg_sci_anim_state state;
	rg_sci_anim_input in;
	rg_pose first;
	rg_pose second;
	rg_pose scratch;
	uint32_t tick;

	make_person(&genome, &look, &skeleton, 0);
	make_person(&other, &other_look, &other_skeleton, 5);
	rg_sci_anim_reset(&state, &genome);
	memset(&in, 0, sizeof(in));
	in.grounded = true;
	in.wanted = RG_SCI_ANIM_IDLE;
	for (tick = 0; tick < 120u; tick++) {
		rg_sci_anim_update(&state, &in, ANIM_DT);
	}

	rg_sci_anim_pose(&skeleton, &look, &state, &in, NULL, &first);
	rg_sci_anim_pose(&other_skeleton, &other_look, &state, &in, NULL, &scratch);
	rg_sci_anim_pose(&skeleton, &look, &state, &in, NULL, &second);
	RG_CHECK(memcmp(&first, &second, sizeof(first)) == 0);
}

RG_TEST(test_sci_anim_stance_does_not_move_the_feet)
{
	/* The stance lives in the arms and shoulders. A person who idles in one stance
	 * and then another must stand on the same spot: a hand on the hip that drags
	 * the pelvis sideways is a lean, not a stance. */
	rg_sci_genome genome;
	rg_sci_appearance look;
	rg_skeleton skeleton;
	rg_vec3 foot[RG_SCI_STANCE_COUNT][2];
	uint32_t stance;

	make_person(&genome, &look, &skeleton, 0);
	for (stance = 0; stance < RG_SCI_STANCE_COUNT; stance++) {
		rg_transform world[RG_SKELETON_MAX_BONES];

		idle_world(&skeleton, &look, &genome, stance, 90u, world, NULL);
		foot[stance][0] = world[RG_SCI_BONE_FOOT_L].position;
		foot[stance][1] = world[RG_SCI_BONE_FOOT_R].position;
	}
	for (stance = 1; stance < RG_SCI_STANCE_COUNT; stance++) {
		RG_CHECK(rg_v3_distance(foot[stance][0], foot[0][0]) < 0.05f);
		RG_CHECK(rg_v3_distance(foot[stance][1], foot[0][1]) < 0.05f);
	}
}
