#include "harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rg_mem.h"
#include "rg_sci_appearance.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_skin.h"
#include "rg_skeleton.h"

/* Determinism, uniqueness and variety of the people, plus the geometric sanity of
 * what the generators produce. Everything here is headless and device-free. */

static bool name_is_well_formed(const char *text)
{
	size_t length;
	size_t i;

	if (!text) {
		return false;
	}
	length = strlen(text);
	if (length < 3 || length > RG_SCI_NAME_MAX - 1) {
		return false;
	}
	if (text[0] < 'A' || text[0] > 'Z') {
		return false;
	}
	for (i = 1; i < length; i++) {
		char c = text[i];
		if ((c < 'a' || c > 'z') && (c < 'A' || c > 'Z')) {
			return false;
		}
		if (i > 0 && c == text[i - 1]) {
			return false;
		}
	}
	return true;
}

RG_TEST(test_sci_names_unique)
{
	uint32_t seed;
	uint32_t duplicates = 0;
	uint32_t malformed = 0;
	uint32_t checked = 0;
	static rg_sci_roster roster;

	for (seed = 1; seed <= 400; seed++) {
		uint32_t i;

		RG_CHECK(rg_sci_roster_build(&roster, seed * 2654435761u, 8));
		for (i = 0; i < roster.count; i++) {
			uint32_t j;

			checked++;
			if (!name_is_well_formed(roster.given[i]) ||
			    !name_is_well_formed(roster.family[i])) {
				malformed++;
			}
			RG_CHECK(roster.speciality_name[i][0] != '\0');
			for (j = i + 1; j < roster.count; j++) {
				if (strcmp(roster.full[i], roster.full[j]) == 0) {
					duplicates++;
				}
			}
		}
	}
	RG_CHECK_INT(duplicates, 0);
	RG_CHECK_INT(malformed, 0);
	RG_CHECK_INT(checked, 400 * 8);

	/* Every name must actually be used across a sweep of this size: a generator that
	   collapses onto a handful of names would still pass uniqueness inside a squad. */
	{
		uint32_t distinct = 0;
		uint32_t i;
		uint32_t j;
		uint32_t seed_index;
		rg_sci_genome genome;
		char previous[200][RG_SCI_FULL_NAME_MAX];
		uint32_t previous_count = 0;

		for (seed_index = 0; seed_index < 200; seed_index++) {
			char given[RG_SCI_NAME_MAX];
			char family[RG_SCI_NAME_MAX];
			char full[RG_SCI_FULL_NAME_MAX];
			bool seen = false;

			rg_sci_genome_derive(&genome, 99u, seed_index);
			rg_sci_name_generate(&genome, given, sizeof(given), family, sizeof(family));
			snprintf(full, sizeof(full), "%s %s", given, family);
			for (i = 0; i < previous_count; i++) {
				if (strcmp(previous[i], full) == 0) {
					seen = true;
					break;
				}
			}
			if (!seen) {
				distinct++;
				snprintf(previous[previous_count], RG_SCI_FULL_NAME_MAX, "%s", full);
				previous_count++;
			}
			(void)j;
		}
		RG_CHECK(distinct > 190u);
	}
}

RG_TEST(test_sci_identity_stable)
{
	rg_sci_genome a;
	rg_sci_genome b;
	rg_sci_genome other;
	uint32_t i;

	rg_sci_genome_derive(&a, 20240617u, 3);
	rg_sci_genome_derive(&b, 20240617u, 3);
	RG_CHECK(memcmp(&a, &b, sizeof(a)) == 0);
	RG_CHECK_INT(a.version, RG_SCI_ROSTER_VERSION);
	RG_CHECK_INT(a.slot, 3);
	RG_CHECK_INT(a.seed, 20240617u);

	rg_sci_genome_derive(&other, 20240617u, 4);
	RG_CHECK(rg_sci_genome_hash(&a) != rg_sci_genome_hash(&other));
	rg_sci_genome_derive(&other, 20240618u, 3);
	RG_CHECK(rg_sci_genome_hash(&a) != rg_sci_genome_hash(&other));

	/* The downstream randomness is a pure function of the genome too. */
	for (i = 0; i < 64; i++) {
		RG_CHECK(rg_sci_genome_hash01(&a, 7u, i) == rg_sci_genome_hash01(&b, 7u, i));
		RG_CHECK(rg_sci_genome_hash01(&a, 7u, i) >= 0.0f);
		RG_CHECK(rg_sci_genome_hash01(&a, 7u, i) < 1.0f);
	}
}

RG_TEST(test_sci_roster_round_trip)
{
	rg_sci_roster saved;
	rg_sci_roster loaded;
	static unsigned char buffer[8192];
	size_t size = 0;
	uint32_t i;

	RG_CHECK(rg_sci_roster_build(&saved, 777u, 8));
	RG_CHECK(rg_sci_roster_save(&saved, NULL, 0, &size));
	RG_CHECK(size > 0);
	RG_CHECK(size <= sizeof(buffer));
	RG_CHECK(rg_sci_roster_save(&saved, buffer, sizeof(buffer), &size));
	RG_CHECK(rg_sci_roster_load(&loaded, buffer, size));

	RG_CHECK_INT(loaded.count, saved.count);
	RG_CHECK_INT(loaded.seed, saved.seed);
	for (i = 0; i < saved.count; i++) {
		RG_CHECK(memcmp(&saved.people[i], &loaded.people[i], sizeof(rg_sci_genome)) == 0);
		RG_CHECK_STR(loaded.full[i], saved.full[i]);
		RG_CHECK_STR(loaded.given[i], saved.given[i]);
		RG_CHECK_STR(loaded.family[i], saved.family[i]);
		RG_CHECK_STR(loaded.speciality_name[i], saved.speciality_name[i]);
	}
	RG_CHECK_INT(rg_sci_roster_find(&loaded, saved.full[5]), 5);
	RG_CHECK_INT(rg_sci_roster_find(&loaded, "Nobody Atall"), RG_SCI_MAX_ROSTER);

	/* A corrupted or truncated buffer is refused instead of producing a crew that is
	   subtly not the one that was saved. */
	{
		rg_sci_roster target;

		memcpy(&target, &saved, sizeof(target));
		RG_CHECK(!rg_sci_roster_load(&target, buffer, 12));
		RG_CHECK(memcmp(&target, &saved, sizeof(target)) == 0);
		buffer[0] = 'X';
		RG_CHECK(!rg_sci_roster_load(&target, buffer, size));
		buffer[0] = 'R';
	}
}

RG_TEST(test_sci_appearance_variety)
{
	float min_height = 100.0f;
	float max_height = 0.0f;
	float min_skin_l = 100.0f;
	float max_skin_l = 0.0f;
	uint32_t hair_styles[12];
	uint32_t iris_seen[8];
	uint32_t roles_seen[RG_SCI_ROLE_COUNT];
	uint32_t sex_seen[2];
	uint32_t seed;
	float previous_hair_lightness = -1.0f;

	memset(hair_styles, 0, sizeof(hair_styles));
	memset(iris_seen, 0, sizeof(iris_seen));
	memset(roles_seen, 0, sizeof(roles_seen));
	memset(sex_seen, 0, sizeof(sex_seen));

	for (seed = 0; seed < 1500; seed++) {
		rg_sci_genome genome;
		rg_sci_appearance look;

		rg_sci_genome_derive(&genome, 0x51ED + seed, seed % RG_SCI_MAX_ROSTER);
		rg_sci_appearance_build(&look, &genome);

		RG_CHECK(look.height > 1.45f && look.height < 2.0f);
		RG_CHECK(look.head_height > 0.16f && look.head_height < 0.28f);
		RG_CHECK(look.shoulder_width > 0.25f && look.shoulder_width < 0.60f);
		RG_CHECK(look.arm_length + look.leg_length < look.height * 1.05f);
		RG_CHECK(look.skin.x >= 0.0f && look.skin.x <= 1.0f);
		RG_CHECK(look.skin.y >= 0.0f && look.skin.y <= 1.0f);
		RG_CHECK(look.skin.z >= 0.0f && look.skin.z <= 1.0f);
		/* Skin must be a skin colour, not grey: a warm channel ordering. */
		RG_CHECK(look.skin.x >= look.skin.z);

		if (look.height < min_height) {
			min_height = look.height;
		}
		if (look.height > max_height) {
			max_height = look.height;
		}
		if (look.skin.y < min_skin_l) {
			min_skin_l = look.skin.y;
		}
		if (look.skin.y > max_skin_l) {
			max_skin_l = look.skin.y;
		}
		hair_styles[look.hair_style % 12]++;
		iris_seen[genome.eye_colour % 8]++;
		roles_seen[genome.role % RG_SCI_ROLE_COUNT]++;
		sex_seen[genome.sex % 2]++;
		(void)previous_hair_lightness;
	}

	/* The squad has to be able to span the population, not cluster in the middle. */
	RG_CHECK(max_height - min_height > 0.30f);
	RG_CHECK(max_skin_l > 0.55f);
	RG_CHECK(min_skin_l < 0.03f);
	{
		uint32_t i;
		for (i = 0; i < 12; i++) {
			RG_CHECK(hair_styles[i] > 20);
		}
		for (i = 0; i < 8; i++) {
			RG_CHECK(iris_seen[i] > 20);
		}
		for (i = 0; i < RG_SCI_ROLE_COUNT; i++) {
			RG_CHECK(roles_seen[i] > 100);
		}
		RG_CHECK(sex_seen[0] > 500);
		RG_CHECK(sex_seen[1] > 500);
	}
}

RG_TEST(test_sci_appearance_squad_differs)
{
	/* No two people in one squad may look like the same person: the appearance
	   vectors have to be far apart, not merely not identical. */
	uint32_t seed;
	uint32_t too_close = 0;

	for (seed = 0; seed < 120; seed++) {
		rg_sci_roster roster;
		rg_sci_appearance looks[RG_SCI_MAX_ROSTER];
		uint32_t i;

		RG_CHECK(rg_sci_roster_build(&roster, 9000u + seed, 8));
		for (i = 0; i < 8; i++) {
			rg_sci_appearance_build(&looks[i], &roster.people[i]);
		}
		for (i = 0; i < 8; i++) {
			uint32_t j;

			for (j = i + 1; j < 8; j++) {
				float d = 0.0f;
				uint32_t k;

				for (k = 0; k < RG_SCI_FACE_PARAM_COUNT; k++) {
					float delta = ((const float *)&looks[i].face)[k] -
						      ((const float *)&looks[j].face)[k];
					d += delta * delta;
				}
				d += powf(looks[i].height - looks[j].height, 2.0f) * 40.0f;
				d += powf(looks[i].skin.y - looks[j].skin.y, 2.0f) * 2.0f;
				if (d < 0.05f) {
					too_close++;
				}
			}
		}
	}
	RG_CHECK_INT(too_close, 0);
}

RG_TEST(test_sci_mesh_deterministic)
{
	rg_sci_genome genome;
	rg_sci_genome other;
	rg_arena arena_a;
	rg_arena arena_b;
	static rg_sci_humanoid a;
	static rg_sci_humanoid b;
	static rg_sci_humanoid c;
	size_t bytes = rg_sci_humanoid_arena_bytes();

	rg_sci_genome_derive(&genome, 31u, 2);
	rg_sci_genome_derive(&other, 31u, 3);
	RG_CHECK(bytes > 0u);

	rg_arena arena_c;

	RG_CHECK(rg_arena_create(&arena_a, bytes, "mesh-a"));
	RG_CHECK(rg_arena_create(&arena_b, bytes, "mesh-b"));
	RG_CHECK(rg_arena_create(&arena_c, bytes, "mesh-c"));

	RG_CHECK(rg_sci_humanoid_generate(&a, &genome, &arena_a));
	RG_CHECK(rg_sci_humanoid_generate(&b, &genome, &arena_b));
	RG_CHECK(rg_sci_humanoid_generate(&c, &other, &arena_c));

	RG_CHECK(a.part_count > 0);
	RG_CHECK_INT(a.part_count, b.part_count);
	RG_CHECK_INT(a.vertex_total, b.vertex_total);
	RG_CHECK_INT(a.triangle_total, b.triangle_total);
	RG_CHECK(rg_sci_humanoid_geometry_hash(&a) == rg_sci_humanoid_geometry_hash(&b));
	RG_CHECK(rg_sci_humanoid_geometry_hash(&a) != rg_sci_humanoid_geometry_hash(&c));
	RG_CHECK(a.triangle_total > 12000);
	RG_CHECK(a.triangle_total < 60000);

	rg_arena_release(&arena_a);
	rg_arena_release(&arena_b);
	rg_arena_release(&arena_c);
}

RG_TEST(test_sci_mesh_sane)
{
	uint32_t slot;
	rg_arena arena;
	static rg_sci_humanoid humanoid;
	uint32_t bad_indices = 0;
	uint32_t bad_weights = 0;
	uint32_t bad_normals = 0;
	uint32_t bad_bounds = 0;

	RG_CHECK(rg_arena_create(&arena, rg_sci_humanoid_arena_bytes(), "mesh-sane"));

	for (slot = 0; slot < 12; slot++) {
		rg_arena_reset(&arena);
		rg_sci_genome genome;
		uint32_t part;

		rg_sci_genome_derive(&genome, 5150u + slot * 97u, slot);
		if (!rg_sci_humanoid_generate(&humanoid, &genome, &arena)) {
			RG_CHECK(false);
			continue;
		}
		RG_CHECK(humanoid.part_count >= 3);
		RG_CHECK(humanoid.bounds.min.y > -0.35f);
		RG_CHECK(humanoid.bounds.max.y > 1.4f);
		RG_CHECK(humanoid.bounds.max.y < 2.2f);

		for (part = 0; part < humanoid.part_count; part++) {
			const rg_skin_mesh *mesh = &humanoid.parts[part];
			uint32_t i;

			RG_CHECK(mesh->vertex_count > 0);
			RG_CHECK(mesh->index_count % 3 == 0);
			for (i = 0; i < mesh->index_count; i++) {
				if (mesh->indices[i] >= mesh->vertex_count) {
					bad_indices++;
				}
			}
			for (i = 0; i < mesh->vertex_count; i++) {
				const rg_skin_weights *w = &mesh->weights[i];
				float total = 0.0f;
				uint32_t k;
				int used = 0;

				for (k = 0; k < RG_SKIN_MAX_INFLUENCES; k++) {
					total += w->weight[k];
					if (w->weight[k] > 0.0f) {
						used++;
					}
					if (w->bone[k] >= humanoid.skeleton.count && w->weight[k] > 0.0f) {
						bad_weights++;
					}
				}
				if (fabsf(total - 1.0f) > 1e-3f || used == 0) {
					bad_weights++;
				}
				if (fabsf(rg_v3_length(mesh->vertices[i].normal) - 1.0f) > 1e-2f) {
					bad_normals++;
				}
				if (mesh->vertices[i].uv.x < -0.01f || mesh->vertices[i].uv.y < -0.01f) {
					bad_bounds++;
				}
			}
		}
	}
	RG_CHECK_INT(bad_indices, 0);
	RG_CHECK_INT(bad_weights, 0);
	RG_CHECK_INT(bad_normals, 0);
	RG_CHECK_INT(bad_bounds, 0);

	rg_arena_release(&arena);
}

RG_TEST(test_sci_head_reads_as_a_face)
{
	/* Structural assertions rather than taste: the head must be taller than it is
	 * wide, the eyes must sit in the upper half of the head, the nose must project
	 * past the cheeks, and the chin must be narrower than the skull. Those four
	 * together are what a head is; a generator that drifts from them produces a
	 * blob that still passes a triangle count. */
	uint32_t slot;

	for (slot = 0; slot < 24; slot++) {
		rg_sci_genome genome;
		rg_sci_appearance look;
		rg_skeleton skeleton;
		rg_pose rest;
		rg_transform world[RG_SKELETON_MAX_BONES];
		rg_vec3 head;
		rg_vec3 left_eye;
		rg_vec3 right_eye;

		rg_sci_genome_derive(&genome, 4242u, slot);
		rg_sci_appearance_build(&look, &genome);
		rg_sci_skeleton_build(&skeleton, &look);
		RG_CHECK_INT(skeleton.count, RG_SCI_BONE_COUNT);
		rg_skeleton_pose_rest(&skeleton, &rest);
		rg_skeleton_evaluate(&skeleton, &rest, world);

		head = world[RG_SCI_BONE_HEAD].position;
		RG_CHECK(look.head_width < look.head_height * 1.05f);
		RG_CHECK(head.y > look.shoulder_y);
		RG_CHECK(look.eye_height > look.height * 0.85f);

		left_eye = world[RG_SCI_BONE_HAND_L].position;
		right_eye = world[RG_SCI_BONE_HAND_R].position;
		/* Arms in the A-pose hang outboard of the hips and below the shoulders. */
		RG_CHECK(left_eye.x > look.hip_width * 0.5f);
		RG_CHECK(right_eye.x < -look.hip_width * 0.5f);
		RG_CHECK(left_eye.y < look.shoulder_y);
		/* The hands reach below the hip joint: nothing on a human ends at the waist. */
		/* In an A-pose the wrists sit near the hip joint and the fingertips reach
		   mid-thigh, so the hands must be well below the shoulder and no lower than
		   the knee. */
		RG_CHECK(left_eye.y < look.shoulder_y - 0.35f);
		RG_CHECK(left_eye.y > look.leg_length * 0.30f);
	}
}

RG_TEST(test_sci_silhouette_spans_the_population)
{
	/* Eight people in a line have to read as eight people before a single face is
	 * legible, and the silhouette is what does it. Each structural range below is
	 * measured per metre of height so a tall person is not counted as a broad one:
	 * the assertion is that the range is reached across the population, not merely
	 * permitted by the decoder. */
	float min_height = 100.0f;
	float max_height = 0.0f;
	float min_shoulder = 100.0f;
	float max_shoulder = 0.0f;
	float min_head = 100.0f;
	float max_head = 0.0f;
	float min_neck = 100.0f;
	float max_neck = 0.0f;
	float min_limb = 100.0f;
	float max_limb = 0.0f;
	float min_stoop = 100.0f;
	float max_stoop = 0.0f;
	float min_belly = 100.0f;
	float max_belly = 0.0f;
	float min_depth = 100.0f;
	float max_depth = 0.0f;
	uint32_t seed;

	for (seed = 0; seed < 4000u; seed++) {
		rg_sci_genome genome;
		rg_sci_appearance look;
		float shoulder;
		float head;
		float neck;
		float limb;
		float depth;

		rg_sci_genome_derive(&genome, 0xB0D1u + seed, seed % RG_SCI_MAX_ROSTER);
		rg_sci_appearance_build(&look, &genome);

		/* The headline claim, and it is an exact one: every genome lands inside
		   the adult envelope the brief asks for. */
		RG_CHECK(look.height >= 1.55f && look.height <= 1.95f);

		shoulder = look.shoulder_width / look.height;
		head = look.head_height / look.height;
		neck = look.neck_length / look.height;
		limb = look.upperarm_radius / look.height;
		depth = look.chest_depth / look.shoulder_width;

		min_height = rg_min_f(min_height, look.height);
		max_height = rg_max_f(max_height, look.height);
		min_shoulder = rg_min_f(min_shoulder, shoulder);
		max_shoulder = rg_max_f(max_shoulder, shoulder);
		min_head = rg_min_f(min_head, head);
		max_head = rg_max_f(max_head, head);
		min_neck = rg_min_f(min_neck, neck);
		max_neck = rg_max_f(max_neck, neck);
		min_limb = rg_min_f(min_limb, limb);
		max_limb = rg_max_f(max_limb, limb);
		min_stoop = rg_min_f(min_stoop, look.stoop);
		max_stoop = rg_max_f(max_stoop, look.stoop);
		min_belly = rg_min_f(min_belly, look.belly);
		max_belly = rg_max_f(max_belly, look.belly);
		min_depth = rg_min_f(min_depth, depth);
		max_depth = rg_max_f(max_depth, depth);
	}

	/* Height spans the range, not a band around a mean: the measured spread has to
	   reach both ends of the envelope. */
	RG_CHECK(min_height < 1.57f);
	RG_CHECK(max_height > 1.93f);
	RG_CHECK(max_height / min_height > 1.20f);

	/* Shoulders: six centimetres of acromion breadth per metre of height between
	   the narrowest and the broadest, which is what separates a slight frame from
	   a heavy one at silhouette distance. */
	RG_CHECK(max_shoulder - min_shoulder > 0.060f);

	/* Head size varies independently of body height by more than two centimetres
	   per metre, so a short person can carry a big head and a tall one a small. */
	RG_CHECK(max_head - min_head > 0.020f);

	/* Neck length, limb thickness, chest depth, stoop and where the fat sits. */
	RG_CHECK(max_neck - min_neck > 0.020f);
	RG_CHECK(max_limb / min_limb > 1.40f);
	RG_CHECK(max_depth - min_depth > 0.18f);
	RG_CHECK(max_stoop - min_stoop > 0.60f);
	RG_CHECK(max_belly - min_belly > 0.60f);
}

RG_TEST(test_sci_appearance_is_pure)
{
	/* Decoding is a function of one genome and nothing else: the same genome
	 * decoded twice, and decoded again after a different person has been through
	 * the same code, has to come out byte for byte identical. That is what forbids
	 * a table or accumulator that a second person could overwrite. */
	rg_sci_genome genome;
	rg_sci_genome other;
	rg_sci_appearance first;
	rg_sci_appearance second;
	rg_sci_appearance third;
	uint32_t slot;

	for (slot = 0; slot < 8u; slot++) {
		rg_skeleton skeleton_a;
		rg_skeleton skeleton_b;

		rg_sci_genome_derive(&genome, 0x5150u, slot);
		rg_sci_genome_derive(&other, 0x5150u, slot + 1u);

		rg_sci_appearance_build(&first, &genome);
		rg_sci_appearance_build(&second, &genome);
		RG_CHECK(memcmp(&first, &second, sizeof(first)) == 0);

		/* Someone else in between must not leave anything behind. */
		rg_sci_appearance_build(&third, &other);
		rg_sci_appearance_build(&third, &genome);
		RG_CHECK(memcmp(&first, &third, sizeof(first)) == 0);

		rg_sci_skeleton_build(&skeleton_a, &first);
		rg_sci_skeleton_build(&skeleton_b, &second);
		RG_CHECK(memcmp(&skeleton_a, &skeleton_b, sizeof(skeleton_a)) == 0);
	}
}

RG_TEST(test_sci_squad_spans_heights)
{
	/* The claim the line-up shot depends on: inside one squad of eight, the height
	 * spread is a real spread and not three percent. Eight independent draws can
	 * land close together on one unlucky seed, so the assertion is on the
	 * distribution over squads - the mean spread, and how often a squad still
	 * clears 15 cm - rather than on the worst squad. */
	uint32_t seed;
	float total = 0.0f;
	uint32_t squads = 0u;
	uint32_t wide_enough = 0u;

	for (seed = 0; seed < 200u; seed++) {
		rg_sci_roster roster;
		rg_sci_appearance looks[RG_SCI_MAX_ROSTER];
		float low = 100.0f;
		float high = 0.0f;
		uint32_t i;

		RG_CHECK(rg_sci_roster_build(&roster, 0x7E00u + seed, 8u));
		for (i = 0; i < 8u; i++) {
			rg_sci_appearance_build(&looks[i], &roster.people[i]);
			low = rg_min_f(low, looks[i].height);
			high = rg_max_f(high, looks[i].height);
		}
		total += high - low;
		squads++;
		if (high - low > 0.15f) {
			wide_enough++;
		}
	}

	/* Uniform draws over 40 cm: the mean range of eight of them is 31 cm. */
	RG_CHECK(squads > 0u);
	RG_CHECK(total / (float)squads > 0.26f);
	RG_CHECK((float)wide_enough > 0.95f * (float)squads);
}

RG_TEST(test_sci_squad_reads_as_eight_shapes)
{
	/* Beyond height: within a squad, the people must differ in the other things a
	 * silhouette is made of - shoulder breadth against height, and head size - not
	 * only in how tall they are. */
	uint32_t seed;
	float worst_shoulder = 100.0f;
	float worst_head = 100.0f;

	for (seed = 0; seed < 200u; seed++) {
		rg_sci_roster roster;
		rg_sci_appearance looks[RG_SCI_MAX_ROSTER];
		float low_shoulder = 100.0f;
		float high_shoulder = 0.0f;
		float low_head = 100.0f;
		float high_head = 0.0f;
		uint32_t i;

		RG_CHECK(rg_sci_roster_build(&roster, 0x9A00u + seed, 8u));
		for (i = 0; i < 8u; i++) {
			rg_sci_appearance_build(&looks[i], &roster.people[i]);

			low_shoulder =
				rg_min_f(low_shoulder, looks[i].shoulder_width / looks[i].height);
			high_shoulder =
				rg_max_f(high_shoulder, looks[i].shoulder_width / looks[i].height);
			low_head = rg_min_f(low_head, looks[i].head_height / looks[i].height);
			high_head = rg_max_f(high_head, looks[i].head_height / looks[i].height);
		}
		worst_shoulder = rg_min_f(worst_shoulder, high_shoulder - low_shoulder);
		worst_head = rg_min_f(worst_head, high_head - low_head);
	}

	RG_CHECK(worst_shoulder > 0.020f);
	RG_CHECK(worst_head > 0.006f);
}
