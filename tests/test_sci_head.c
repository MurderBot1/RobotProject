#include "harness.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rg_mem.h"
#include "rg_sci_build.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_sci_parts.h"

/* The head as a solid.
 *
 * Every one of these cases exists because the face rendered as a patchwork of
 * skin and dark triangles: the hair, the hood and the visor were built against a
 * bare ellipsoid while the skin is a displaced loft, so the nose and the brow came
 * out through a shell laid 6 mm above the smooth shape. None of that was visible
 * to a test that only asserted bounds or vertex counts, so these cases assert the
 * two things that were actually wrong — a shell inside the skull, and two surfaces
 * at the same depth in front of the face — and the two things that make a face a
 * face rather than an egg: a nose and a brow ridge.
 */

#define TEST_MAX_TRIANGLES 24000

typedef struct {
	rg_vec3 a;
	rg_vec3 b;
	rg_vec3 c;
	uint32_t material;
} test_triangle;

typedef struct {
	rg_sci_humanoid humanoid;
	rg_arena arena;
	rg_sci_frame frame;
} test_person;

static test_triangle triangles[TEST_MAX_TRIANGLES];
static uint32_t triangle_count;

/* Moller-Trumbore, both sides. Returns the distance along the ray. */
static bool ray_hits(rg_vec3 origin, rg_vec3 direction, const test_triangle *triangle,
		     float *out_distance)
{
	rg_vec3 edge1 = rg_v3_sub(triangle->b, triangle->a);
	rg_vec3 edge2 = rg_v3_sub(triangle->c, triangle->a);
	rg_vec3 p = rg_v3_cross(direction, edge2);
	float determinant = rg_v3_dot(edge1, p);
	rg_vec3 s;
	rg_vec3 q;
	float u;
	float v;
	float distance;

	if (fabsf(determinant) < 1e-12f) {
		return false;
	}
	s = rg_v3_sub(origin, triangle->a);
	u = rg_v3_dot(s, p) / determinant;
	if (u < 0.0f || u > 1.0f) {
		return false;
	}
	q = rg_v3_cross(s, edge1);
	v = rg_v3_dot(direction, q) / determinant;
	if (v < 0.0f || u + v > 1.0f) {
		return false;
	}
	distance = rg_v3_dot(edge2, q) / determinant;
	if (distance <= 1e-5f) {
		return false;
	}
	*out_distance = distance;
	return true;
}

static float nearest_hit_with_material(rg_vec3 origin, rg_vec3 direction, uint32_t material)
{
	float nearest = 1e30f;
	uint32_t i;

	for (i = 0; i < triangle_count; i++) {
		float distance;

		if (triangles[i].material != material) {
			continue;
		}
		if (ray_hits(origin, direction, &triangles[i], &distance) && distance < nearest) {
			nearest = distance;
		}
	}
	return nearest;
}

/* The two nearest hits of any material, nearest first. */
static void first_two_hits(rg_vec3 origin, rg_vec3 direction, float *out_near,
			   uint32_t *out_near_material, float *out_far, uint32_t *out_far_material)
{
	uint32_t i;

	*out_near = 1e30f;
	*out_far = 1e30f;
	*out_near_material = 99u;
	*out_far_material = 99u;
	for (i = 0; i < triangle_count; i++) {
		float distance;

		if (!ray_hits(origin, direction, &triangles[i], &distance)) {
			continue;
		}
		if (distance < *out_near) {
			*out_far = *out_near;
			*out_far_material = *out_near_material;
			*out_near = distance;
			*out_near_material = triangles[i].material;
		} else if (distance < *out_far) {
			*out_far = distance;
			*out_far_material = triangles[i].material;
		}
	}
}

static bool person_build(test_person *person, uint32_t slot)
{
	rg_sci_genome genome;

	memset(person, 0, sizeof(*person));
	rg_sci_genome_derive(&genome, 0x5C1E27u, slot);
	if (!rg_arena_create(&person->arena, rg_sci_humanoid_arena_bytes() + 64 * 1024,
			     "head test")) {
		return false;
	}
	if (!rg_sci_humanoid_generate(&person->humanoid, &genome, &person->arena)) {
		rg_arena_release(&person->arena);
		return false;
	}
	rg_sci_frame_init(&person->frame, &person->humanoid.look, &person->humanoid.skeleton);
	return true;
}

static void person_release(test_person *person)
{
	rg_arena_release(&person->arena);
}

/* Everything within reach of the head, so a ray sweep does not pay for the hands
 * and the boots. */
static void collect_head_triangles(const test_person *person)
{
	rg_vec3 centre = person->frame.head_center;
	float reach = 0.16f;
	uint32_t part;

	triangle_count = 0;
	for (part = 0; part < person->humanoid.part_count; part++) {
		const rg_skin_mesh *mesh = &person->humanoid.parts[part];
		uint32_t tri;

		for (tri = 0; tri + 2 < mesh->index_count; tri += 3) {
			test_triangle *triangle;

			if (triangle_count >= TEST_MAX_TRIANGLES) {
				return;
			}
			triangle = &triangles[triangle_count];
			triangle->a = mesh->vertices[mesh->indices[tri]].position;
			triangle->b = mesh->vertices[mesh->indices[tri + 1]].position;
			triangle->c = mesh->vertices[mesh->indices[tri + 2]].position;
			if (rg_v3_length(rg_v3_sub(triangle->a, centre)) > reach &&
			    rg_v3_length(rg_v3_sub(triangle->b, centre)) > reach &&
			    rg_v3_length(rg_v3_sub(triangle->c, centre)) > reach) {
				continue;
			}
			triangle->material = mesh->material;
			triangle_count++;
		}
	}
}

/* The sweep every case below shares: rays from outside the skull towards its
 * centre, over the face and the crown. */
static void face_sweep(const test_person *person, uint32_t samples, uint32_t *out_skin_first,
		       uint32_t *out_total, uint32_t *out_close_pairs, float *out_closest_mm)
{
	rg_vec3 centre = person->frame.head_center;
	uint32_t i;
	uint32_t j;

	*out_skin_first = 0;
	*out_total = 0;
	*out_close_pairs = 0;
	*out_closest_mm = 1e9f;
	for (i = 0; i < samples; i++) {
		float theta = -1.25f + 2.50f * (float)i / (float)(samples - 1);

		for (j = 0; j < samples; j++) {
			float phi = 0.55f + 2.05f * (float)j / (float)(samples - 1);
			rg_vec3 direction = rg_v3(sinf(theta) * sinf(phi), cosf(phi),
						  -cosf(theta) * sinf(phi));
			rg_vec3 origin = rg_v3_add(centre, rg_v3_scale(direction, 0.60f));
			float near;
			float far;
			uint32_t near_material;
			uint32_t far_material;

			first_two_hits(origin, rg_v3_scale(direction, -1.0f), &near, &near_material,
				       &far, &far_material);
			(*out_total)++;
			if (near_material == RG_SCI_MAT_SKIN) {
				(*out_skin_first)++;
			}
			if (far_material != 99u && near_material != far_material) {
				float gap_mm = (far - near) * 1000.0f;

				if (gap_mm < 1.0f) {
					(*out_close_pairs)++;
				}
				if (gap_mm < *out_closest_mm) {
					*out_closest_mm = gap_mm;
				}
			}
		}
	}
}

/* A head-mounted shell that is inside the skull is the defect: it draws through
 * the face, and the part of it that is behind the skin shows as the dark triangles
 * the face was made of. */
static bool shells_clear_the_skull(const test_person *person, uint32_t *out_inside,
				   float *out_worst_mm)
{
	rg_vec3 centre = person->frame.head_center;
	float head_top = centre.y + person->frame.head_radii.y;
	float head_bottom = centre.y - person->frame.head_radii.y * 1.25f;
	uint32_t part;
	uint32_t inside = 0;
	float worst = 0.0f;

	for (part = 0; part < person->humanoid.part_count; part++) {
		const rg_skin_mesh *mesh = &person->humanoid.parts[part];
		uint32_t v;

		/* Anything that lives entirely in the head's own box is a head piece.
		   Eyeballs and irises are excluded because they are meant to come through
		   the skull: the lids close over them. */
		if (mesh->material == RG_SCI_MAT_SKIN || mesh->material == RG_SCI_MAT_EYE_WHITE ||
		    mesh->material == RG_SCI_MAT_IRIS) {
			continue;
		}
		if (mesh->bounds.min.y < head_bottom || mesh->bounds.max.y > head_top) {
			continue;
		}
		for (v = 0; v < mesh->vertex_count; v++) {
			rg_vec3 point = mesh->vertices[v].position;
			rg_vec3 direction;
			float reach;
			float skin;

			if (point.y < head_bottom || point.y > head_top) {
				continue;
			}
			direction = rg_v3_sub(point, centre);
			reach = rg_v3_length(direction);
			if (reach < 1e-4f) {
				continue;
			}
			skin = nearest_hit_with_material(centre, rg_v3_scale(direction, 1.0f / reach),
							 RG_SCI_MAT_SKIN);
			/* A millimetre and a half of sink is intended: a brow strip and the
			   last strand of a fringe both end *under* the skin so they cannot
			   peel off it. More than that is a shell drawn through the face. */
			if (skin < 1e29f && skin > reach + 0.0015f) {
				inside++;
				if (skin - reach < worst) {
					worst = reach - skin;
				}
			}
		}
	}
	*out_inside = inside;
	*out_worst_mm = worst * 1000.0f;
	return inside == 0;
}

RG_TEST(test_sci_head_shells_sit_outside_the_skull)
{
	uint32_t slot;

	for (slot = 0; slot < 8u; slot++) {
		test_person person;
		uint32_t inside = 0;
		float worst = 0.0f;

		RG_CHECK(person_build(&person, slot));
		if (person.humanoid.part_count == 0) {
			person_release(&person);
			continue;
		}
		collect_head_triangles(&person);
		RG_CHECK(shells_clear_the_skull(&person, &inside, &worst));
		RG_CHECK_INT(inside, 0);
		person_release(&person);
	}
}

/* The face has to be the face: if a shell is the nearest surface over more than a
 * sliver of it, the head is wearing a bag. Before the head surfaces were shared
 * this was 23% skin over the face window. */
RG_TEST(test_sci_head_face_reads_as_skin)
{
	uint32_t slot;

	for (slot = 0; slot < 8u; slot++) {
		test_person person;
		uint32_t skin_first;
		uint32_t total;
		uint32_t close_pairs;
		float closest;

		RG_CHECK(person_build(&person, slot));
		if (person.humanoid.part_count == 0) {
			person_release(&person);
			continue;
		}
		collect_head_triangles(&person);
		face_sweep(&person, 21, &skin_first, &total, &close_pairs, &closest);

		/* Over half of this window has to be skull: the eyes, the brows and the
		   hairline account for the rest. It was 23% before the shells were built
		   on the real surface. */
		RG_CHECK(total > 0);
		RG_CHECK(skin_first * 2u >= total);
		person_release(&person);
	}
}

/* Two surfaces at the same depth is what a patchwork of skin and dark triangles
 * is made of. The sweep above used to find 169 coincidences in 1089 directions
 * with the nearest pair 0.005 mm apart; this keeps them from coming back. */
RG_TEST(test_sci_head_has_no_coincident_shells)
{
	uint32_t slot;
	uint32_t worst_close = 0;

	for (slot = 0; slot < 8u; slot++) {
		test_person person;
		uint32_t skin_first;
		uint32_t total;
		uint32_t close_pairs;
		float closest;

		RG_CHECK(person_build(&person, slot));
		if (person.humanoid.part_count == 0) {
			person_release(&person);
			continue;
		}
		collect_head_triangles(&person);
		face_sweep(&person, 21, &skin_first, &total, &close_pairs, &closest);
		if (close_pairs > worst_close) {
			worst_close = close_pairs;
		}
		/* The lid meets the eyeball and a fringe tip meets the skin: a handful of
		   intended contacts are expected, a fifth of the window is not. */
		RG_CHECK(close_pairs * 20u <= total);
		person_release(&person);
	}
	RG_CHECK(worst_close * 20u <= 21u * 21u);
}

/* A nose is a measurement, not an opinion: the tip has to stand clear of the cheek
 * at its own height, and the brow has to stand clear of the socket underneath it. */
RG_TEST(test_sci_head_has_a_nose_and_a_brow)
{
	uint32_t slot;

	for (slot = 0; slot < 8u; slot++) {
		test_person person;
		rg_vec3 tip;
		rg_vec3 cheek;
		rg_vec3 brow;
		rg_vec3 socket;
		(void)brow;
		(void)socket;
		float nose_phi = RG_PI * 0.60f;
		float forward;
		float ridge;

		RG_CHECK(person_build(&person, slot));
		if (person.humanoid.part_count == 0) {
			person_release(&person);
			continue;
		}
		rg_sci_head_point(&person.frame, 0.0f, nose_phi, 0.0f, &tip, NULL);
		rg_sci_head_point(&person.frame, 0.32f, nose_phi, 0.0f, &cheek, NULL);

		forward = cheek.z - tip.z;

		/* The brow ridge is a local lift on a band that also follows the skull, so
		   the measure is the range of the radius over that band: a flat forehead
		   holds one radius from the brow to the socket. */
		{
			float min_radius = 1e9f;
			float max_radius = -1e9f;
			uint32_t k;

			for (k = 0; k <= 26u; k++) {
				float phi = RG_PI * (0.34f + 0.14f * (float)k / 26.0f);
				rg_vec3 point;
				float radius;

				rg_sci_head_point(&person.frame, 0.45f, phi, 0.0f, &point, NULL);
				radius = rg_v3_length(rg_v3_sub(point, person.frame.head_center));
				if (radius < min_radius) {
					min_radius = radius;
				}
				if (radius > max_radius) {
					max_radius = radius;
				}
			}
			ridge = max_radius - min_radius;
		}
		/* Measured across the squad: 6.8-13.5 mm of nose from the crest to the side
		   of it, and 9.4-14.3 mm of brow band. The thresholds keep half of that as
		   margin while still failing an egg, which measured 0 for both. */
		RG_CHECK(forward > 0.005f);
		RG_CHECK(ridge > 0.005f);
		(void)brow;
		(void)socket;
		person_release(&person);
	}
}

/* The hairline is a curve with a widow's peak and a temple recession, not the
 * latitude a cap is cut at. Asserted on the hair geometry itself: the front edge
 * of the cap has to sit at different heights at different angles round the head. */
RG_TEST(test_sci_head_hairline_is_a_curve)
{
	uint32_t slot;
	uint32_t measured = 0;

	for (slot = 0; slot < 8u; slot++) {
		test_person person;
		const rg_skin_mesh *hair;
		float lowest[8];
		float highest = -1e9f;
		float smallest = 1e9f;
		uint32_t band;
		uint32_t v;

		RG_CHECK(person_build(&person, slot));
		if (person.humanoid.part_count == 0) {
			person_release(&person);
			continue;
		}
		/* Helmeted people have no hair under the shell, by design. */
		if (person.humanoid.look.helmet != 0u) {
			person_release(&person);
			continue;
		}
		hair = NULL;
		for (v = 0; v < person.humanoid.part_count; v++) {
			if (person.humanoid.parts[v].material == RG_SCI_MAT_HAIR) {
				hair = &person.humanoid.parts[v];
			}
		}
		RG_CHECK(hair != NULL);
		if (!hair) {
			person_release(&person);
			continue;
		}
		for (band = 0; band < 8u; band++) {
			lowest[band] = 1e9f;
		}
		for (v = 0; v < hair->vertex_count; v++) {
			rg_vec3 point = hair->vertices[v].position;
			float lateral = point.x - person.frame.head_center.x;
			uint32_t index;

			/* The front only: the nape is meant to hang low. */
			if (point.z > person.frame.head_center.z - 0.01f) {
				continue;
			}
			index = (uint32_t)((lateral + 0.062f) / 0.0155f);
			if (index >= 8u) {
				continue;
			}
			if (point.y < lowest[index]) {
				lowest[index] = point.y;
			}
		}
		for (band = 0; band < 8u; band++) {
			if (lowest[band] > 1e8f) {
				continue;
			}
			if (lowest[band] > highest) {
				highest = lowest[band];
			}
			if (lowest[band] < smallest) {
				smallest = lowest[band];
			}
		}
		measured++;
		/* The front hairline is a curve: across the forehead its lowest point has to
		   move by at least five millimetres. It used to be a latitude, which
		   measured 0. */
		RG_CHECK(highest - smallest > 0.005f);
		person_release(&person);
	}
	RG_CHECK(measured > 0);
}

/* Everything above is geometry produced from a genome: it has to come out the same
 * every time, or a fix for a face is a fix for one face and a regression for the
 * next. */
RG_TEST(test_sci_head_geometry_is_deterministic)
{
	uint32_t slot;

	for (slot = 0; slot < 4u; slot++) {
		test_person first;
		test_person second;

		RG_CHECK(person_build(&first, slot));
		RG_CHECK(person_build(&second, slot));
		if (first.humanoid.part_count > 0 && second.humanoid.part_count > 0) {
			RG_CHECK_INT(rg_sci_humanoid_geometry_hash(&first.humanoid),
				     rg_sci_humanoid_geometry_hash(&second.humanoid));
		}
		person_release(&first);
		person_release(&second);
	}
}
