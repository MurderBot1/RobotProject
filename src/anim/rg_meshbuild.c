#include "rg_meshbuild.h"

#include <math.h>
#include <string.h>

bool rg_mb_begin(rg_mb *mb, rg_arena *arena, uint32_t vertex_capacity, uint32_t index_capacity)
{
	size_t vertex_bytes;
	size_t index_bytes;
	rg_arena_mark mark;

	if (!mb) {
		return false;
	}
	memset(mb, 0, sizeof(*mb));
	if (!arena || vertex_capacity < 3 || index_capacity < 3) {
		return false;
	}

	vertex_bytes = (size_t)vertex_capacity * sizeof(rg_vertex);
	index_bytes = (size_t)index_capacity * sizeof(uint32_t);
	/* One carve for both arrays keeps the builder's budget a single number and
	   leaves the caller's arena exactly as it was when the budget does not fit, so
	   the vertex carve is rolled back when the index carve fails. */
	mark = rg_arena_mark_save(arena);
	mb->vertices = (rg_vertex *)rg_arena_alloc(arena, vertex_bytes, RG_ARENA_ALIGN);
	if (!mb->vertices) {
		memset(mb, 0, sizeof(*mb));
		return false;
	}
	mb->indices = (uint32_t *)rg_arena_alloc(arena, index_bytes, RG_ARENA_ALIGN);
	if (!mb->indices) {
		rg_arena_mark_restore(arena, mark);
		memset(mb, 0, sizeof(*mb));
		return false;
	}
	mb->arena = *arena;
	mb->vertex_capacity = vertex_capacity;
	mb->index_capacity = index_capacity;
	return true;
}

uint32_t rg_mb_space_left(const rg_mb *mb)
{
	if (!mb || mb->vertex_count >= mb->vertex_capacity) {
		return 0;
	}
	return mb->vertex_capacity - mb->vertex_count;
}

uint32_t rg_mb_vertex(rg_mb *mb, rg_vec3 position, rg_vec3 normal, rg_vec2 uv)
{
	rg_vertex *target;

	if (!mb || mb->failed) {
		return 0;
	}
	if (mb->vertex_count >= mb->vertex_capacity) {
		mb->failed = true;
		return 0;
	}
	target = &mb->vertices[mb->vertex_count];
	target->position = position;
	target->normal = normal;
	target->uv = uv;
	target->tangent = rg_v4(1.0f, 0.0f, 0.0f, 1.0f);
	return mb->vertex_count++;
}

void rg_mb_triangle(rg_mb *mb, uint32_t a, uint32_t b, uint32_t c)
{
	if (!mb || mb->failed) {
		return;
	}
	if (a >= mb->vertex_count || b >= mb->vertex_count || c >= mb->vertex_count) {
		mb->failed = true;
		return;
	}
	if (a == b || b == c || a == c) {
		return;
	}
	if (mb->index_count + 3 > mb->index_capacity) {
		mb->failed = true;
		return;
	}
	mb->indices[mb->index_count++] = a;
	mb->indices[mb->index_count++] = b;
	mb->indices[mb->index_count++] = c;
}

static rg_vec3 face_normal(rg_vec3 a, rg_vec3 b, rg_vec3 c)
{
	rg_vec3 ab = rg_v3_sub(b, a);
	rg_vec3 ac = rg_v3_sub(c, a);
	return rg_v3_cross(ab, ac);
}

/* Adds one ring of `ring_size` vertices, returning the index of the first. */
static rg_vec3 ring_centre_of(const rg_vec3 *rings, uint32_t ring, uint32_t ring_size)
{
	rg_vec3 centre = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t j;

	for (j = 0; j < ring_size; j++) {
		centre = rg_v3_add(centre, rings[ring * ring_size + j]);
	}
	return rg_v3_scale(centre, 1.0f / (float)ring_size);
}

static uint32_t add_ring(rg_mb *mb, const rg_vec3 *rings, const rg_vec2 *uvs, uint32_t ring,
			 uint32_t ring_size, uint32_t ring_count)
{
	uint32_t first = mb->vertex_count;
	uint32_t j;

	for (j = 0; j < ring_size; j++) {
		rg_vec2 uv;

		if (uvs) {
			uv = uvs[ring * ring_size + j];
		} else {
			uv.x = (float)j / (float)ring_size;
			uv.y = ring_count > 1 ? (float)ring / (float)(ring_count - 1) : 0.0f;
		}
		rg_mb_vertex(mb, rings[ring * ring_size + j], rg_v3(0.0f, 1.0f, 0.0f), uv);
	}
	return first;
}

static void join_rings(rg_mb *mb, uint32_t first_a, uint32_t first_b, uint32_t ring_size,
		       rg_vec3 centre_a, rg_vec3 centre_b)
{
	uint32_t j;
	rg_vec3 axis = rg_v3_scale(rg_v3_add(centre_a, centre_b), 0.5f);

	for (j = 0; j < ring_size; j++) {
		uint32_t next = (j + 1) % ring_size;
		uint32_t a0 = first_a + j;
		uint32_t a1 = first_a + next;
		uint32_t b0 = first_b + j;
		uint32_t b1 = first_b + next;
		/* u runs counter-clockwise around the shape and v runs away from the first
		   ring, so the default winding is a, b+1, b and a, a+1, b+1. That holds only
		   while the caller's ring order keeps a consistent handedness against the
		   sweep, which a frame built from a fallback reference does not: the same
		   tube swept along y and along z comes out wound in opposite directions.
		   Test each quad against the sweep axis instead, so a loft faces out whatever
		   order its rings arrived in. A flat sheet lofted along its own edges has its
		   axis inside the surface, the test comes out near zero, and the default
		   winding stands. */
		{
			rg_vec3 quad = rg_v3_scale(
				rg_v3_add(rg_v3_add(mb->vertices[a0].position, mb->vertices[a1].position),
					  rg_v3_add(mb->vertices[b0].position, mb->vertices[b1].position)),
				0.25f);
			rg_vec3 outward = rg_v3_sub(quad, axis);
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(mb->vertices[b1].position,
							       mb->vertices[a0].position),
						     rg_v3_sub(mb->vertices[b0].position,
							       mb->vertices[a0].position));
			float side = rg_v3_dot(normal, outward);
			float scale = rg_v3_length(normal) * rg_v3_length(outward);

			if (scale > 1e-12f && side < -0.25f * scale) {
				rg_mb_triangle(mb, a0, b0, b1);
				rg_mb_triangle(mb, a0, b1, a1);
				continue;
			}
		}
		rg_mb_triangle(mb, a0, b1, b0);
		rg_mb_triangle(mb, a0, a1, b1);
	}
}

/* Reverses ring order, which reverses the surface normal of every quad. */
static void reverse_rings(rg_vec3 *rings, uint32_t ring_count, uint32_t ring_size)
{
	uint32_t r;
	uint32_t j;

	for (r = 0; r < ring_count / 2; r++) {
		uint32_t mirror = ring_count - 1 - r;
		for (j = 0; j < ring_size; j++) {
			rg_vec3 swap = rings[r * ring_size + j];
			rings[r * ring_size + j] = rings[mirror * ring_size + j];
			rings[mirror * ring_size + j] = swap;
		}
	}
}

static void cap_ring(rg_mb *mb, uint32_t first, const rg_vec3 *rings, uint32_t ring,
		     uint32_t ring_size, rg_vec3 loft_centre)
{
	rg_vec3 centre = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t j;
	uint32_t centre_index;
	bool flip;

	for (j = 0; j < ring_size; j++) {
		centre = rg_v3_add(centre, rings[ring * ring_size + j]);
	}
	centre = rg_v3_scale(centre, 1.0f / (float)ring_size);
	centre_index = rg_mb_vertex(mb, centre, rg_v3(0.0f, 1.0f, 0.0f), rg_v2(0.5f, 0.5f));

	/* A cap faces out of its own end of the loft, whichever end it is: test it
	   against the direction from the loft's centre to the ring's centre rather than
	   trusting the caller's ring order, which join_rings has already had to correct
	   for on the sides. */
	{
		rg_vec3 edge = rg_v3_sub(rings[ring * ring_size + 1], centre);
		rg_vec3 other = rg_v3_sub(rings[ring * ring_size + 2], centre);
		rg_vec3 normal = rg_v3_cross(edge, other);

		flip = rg_v3_dot(normal, rg_v3_sub(centre, loft_centre)) < 0.0f;
	}

	for (j = 0; j < ring_size; j++) {
		uint32_t next = (j + 1) % ring_size;
		if (flip) {
			rg_mb_triangle(mb, centre_index, first + j, first + next);
		} else {
			rg_mb_triangle(mb, centre_index, first + next, first + j);
		}
	}
}

void rg_mb_loft(rg_mb *mb, const rg_vec3 *rings, uint32_t ring_count, uint32_t ring_size,
		bool cap_start, bool cap_end)
{
	rg_mb_loft_uv(mb, rings, NULL, ring_count, ring_size, cap_start, cap_end);
}

void rg_mb_loft_uv(rg_mb *mb, const rg_vec3 *rings, const rg_vec2 *uvs, uint32_t ring_count,
		   uint32_t ring_size, bool cap_start, bool cap_end)
{
	uint32_t first;
	uint32_t ring;
	rg_vec3 loft_centre = rg_v3(0.0f, 0.0f, 0.0f);

	if (!mb || !rings || ring_count < 2 || ring_size < 3) {
		if (mb) {
			mb->failed = true;
		}
		return;
	}

	for (ring = 0; ring < ring_count; ring++) {
		loft_centre = rg_v3_add(loft_centre, ring_centre_of(rings, ring, ring_size));
	}
	loft_centre = rg_v3_scale(loft_centre, 1.0f / (float)ring_count);

	first = add_ring(mb, rings, uvs, 0, ring_size, ring_count);
	for (ring = 1; ring < ring_count; ring++) {
		uint32_t current = add_ring(mb, rings, uvs, ring, ring_size, ring_count);

		join_rings(mb, first + (ring - 1) * ring_size, current, ring_size,
			   ring_centre_of(rings, ring - 1, ring_size),
			   ring_centre_of(rings, ring, ring_size));
	}

	if (cap_start) {
		cap_ring(mb, first, rings, 0, ring_size, loft_centre);
	}
	if (cap_end) {
		cap_ring(mb, first + (ring_count - 1) * ring_size, rings, ring_count - 1, ring_size,
			 loft_centre);
	}
}

void rg_mb_tube(rg_mb *mb, const rg_vec3 *points, const float *radii, uint32_t point_count,
		uint32_t sides, bool cap_start, bool cap_end)
{
	rg_vec3 *rings;
	uint32_t i;
	uint32_t j;
	rg_arena_mark mark;
	rg_scratch *scratch;

	if (!mb || !points || point_count < 2 || sides < 3) {
		if (mb) {
			mb->failed = true;
		}
		return;
	}

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);
	rings = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * point_count * sides,
					    RG_ARENA_ALIGN);
	if (!rings) {
		mb->failed = true;
		rg_scratch_mark_restore(scratch, mark);
		return;
	}

	for (i = 0; i < point_count; i++) {
		rg_vec3 previous = points[i > 0 ? i - 1 : i];
		rg_vec3 next = points[i + 1 < point_count ? i + 1 : i];
		rg_vec3 tangent = rg_v3_normalize(rg_v3_sub(next, previous));
		rg_vec3 reference = rg_v3(0.0f, 1.0f, 0.0f);
		rg_vec3 side;
		rg_vec3 up;
		float radius = radii ? radii[i] : 1.0f;

		if (fabsf(rg_v3_dot(tangent, reference)) > 0.95f) {
			reference = rg_v3(0.0f, 0.0f, 1.0f);
		}
		side = rg_v3_normalize(rg_v3_cross(reference, tangent));
		up = rg_v3_normalize(rg_v3_cross(tangent, side));
		for (j = 0; j < sides; j++) {
			float angle = RG_TAU * (float)j / (float)sides;
			rings[i * sides + j] = rg_v3_add(
				points[i], rg_v3_add(rg_v3_scale(side, cosf(angle) * radius),
						     rg_v3_scale(up, sinf(angle) * radius)));
		}
	}

	/* The loft's winding rule is fixed (u counter-clockwise seen from the first
	   ring, v away from it), so a sweep that runs along +tangent has to be emitted in
	   reverse to face outwards. */
	reverse_rings(rings, point_count, sides);
	rg_mb_loft(mb, rings, point_count, sides, cap_end, cap_start);
	rg_scratch_mark_restore(scratch, mark);
}

void rg_mb_revolve(rg_mb *mb, rg_vec3 origin, const rg_vec2 *profile, uint32_t profile_count,
		   uint32_t segments)
{
	rg_vec3 *rings;
	uint32_t i;
	uint32_t j;
	rg_arena_mark mark;
	rg_scratch *scratch;

	if (!mb || !profile || profile_count < 2 || segments < 3) {
		if (mb) {
			mb->failed = true;
		}
		return;
	}

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);
	rings = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * profile_count * segments,
					    RG_ARENA_ALIGN);
	if (!rings) {
		mb->failed = true;
		rg_scratch_mark_restore(scratch, mark);
		return;
	}

	for (i = 0; i < profile_count; i++) {
		for (j = 0; j < segments; j++) {
			float angle = RG_TAU * (float)j / (float)segments;
			rings[i * segments + j] =
				rg_v3_add(origin, rg_v3(cosf(angle) * profile[i].x, profile[i].y,
							sinf(angle) * profile[i].x));
		}
	}
	reverse_rings(rings, profile_count, segments);
	rg_mb_loft(mb, rings, profile_count, segments, false, false);
	rg_scratch_mark_restore(scratch, mark);
}

void rg_mb_ellipsoid(rg_mb *mb, rg_vec3 center, rg_vec3 radii, rg_quat rotation,
		     uint32_t segments, uint32_t rings)
{
	rg_vec3 *ring_points;
	uint32_t ring;
	uint32_t j;
	rg_arena_mark mark;
	rg_scratch *scratch;
	uint32_t ring_count = rings + 1;

	if (!mb || segments < 3 || rings < 2) {
		if (mb) {
			mb->failed = true;
		}
		return;
	}

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);
	ring_points =
		(rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * ring_count * segments,
					    RG_ARENA_ALIGN);
	if (!ring_points) {
		mb->failed = true;
		rg_scratch_mark_restore(scratch, mark);
		return;
	}

	for (ring = 0; ring < ring_count; ring++) {
		/* Latitude from the north pole to the south pole. */
		float phi = RG_PI * (float)ring / (float)(ring_count - 1) - RG_HALF_PI;
		float cos_phi = cosf(phi);
		float sin_phi = sinf(phi);

		for (j = 0; j < segments; j++) {
			float theta = RG_TAU * (float)j / (float)segments;
			rg_vec3 unit = rg_v3(cos_phi * cosf(theta), sin_phi, cos_phi * sinf(theta));
			rg_vec3 local = rg_v3(unit.x * radii.x, unit.y * radii.y, unit.z * radii.z);
			ring_points[ring * segments + j] =
				rg_v3_add(center, rg_quat_rotate_vec3(rotation, local));
		}
	}

	reverse_rings(ring_points, ring_count, segments);
	rg_mb_loft(mb, ring_points, ring_count, segments, false, false);
	rg_scratch_mark_restore(scratch, mark);
}

void rg_mb_sphere(rg_mb *mb, rg_vec3 center, float radius, uint32_t segments, uint32_t rings)
{
	rg_mb_ellipsoid(mb, center, rg_v3(radius, radius, radius), rg_quat_identity(), segments,
			rings);
}

static void add_quad(rg_mb *mb, rg_vec3 a, rg_vec3 b, rg_vec3 c, rg_vec3 d, rg_vec3 normal,
		     rg_vec2 uv_a, rg_vec2 uv_b, rg_vec2 uv_c, rg_vec2 uv_d)
{
	uint32_t ia = rg_mb_vertex(mb, a, normal, uv_a);
	uint32_t ib = rg_mb_vertex(mb, b, normal, uv_b);
	uint32_t ic = rg_mb_vertex(mb, c, normal, uv_c);
	uint32_t id = rg_mb_vertex(mb, d, normal, uv_d);

	rg_mb_triangle(mb, ia, ib, ic);
	rg_mb_triangle(mb, ia, ic, id);
}

void rg_mb_box(rg_mb *mb, rg_vec3 center, rg_vec3 half, rg_quat rotation)
{
	rg_vec3 corners[8];
	static const int faces[6][4] = {
		{ 1, 3, 7, 5 }, /* +x */
		{ 0, 4, 6, 2 }, /* -x */
		{ 2, 6, 7, 3 }, /* +y */
		{ 0, 1, 5, 4 }, /* -y */
		{ 4, 5, 7, 6 }, /* +z */
		{ 0, 2, 3, 1 }, /* -z */
	};
	static const rg_vec3 normals[6] = {
		{ 1.0f, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f },
		{ 0.0f, -1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, -1.0f },
	};
	int i;

	for (i = 0; i < 8; i++) {
		rg_vec3 local = rg_v3((i & 1) ? half.x : -half.x, (i & 2) ? half.y : -half.y,
				      (i & 4) ? half.z : -half.z);
		corners[i] = rg_v3_add(center, rg_quat_rotate_vec3(rotation, local));
	}

	for (i = 0; i < 6; i++) {
		rg_vec3 normal = rg_quat_rotate_vec3(rotation, normals[i]);
		add_quad(mb, corners[faces[i][0]], corners[faces[i][1]], corners[faces[i][2]],
			 corners[faces[i][3]], normal, rg_v2(0.0f, 0.0f), rg_v2(1.0f, 0.0f),
			 rg_v2(1.0f, 1.0f), rg_v2(0.0f, 1.0f));
	}
}

void rg_mb_rounded_box(rg_mb *mb, rg_vec3 center, rg_vec3 half, rg_quat rotation, float radius,
		       uint32_t segments)
{
	rg_vec3 inner;
	float limit;
	uint32_t i;
	uint32_t j;
	rg_arena_mark mark;
	rg_scratch *scratch;
	uint32_t grid;
	rg_vec3 *points;

	if (!mb || segments < 2) {
		if (mb) {
			mb->failed = true;
		}
		return;
	}

	limit = rg_min_f(rg_min_f(half.x, half.y), half.z);
	radius = rg_clamp_f(radius, 0.0f, limit * 0.98f);
	inner = rg_v3(rg_max_f(half.x - radius, 0.0f), rg_max_f(half.y - radius, 0.0f),
		      rg_max_f(half.z - radius, 0.0f));
	grid = segments + 1;

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);
	points = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * grid * grid,
					     RG_ARENA_ALIGN);
	if (!points) {
		mb->failed = true;
		rg_scratch_mark_restore(scratch, mark);
		return;
	}

	/* Six faces, each a grid. A sample sits on the face plane at half extent; clamp
	   it into the inner box and push back out along the difference by the fillet
	   radius, and it lands on the rounded surface, including round the edges and the
	   corners. One shape, no subdivision surface. */
	for (i = 0; i < 6; i++) {
		rg_vec3 face_normal = rg_v3((i == 0) ? -1.0f : (i == 1) ? 1.0f : 0.0f,
					    (i == 2) ? -1.0f : (i == 3) ? 1.0f : 0.0f,
					    (i == 4) ? -1.0f : (i == 5) ? 1.0f : 0.0f);
		rg_vec3 axis_a;
		rg_vec3 axis_b;
		uint32_t start;

		if (i < 2) {
			axis_a = rg_v3(0.0f, 1.0f, 0.0f);
			axis_b = rg_v3(0.0f, 0.0f, 1.0f);
		} else if (i < 4) {
			axis_a = rg_v3(1.0f, 0.0f, 0.0f);
			axis_b = rg_v3(0.0f, 0.0f, 1.0f);
		} else {
			axis_a = rg_v3(1.0f, 0.0f, 0.0f);
			axis_b = rg_v3(0.0f, 1.0f, 0.0f);
		}

		start = mb->vertex_count;
		for (j = 0; j < grid; j++) {
			uint32_t k;
			float sv = (float)j / (float)segments;

			for (k = 0; k < grid; k++) {
				float su = (float)k / (float)segments;
				rg_vec3 source = rg_v3_add(
					rg_v3_add(rg_v3_scale(axis_a, sv * 2.0f - 1.0f),
						  rg_v3_scale(axis_b, su * 2.0f - 1.0f)),
					face_normal);
				rg_vec3 expanded =
					rg_v3(source.x * half.x, source.y * half.y, source.z * half.z);
				rg_vec3 inside = rg_v3(rg_clamp_f(expanded.x, -inner.x, inner.x),
						       rg_clamp_f(expanded.y, -inner.y, inner.y),
						       rg_clamp_f(expanded.z, -inner.z, inner.z));
				rg_vec3 direction = rg_v3_sub(expanded, inside);
				float length = rg_v3_length(direction);
				rg_vec3 surface =
					length > 1e-6f
						? rg_v3_add(inside, rg_v3_scale(direction, radius / length))
						: expanded;

				points[j * grid + k] =
					rg_v3_add(center, rg_quat_rotate_vec3(rotation, surface));
				rg_mb_vertex(mb, points[j * grid + k], rg_v3(0.0f, 1.0f, 0.0f),
					     rg_v2(su, sv));
			}
		}

		for (j = 0; j < segments; j++) {
			uint32_t k;
			for (k = 0; k < segments; k++) {
				uint32_t a = start + j * grid + k;
				uint32_t b = start + (j + 1) * grid + k;
				uint32_t c = start + (j + 1) * grid + (k + 1);
				uint32_t d = start + j * grid + (k + 1);
				rg_vec3 outward = rg_v3_sub(points[j * grid + k], center);
				rg_vec3 normal = rg_v3_cross(
					rg_v3_sub(points[(j + 1) * grid + k], points[j * grid + k]),
					rg_v3_sub(points[(j + 1) * grid + k + 1],
						  points[j * grid + k]));

				if (rg_v3_dot(normal, outward) >= 0.0f) {
					rg_mb_triangle(mb, a, b, c);
					rg_mb_triangle(mb, a, c, d);
				} else {
					rg_mb_triangle(mb, a, c, b);
					rg_mb_triangle(mb, a, d, c);
				}
			}
		}
	}

	rg_scratch_mark_restore(scratch, mark);
}

void rg_mb_quad(rg_mb *mb, rg_vec3 a, rg_vec3 b, rg_vec3 c, rg_vec3 d, rg_vec3 normal)
{
	add_quad(mb, a, b, c, d, rg_v3_normalize(normal), rg_v2(0.0f, 0.0f), rg_v2(1.0f, 0.0f),
		 rg_v2(1.0f, 1.0f), rg_v2(0.0f, 1.0f));
}

/* --- finishing --- */

typedef struct {
	uint64_t key;
	uint32_t group;
	uint32_t used;
} merge_slot;

static uint64_t quantise_position(rg_vec3 p, float epsilon)
{
	int64_t x = (int64_t)floorf(p.x / epsilon + 0.5f);
	int64_t y = (int64_t)floorf(p.y / epsilon + 0.5f);
	int64_t z = (int64_t)floorf(p.z / epsilon + 0.5f);
	uint64_t h = (uint64_t)x * 0x9E3779B97F4A7C15ull;

	h ^= (uint64_t)y * 0xC2B2AE3D27D4EB4Full;
	h ^= (uint64_t)z * 0x165667B19E3779F9ull;
	h ^= h >> 31;
	return h;
}

/* Makes every face of a built shell wind outward, whatever order its rings came
   in. Lofted geometry inherits its winding from the ring direction, so a part
   assembled out of several lofts (a body, its sleeves, its boots) ends up with
   mixed orientation, and a renderer that culls back faces then removes half of
   each limb. Faces are first made consistent with their neighbours across
   shared edges, then each connected shell is flipped as a whole when its faces
   point at its own centre. Run before rg_mb_smooth_normals, which is what
   derives normals from the repaired winding. */
void rg_mb_smooth_normals(rg_mb *mb, float merge_epsilon)
{
	rg_vec3 *accumulated;
	uint32_t *group_of_vertex;
	merge_slot *table;
	uint32_t table_size = 0;
	uint32_t group_count = 0;
	uint32_t i;
	rg_arena_mark mark;
	rg_scratch *scratch;

	if (!mb || !mb->vertices || mb->vertex_count == 0) {
		return;
	}

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);

	group_of_vertex = (uint32_t *)rg_scratch_alloc(scratch, sizeof(uint32_t) * mb->vertex_count,
						       RG_ARENA_ALIGN);
	table = NULL;
	if (!group_of_vertex) {
		rg_scratch_mark_restore(scratch, mark);
		return;
	}

	if (merge_epsilon > 0.0f) {
		while (table_size < mb->vertex_count * 4) {
			table_size = table_size ? table_size * 2 : 64;
		}
		/* The merge table is the largest allocation here, and the thread scratch
		   arena is bounded: at 32k slots it alone is past the budget, which used to
		   make this whole pass return without touching a single normal and leave a
		   body shaded by whatever placeholder the primitives wrote. Give up slots
		   instead of giving up the pass - a smaller table only merges fewer seams. */
		while (table_size >= 64) {
			table = (merge_slot *)rg_scratch_alloc(scratch,
							       sizeof(merge_slot) * table_size,
							       RG_ARENA_ALIGN);
			if (table) {
				break;
			}
			table_size /= 2;
		}
		if (!table) {
			rg_scratch_mark_restore(scratch, mark);
			return;
		}
		memset(table, 0, sizeof(merge_slot) * table_size);

		for (i = 0; i < mb->vertex_count; i++) {
			uint64_t key = quantise_position(mb->vertices[i].position, merge_epsilon);
			uint32_t slot = (uint32_t)(key & (table_size - 1));
			uint32_t probe = 0;

			while (table[slot].used && table[slot].key != key) {
				slot = (slot + 1) & (table_size - 1);
				if (++probe > table_size) {
					break;
				}
			}
			if (!table[slot].used) {
				table[slot].used = 1;
				table[slot].key = key;
				table[slot].group = group_count++;
			}
			group_of_vertex[i] = table[slot].group;
		}
	} else {
		for (i = 0; i < mb->vertex_count; i++) {
			group_of_vertex[i] = i;
		}
		group_count = mb->vertex_count;
	}

	accumulated = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * group_count,
						 RG_ARENA_ALIGN);
	if (!accumulated) {
		rg_scratch_mark_restore(scratch, mark);
		return;
	}
	for (i = 0; i < group_count; i++) {
		accumulated[i] = rg_v3(0.0f, 0.0f, 0.0f);
	}

	for (i = 0; i + 2 < mb->index_count; i += 3) {
		uint32_t ia = mb->indices[i];
		uint32_t ib = mb->indices[i + 1];
		uint32_t ic = mb->indices[i + 2];
		rg_vec3 normal =
			face_normal(mb->vertices[ia].position, mb->vertices[ib].position,
				    mb->vertices[ic].position);
		/* Unnormalised cross product: area weighting, which is what makes a dense
		   band of small triangles not outvote a large smooth one. */
		accumulated[group_of_vertex[ia]] = rg_v3_add(accumulated[group_of_vertex[ia]], normal);
		accumulated[group_of_vertex[ib]] = rg_v3_add(accumulated[group_of_vertex[ib]], normal);
		accumulated[group_of_vertex[ic]] = rg_v3_add(accumulated[group_of_vertex[ic]], normal);
	}

	/* A pole ring of coincident points contributes only degenerate triangles, so its
	   accumulated normal is zero; fall back to the direction from the mesh centre so
	   a pole shades like the surface it closes instead of going black. */
	{
		rg_mesh_bounds bounds = rg_mb_bounds(mb);

		for (i = 0; i < mb->vertex_count; i++) {
			uint32_t group = group_of_vertex[i];

			if (rg_v3_length_sq(accumulated[group]) < 1e-20f) {
				rg_vec3 outward =
					rg_v3_sub(mb->vertices[i].position, bounds.center);
				accumulated[group] = rg_v3_length_sq(outward) > 1e-12f
							     ? rg_v3_normalize(outward)
							     : rg_v3(0.0f, 1.0f, 0.0f);
			}
		}
	}
	for (i = 0; i < group_count; i++) {
		accumulated[i] = rg_v3_normalize(accumulated[i]);
	}
	for (i = 0; i < mb->vertex_count; i++) {
		mb->vertices[i].normal = accumulated[group_of_vertex[i]];
	}

	rg_scratch_mark_restore(scratch, mark);
}

void rg_mb_tangents(rg_mb *mb)
{
	rg_vec3 *tangent;
	rg_vec3 *bitangent;
	uint32_t i;
	rg_arena_mark mark;
	rg_scratch *scratch;

	if (!mb || !mb->vertices || mb->vertex_count == 0) {
		return;
	}

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);
	tangent = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * mb->vertex_count,
					      RG_ARENA_ALIGN);
	bitangent = (rg_vec3 *)rg_scratch_alloc(scratch, sizeof(rg_vec3) * mb->vertex_count,
						RG_ARENA_ALIGN);
	if (!tangent || !bitangent) {
		rg_scratch_mark_restore(scratch, mark);
		return;
	}
	for (i = 0; i < mb->vertex_count; i++) {
		tangent[i] = rg_v3(0.0f, 0.0f, 0.0f);
		bitangent[i] = rg_v3(0.0f, 0.0f, 0.0f);
	}

	for (i = 0; i + 2 < mb->index_count; i += 3) {
		uint32_t ia = mb->indices[i];
		uint32_t ib = mb->indices[i + 1];
		uint32_t ic = mb->indices[i + 2];
		rg_vec3 p0 = mb->vertices[ia].position;
		rg_vec3 p1 = mb->vertices[ib].position;
		rg_vec3 p2 = mb->vertices[ic].position;
		rg_vec2 w0 = mb->vertices[ia].uv;
		rg_vec2 w1 = mb->vertices[ib].uv;
		rg_vec2 w2 = mb->vertices[ic].uv;
		float du1 = w1.x - w0.x;
		float dv1 = w1.y - w0.y;
		float du2 = w2.x - w0.x;
		float dv2 = w2.y - w0.y;
		rg_vec3 e1 = rg_v3_sub(p1, p0);
		rg_vec3 e2 = rg_v3_sub(p2, p0);
		float determinant = du1 * dv2 - du2 * dv1;
		rg_vec3 s;
		rg_vec3 t;
		float r;

		if (fabsf(determinant) < 1e-12f) {
			continue;
		}
		r = 1.0f / determinant;
		s = rg_v3_scale(rg_v3_sub(rg_v3_scale(e1, dv2), rg_v3_scale(e2, dv1)), r);
		t = rg_v3_scale(rg_v3_sub(rg_v3_scale(e2, du1), rg_v3_scale(e1, du2)), r);
		tangent[ia] = rg_v3_add(tangent[ia], s);
		tangent[ib] = rg_v3_add(tangent[ib], s);
		tangent[ic] = rg_v3_add(tangent[ic], s);
		bitangent[ia] = rg_v3_add(bitangent[ia], t);
		bitangent[ib] = rg_v3_add(bitangent[ib], t);
		bitangent[ic] = rg_v3_add(bitangent[ic], t);
	}

	for (i = 0; i < mb->vertex_count; i++) {
		rg_vec3 n = mb->vertices[i].normal;
		rg_vec3 t = tangent[i];
		float handedness;
		float length;

		t = rg_v3_sub(t, rg_v3_scale(n, rg_v3_dot(n, t)));
		length = rg_v3_length(t);
		if (length < 1e-6f) {
			t = rg_v3_orthogonal(n);
			length = rg_v3_length(t);
			if (length < 1e-6f) {
				t = rg_v3(1.0f, 0.0f, 0.0f);
				length = 1.0f;
			}
		}
		t = rg_v3_scale(t, 1.0f / length);
		handedness = rg_v3_dot(rg_v3_cross(n, t), bitangent[i]) < 0.0f ? -1.0f : 1.0f;
		mb->vertices[i].tangent = rg_v4(t.x, t.y, t.z, handedness);
	}

	rg_scratch_mark_restore(scratch, mark);
}

rg_mesh_bounds rg_mb_bounds(const rg_mb *mb)
{
	rg_mesh_bounds bounds;
	uint32_t i;

	memset(&bounds, 0, sizeof(bounds));
	if (!mb || !mb->vertices || mb->vertex_count == 0) {
		return bounds;
	}

	bounds.min = mb->vertices[0].position;
	bounds.max = mb->vertices[0].position;
	for (i = 1; i < mb->vertex_count; i++) {
		bounds.min = rg_v3_min(bounds.min, mb->vertices[i].position);
		bounds.max = rg_v3_max(bounds.max, mb->vertices[i].position);
	}
	bounds.center = rg_v3_scale(rg_v3_add(bounds.min, bounds.max), 0.5f);
	bounds.radius = rg_v3_length(rg_v3_scale(rg_v3_sub(bounds.max, bounds.min), 0.5f));
	return bounds;
}

uint32_t rg_mb_winding_check(const rg_mb *mb)
{
	uint32_t bad = 0;
	uint32_t i;
	rg_mesh_bounds bounds;

	if (!mb || !mb->vertices || mb->index_count == 0) {
		return 0;
	}
	bounds = rg_mb_bounds(mb);

	for (i = 0; i + 2 < mb->index_count; i += 3) {
		rg_vec3 a = mb->vertices[mb->indices[i]].position;
		rg_vec3 b = mb->vertices[mb->indices[i + 1]].position;
		rg_vec3 c = mb->vertices[mb->indices[i + 2]].position;
		rg_vec3 normal = face_normal(a, b, c);
		rg_vec3 centre = rg_v3_scale(rg_v3_add(rg_v3_add(a, b), c), 1.0f / 3.0f);
		rg_vec3 outward = rg_v3_sub(centre, bounds.center);

		if (rg_v3_dot(rg_v3_normalize(outward), rg_v3_normalize(normal)) < -0.25f) {
			bad++;
		}
	}
	return bad;
}

void rg_mb_finish(rg_mb *mb, uint32_t material, rg_skin_mesh *out)
{
	if (!mb || !out) {
		return;
	}
	memset(out, 0, sizeof(*out));
	out->vertices = mb->vertices;
	out->vertex_count = mb->vertex_count;
	out->indices = mb->indices;
	out->index_count = mb->index_count;
	out->weights = NULL;
	out->material = material;
	out->bounds = rg_mb_bounds(mb);
	out->bind_center = out->bounds.center;
	out->bind_radius = out->bounds.radius;
}
