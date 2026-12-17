#include "rg_sci_parts.h"

#include <math.h>

/* Clothing and role equipment for the field scientists.
 *
 * Every shell here is cut from the same torso and limb rings the body is lofted
 * from, at a fixed outward offset. That is the only reason a garment fits a
 * 1.58 m person and a 1.94 m person without a per-person fitting pass: the body
 * is the pattern. The layering is the silhouette argument of the whole design, so
 * the offsets are named rather than sprinkled:
 *
 *   body skin            0 mm
 *   suit shell        10-17 mm  padding, so the suit is not a second skin
 *   soft panels       16-18 mm  seams and pocket edges, raised 4-5 mm
 *   webbing and gear  20-22 mm  straps and packs sit on the panels, never under
 *
 * Winding is decided against the geometry, never against a builder's convention:
 * loft_shell winds each quad from its own radial direction and closes its own
 * ends, and the shared loft's convention moved under this file while it was being
 * written. A suit panel that silently renders inside-out is the one failure this
 * world cannot afford to find in a screenshot.
 */

enum {
	SEG_TORSO = 24, /* the body rings are finer; cloth does not need them finer */
	SEG_LIMB = 16,
	SEG_FINGER = 6,
	SEG_TRIM = 5,
	SEG_GEAR = 10,
	SWEEP_MAX_POINTS = 40,
	SWEEP_MAX_SIDES = 8,
	LOFT_MAX_RINGS = 48
};

#define SUIT_PAD 0.012f
#define PANEL_PAD 0.017f
#define STRAP_PAD 0.021f
#define CLOTH_SMOOTH 0.0015f

/* The suit's own padding, by torso parameter and by limb. Everything worn on top
 * of the suit is placed against this: a band whose ends are not inside the garment
 * underneath it is a floating ring, and a band coplanar with it z-fights. Both were
 * visible on the shoulders and the sternum before these tables were shared. */
static const float suit_heights[10] = { 0.02f, 0.12f, 0.25f, 0.38f, 0.50f,
					0.62f, 0.74f, 0.85f, 0.94f, 1.00f };
static const float suit_pads[10] = { 0.011f, 0.015f, 0.013f, 0.016f, 0.015f,
				     0.014f, 0.017f, 0.014f, 0.012f, 0.011f };
static const float upper_t_table[5] = { 0.02f, 0.24f, 0.52f, 0.78f, 0.96f };
static const float upper_pad_table[5] = { 0.017f, 0.014f, 0.013f, 0.015f, 0.023f };
static const float fore_t_table[4] = { 0.04f, 0.28f, 0.62f, 0.93f };
static const float fore_pad_table[4] = { 0.023f, 0.015f, 0.012f, 0.016f };
static const float thigh_t_table[5] = { 0.04f, 0.24f, 0.48f, 0.72f, 0.95f };
static const float thigh_pad_table[5] = { 0.012f, 0.016f, 0.016f, 0.014f, 0.019f };
static const float shin_t_table[4] = { 0.02f, 0.22f, 0.44f, 0.66f };
static const float shin_pad_table[4] = { 0.022f, 0.014f, 0.015f, 0.022f };

static float table_at(const float *xs, const float *ys, uint32_t count, float x)
{
	uint32_t i;

	if (x <= xs[0]) {
		return ys[0];
	}
	for (i = 0; i + 1 < count; i++) {
		if (x <= xs[i + 1]) {
			float u = (x - xs[i]) / rg_max_f(xs[i + 1] - xs[i], 1e-6f);

			return rg_lerp_f(ys[i], ys[i + 1], u);
		}
	}
	return ys[count - 1];
}

static float suit_offset_at(float t)
{
	return table_at(suit_heights, suit_pads, 10, t);
}

static float limb_sleeve_offset(rg_sci_bone bone, float t, float scale)
{
	switch (bone) {
	case RG_SCI_BONE_UPPERARM_L:
	case RG_SCI_BONE_UPPERARM_R:
		return table_at(upper_t_table, upper_pad_table, 5, rg_clamp01(t)) +
		       (scale - 1.0f) * 0.02f;
	case RG_SCI_BONE_FOREARM_L:
	case RG_SCI_BONE_FOREARM_R:
		return table_at(fore_t_table, fore_pad_table, 4, rg_clamp01(t)) +
		       (scale - 1.0f) * 0.02f;
	case RG_SCI_BONE_THIGH_L:
	case RG_SCI_BONE_THIGH_R:
		return table_at(thigh_t_table, thigh_pad_table, 5, rg_clamp01(t)) +
		       (scale - 1.0f) * 0.02f;
	case RG_SCI_BONE_SHIN_L:
	case RG_SCI_BONE_SHIN_R:
		return table_at(shin_t_table, shin_pad_table, 4, rg_clamp01(t)) +
		       (scale - 1.0f) * 0.02f;
	default:
		return 0.016f;
	}
}

/* --- frames and rings -------------------------------------------------- */

static float bone_length(const rg_sci_frame *frame, rg_sci_bone bone)
{
	if (!frame || !frame->skeleton || bone >= RG_SCI_BONE_COUNT) {
		return 0.0f;
	}
	return frame->skeleton->bones[bone].length;
}

/* A point `t` of the way down a bone, the parameter every limb ring, sleeve band
 * and strap samples in. */
static rg_vec3 bone_at(const rg_sci_frame *frame, rg_sci_bone bone, float t)
{
	return rg_sci_bone_point(frame, bone, t * bone_length(frame, bone));
}

static rg_sci_bone arm_bone(rg_sci_bone left, bool is_left)
{
	if (is_left) {
		return left;
	}
	return (rg_sci_bone)((int)left + (RG_SCI_BONE_UPPERARM_R - RG_SCI_BONE_UPPERARM_L));
}

static rg_sci_bone leg_bone(rg_sci_bone left, bool is_left)
{
	if (is_left) {
		return left;
	}
	return (rg_sci_bone)((int)left + (RG_SCI_BONE_THIGH_R - RG_SCI_BONE_THIGH_L));
}

static float lateral_sign(bool is_left)
{
	return is_left ? 1.0f : -1.0f;
}

static void ring_centre(const rg_vec3 *ring, uint32_t count, rg_vec3 *out)
{
	rg_vec3 sum = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t i;

	for (i = 0; i < count; i++) {
		sum = rg_v3_add(sum, ring[i]);
	}
	*out = count > 0 ? rg_v3_scale(sum, 1.0f / (float)count) : sum;
}

/* The ring vertex most nearly facing `direction`; gear is hung by compass
 * direction rather than by vertex index so it lands on the same side of the body
 * whichever way a ring helper chose to run. */
static rg_vec3 ring_point_toward(const rg_vec3 *ring, uint32_t count, rg_vec3 direction)
{
	rg_vec3 centre;
	rg_vec3 best;
	float best_dot = -1e30f;
	uint32_t i;

	ring_centre(ring, count, &centre);
	best = ring[0];
	for (i = 0; i < count; i++) {
		rg_vec3 radial = rg_v3_sub(ring[i], centre);
		float d = radial.x * direction.x + radial.z * direction.z;

		if (d > best_dot) {
			best_dot = d;
			best = ring[i];
		}
	}
	return best;
}

/* Closes the end of a shell with a fan that faces `facing`, tested per triangle so
 * it comes out right whichever way the ring runs. `ring_first` is the mesh index
 * of ring[0]; the fan centre is appended after it. */
static void cap_ring_outward(rg_mb *mb, const rg_vec3 *ring, uint32_t count,
			     uint32_t ring_first, rg_vec3 facing)
{
	rg_vec3 centre;
	uint32_t hub;
	uint32_t i;

	if (count < 3) {
		return;
	}
	ring_centre(ring, count, &centre);
	hub = rg_mb_vertex(mb, centre, rg_v3_normalize(facing), rg_v2(0.5f, 0.5f));
	for (i = 0; i < count; i++) {
		uint32_t next = (i + 1) % count;
		rg_vec3 normal =
			rg_v3_cross(rg_v3_sub(ring[i], centre), rg_v3_sub(ring[next], centre));

		if (rg_v3_length(normal) < 1e-12f) {
			continue;
		}
		if (rg_v3_dot(normal, facing) >= 0.0f) {
			rg_mb_triangle(mb, hub, ring_first + i, ring_first + next);
		} else {
			rg_mb_triangle(mb, hub, ring_first + next, ring_first + i);
		}
	}
}

/* Lofts a closed shell and caps both ends outward. The quads are emitted here
 * rather than through rg_mb_loft because each face is wound against its own radial
 * direction, measured from the spine of the loft, which no builder's convention
 * can invert. */
static uint32_t loft_shell(rg_mb *mb, const rg_vec3 *rings, uint32_t ring_count,
			   uint32_t ring_size, bool cap_start, bool cap_end)
{
	rg_vec3 centres[LOFT_MAX_RINGS];
	uint32_t first;
	uint32_t i;
	uint32_t j;

	if (!mb || !rings || ring_count < 2 || ring_count > LOFT_MAX_RINGS || ring_size < 3) {
		return 0;
	}
	first = mb->vertex_count;
	for (i = 0; i < ring_count; i++) {
		ring_centre(rings + (size_t)i * ring_size, ring_size, &centres[i]);
		for (j = 0; j < ring_size; j++) {
			rg_mb_vertex(mb, rings[(size_t)i * ring_size + j],
				     rg_v3(0.0f, 1.0f, 0.0f),
				     rg_v2((float)j / (float)ring_size,
					   (float)i / (float)(ring_count - 1)));
		}
	}
	for (i = 0; i + 1 < ring_count; i++) {
		rg_vec3 spine = rg_v3_scale(rg_v3_add(centres[i], centres[i + 1]), 0.5f);
		uint32_t ring_a = first + i * ring_size;
		uint32_t ring_b = ring_a + ring_size;

		for (j = 0; j < ring_size; j++) {
			uint32_t next = (j + 1) % ring_size;
			rg_vec3 a = rings[(size_t)i * ring_size + j];
			rg_vec3 b = rings[(size_t)(i + 1) * ring_size + j];
			rg_vec3 d = rings[(size_t)i * ring_size + next];
			rg_vec3 ref = rg_v3_sub(rg_v3_scale(rg_v3_add(a, b), 0.5f), spine);
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(b, a), rg_v3_sub(d, a));

			/* A collapsed ring (an ellipsoid pole) has no quad to wind. */
			if (rg_v3_length(normal) < 1e-9f * rg_v3_length(ref) ||
			    rg_v3_length_sq(rg_v3_sub(d, a)) < 1e-14f ||
			    rg_v3_length_sq(rg_v3_sub(b, a)) < 1e-14f) {
				continue;
			}
			{
				/* A collapsed end ring (an ellipsoid pole) leaves one of the
				 * two triangles with two coincident corners: drop those and keep
				 * the sliver that does close the surface. */
				rg_vec3 far = rings[(size_t)(i + 1) * ring_size + next];
				bool first_ok = rg_v3_length_sq(rg_v3_sub(b, far)) > 1e-14f;
				bool second_ok = rg_v3_length_sq(rg_v3_sub(a, d)) > 1e-14f;

				if (rg_v3_dot(normal, ref) >= 0.0f) {
					if (first_ok) {
						rg_mb_triangle(mb, ring_a + j, ring_b + j,
							       ring_b + next);
					}
					if (second_ok) {
						rg_mb_triangle(mb, ring_a + j, ring_b + next,
							       ring_a + next);
					}
				} else {
					if (first_ok) {
						rg_mb_triangle(mb, ring_a + j, ring_b + next,
							       ring_b + j);
					}
					if (second_ok) {
						rg_mb_triangle(mb, ring_a + j, ring_a + next,
							       ring_b + next);
					}
				}
			}
		}
	}

	if (cap_start) {
		rg_vec3 axis = rg_v3_sub(centres[1], centres[0]);

		if (rg_v3_length(axis) > 1e-6f) {
			cap_ring_outward(mb, rings, ring_size, first, rg_v3_neg(axis));
		}
	}
	if (cap_end) {
		rg_vec3 axis = rg_v3_sub(centres[ring_count - 1], centres[ring_count - 2]);

		if (rg_v3_length(axis) > 1e-6f) {
			cap_ring_outward(mb, rings + (size_t)(ring_count - 1) * ring_size,
					 ring_size, first + (ring_count - 1) * ring_size, axis);
		}
	}
	return first;
}

/* Ellipsoid in the module's own loft, for the deltoid pad. */
static void ellipsoid_shell(rg_mb *mb, rg_vec3 centre, rg_vec3 radii, uint32_t segments,
			    uint32_t rings)
{
	rg_vec3 grid[10 * SEG_LIMB];
	uint32_t lat;
	uint32_t j;

	if (segments < 3 || segments > SEG_LIMB || rings < 2 || rings > 9) {
		return;
	}
	for (lat = 0; lat <= rings; lat++) {
		float phi = RG_PI * (float)lat / (float)rings - RG_HALF_PI;
		/* Snap the poles: a cosf() of 1e-8 leaves a ring of near-coincident
		   points whose quads have no usable normal. */
		float cphi = fabsf(phi) > 1.5533f ? 0.0f : cosf(phi);
		float sphi = sinf(phi);

		for (j = 0; j < segments; j++) {
			float theta = RG_TAU * (float)j / (float)segments;

			grid[(size_t)lat * segments + j] =
				rg_v3_add(centre, rg_v3(cphi * cosf(theta) * radii.x,
							sphi * radii.y,
							cphi * sinf(theta) * radii.z));
		}
	}
	loft_shell(mb, grid, rings + 1, segments, false, false);
}

/* Sweeps a tapering circular cross-section along a polyline or round a closed
 * loop: hoses, tool handles, the mast, antennae. For flat webbing and raised
 * panels use sweep_ribbon. */
static void sweep_path(rg_mb *mb, const rg_vec3 *points, float radius0, float radius1,
		       uint32_t count, uint32_t sides, bool loop)
{
	rg_vec3 rings[SWEEP_MAX_POINTS * SWEEP_MAX_SIDES];
	const rg_vec3 world_up = { 0.0f, 1.0f, 0.0f };
	const rg_vec3 world_z = { 0.0f, 0.0f, 1.0f };
	uint32_t ring_count;
	uint32_t i;
	uint32_t j;

	if (!mb || !points || count < 2 || sides < 3) {
		return;
	}
	if (count > SWEEP_MAX_POINTS) {
		count = SWEEP_MAX_POINTS;
	}
	if (sides > SWEEP_MAX_SIDES) {
		sides = SWEEP_MAX_SIDES;
	}
	ring_count = loop ? count + 1 : count;

	for (i = 0; i < ring_count; i++) {
		uint32_t at = i % count;
		rg_vec3 previous =
			points[loop ? (at + count - 1) % count : (at > 0 ? at - 1 : at)];
		rg_vec3 next = points[loop ? (at + 1) % count : (at + 1 < count ? at + 1 : at)];
		rg_vec3 tangent = rg_v3_normalize(rg_v3_sub(next, previous));
		rg_vec3 up_hint = world_up;
		rg_vec3 side;
		rg_vec3 up;
		float radius;

		if (fabsf(rg_v3_dot(tangent, up_hint)) > 0.92f) {
			up_hint = world_z;
		}
		side = rg_v3_normalize(rg_v3_cross(up_hint, tangent));
		up = rg_v3_normalize(rg_v3_cross(tangent, side));
		radius = loop ? radius0
			      : rg_lerp_f(radius0, radius1,
					  (float)i / (float)(ring_count - 1));
		for (j = 0; j < sides; j++) {
			float angle = RG_TAU * (float)j / (float)sides;

			rings[(size_t)i * sides + j] = rg_v3_add(
				points[at],
				rg_v3_add(rg_v3_scale(side, cosf(angle) * radius),
					  rg_v3_scale(up, -sinf(angle) * radius)));
		}
	}

	{
		uint32_t first = loft_shell(mb, rings, ring_count, sides, false, false);

		if (!loop) {
			cap_ring_outward(mb, rings, sides, first,
					 rg_v3_neg(rg_v3_sub(points[1], points[0])));
			cap_ring_outward(mb, rings + (size_t)(ring_count - 1) * sides, sides,
					 first + (ring_count - 1) * sides,
					 rg_v3_sub(points[count - 1], points[count - 2]));
		}
	}
}

/* A shallow arc swept over the surface: the raised strip a seam, a panel edge or a
 * pocket border is made of. Only the outward face exists and the two edges land
 * on the shell, so a strip is 4-5 mm proud without a tube's hidden inner half and
 * without a tube's cost. */
static void sweep_ribbon(rg_mb *mb, const rg_vec3 *points, const rg_vec3 *normals,
			 float half_width, float height, uint32_t count, uint32_t sides,
			 bool loop)
{
	rg_vec3 rings[SWEEP_MAX_POINTS * SWEEP_MAX_SIDES];
	uint32_t ring_count;
	uint32_t first;
	uint32_t i;
	uint32_t j;

	if (!mb || !points || !normals || count < 2 || sides < 3) {
		return;
	}
	if (count > SWEEP_MAX_POINTS) {
		count = SWEEP_MAX_POINTS;
	}
	if (sides > SWEEP_MAX_SIDES) {
		sides = SWEEP_MAX_SIDES;
	}
	ring_count = loop ? count + 1 : count;
	first = mb->vertex_count;

	for (i = 0; i < ring_count; i++) {
		uint32_t at = i % count;
		rg_vec3 previous =
			points[loop ? (at + count - 1) % count : (at > 0 ? at - 1 : at)];
		rg_vec3 next = points[loop ? (at + 1) % count : (at + 1 < count ? at + 1 : at)];
		rg_vec3 tangent = rg_v3_normalize(rg_v3_sub(next, previous));
		rg_vec3 normal = rg_v3_normalize(normals[at]);
		rg_vec3 side = rg_v3_cross(normal, tangent);
		float len = rg_v3_length(side);

		if (len < 1e-5f) {
			return;
		}
		side = rg_v3_scale(side, 1.0f / len);
		for (j = 0; j < sides; j++) {
			float u = -1.0f + 2.0f * (float)j / (float)(sides - 1);
			rg_vec3 p = rg_v3_add(
				points[at], rg_v3_add(rg_v3_scale(side, u * half_width),
						      rg_v3_scale(normal, height * (1.0f - u * u))));

			rings[(size_t)i * sides + j] = p;
			rg_mb_vertex(mb, p, normal,
				     rg_v2(0.5f + 0.5f * u, (float)i / (float)(ring_count - 1)));
		}
	}

	for (i = 0; i + 1 < ring_count; i++) {
		rg_vec3 reference = rg_v3_add(normals[i % count], normals[(i + 1) % count]);
		uint32_t ring_a = first + i * sides;
		uint32_t ring_b = ring_a + sides;

		for (j = 0; j + 1 < sides; j++) {
			rg_vec3 a = rings[(size_t)i * sides + j];
			rg_vec3 b = rings[(size_t)(i + 1) * sides + j];
			rg_vec3 d = rings[(size_t)i * sides + j + 1];
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(b, a), rg_v3_sub(d, a));

			if (rg_v3_length(normal) < 1e-12f) {
				continue;
			}
			if (rg_v3_dot(normal, reference) >= 0.0f) {
				rg_mb_triangle(mb, ring_a + j, ring_b + j, ring_b + j + 1);
				rg_mb_triangle(mb, ring_a + j, ring_b + j + 1, ring_a + j + 1);
			} else {
				rg_mb_triangle(mb, ring_a + j, ring_b + j + 1, ring_b + j);
				rg_mb_triangle(mb, ring_a + j, ring_a + j + 1, ring_b + j + 1);
			}
		}
	}
}

/* A cylinder standing on `base`: canisters, the torch barrel, the mast, the
 * specimen tank. Two chamfers read as a machined end without a bevel pass. */
static void cylinder(rg_mb *mb, rg_vec3 base, rg_vec3 axis, float radius, float height,
		     uint32_t segments)
{
	static const float steps[4] = { 0.0f, 0.05f, 0.95f, 1.0f };
	static const float bulge[4] = { 0.84f, 1.0f, 1.0f, 0.82f };
	rg_vec3 rings[4 * SEG_LIMB];
	rg_vec3 up = rg_v3_normalize(axis);
	rg_vec3 side = rg_v3_normalize(rg_v3_orthogonal(up));
	rg_vec3 front = rg_v3_cross(up, side);
	uint32_t i;
	uint32_t j;

	if (segments > SEG_LIMB) {
		segments = SEG_LIMB;
	}
	if (height < 1e-4f || radius < 1e-4f) {
		return;
	}
	for (i = 0; i < 4; i++) {
		rg_vec3 centre = rg_v3_add(base, rg_v3_scale(up, steps[i] * height));

		for (j = 0; j < segments; j++) {
			float angle = RG_TAU * (float)j / (float)segments;

			rings[(size_t)i * segments + j] = rg_v3_add(
				centre,
				rg_v3_add(rg_v3_scale(side, cosf(angle) * radius * bulge[i]),
					  rg_v3_scale(front, sinf(angle) * radius * bulge[i])));
		}
	}
	loft_shell(mb, rings, 4, segments, true, true);
}

static void ellipse_ring(rg_vec3 centre, rg_vec3 right, rg_vec3 up, float half_right,
			 float half_up, uint32_t segments, rg_vec3 *out)
{
	uint32_t j;

	for (j = 0; j < segments; j++) {
		float angle = RG_TAU * (float)j / (float)segments;

		out[j] = rg_v3_add(centre, rg_v3_add(rg_v3_scale(right, cosf(angle) * half_right),
						     rg_v3_scale(up, sinf(angle) * half_up)));
	}
}

/* Free-standing ring of tube in the plane through `centre` facing `normal`: a tool
 * eyelet, a canister collar. Straps and panel strips use sweep_ribbon instead. */
static void loop_tube(rg_mb *mb, rg_vec3 centre, rg_vec3 normal, float radius, float tube,
		      uint32_t segments)
{
	rg_vec3 points[24];
	rg_vec3 axis = rg_v3_normalize(normal);
	rg_vec3 side = rg_v3_normalize(rg_v3_orthogonal(axis));
	rg_vec3 up = rg_v3_cross(axis, side);
	uint32_t j;

	if (segments > 24) {
		segments = 24;
	}
	for (j = 0; j < segments; j++) {
		float angle = RG_TAU * (float)j / (float)segments;

		points[j] = rg_v3_add(centre, rg_v3_add(rg_v3_scale(side, cosf(angle) * radius),
							rg_v3_scale(up, sinf(angle) * radius)));
	}
	sweep_path(mb, points, tube, tube, segments, SEG_TRIM, true);
}

/* Rotation whose local +Z is `outward` and whose local +Y leans towards
 * `up_hint`: how a plate, pouch or pack is laid flat on the body. */
static rg_quat surface_quat(rg_vec3 outward, rg_vec3 up_hint)
{
	rg_mat4 m = rg_mat4_identity();
	rg_vec3 forward = rg_v3_normalize(outward);
	rg_vec3 right = rg_v3_cross(up_hint, forward);
	rg_vec3 up;

	if (rg_v3_length(right) < 1e-4f) {
		right = rg_v3_cross(rg_v3(1.0f, 0.0f, 0.0f), forward);
	}
	right = rg_v3_normalize(right);
	up = rg_v3_cross(forward, right);
	m.m[0][0] = right.x;
	m.m[1][0] = right.y;
	m.m[2][0] = right.z;
	m.m[0][1] = up.x;
	m.m[1][1] = up.y;
	m.m[2][1] = up.z;
	m.m[0][2] = forward.x;
	m.m[1][2] = forward.y;
	m.m[2][2] = forward.z;
	return rg_quat_from_mat4(m);
}

/* A rounded slab laid on the body: pouches, packs, plates, pads. rg_mb_rounded_box
 * decides its own winding from the quad's outward direction, so it is safe to
 * borrow however the rest of the builder behaves. */
static void plate(rg_mb *mb, rg_vec3 centre, rg_vec3 half, rg_vec3 outward, float radius)
{
	rg_mb_rounded_box(mb, centre, half, surface_quat(outward, rg_v3(0.0f, 1.0f, 0.0f)),
			  radius, 3);
}

/* A plate laid on a surface: `half.z` is its thickness along `outward`, and it is
 * sunk `sink` metres into the surface, so its back face is inside the body and its
 * front stands proud by the rest. A plate placed by its centre instead is at the
 * mercy of how thick it happens to be — which is how a chest panel ends up 2 mm off
 * the body and a pack ends up coplanar with the suit. */
static void plate_on(rg_mb *mb, rg_vec3 surface, rg_vec3 outward, float sink, rg_vec3 half,
		     float radius)
{
	plate(mb, rg_v3_add(surface, rg_v3_scale(outward, half.z - sink)), half, outward, radius);
}

static rg_vec3 torso_point(const rg_sci_frame *frame, float t, float offset, rg_vec3 direction)
{
	rg_vec3 ring[SEG_TORSO];

	rg_sci_torso_ring(frame, t, offset, SEG_TORSO, ring);
	return ring_point_toward(ring, SEG_TORSO, direction);
}

/* Outward normal of the torso surface at a compass direction, so a strip or a
 * plate can be laid flat instead of facing a fixed axis. */
static rg_vec3 torso_outward(const rg_sci_frame *frame, float t, rg_vec3 direction)
{
	rg_vec3 inner = torso_point(frame, t, 0.0f, direction);
	rg_vec3 outer = torso_point(frame, t, SUIT_PAD, direction);
	rg_vec3 delta = rg_v3_sub(outer, inner);

	if (rg_v3_length(delta) < 1e-4f) {
		return rg_v3_normalize(rg_v3(direction.x, 0.0f, direction.z));
	}
	return rg_v3_normalize(delta);
}

static rg_vec3 limb_point(const rg_sci_frame *frame, rg_sci_bone bone, float t, float scale,
			  float offset, rg_vec3 direction)
{
	rg_vec3 ring[SEG_LIMB];

	rg_sci_limb_ring(frame, bone, t, scale, offset, SEG_LIMB, ring);
	return ring_point_toward(ring, SEG_LIMB, direction);
}

static rg_vec3 limb_outward(const rg_sci_frame *frame, rg_sci_bone bone, float t, float scale,
			    float offset, rg_vec3 direction)
{
	rg_vec3 inner = limb_point(frame, bone, t, scale, 0.0f, direction);
	rg_vec3 outer = limb_point(frame, bone, t, scale, offset, direction);
	rg_vec3 delta = rg_v3_sub(outer, inner);

	if (rg_v3_length(delta) < 1e-4f) {
		return rg_v3_normalize(rg_v3(direction.x, 0.0f, direction.z));
	}
	return rg_v3_normalize(delta);
}

/* Webbing round the torso: a short cylinder lofted between two heights with its
 * ends sunk under the shell, so a belt or a harness strap grows out of the suit
 * rather than lying on it. `span` is in torso parameter, `raise` in metres above
 * the suit's own padding — the ends are placed a millimetre *inside* the suit, so
 * a band can never float, whatever padding the suit has at that height. */
static void torso_band(rg_mb *mb, const rg_sci_frame *frame, float t, float span, float raise)
{
	static const float step[3] = { -1.0f, 0.0f, 1.0f };
	static const float lift[3] = { 0.0f, 1.0f, 0.0f };
	rg_vec3 rings[3 * SEG_TORSO];
	uint32_t i;

	for (i = 0; i < 3; i++) {
		float at = rg_clamp01(t + step[i] * span);
		float base = suit_offset_at(at) - 0.0012f;

		rg_sci_torso_ring(frame, at, base + lift[i] * raise, SEG_TORSO,
				  rings + (size_t)i * SEG_TORSO);
	}
	loft_shell(mb, rings, 3, SEG_TORSO, false, false);
}

static void limb_band(rg_mb *mb, const rg_sci_frame *frame, rg_sci_bone bone, float t,
		      float span, float scale, float raise)
{
	static const float step[3] = { -1.0f, 0.0f, 1.0f };
	static const float lift[3] = { 0.0f, 1.0f, 0.0f };
	rg_vec3 rings[3 * SEG_LIMB];
	uint32_t i;

	for (i = 0; i < 3; i++) {
		float at = rg_clamp01(t + step[i] * span);
		float base = limb_sleeve_offset(bone, at, scale) - 0.0012f;

		rg_sci_limb_ring(frame, bone, at, scale, base + lift[i] * raise, SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 3, SEG_LIMB, false, false);
}

/* A raised strip running between two heights of the torso: the chest seam, the
 * side seams, a pocket border. */
static void torso_strip(rg_mb *mb, const rg_sci_frame *frame, float t0, float t1, float offset,
			rg_vec3 direction, float half_width, float raise, uint32_t samples)
{
	rg_vec3 points[14];
	rg_vec3 normals[14];
	uint32_t i;

	if (samples < 2 || samples > 14) {
		return;
	}
	for (i = 0; i < samples; i++) {
		float u = (float)i / (float)(samples - 1);
		float t = rg_lerp_f(t0, t1, u);

		normals[i] = torso_outward(frame, t, direction);
		points[i] = torso_point(frame, t, offset, direction);
	}
	sweep_ribbon(mb, points, normals, half_width, raise, samples, SEG_TRIM, false);
}

static void limb_strip(rg_mb *mb, const rg_sci_frame *frame, rg_sci_bone bone, float t0, float t1,
		       float scale, float offset, rg_vec3 direction, float half_width,
		       float raise, uint32_t samples)
{
	rg_vec3 points[14];
	rg_vec3 normals[14];
	uint32_t i;

	if (samples < 2 || samples > 14) {
		return;
	}
	for (i = 0; i < samples; i++) {
		float u = (float)i / (float)(samples - 1);
		float t = rg_lerp_f(t0, t1, u);

		normals[i] = limb_outward(frame, bone, t, scale, offset, direction);
		points[i] = limb_point(frame, bone, t, scale, offset, direction);
	}
	sweep_ribbon(mb, points, normals, half_width, raise, samples, SEG_TRIM, false);
}

/* --- the suit ---------------------------------------------------------- */

static void suit_torso(const rg_sci_frame *frame, rg_mb *mb)
{
	/* Padding is uneven on purpose: thick over the belly and the chest shelf, thin
	   at the neck so the collar can stand clear of it. The table lives at the top of
	   the file because every band and strip on the torso is placed against it. */
	const float *heights = suit_heights;
	const float *pads = suit_pads;
	const rg_vec3 front = { 0.0f, 0.0f, -1.0f };
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	const rg_vec3 left_side = { 1.0f, 0.0f, 0.0f };
	const rg_vec3 right_side = { -1.0f, 0.0f, 0.0f };
	rg_vec3 rings[10 * SEG_TORSO];
	uint32_t i;

	for (i = 0; i < 10; i++) {
		rg_sci_torso_ring(frame, heights[i], pads[i], SEG_TORSO,
				  rings + (size_t)i * SEG_TORSO);
	}
	loft_shell(mb, rings, 10, SEG_TORSO, true, true);

	/* Strips stand 5 mm proud of the shell on a 4 mm-wide face: enough to catch a
	 * rim light at 2 m and to break the silhouette at 40 m, cheap enough to run
	 * down every seam. */
	torso_strip(mb, frame, 0.44f, 0.965f, SUIT_PAD + 0.001f, front, 0.0045f, 0.005f, 9);
	torso_strip(mb, frame, 0.56f, 0.94f, SUIT_PAD + 0.001f, rg_v3(0.62f, 0.0f, -0.79f),
		    0.004f, 0.0045f, 7);
	torso_strip(mb, frame, 0.56f, 0.94f, SUIT_PAD + 0.001f, rg_v3(-0.62f, 0.0f, -0.79f),
		    0.004f, 0.0045f, 7);
	torso_strip(mb, frame, 0.10f, 0.92f, SUIT_PAD, left_side, 0.004f, 0.0045f, 8);
	torso_strip(mb, frame, 0.10f, 0.92f, SUIT_PAD, right_side, 0.004f, 0.0045f, 8);
	torso_strip(mb, frame, 0.14f, 0.94f, SUIT_PAD, back, 0.004f, 0.0045f, 8);

	/* Waist belt: four rings, the middle two lifted 13 mm clear of the shell. */
	{
		static const float belt_t[4] = { 0.352f, 0.386f, 0.438f, 0.472f };
		static const float belt_pad[4] = { 0.007f, 0.025f, 0.025f, 0.007f };
		rg_vec3 band[4 * SEG_TORSO];

		for (i = 0; i < 4; i++) {
			rg_sci_torso_ring(frame, belt_t[i], belt_pad[i], SEG_TORSO,
					  band + (size_t)i * SEG_TORSO);
		}
		loft_shell(mb, band, 4, SEG_TORSO, false, false);
	}

	/* Chest pocket on the character's left, opposite the accent patch: a border
	 * strip, the pocket face and its flap, which is what a field suit reads like
	 * from arm's length. */
	{
		rg_vec3 dir = rg_v3(0.52f, 0.0f, -0.86f);
		rg_vec3 p = torso_point(frame, 0.700f, SUIT_PAD, dir);
		rg_vec3 out = torso_outward(frame, 0.700f, dir);

		plate_on(mb, p, out, 0.004f, rg_v3(0.052f, 0.060f, 0.008f), 0.006f);
		plate(mb, rg_v3_add(rg_v3_add(p, rg_v3_scale(out, 0.013f)),
				    rg_v3(0.0f, 0.058f, 0.0f)),
		      rg_v3(0.054f, 0.012f, 0.010f), out, 0.004f);
	}

	/* Buckle, on the belt's front. */
	{
		rg_vec3 p = torso_point(frame, 0.412f, 0.026f, front);
		rg_vec3 out = torso_outward(frame, 0.412f, front);

		plate_on(mb, p, out, 0.004f, rg_v3(0.042f, 0.026f, 0.010f), 0.005f);
	}
}

/* The tall collar: an outer wall that stands 80 mm up, folds over at the top and
 * returns down the inside. The fold is what reads as padding, and the inner wall
 * is real because you can see into a collar from above. */
static void suit_collar(const rg_sci_frame *frame, rg_mb *mb)
{
	static const float lift[8] = { -0.030f, 0.000f, 0.028f, 0.055f,
				       0.072f, 0.080f, 0.072f, 0.020f };
	static const float flare[8] = { 0.010f, 0.016f, 0.020f, 0.024f,
					0.026f, 0.020f, 0.012f, 0.010f };
	rg_vec3 origin;
	rg_vec3 axis;
	rg_vec3 right;
	rg_vec3 front;
	rg_vec3 rings[8 * SEG_LIMB];
	float neck = frame->look->neck_radius;
	uint32_t i;

	rg_sci_limb_frame(frame, RG_SCI_BONE_NECK, 0.5f, &origin, &axis, &right, &front);
	for (i = 0; i < 8; i++) {
		rg_vec3 centre = rg_v3_add(origin, rg_v3_scale(axis, lift[i]));

		ellipse_ring(centre, right, front, neck * 1.18f + flare[i],
			     neck * 1.02f + flare[i], SEG_LIMB, rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 8, SEG_LIMB, false, false);
}

static void suit_arm(const rg_sci_frame *frame, bool is_left, rg_mb *mb)
{
	const float *upper_t = upper_t_table;
	const float *upper_pad = upper_pad_table;
	const float *fore_t = fore_t_table;
	const float *fore_pad = fore_pad_table;
	rg_sci_bone upper = arm_bone(RG_SCI_BONE_UPPERARM_L, is_left);
	rg_sci_bone fore = arm_bone(RG_SCI_BONE_FOREARM_L, is_left);
	rg_vec3 rings[5 * SEG_LIMB];
	rg_vec3 outward = rg_v3(lateral_sign(is_left), 0.0f, 0.0f);
	rg_vec3 back = rg_v3(0.0f, 0.0f, 1.0f);
	uint32_t i;

	for (i = 0; i < 5; i++) {
		rg_sci_limb_ring(frame, upper, upper_t[i], 1.17f, upper_pad[i], SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 5, SEG_LIMB, true, true);
	for (i = 0; i < 4; i++) {
		rg_sci_limb_ring(frame, fore, fore_t[i], 1.16f, fore_pad[i], SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 4, SEG_LIMB, true, true);

	/* Deltoid padding: the sleeve is a tube, the shoulder has to be a shoulder. The
	 * pad is a closed shell centred on the sleeve's own axis and wide enough to
	 * swallow it — an ellipsoid that fits *inside* the sleeve leaves the sleeve end
	 * cap showing and reads as a detached ball sitting on the arm. */
	{
		rg_vec3 origin;
		rg_vec3 axis;
		rg_vec3 right;
		rg_vec3 front;
		float sleeve = rg_sci_limb_radius(frame, upper, 0.10f) * 1.17f +
			       limb_sleeve_offset(upper, 0.10f, 1.17f);

		rg_sci_limb_frame(frame, upper, 0.10f, &origin, &axis, &right, &front);
		ellipsoid_shell(mb,
				rg_v3_add(origin, rg_v3_scale(axis, -0.018f)),
				rg_v3(sleeve + 0.009f, sleeve + 0.004f, sleeve + 0.009f), 14, 7);
	}

	/* Elbow panel on the outside of the joint. */
	{
		rg_vec3 p = limb_point(frame, upper, 0.94f, 1.17f, 0.018f, back);
		rg_vec3 out = limb_outward(frame, upper, 0.94f, 1.17f, 0.018f, back);

		plate_on(mb, p, out, 0.004f, rg_v3(0.030f, 0.036f, 0.011f), 0.007f);
	}

	limb_strip(mb, frame, upper, 0.12f, 0.90f, 1.17f, SUIT_PAD, outward, 0.004f, 0.0045f, 6);
	/* An articulation band either side of the elbow: two ridges with a crease
	 * between them read as a joint at 2 m, where a single bulge reads as swelling. */
	limb_band(mb, frame, upper, 0.88f, 0.045f, 1.17f, 0.005f);
	limb_band(mb, frame, fore, 0.10f, 0.045f, 1.16f, 0.005f);
	limb_band(mb, frame, fore, 0.95f, 0.022f, 1.16f, 0.009f);
	/* Shoulder reinforcement over the deltoid. */
	limb_strip(mb, frame, upper, 0.06f, 0.34f, 1.17f, SUIT_PAD, back, 0.012f, 0.004f, 4);
}

static void suit_leg(const rg_sci_frame *frame, bool is_left, rg_mb *mb)
{
	const float *thigh_t = thigh_t_table;
	const float *thigh_pad = thigh_pad_table;
	const float *shin_t = shin_t_table;
	const float *shin_pad = shin_pad_table;
	rg_sci_bone thigh = leg_bone(RG_SCI_BONE_THIGH_L, is_left);
	rg_sci_bone shin = leg_bone(RG_SCI_BONE_SHIN_L, is_left);
	rg_vec3 rings[5 * SEG_LIMB];
	rg_vec3 outward = rg_v3(lateral_sign(is_left), 0.0f, 0.0f);
	rg_vec3 front = rg_v3(0.0f, 0.0f, -1.0f);
	uint32_t i;

	for (i = 0; i < 5; i++) {
		rg_sci_limb_ring(frame, thigh, thigh_t[i], 1.16f, thigh_pad[i], SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 5, SEG_LIMB, true, true);
	for (i = 0; i < 4; i++) {
		rg_sci_limb_ring(frame, shin, shin_t[i], 1.16f, shin_pad[i], SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 4, SEG_LIMB, true, true);

	/* Knee panel, and the trouser hem flaring over the boot cuff. */
	{
		rg_vec3 p = limb_point(frame, shin, 0.05f, 1.16f, 0.014f, front);
		rg_vec3 out = limb_outward(frame, shin, 0.05f, 1.16f, 0.014f, front);

		plate_on(mb, p, out, 0.004f, rg_v3(0.042f, 0.050f, 0.012f), 0.008f);
	}
	limb_band(mb, frame, thigh, 0.90f, 0.045f, 1.16f, 0.005f);
	limb_band(mb, frame, shin, 0.13f, 0.045f, 1.16f, 0.005f);
	limb_band(mb, frame, shin, 0.655f, 0.030f, 1.16f, 0.006f);
	limb_strip(mb, frame, thigh, 0.14f, 0.88f, 1.16f, SUIT_PAD, outward, 0.004f, 0.0045f, 6);

	/* Thigh pocket with a flap: the cargo pocket every field suit has, and the one
	   detail that stops a trouser leg reading as a cone. */
	{
		rg_vec3 dir = rg_v3(lateral_sign(is_left), 0.0f, -0.30f);
		rg_vec3 p = limb_point(frame, thigh, 0.44f, 1.16f, 0.016f, dir);
		rg_vec3 out = limb_outward(frame, thigh, 0.44f, 1.16f, 0.016f, dir);
		rg_vec3 pocket = rg_v3_add(p, rg_v3_scale(out, 0.012f));

		plate(mb, pocket, rg_v3(0.044f, 0.056f, 0.014f), out, 0.008f);
		plate(mb, rg_v3_add(pocket, rg_v3_add(rg_v3_scale(out, 0.005f),
						      rg_v3(0.0f, 0.055f, 0.0f))),
		      rg_v3(0.046f, 0.013f, 0.016f), out, 0.005f);
	}
}

void rg_sci_build_suit(const rg_sci_frame *frame, rg_mb *mb)
{
	if (!frame || !mb || !frame->look) {
		return;
	}
	suit_torso(frame, mb);
	suit_collar(frame, mb);
	suit_arm(frame, true, mb);
	suit_arm(frame, false, mb);
	suit_leg(frame, true, mb);
	suit_leg(frame, false, mb);
	rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
}

/* --- boots ------------------------------------------------------------- */

/* A calf-height boot: a shaft around the shin, a foot lofted along the foot and toe
 * bones, a defined sole slab with a heel block, a folded ankle cuff and straps. */
static void boot_side(const rg_sci_frame *frame, bool is_left, rg_mb *mb)
{
	static const float shaft_t[3] = { 0.52f, 0.72f, 0.99f };
	static const float shaft_pad[3] = { 0.018f, 0.015f, 0.013f };
	static const float along[6] = { 0.0f, 0.24f, 0.52f, 0.76f, 0.92f, 1.0f };
	static const float width_scale[6] = { 0.80f, 0.92f, 1.0f, 0.99f, 0.90f, 0.66f };
	static const float height[6] = { 0.050f, 0.058f, 0.048f, 0.041f, 0.033f, 0.023f };
	const rg_sci_appearance *look = frame->look;
	rg_sci_bone shin = leg_bone(RG_SCI_BONE_SHIN_L, is_left);
	rg_sci_bone foot = leg_bone(RG_SCI_BONE_FOOT_L, is_left);
	rg_sci_bone toe = leg_bone(RG_SCI_BONE_TOE_L, is_left);
	rg_vec3 ankle = bone_at(frame, foot, 0.0f);
	rg_vec3 tip = bone_at(frame, toe, 1.0f);
	rg_vec3 forward = rg_v3_sub(tip, ankle);
	rg_vec3 heel;
	rg_vec3 right;
	rg_vec3 rings[6 * SEG_LIMB];
	float half_width = look->foot_width * 0.5f;
	float length;
	uint32_t i;

	forward.y = 0.0f;
	if (rg_v3_length(forward) < 1e-4f) {
		return;
	}
	forward = rg_v3_normalize(forward);
	right = rg_v3_normalize(rg_v3_cross(forward, rg_v3(0.0f, -1.0f, 0.0f)));
	heel = rg_v3_add(ankle, rg_v3_scale(forward, -0.062f));
	length = rg_v3_distance(heel, tip);
	if (length < 1e-3f) {
		return;
	}

	for (i = 0; i < 3; i++) {
		rg_sci_limb_ring(frame, shin, shaft_t[i], 1.08f, shaft_pad[i], SEG_LIMB,
				 rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 3, SEG_LIMB, true, true);

	for (i = 0; i < 6; i++) {
		rg_vec3 centre = rg_v3_add(heel, rg_v3_scale(forward, along[i] * length));

		centre.y = 0.020f + height[i];
		ellipse_ring(centre, right, rg_v3(0.0f, 1.0f, 0.0f),
			     half_width * width_scale[i] + 0.014f, height[i], SEG_LIMB,
			     rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 6, SEG_LIMB, true, true);

	/* Sole: a slab lofted from the same six stations as the boot itself, so it
	 * follows the toe and the heel instead of being a box that ends up pointing
	 * out in front of the boot. Its top is inside the upper and its bottom is on
	 * the ground. */
	{
		rg_vec3 sole_rings[6 * SEG_LIMB];

		for (i = 0; i < 6; i++) {
			rg_vec3 centre = rg_v3_add(heel, rg_v3_scale(forward, along[i] * length));

			centre.y = 0.013f;
			ellipse_ring(centre, right, rg_v3(0.0f, 1.0f, 0.0f),
				     half_width * width_scale[i] + 0.011f, 0.013f, SEG_LIMB,
				     sole_rings + (size_t)i * SEG_LIMB);
		}
		loft_shell(mb, sole_rings, 6, SEG_LIMB, true, true);

		/* Heel block, sunk into the sole above it. */
		{
			rg_vec3 centre = rg_v3_add(rg_v3_add(heel, rg_v3_scale(forward, 0.030f)),
						   rg_v3(0.0f, 0.016f, 0.0f));

			rg_mb_rounded_box(mb, centre,
					  rg_v3(half_width * 0.86f + 0.010f, 0.016f, 0.030f),
					  surface_quat(forward, rg_v3(0.0f, 1.0f, 0.0f)), 0.005f, 2);
		}
	}

	/* Folded cuff at the top, two shaft straps and an instep strap. */
	limb_band(mb, frame, shin, 0.545f, 0.045f, 1.08f, 0.007f);
	limb_band(mb, frame, shin, 0.700f, 0.020f, 1.08f, 0.005f);
	limb_band(mb, frame, shin, 0.840f, 0.020f, 1.08f, 0.005f);
	limb_band(mb, frame, foot, 0.450f, 0.060f, 1.05f, 0.005f);
}

void rg_sci_build_boots(const rg_sci_frame *frame, rg_mb *mb)
{
	if (!frame || !mb || !frame->look) {
		return;
	}
	boot_side(frame, true, mb);
	boot_side(frame, false, mb);
	rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
}

/* --- gloves ------------------------------------------------------------ */

static bool glove_is_gauntlet(const rg_sci_frame *frame)
{
	/* Xenobiologists work in sealed gauntlets whatever their glove draw is: the
	 * role reads before the wardrobe does, and a long cuff is a 40 m silhouette. */
	return frame->look->glove >= 2u || frame->look->role == RG_SCI_ROLE_XENOBIOLOGIST;
}

static void glove_fingers(const rg_sci_frame *frame, bool is_left, rg_mb *mb, float base_radius)
{
	static const uint8_t first[5] = { 0, 2, 5, 8, 11 };
	static const uint8_t count[5] = { 2, 3, 3, 3, 3 };
	static const float girth[5] = { 1.18f, 1.02f, 1.0f, 0.92f, 0.82f };
	rg_sci_bone root = is_left ? RG_SCI_BONE_THUMB_1_L : RG_SCI_BONE_THUMB_1_R;
	uint32_t f;

	for (f = 0; f < 5; f++) {
		rg_vec3 points[4];
		uint32_t n = 0;
		uint32_t k;
		rg_sci_bone last = (rg_sci_bone)((int)root + first[f] + count[f] - 1);

		for (k = 0; k < count[f]; k++) {
			points[n++] = rg_sci_bone_point(
				frame, (rg_sci_bone)((int)root + first[f] + k), 0.0f);
		}
		points[n++] = rg_sci_bone_point(frame, last, bone_length(frame, last));
		sweep_path(mb, points, base_radius * girth[f], base_radius * girth[f] * 0.76f, n,
			   SEG_FINGER, false);
	}
}

static void glove_side(const rg_sci_frame *frame, bool is_left, rg_mb *mb)
{
	static const float palm_t[5] = { 0.0f, 0.34f, 0.72f, 1.0f, 1.14f };
	static const float palm_scale[5] = { 0.88f, 1.0f, 1.0f, 0.96f, 0.74f };
	const rg_sci_appearance *look = frame->look;
	rg_sci_bone hand = arm_bone(RG_SCI_BONE_HAND_L, is_left);
	rg_sci_bone fore = arm_bone(RG_SCI_BONE_FOREARM_L, is_left);
	rg_vec3 rings[5 * SEG_LIMB];
	rg_vec3 outward = rg_v3(lateral_sign(is_left), 0.0f, 0.0f);
	float pad = 0.0045f;
	float half_width = look->hand_width * 0.5f + pad;
	float half_thick = look->palm_thickness * 0.58f + pad;
	uint32_t i;

	for (i = 0; i < 5; i++) {
		rg_vec3 origin;
		rg_vec3 axis;
		rg_vec3 right;
		rg_vec3 front;

		rg_sci_limb_frame(frame, hand, palm_t[i], &origin, &axis, &right, &front);
		ellipse_ring(origin, right, front, half_width * palm_scale[i],
			     half_thick * palm_scale[i], SEG_LIMB,
			     rings + (size_t)i * SEG_LIMB);
	}
	loft_shell(mb, rings, 5, SEG_LIMB, true, true);

	glove_fingers(frame, is_left, mb, look->hand_width * 0.088f + pad);

	/* Knuckle guard on the back of the hand. */
	{
		rg_vec3 p = limb_point(frame, hand, 0.86f, 1.0f, pad * 2.0f, outward);
		rg_vec3 out = limb_outward(frame, hand, 0.86f, 1.0f, pad * 2.0f, outward);

		plate_on(mb, p, out, 0.003f, rg_v3(0.026f, 0.030f, 0.006f), 0.004f);
	}

	if (glove_is_gauntlet(frame)) {
		static const float gaunt_t[4] = { 0.42f, 0.62f, 0.86f, 1.02f };
		static const float gaunt_pad[4] = { 0.012f, 0.014f, 0.016f, 0.024f };
		rg_vec3 cuff[4 * SEG_LIMB];

		for (i = 0; i < 4; i++) {
			rg_sci_limb_ring(frame, fore, gaunt_t[i], 1.20f, gaunt_pad[i], SEG_LIMB,
					 cuff + (size_t)i * SEG_LIMB);
		}
		loft_shell(mb, cuff, 4, SEG_LIMB, true, true);
		limb_band(mb, frame, fore, 0.44f, 0.030f, 1.20f, 0.008f);
	} else {
		limb_band(mb, frame, hand, 0.05f, 0.05f, 1.0f, 0.008f);
	}
}

void rg_sci_build_gloves(const rg_sci_frame *frame, rg_mb *mb)
{
	if (!frame || !mb || !frame->look) {
		return;
	}
	/* A bare-handed draw leaves the body's own hands showing: nothing to draw. */
	if (frame->look->glove == 0u) {
		return;
	}
	glove_side(frame, true, mb);
	glove_side(frame, false, mb);
	rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
}

/* --- role gear --------------------------------------------------------- */

/* Webbing over one shoulder, from the front of the belt to the back of it. It
 * crests at rg_sci_shoulder_height so the strap clears the deltoid instead of
 * cutting through it. */
static void shoulder_strap(const rg_sci_frame *frame, float lateral, float tube, rg_mb *mb)
{
	rg_vec3 points[9];
	float crest_y = rg_sci_shoulder_height(frame);
	rg_vec3 crest_front;
	rg_vec3 crest_top;
	rg_vec3 crest_back;

	points[0] = torso_point(frame, 0.40f, STRAP_PAD, rg_v3(lateral * 0.55f, 0.0f, -1.0f));
	points[1] = torso_point(frame, 0.62f, STRAP_PAD, rg_v3(lateral * 0.55f, 0.0f, -1.0f));
	points[2] = torso_point(frame, 0.82f, STRAP_PAD, rg_v3(lateral * 0.80f, 0.0f, -0.60f));

	/* Over the crest, sampled off the torso itself and lifted to the shoulder
	 * height. Hard-coding those three points put the path inside the deltoid and
	 * the swept tube folded back through itself, which reads as an inside-out
	 * component however carefully the rings are wound. */
	crest_front = torso_point(frame, 0.90f, STRAP_PAD, rg_v3(lateral * 0.85f, 0.0f, -0.45f));
	crest_front.y = rg_max_f(crest_front.y, crest_y - 0.032f);
	crest_top = torso_point(frame, 0.92f, STRAP_PAD, rg_v3(lateral, 0.0f, 0.0f));
	crest_top.y = rg_max_f(crest_top.y, crest_y + 0.003f);
	crest_back = torso_point(frame, 0.90f, STRAP_PAD, rg_v3(lateral * 0.85f, 0.0f, 0.45f));
	crest_back.y = rg_max_f(crest_back.y, crest_y - 0.032f);
	points[3] = crest_front;
	points[4] = crest_top;
	points[5] = crest_back;

	points[6] = torso_point(frame, 0.82f, STRAP_PAD, rg_v3(lateral * 0.80f, 0.0f, 0.60f));
	points[7] = torso_point(frame, 0.62f, STRAP_PAD, rg_v3(lateral * 0.55f, 0.0f, 1.0f));
	points[8] = torso_point(frame, 0.44f, STRAP_PAD, rg_v3(lateral * 0.55f, 0.0f, 1.0f));
	sweep_path(mb, points, tube, tube, 9, SEG_TRIM, false);
}

static void backpack_straps(const rg_sci_frame *frame, float tube, rg_mb *mb)
{
	shoulder_strap(frame, 1.0f, tube, mb);
	shoulder_strap(frame, -1.0f, tube, mb);
}

static void belt_canister(const rg_sci_frame *frame, float angle, float radius, float height,
			  rg_mb *mb)
{
	rg_vec3 dir = rg_v3(sinf(angle), 0.0f, -cosf(angle));
	rg_vec3 p = torso_point(frame, 0.44f, 0.028f, dir);
	rg_vec3 up = rg_v3(0.0f, 1.0f, 0.0f);
	rg_vec3 base = rg_v3(p.x, p.y - height * 0.92f, p.z);

	cylinder(mb, base, up, radius, height, SEG_GEAR);
	cylinder(mb, rg_v3(base.x, base.y + height * 0.94f, base.z), up, radius * 0.92f, 0.010f,
		 SEG_GEAR);
}

/* A wide-brim survey hat for a botanist who drew no helmet: a flat brim from a
 * closed ring profile, and a crown dome above it. */
static void survey_hat(const rg_sci_frame *frame, rg_mb *mb)
{
	static const float profile[6] = { 1.02f, 1.72f, 2.38f, 2.34f, 1.70f, 1.02f };
	static const float drop[6] = { 0.0f, -0.012f, -0.030f, -0.038f, -0.022f, -0.008f };
	rg_vec3 rings[7 * SEG_LIMB];
	rg_vec3 c = frame->head_center;
	rg_vec3 radii = frame->head_radii;
	float brim_y = c.y + radii.y * 0.60f;
	float r0 = radii.x * 1.02f;
	uint32_t i;

	for (i = 0; i < 6; i++) {
		rg_vec3 centre = rg_v3(c.x, brim_y + drop[i] * (radii.y / 0.10f), c.z);

		ellipse_ring(centre, rg_v3(1.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 1.0f),
			     r0 * profile[i], r0 * profile[i] * 0.94f, SEG_LIMB,
			     rings + (size_t)i * SEG_LIMB);
	}
	for (i = 0; i < SEG_LIMB; i++) {
		rings[(size_t)6 * SEG_LIMB + i] = rings[i];
	}
	loft_shell(mb, rings, 7, SEG_LIMB, false, false);

	{
		static const float crown_r[4] = { 1.0f, 0.86f, 0.58f, 0.20f };
		static const float crown_h[4] = { 0.0f, 0.045f, 0.080f, 0.098f };

		for (i = 0; i < 4; i++) {
			rg_vec3 centre = rg_v3(c.x, brim_y + crown_h[i], c.z);

			ellipse_ring(centre, rg_v3(1.0f, 0.0f, 0.0f), rg_v3(0.0f, 0.0f, 1.0f),
				     r0 * crown_r[i], r0 * crown_r[i] * 0.96f, SEG_LIMB,
				     rings + (size_t)i * SEG_LIMB);
		}
		loft_shell(mb, rings, 4, SEG_LIMB, true, true);
	}
}

static void gear_botanist(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	float lean = (frame->look->gear_variant & 1u) ? -1.0f : 1.0f;
	rg_vec3 p;
	rg_vec3 out;
	uint32_t k;

	for (k = 0; k < 3; k++) {
		belt_canister(frame, lean * (0.55f + 0.38f * (float)k), 0.025f, 0.108f, mb);
	}

	/* Plant press: a flat case on the back, worn like a pack. */
	p = torso_point(frame, 0.64f, 0.020f, back);
	out = torso_outward(frame, 0.64f, back);
	plate_on(mb, p, out, 0.006f, rg_v3(0.145f, 0.165f, 0.026f), 0.010f);
	plate(mb, rg_v3_add(rg_v3_add(p, rg_v3_scale(out, 0.062f)), rg_v3(0.0f, 0.120f, 0.0f)),
	      rg_v3(0.150f, 0.016f, 0.030f), out, 0.006f);
	backpack_straps(frame, 0.011f, mb);

	if (frame->look->helmet == 0u) {
		survey_hat(frame, mb);
	}
}

static void gear_geologist(const rg_sci_frame *frame, rg_mb *mb)
{
	rg_sci_bone thigh = RG_SCI_BONE_THIGH_R;
	rg_sci_bone shin = RG_SCI_BONE_SHIN_L;
	rg_vec3 side = rg_v3(-1.0f, 0.0f, -0.20f);
	rg_vec3 front = rg_v3(0.0f, 0.0f, -1.0f);
	rg_vec3 p;
	rg_vec3 out;
	uint32_t k;

	/* Rock hammer hung from the belt on the hip: head up, handle down the thigh. */
	p = limb_point(frame, thigh, 0.24f, 1.16f, 0.016f, side);
	out = limb_outward(frame, thigh, 0.24f, 1.16f, 0.016f, side);
	{
		rg_vec3 head = rg_v3_add(p, rg_v3_scale(out, 0.048f));
		rg_vec3 handle_base = rg_v3_add(head, rg_v3(0.0f, -0.030f, 0.0f));

		plate(mb, head, rg_v3(0.020f, 0.024f, 0.055f), out, 0.006f);
		cylinder(mb, handle_base, rg_v3(0.0f, -1.0f, 0.0f), 0.010f, 0.235f, 8);
		loop_tube(mb, rg_v3(head.x, head.y + 0.040f, head.z), out, 0.030f, 0.006f, 10);
	}

	/* Core sample bags on the other thigh. */
	for (k = 0; k < 2; k++) {
		rg_vec3 dir = rg_v3(1.0f, 0.0f, -0.30f);
		float t = 0.34f + 0.24f * (float)k;

		p = limb_point(frame, RG_SCI_BONE_THIGH_L, t, 1.16f, 0.016f, dir);
		out = limb_outward(frame, RG_SCI_BONE_THIGH_L, t, 1.16f, 0.016f, dir);
		plate_on(mb, p, out, 0.005f, rg_v3(0.052f, 0.056f, 0.022f), 0.012f);
	}

	/* Knee pad, and the chisel loop on the right of the belt. */
	p = limb_point(frame, shin, 0.06f, 1.16f, 0.014f, front);
	out = limb_outward(frame, shin, 0.06f, 1.16f, 0.014f, front);
	plate_on(mb, p, out, 0.004f, rg_v3(0.052f, 0.064f, 0.017f), 0.010f);

	{
		rg_vec3 dir = rg_v3(-0.75f, 0.0f, -0.66f);

		p = torso_point(frame, 0.42f, 0.028f, dir);
		loop_tube(mb, p, dir, 0.018f, 0.004f, 8);
		cylinder(mb, rg_v3(p.x, p.y - 0.185f, p.z), rg_v3(0.0f, 1.0f, 0.0f), 0.007f, 0.190f,
			 8);
	}
}

static void gear_xenobiologist(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	rg_vec3 points[6];
	rg_vec3 p;
	rg_vec3 out;
	rg_vec3 tank_top;

	/* Sealed specimen canister, worn high on the back so it clears the hips. */
	p = torso_point(frame, 0.66f, 0.020f, back);
	out = torso_outward(frame, 0.66f, back);
	{
		rg_vec3 base = rg_v3_add(rg_v3_add(p, rg_v3_scale(out, 0.075f)),
					 rg_v3(0.0f, -0.150f, 0.0f));

		cylinder(mb, base, rg_v3(0.0f, 1.0f, 0.0f), 0.082f, 0.300f, SEG_LIMB);
		tank_top = rg_v3(base.x, base.y + 0.300f, base.z);
		plate(mb, rg_v3_add(tank_top, rg_v3(0.0f, 0.012f, 0.0f)),
		      rg_v3(0.062f, 0.014f, 0.062f), rg_v3(0.0f, 1.0f, 0.0f), 0.006f);
	}

	/* Chest port and the hose feeding it from the tank, routed round the ribs so it
	 * does not vanish through the torso. */
	{
		rg_vec3 port = torso_point(frame, 0.72f, 0.020f, rg_v3(-0.30f, 0.0f, -1.0f));
		rg_vec3 port_out = torso_outward(frame, 0.72f, rg_v3(-0.30f, 0.0f, -1.0f));

		cylinder(mb, port, port_out, 0.024f, 0.026f, 8);
		points[0] = rg_v3_add(tank_top, rg_v3(0.0f, 0.010f, -0.030f));
		points[1] = torso_point(frame, 0.80f, 0.030f, rg_v3(-0.85f, 0.0f, 0.50f));
		points[2] = torso_point(frame, 0.78f, 0.030f, rg_v3(-1.0f, 0.0f, -0.10f));
		points[3] = torso_point(frame, 0.74f, 0.028f, rg_v3(-0.85f, 0.0f, -0.75f));
		points[4] = torso_point(frame, 0.72f, 0.028f, rg_v3(-0.55f, 0.0f, -1.0f));
		points[5] = rg_v3_add(port, rg_v3_scale(port_out, 0.020f));
		sweep_path(mb, points, 0.011f, 0.011f, 6, SEG_FINGER, false);
	}

	backpack_straps(frame, 0.012f, mb);
}

static void gear_medic(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 front = { 0.0f, 0.0f, -1.0f };
	rg_vec3 dir = rg_v3(0.72f, 0.0f, -0.69f);
	rg_vec3 p;
	rg_vec3 out;

	/* Satchel on the hip, strap over the opposite shoulder. */
	p = torso_point(frame, 0.40f, 0.022f, dir);
	out = torso_outward(frame, 0.40f, dir);
	plate(mb, rg_v3_add(p, rg_v3_scale(out, 0.026f)), rg_v3(0.085f, 0.075f, 0.034f), out,
	      0.012f);
	shoulder_strap(frame, 1.0f, 0.012f, mb);

	/* Chest panel with the cross plate. */
	p = torso_point(frame, 0.74f, 0.018f, front);
	out = torso_outward(frame, 0.74f, front);
	plate_on(mb, p, out, 0.004f, rg_v3(0.052f, 0.044f, 0.010f), 0.006f);
	{
		rg_vec3 face = rg_v3_add(p, rg_v3_scale(out, 0.024f));
		rg_vec3 horizontal = rg_v3_normalize(rg_v3_cross(rg_v3(0.0f, 1.0f, 0.0f), out));
		rg_vec3 vertical = rg_v3_cross(out, horizontal);

		rg_mb_rounded_box(mb, rg_v3_add(face, rg_v3_scale(horizontal, -0.004f)),
				  rg_v3(0.030f, 0.009f, 0.005f), surface_quat(out, vertical), 0.003f,
				  2);
		rg_mb_rounded_box(mb, rg_v3_add(face, rg_v3_scale(horizontal, 0.004f)),
				  rg_v3(0.009f, 0.030f, 0.005f), surface_quat(out, vertical), 0.003f,
				  2);
	}
}

static void gear_engineer(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 front = { 0.0f, 0.0f, -1.0f };
	rg_vec3 p;
	rg_vec3 out;
	uint32_t k;

	/* Three tools slung from the tool belt, each hanging from its own eyelet. */
	for (k = 0; k < 3; k++) {
		float angle = 0.34f + 0.30f * (float)k;
		rg_vec3 dir = rg_v3(sinf(angle), 0.0f, -cosf(angle));
		float drop = 0.135f + 0.028f * (float)k;

		p = torso_point(frame, 0.44f, 0.028f, dir);
		out = torso_outward(frame, 0.44f, dir);
		loop_tube(mb, rg_v3(p.x, p.y - 0.014f, p.z), out, 0.014f, 0.004f, 6);
		cylinder(mb, rg_v3(p.x, p.y - drop, p.z), rg_v3(0.0f, 1.0f, 0.0f), 0.011f, drop,
			 6);
		plate(mb, rg_v3(p.x, p.y - drop * 0.55f, p.z), rg_v3(0.014f, 0.030f, 0.014f), out,
		      0.004f);
	}

	/* Chest harness plus torch on the sternum. */
	backpack_straps(frame, 0.010f, mb);
	torso_band(mb, frame, 0.60f, 0.030f, 0.008f);
	p = torso_point(frame, 0.80f, 0.020f, front);
	out = torso_outward(frame, 0.80f, front);
	{
		rg_vec3 mount = rg_v3_add(p, rg_v3_scale(out, 0.014f));

		plate_on(mb, p, out, 0.004f, rg_v3(0.022f, 0.028f, 0.010f), 0.005f);
		cylinder(mb, rg_v3_add(mount, rg_v3_scale(out, 0.008f)), out, 0.016f, 0.052f, 8);
		cylinder(mb, rg_v3_add(mount, rg_v3_scale(out, 0.060f)), out, 0.020f, 0.010f, 8);
	}
}

static void gear_climatologist(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	rg_vec3 points[4];
	rg_vec3 p;
	rg_vec3 out;
	float crest_y = rg_sci_shoulder_height(frame);
	rg_vec3 mast_top;
	rg_vec3 mast_base;

	p = torso_point(frame, 0.58f, 0.020f, back);
	out = torso_outward(frame, 0.58f, back);
	plate_on(mb, p, out, 0.005f, rg_v3(0.070f, 0.090f, 0.024f), 0.010f);

	mast_base = rg_v3_add(p, rg_v3_scale(out, 0.046f));
	mast_top = rg_v3(mast_base.x, crest_y + 0.360f, mast_base.z);
	cylinder(mb, mast_base, rg_v3(0.0f, 1.0f, 0.0f), 0.013f, mast_top.y - mast_base.y,
		 SEG_FINGER);

	/* Two crossarms and a sensor head, so the mast is a silhouette and not a stick:
	 * this is the only role that pokes above the helmet. */
	{
		float arm_y = crest_y + 0.130f;
		float arm_half = 0.075f;

		cylinder(mb, rg_v3(mast_base.x - arm_half, arm_y, mast_base.z),
			 rg_v3(1.0f, 0.0f, 0.0f), 0.005f, arm_half * 2.0f, 6);
		cylinder(mb, rg_v3(mast_base.x - arm_half * 0.7f, arm_y + 0.075f, mast_base.z),
			 rg_v3(1.0f, 0.0f, 0.0f), 0.004f, arm_half * 1.4f, 6);
	}
	plate(mb, rg_v3_add(mast_top, rg_v3(0.0f, 0.020f, 0.0f)), rg_v3(0.030f, 0.034f, 0.024f),
	      back, 0.006f);
	{
		rg_vec3 antenna_base = rg_v3_add(mast_top, rg_v3(0.0f, 0.036f, 0.0f));
		rg_vec3 antenna_tip = rg_v3_add(antenna_base, rg_v3(0.020f, 0.115f, 0.030f));

		points[0] = antenna_base;
		points[1] = antenna_tip;
		sweep_path(mb, points, 0.0045f, 0.0015f, 2, 5, false);
	}

	backpack_straps(frame, 0.011f, mb);
}

static void gear_cartographer(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	rg_vec3 p;
	rg_vec3 out;
	rg_vec3 shoulder_dir = rg_v3(0.55f, 0.0f, -0.45f);

	/* Flat map case, hinges at the head end. */
	p = torso_point(frame, 0.60f, 0.020f, back);
	out = torso_outward(frame, 0.60f, back);
	plate_on(mb, p, out, 0.006f, rg_v3(0.170f, 0.125f, 0.026f), 0.010f);
	plate(mb, rg_v3_add(rg_v3_add(p, rg_v3_scale(out, 0.050f)), rg_v3(0.0f, 0.118f, 0.0f)),
	      rg_v3(0.150f, 0.012f, 0.030f), out, 0.005f);

	/* Shoulder-mounted rangefinder on the left shoulder. */
	{
		rg_vec3 mount = torso_point(frame, 0.95f, 0.014f, shoulder_dir);
		rg_vec3 mount_out = torso_outward(frame, 0.95f, shoulder_dir);
		rg_vec3 body = rg_v3_add(rg_v3_add(mount, rg_v3_scale(mount_out, 0.030f)),
					 rg_v3(0.0f, 0.020f, 0.0f));

		plate(mb, body, rg_v3(0.028f, 0.022f, 0.045f), mount_out, 0.006f);
		cylinder(mb, rg_v3_add(body, rg_v3(0.0f, -0.002f, -0.048f)),
			 rg_v3(0.0f, 0.0f, -1.0f), 0.014f, 0.020f, 8);
	}

	backpack_straps(frame, 0.010f, mb);
}

static void gear_pilot(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 front = { 0.0f, 0.0f, -1.0f };
	const rg_vec3 back = { 0.0f, 0.0f, 1.0f };
	rg_vec3 p;
	rg_vec3 out;

	/* Flight harness: shoulder straps, waist webbing and a chest buckle. */
	backpack_straps(frame, 0.013f, mb);
	torso_band(mb, frame, 0.435f, 0.028f, 0.009f);
	torso_band(mb, frame, 0.565f, 0.022f, 0.008f);

	p = torso_point(frame, 0.70f, 0.022f, front);
	out = torso_outward(frame, 0.70f, front);
	plate_on(mb, p, out, 0.004f, rg_v3(0.040f, 0.030f, 0.012f), 0.006f);

	/* Survival pack low on the back, so the harness has something to carry. */
	p = torso_point(frame, 0.36f, 0.018f, back);
	out = torso_outward(frame, 0.36f, back);
	plate_on(mb, p, out, 0.006f, rg_v3(0.095f, 0.085f, 0.052f), 0.014f);
}

void rg_sci_build_gear(const rg_sci_frame *frame, rg_mb *mb)
{
	if (!frame || !mb || !frame->look) {
		return;
	}
	switch (frame->look->role) {
	case RG_SCI_ROLE_BOTANIST:
		gear_botanist(frame, mb);
		break;
	case RG_SCI_ROLE_GEOLOGIST:
		gear_geologist(frame, mb);
		break;
	case RG_SCI_ROLE_XENOBIOLOGIST:
		gear_xenobiologist(frame, mb);
		break;
	case RG_SCI_ROLE_MEDIC:
		gear_medic(frame, mb);
		break;
	case RG_SCI_ROLE_ENGINEER:
		gear_engineer(frame, mb);
		break;
	case RG_SCI_ROLE_CLIMATOLOGIST:
		gear_climatologist(frame, mb);
		break;
	case RG_SCI_ROLE_CARTOGRAPHER:
		gear_cartographer(frame, mb);
		break;
	case RG_SCI_ROLE_PILOT:
		gear_pilot(frame, mb);
		break;
	default:
		break;
	}
	rg_mb_smooth_normals(mb, 0.0f);
}

/* --- helmet ------------------------------------------------------------ */

enum {
	HEAD_PATCH_MAX = 16
};

/* Point on the skull the head generator publishes: theta measured from the face
 * towards the character's left, phi from the jaw up towards the crown (0 at the
 * eye line). This used to be a bare ellipsoid, and every shell cut from it —
 * hood, visor, helmet, hat — went through the nose and the brow, which is the
 * patchwork of skin and dark triangles the face rendered as. It is now the real
 * displaced skull surface, so a shell lifted off it clears the features. */
static rg_vec3 head_point(const rg_sci_frame *frame, float theta, float phi, float offset)
{
	rg_vec3 point;

	rg_sci_head_point(frame, theta, RG_HALF_PI - phi, offset, &point, NULL);
	return point;
}

static rg_vec3 head_normal(const rg_sci_frame *frame, float theta, float phi)
{
	rg_vec3 normal;

	rg_sci_head_point(frame, theta, RG_HALF_PI - phi, 0.0f, NULL, &normal);
	return normal;
}

/* Open shell over part of the skull. Winding is decided per quad against the
 * radial direction, which is what lets a hood and a hard helmet share one patch
 * builder without either ending up inside-out. */
static void head_patch(const rg_sci_frame *frame, float theta0, float theta1, float phi0,
		       float phi1, float offset, uint32_t nt, uint32_t np, rg_mb *mb)
{
	rg_vec3 grid[(HEAD_PATCH_MAX + 1) * (HEAD_PATCH_MAX + 1)];
	uint32_t stride = np + 1;
	uint32_t first;
	uint32_t i;
	uint32_t j;

	if (nt > HEAD_PATCH_MAX || np > HEAD_PATCH_MAX || nt < 1 || np < 1) {
		return;
	}
	first = mb->vertex_count;
	for (i = 0; i <= nt; i++) {
		float theta = rg_lerp_f(theta0, theta1, (float)i / (float)nt);

		for (j = 0; j <= np; j++) {
			float phi = rg_lerp_f(phi0, phi1, (float)j / (float)np);
			rg_vec3 p = head_point(frame, theta, phi, offset);

			grid[i * stride + j] = p;
			rg_mb_vertex(mb, p, head_normal(frame, theta, phi),
				     rg_v2((float)i / (float)nt, (float)j / (float)np));
		}
	}
	for (i = 0; i < nt; i++) {
		for (j = 0; j < np; j++) {
			uint32_t a = first + i * stride + j;
			uint32_t b = first + (i + 1) * stride + j;
			uint32_t c = first + (i + 1) * stride + j + 1;
			uint32_t d = first + i * stride + j + 1;
			rg_vec3 corner = grid[i * stride + j];
			rg_vec3 normal = rg_v3_cross(rg_v3_sub(grid[(i + 1) * stride + j], corner),
						     rg_v3_sub(grid[i * stride + j + 1], corner));
			rg_vec3 radial = rg_v3_sub(corner, frame->head_center);

			if (rg_v3_dot(normal, radial) >= 0.0f) {
				rg_mb_triangle(mb, a, b, c);
				rg_mb_triangle(mb, a, c, d);
			} else {
				rg_mb_triangle(mb, a, c, b);
				rg_mb_triangle(mb, a, d, c);
			}
		}
	}
}

/* A folded hem round the boundary of a head patch. It is a ribbon, not a tube,
 * because a helmet has 8 mm of room over the skull and a 7 mm tube of padding on
 * the same ring would put the rim 14 mm out. */
static void head_rim(const rg_sci_frame *frame, float theta0, float theta1, float phi0,
		     float phi1, float offset, float half_width, float height, rg_mb *mb)
{
	rg_vec3 points[20];
	rg_vec3 normals[20];
	const uint32_t steps = 4;
	uint32_t n = 0;
	uint32_t k;

	for (k = 0; k <= steps; k++) {
		float u = (float)k / (float)steps;
		float theta = rg_lerp_f(theta0, theta1, u);

		points[n] = head_point(frame, theta, phi0, offset);
		normals[n] = head_normal(frame, theta, phi0);
		n++;
	}
	for (k = 1; k <= steps; k++) {
		float u = (float)k / (float)steps;
		float phi = rg_lerp_f(phi0, phi1, u);

		points[n] = head_point(frame, theta1, phi, offset);
		normals[n] = head_normal(frame, theta1, phi);
		n++;
	}
	for (k = 1; k <= steps; k++) {
		float u = (float)k / (float)steps;
		float theta = rg_lerp_f(theta1, theta0, u);

		points[n] = head_point(frame, theta, phi1, offset);
		normals[n] = head_normal(frame, theta, phi1);
		n++;
	}
	for (k = 1; k < steps; k++) {
		float u = (float)k / (float)steps;
		float phi = rg_lerp_f(phi1, phi0, u);

		points[n] = head_point(frame, theta0, phi, offset);
		normals[n] = head_normal(frame, theta0, phi);
		n++;
	}
	sweep_ribbon(mb, points, normals, half_width, height, n, SEG_TRIM, true);
}

/* Shell over the crown, full circle: rings from `phi_low` up to just short of the
 * pole, capped. Lofted on the real skull, so it clears the brow by its offset. */
static void head_dome(const rg_sci_frame *frame, float phi_low, float offset, uint32_t segments,
		      uint32_t rings, rg_mb *mb)
{
	rg_vec3 grid[8 * 40];
	uint32_t r;
	uint32_t j;

	if (segments > 40 || rings > 8) {
		return;
	}
	for (r = 0; r < rings; r++) {
		float t = (float)r / (float)(rings - 1);
		float phi = rg_lerp_f(phi_low, 1.520f, t);

		for (j = 0; j < segments; j++) {
			float theta = RG_TAU * (float)j / (float)segments;

			grid[(size_t)r * segments + j] = head_point(frame, theta, phi, offset);
		}
	}
	loft_shell(mb, grid, rings, segments, false, true);
}

/* Soft hood: a crown cap and the cloth behind the face opening. The opening is
 * wide — a hood shows the whole face, not a slit — and the shell is lofted on the
 * displaced skull so the brow ridge sits under it instead of through it. */
static void helmet_hood(const rg_sci_frame *frame, rg_mb *mb)
{
	head_dome(frame, 0.86f, 0.0090f, 32, 6, mb);
	head_patch(frame, 0.92f, RG_TAU - 0.92f, -0.24f, 1.02f, 0.0098f, 10, 5, mb);
	head_rim(frame, 0.92f, RG_TAU - 0.92f, -0.24f, 1.02f, 0.0090f, 0.007f, 0.0030f, mb);
}

/* Hard shell: a dome, a jaw guard behind the face opening, a brow brim that
 * projects far enough to shade the eyes and a chin strap. The face itself stays
 * open, because the only material a helmet can be drawn in here is opaque — a
 * "transparent" visor shell drawn in the suit material is a black face. */
static void helmet_hard(const rg_sci_frame *frame, rg_mb *mb)
{
	const float opening = 0.90f;
	rg_vec3 brim[9];
	rg_vec3 brim_normals[9];
	rg_vec3 jaw[5];
	uint32_t k;

	head_dome(frame, 0.95f, 0.0085f, 32, 6, mb);
	head_patch(frame, opening, RG_TAU - opening, -0.30f, 1.02f, 0.0092f, 12, 7, mb);
	head_rim(frame, opening, RG_TAU - opening, -0.30f, 1.02f, 0.0085f, 0.0075f, 0.0032f, mb);

	/* Brow brim: a ribbon standing off the brow, which is the one detail that makes
	 * a helmet read as worn rather than as a hood. It follows the skull so it never
	 * cuts the brow ridge. */
	for (k = 0; k < 9; k++) {
		float theta = rg_lerp_f(-1.05f, 1.05f, (float)k / 8.0f);
		float phi = 0.52f - 0.10f * powf(theta / 1.05f, 2.0f);

		brim[k] = head_point(frame, theta, phi, 0.020f);
		brim_normals[k] = head_normal(frame, theta, phi);
	}
	sweep_ribbon(mb, brim, brim_normals, 0.009f, 0.0045f, 9, SEG_TRIM, false);

	/* Chin strap: left rim, under the jaw, right rim, on the skull surface. */
	jaw[0] = head_point(frame, 1.55f, -0.30f, 0.010f);
	jaw[1] = head_point(frame, 1.05f, -1.05f, 0.008f);
	jaw[2] = head_point(frame, 0.0f, -1.28f, 0.006f);
	jaw[3] = head_point(frame, -1.05f, -1.05f, 0.008f);
	jaw[4] = head_point(frame, -1.55f, -0.30f, 0.010f);
	sweep_path(mb, jaw, 0.0035f, 0.0035f, 5, 4, false);
}

/* Sealed helmet: a deep dome down to the brow, a raised visor above it and side
 * panels that come down past the ears. The face opening is that deep dome's lower
 * edge — the nose and the mouth are outside the shell, not buried in it. */
static void helmet_visor(const rg_sci_frame *frame, rg_mb *mb)
{
	const float opening = 1.02f;
	rg_vec3 brow[9];
	rg_vec3 brow_normals[9];
	uint32_t k;

	head_dome(frame, 0.62f, 0.0075f, 32, 7, mb);
	head_patch(frame, opening, RG_TAU - opening, -0.55f, 0.72f, 0.0085f, 12, 6, mb);
	head_rim(frame, opening, RG_TAU - opening, -0.55f, 0.72f, 0.0075f, 0.008f, 0.0035f, mb);

	/* Rolled-up visor: a plate standing off the brow, which is where a visor is
	 * when it is not down over the face. */
	for (k = 0; k < 9; k++) {
		float theta = rg_lerp_f(-1.00f, 1.00f, (float)k / 8.0f);
		float phi = 0.72f - 0.06f * powf(theta / 1.00f, 2.0f);

		brow[k] = head_point(frame, theta, phi, 0.014f);
		brow_normals[k] = head_normal(frame, theta, phi);
	}
	sweep_ribbon(mb, brow, brow_normals, 0.014f, 0.008f, 9, SEG_TRIM, false);

	/* Seal ring where the shell meets the collar, on the skull. */
	{
		rg_vec3 points[16];
		rg_vec3 normals[16];

		for (k = 0; k < 16; k++) {
			float a = RG_TAU * (float)k / 16.0f;
			float theta = 1.02f * sinf(a);
			float phi = -0.55f + 0.02f * cosf(a);

			points[k] = head_point(frame, theta, phi, 0.0060f);
			normals[k] = head_normal(frame, theta, phi);
		}
		sweep_ribbon(mb, points, normals, 0.008f, 0.003f, 16, SEG_TRIM, true);
	}
}

/* Goggles: two lens rings over the eyes and a strap over the temples, all as thin
 * ribbons lying on the skull, placed at the latitude the head generator actually
 * put the eyes at. Anything thicker on a head reads as a second helmet from the
 * front. */
static void helmet_goggles(const rg_sci_frame *frame, rg_mb *mb)
{
	rg_vec3 points[16];
	rg_vec3 normals[16];
	float eye_theta;
	float eye_phi;
	float eye_radius;
	float lens_x;
	float lens_y;
	uint32_t side;
	uint32_t i;

	rg_sci_head_eye(frame, &eye_theta, &eye_phi, &eye_radius);
	lens_x = eye_radius * 2.1f;
	lens_y = eye_radius * 1.15f;

	for (side = 0; side < 2; side++) {
		float centre_theta = side == 0 ? eye_theta : -eye_theta;

		for (i = 0; i < 16; i++) {
			float angle = RG_TAU * (float)i / 16.0f;
			float local_x = frame->head_radii.x * sinf(eye_phi);
			float theta = centre_theta + (lens_x / rg_max_f(local_x, 1e-4f)) *
							  cosf(angle);
			float phi = (RG_HALF_PI - eye_phi) +
				    (lens_y / rg_max_f(frame->head_radii.y, 1e-4f)) * sinf(angle);

			points[i] = head_point(frame, theta, phi, 0.0020f);
			normals[i] = head_normal(frame, theta, phi);
		}
		sweep_ribbon(mb, points, normals, 0.0042f, 0.0025f, 16, SEG_TRIM, true);
	}

	/* Strap band over the temples and round the back of the skull. */
	for (i = 0; i < 14; i++) {
		float theta = rg_lerp_f(-1.30f, 1.30f, (float)i / 13.0f);
		float phi = (RG_HALF_PI - eye_phi) + 0.20f * (1.0f - cosf(theta));

		points[i] = head_point(frame, theta, phi, 0.0020f);
		normals[i] = head_normal(frame, theta, phi);
	}
	sweep_ribbon(mb, points, normals, 0.0040f, 0.0020f, 14, SEG_TRIM, false);
}

void rg_sci_build_helmet(const rg_sci_frame *frame, rg_mb *mb)
{
	if (!frame || !mb || !frame->look) {
		return;
	}
	switch (frame->look->helmet) {
	case 1u:
		helmet_hood(frame, mb);
		helmet_goggles(frame, mb);
		rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
		break;
	case 2u:
		helmet_visor(frame, mb);
		rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
		break;
	case 3u:
		helmet_hard(frame, mb);
		helmet_goggles(frame, mb);
		rg_mb_smooth_normals(mb, 0.0f);
		break;
	default:
		/* No helmet: the hair is the head, and a botanist's survey hat is the only
		 * cover a bare-headed role adds. */
		break;
	}
}

/* --- accent trims ------------------------------------------------------- */

void rg_sci_build_accents(const rg_sci_frame *frame, rg_mb *mb)
{
	const rg_vec3 front = { 0.0f, 0.0f, -1.0f };
	rg_vec3 dir = rg_v3(-0.62f, 0.0f, -0.78f);
	rg_vec3 p;
	rg_vec3 out;

	if (!frame || !mb || !frame->look) {
		return;
	}

	/* Team yoke: one band round the upper chest that reads across both shoulders at
	 * distance, plus a band on the character's left upper arm. It used to be a band
	 * and a narrower ribbon crossing each other at slightly different offsets, which
	 * is a pair of coplanar shells: the sawtooth of lime triangles on both shoulders
	 * was those two strips fighting in the depth buffer. */
	torso_band(mb, frame, 0.880f, 0.016f, 0.006f);
	limb_band(mb, frame, RG_SCI_BONE_UPPERARM_L, 0.34f, 0.045f, 1.17f, 0.006f);

	/* Role patch, raised, on the right chest. */
	p = torso_point(frame, 0.790f, PANEL_PAD, dir);
	out = torso_outward(frame, 0.790f, dir);
	plate_on(mb, p, out, 0.002f, rg_v3(0.032f, 0.024f, 0.005f), 0.003f);

	/* Buckle highlights: a strike plate and two studs. */
	p = torso_point(frame, 0.412f, 0.026f, front);
	out = torso_outward(frame, 0.412f, front);
	{
		rg_vec3 face = rg_v3_add(p, rg_v3_scale(out, 0.019f));
		rg_vec3 right = rg_v3_normalize(rg_v3_cross(rg_v3(0.0f, 1.0f, 0.0f), out));

		plate(mb, face, rg_v3(0.024f, 0.008f, 0.004f), out, 0.002f);
		rg_mb_rounded_box(mb, rg_v3_add(face, rg_v3_scale(right, 0.030f)),
				  rg_v3(0.006f, 0.006f, 0.004f),
				  surface_quat(out, rg_v3(0.0f, 1.0f, 0.0f)), 0.002f, 2);
		rg_mb_rounded_box(mb, rg_v3_add(face, rg_v3_scale(right, -0.030f)),
				  rg_v3(0.006f, 0.006f, 0.004f),
				  surface_quat(out, rg_v3(0.0f, 1.0f, 0.0f)), 0.002f, 2);
	}

	rg_mb_smooth_normals(mb, CLOTH_SMOOTH);
}
