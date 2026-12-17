#include "rg_sci_parts.h"

#include <math.h>
#include <string.h>

/* The head.
 *
 * One warped loft carries the whole skull: rings run from the crown to under the
 * chin, segments run around the head, and both parameterisations are warped so the
 * vertex budget lands where the eye reads it — 44 of 64 segments across the front
 * 120 degrees, and the densest rings across the brow, eyes, nose and mouth. Every
 * facial structure is then a displacement field over that one surface, so the nose
 * grows out of the face rather than being a piece bolted onto it.
 *
 * The eye opening is real geometry: the socket is recessed, an almond lid shell
 * closes over an eyeball whose cornea pushes through the aperture, and the lid
 * crease is a depression above it. That is the difference between an eye and a
 * painted circle at close range.
 */

#define HEAD_SEGMENTS 64
#define HEAD_RINGS 56
#define HEAD_UV_SEGMENTS 384

typedef struct {
	rg_vec3 centre;
	float rx;
	float ry;
	float rz;
	float eye_theta;
	float eye_phi;
	float brow_phi;
	float nose_tip_phi;
	float mouth_phi;
	float chin_phi;
	float jaw_phi;
	float eye_radius;
	float face_flat;
	rg_vec3 eye_pos_l;
	rg_vec3 eye_pos_r;
	rg_vec3 eye_dir_l;
	rg_vec3 eye_dir_r;
	rg_vec3 mouth_centre;
	rg_vec3 mouth_right;
	rg_vec3 mouth_up;
	float mouth_half_width;
} head_shape;

static float smooth01(float edge0, float edge1, float x)
{
	float t = rg_clamp01((x - edge0) / rg_max_f(edge1 - edge0, 1e-6f));
	return t * t * (3.0f - 2.0f * t);
}

/* Wraps an angular difference into [-pi, pi]. */
static float angle_delta(float a, float b)
{
	float d = a - b;
	while (d > RG_PI) {
		d -= RG_TAU;
	}
	while (d < -RG_PI) {
		d += RG_TAU;
	}
	return d;
}

/* An anisotropic angular gaussian: the tool for every facial feature. */
static float lobe(float theta, float theta0, float sigma_theta, float phi, float phi0,
		  float sigma_phi)
{
	float dt = angle_delta(theta, theta0) / rg_max_f(sigma_theta, 1e-5f);
	float dp = (phi - phi0) / rg_max_f(sigma_phi, 1e-5f);
	return expf(-0.5f * (dt * dt + dp * dp));
}

static void shape_init(head_shape *shape, const rg_sci_frame *frame)
{
	const rg_sci_appearance *look = frame->look;
	const rg_sci_face *face = &look->face;

	memset(shape, 0, sizeof(*shape));
	shape->centre = frame->head_center;
	shape->rx = look->head_width * 0.5f;
	shape->ry = look->head_height * 0.5f;
	shape->rz = look->head_depth * 0.5f;

	shape->eye_theta = 0.30f + 0.16f * face->eye_spacing;
	shape->eye_phi = RG_PI * (0.445f - 0.030f * face->orbit_depth);
	shape->brow_phi = shape->eye_phi - 0.155f - 0.05f * face->brow_height;
	shape->nose_tip_phi = RG_PI * (0.585f + 0.045f * face->nose_length - 0.02f * face->nose_tip_rotation);
	shape->mouth_phi = RG_PI * (0.695f + 0.05f * face->philtrum - 0.02f * face->chin_projection);
	shape->chin_phi = RG_PI * 0.855f;
	shape->jaw_phi = RG_PI * 0.70f;
	shape->face_flat = 0.12f + 0.10f * face->midface_length;
	shape->eye_radius = 0.0118f * (0.96f + 0.08f * look->iris_size_scale);
}

/* Base ellipsoid point at (theta, phi) in head-local space, before features. */
static rg_vec3 base_point(const head_shape *shape, float theta, float phi)
{
	float sin_phi = sinf(phi);
	float cos_phi = cosf(phi);
	rg_vec3 point;

	point.x = shape->rx * sin_phi * sinf(theta);
	point.y = shape->ry * cos_phi;
	point.z = -shape->rz * sin_phi * cosf(theta);

	/* Cranium: wider and longer above the eyes, narrower at the very top, and the
	   occiput bulges backwards. Without this a head is a hen's egg. */
	{
		float crown = smooth01(0.0f, 0.55f, phi);
		float occiput = smooth01(0.35f, 2.35f, fabsf(theta)) * smooth01(0.15f, 0.5f, phi);

		point.x *= 0.88f + 0.14f * crown;
		point.z += shape->rz * 0.10f * occiput * (1.0f - smooth01(0.55f, 0.85f, phi));
	}
	return point;
}

/* Replacement for face_displacement: every feature is a scalar displacement along
 * the local surface normal, so "outward" cannot be got wrong by a sign. */

static rg_vec3 face_displacement(const head_shape *shape, const rg_sci_appearance *look, float theta,
				 float phi)
{
	const rg_sci_face *face = &look->face;
	rg_vec3 base = base_point(shape, theta, phi);
	/* The true ellipsoid normal, not the direction from the centre: at eye level the
	   radial direction leans heavily upward, and displacing along it smears every
	   feature up over the crown instead of out of the face. */
	rg_vec3 outward = rg_v3_normalize(rg_v3(base.x / (shape->rx * shape->rx),
						base.y / (shape->ry * shape->ry),
						base.z / (shape->rz * shape->rz)));
	float out = 0.0f;
	float lateral = 0.0f;
	float at = fabsf(theta);
	float rx = shape->rx;
	float rz = shape->rz;
	int side;

	/* The face plane: humans have a flat frontal plane from brow to chin, not the
	   curve of an ellipsoid. Negative is inward. */
	out -= rz * shape->face_flat * 0.85f * smooth01(0.10f, 0.55f, phi) *
	       (1.0f - smooth01(0.74f, 0.96f, phi)) *
	       expf(-powf(angle_delta(theta, 0.0f) / 1.10f, 2.0f));

	/* Forehead: a vertical forehead projects further than a receding one. */
	{
		float s = lobe(theta, 0.0f, 0.80f, phi, RG_PI * 0.27f, 0.17f);

		out += rz * 0.075f * (face->forehead_slope - 0.45f) * s;
		out += rz * 0.030f * (face->forehead_height - 0.5f) * s;
	}

	/* Temple: flattening either side of the brow, which is what stops the brow from
	   reading as a helmet rim. */
	out -= rx * 0.05f * lobe(at, 1.18f, 0.40f, phi, RG_PI * 0.30f, 0.20f);

	/* Brow ridge. */
	for (side = -1; side <= 1; side += 2) {
		float ridge = lobe(theta, (float)side * 0.46f, 0.40f, phi, shape->brow_phi, 0.11f);

		/* Two lobes sharing a midline double up into a horn; the glabella is the
		   flattest part of the brow, so suppress the overlap. */
		ridge *= 1.0f - 0.75f * expf(-powf(angle_delta(theta, 0.0f) / 0.20f, 2.0f));
		out += rz * 0.085f * face->brow_ridge * ridge;
	}

	/* Eye sockets: recessed, deeper with orbit_depth, and the canthal tilt lifts the
	   outer corner. */
	for (side = -1; side <= 1; side += 2) {
		float t0 = (float)side * shape->eye_theta;
		float socket = lobe(theta, t0, 0.32f, phi, shape->eye_phi, 0.115f);

		out -= rz * (0.110f + 0.060f * face->orbit_depth) * socket;
		lateral += rx * 0.02f * (face->orbit_tilt - 0.5f) * socket * (float)side;
	}

	/* The lid crease is a groove, and the hood above it a pad: between them they are
	   most of what makes an eye look like an eye in a render. */
	for (side = -1; side <= 1; side += 2) {
		float t0 = (float)side * shape->eye_theta;

		out -= rz * 0.022f * (0.5f + 0.9f * face->lid_crease) *
		       lobe(theta, t0, 0.28f, phi, shape->eye_phi - 0.105f, 0.038f);
		out += rz * 0.016f * (1.0f - face->lid_crease) *
		       lobe(theta, t0, 0.30f, phi, shape->eye_phi - 0.165f, 0.055f);
	}

	/* Cheekbones: height and flare separate, so a face can be high- and narrow- or
	   low- and wide-boned. */
	for (side = -1; side <= 1; side += 2) {
		float t0 = (float)side * 0.82f;
		float phi0 = RG_PI * (0.50f + 0.09f * face->cheekbone_height);
		float malar = lobe(theta, t0, 0.40f, phi, phi0, 0.115f);

		out += rz * 0.075f * face->cheekbone_flare * malar;
		out += rx * 0.07f * face->cheekbone_flare * malar;
		/* Buccal fullness below the bone, which is where youth sits. */
		out += rz * 0.035f * (face->cheek_fullness - 0.40f) *
		       lobe(theta, t0, 0.46f, phi, phi0 + 0.30f, 0.15f);
	}

	/* Jaw and chin. The gonial angle decides square versus tapered; the chin
	   projects independently of the jaw width. */
	{
		float jaw = smooth01(shape->jaw_phi - 0.10f, RG_PI * 0.90f, phi);
		float keep = rg_lerp_f(0.62f, 0.92f, face->jaw_width) *
			     rg_lerp_f(1.06f, 0.94f, face->jaw_angle);

		lateral -= base.x * jaw * (1.0f - keep) * 1.35f * smooth01(0.15f, 0.65f, at);
		out += rz * (0.10f + 0.22f * face->chin_projection) *
		       lobe(theta, 0.0f, 0.55f, phi, shape->chin_phi - 0.04f, 0.135f);
		out -= rz * 0.035f * face->chin_cleft *
		       lobe(theta, 0.0f, 0.09f, phi, shape->chin_phi - 0.04f, 0.075f);
		lateral += base.x * 0.30f * (face->chin_width - 0.5f) *
			   lobe(theta, 0.0f, 0.75f, phi, shape->chin_phi, 0.12f);
		/* The jaw line itself: a crease where the mandible meets the neck. */
		out -= rz * 0.03f * lobe(at, 1.30f, 0.30f, phi, RG_PI * 0.88f, 0.10f);
	}

	/* Nose. The strongest silhouette cue on a lit face, so it gets the most energy:
	 * a bridge ridge, a dorsal curve, a bulbous tip and alar wings. */
	{
		float bridge_phi = RG_PI * (0.45f + 0.03f * face->midface_length);
		float tip_phi = shape->nose_tip_phi;
		float ridge = lobe(theta, 0.0f, 0.26f + 0.10f * face->nasal_bridge_width, phi,
				   (bridge_phi + tip_phi) * 0.5f, (tip_phi - bridge_phi) * 0.72f);

		out += rz * (0.055f + 0.105f * face->nasal_bridge_height) * ridge;
		/* Dorsal curve: concave noses dip between brow and tip, convex ones bow. */
		out += rz * 0.055f * (face->nasal_dorsal - 0.5f) *
		       lobe(theta, 0.0f, 0.22f, phi, bridge_phi + (tip_phi - bridge_phi) * 0.34f,
			    0.18f);
		out += rz * (0.085f + 0.075f * face->nose_tip_projection) *
		       lobe(theta, 0.0f, 0.30f, phi, tip_phi, 0.095f);
		/* Tip rotation: upturned noses tuck the tip up and show more nostril. */
		out += rz * 0.03f * (face->nose_tip_rotation - 0.5f) *
		       lobe(theta, 0.0f, 0.28f, phi, tip_phi + 0.06f, 0.07f);
		for (side = -1; side <= 1; side += 2) {
			float t0 = (float)side * (0.135f + 0.13f * face->nose_width);
			float wing = lobe(theta, t0, 0.13f, phi, tip_phi + 0.045f, 0.055f);

			out += rz * 0.075f * wing;
			lateral += rx * 0.05f * face->nostril_flare * wing * (float)side;
		}
		/* Underside of the nose: the nares have to be a break, not a smooth blend. */
		out -= rz * 0.075f * lobe(theta, 0.0f, 0.20f, phi, tip_phi + 0.105f, 0.042f);
	}

	/* Mouth region: the lips are separate geometry, so the skin below them has to
	   recede and the philtrum cut in above. */
	out -= rz * 0.05f * lobe(theta, 0.0f, 0.52f, phi, shape->mouth_phi, 0.070f);
	out -= rz * 0.022f * lobe(theta, 0.0f, 0.07f, phi, shape->mouth_phi - 0.072f, 0.042f);
	out -= rz * 0.020f * lobe(theta, 0.0f, 0.38f, phi, shape->mouth_phi + 0.125f, 0.048f);

	/* Age: under-eye bags and the nasolabial fold, which are the two folds that read
	   at a glance. */
	if (look->age > 0.0f) {
		for (side = -1; side <= 1; side += 2) {
			out += rz * 0.020f * look->age *
			       lobe(theta, (float)side * shape->eye_theta, 0.28f, phi,
				    shape->eye_phi + 0.17f, 0.055f);
			out -= rz * 0.026f * look->age *
			       lobe(theta, (float)side * 0.50f, 0.14f, phi,
				    (shape->eye_phi + shape->mouth_phi) * 0.5f, 0.15f);
		}
	}

	/* Asymmetry: a low-frequency tilt plus one displaced feature, so the halves are
	   not a mirror. */
	if (face->asymmetry > 0.0f) {
		lateral += rx * 0.030f * face->asymmetry * sinf(phi * 2.0f + 0.6f);
		out += rz * 0.014f * face->asymmetry * lobe(theta, 0.55f, 0.5f, phi, shape->mouth_phi, 0.2f);
		out += rz * 0.012f * face->asymmetry * cosf(theta * 0.9f);
	}

	{
		rg_vec3 tangent = rg_v3_normalize(
			rg_v3_sub(base_point(shape, theta + 0.02f, phi), base_point(shape, theta, phi)));
		rg_vec3 result = rg_v3_add(rg_v3_scale(outward, out), rg_v3_scale(tangent, lateral));

		return result;
	}
}

/* The surface point used by everything that has to sit on the face: lids, brows,
 * lips, goggles. */
static rg_vec3 head_surface(const head_shape *shape, const rg_sci_appearance *look, float theta,
			    float phi, float offset)
{
	rg_vec3 point = base_point(shape, theta, phi);
	rg_vec3 disp = face_displacement(shape, look, theta, phi);
	rg_vec3 normal;

	point = rg_v3_add(point, disp);
	if (offset != 0.0f) {
		normal = rg_v3_normalize(rg_v3(point.x / (shape->rx * shape->rx),
					       point.y / (shape->ry * shape->ry),
					       point.z / (shape->rz * shape->rz)));
		point = rg_v3_add(point, rg_v3_scale(normal, offset));
	}
	return rg_v3_add(shape->centre, point);
}

/* theta that puts segment j at the requested warped position: dense at the front. */
static float theta_of(float u)
{
	float a = u * 2.0f - 1.0f;
	float sign = a < 0.0f ? -1.0f : 1.0f;

	return sign * powf(fabsf(a), 1.55f) * RG_PI;
}

/* phi for ring r: dense from the brow to the chin. */
static float phi_of(float v)
{
	float dense = smooth01(0.18f, 0.62f, v) * (1.0f - smooth01(0.72f, 1.0f, v));

	return RG_PI * (v * 0.94f) + dense * RG_PI * 0.06f;
}

static void build_eye_placements(head_shape *shape, const rg_sci_appearance *look)
{
	const rg_sci_face *face = &look->face;
	int side;

	for (side = 0; side < 2; side++) {
		float sign = side == 0 ? 1.0f : -1.0f;
		float theta = sign * shape->eye_theta;
		rg_vec3 surface = head_surface(shape, look, theta, shape->eye_phi, 0.0f);
		rg_vec3 centre_local = rg_v3_sub(surface, shape->centre);
		rg_vec3 normal = rg_v3_normalize(centre_local);

		/* The socket floor is where the displacement put the skin; the eyeball is
		   placed forward of it by most of its radius, so the cornea arrives just under
		   the rim of the aperture and the eye reads as sitting in the socket rather
		   than being a painted dot or a buried ball. */
		centre_local = rg_v3_add(centre_local, rg_v3_scale(normal, shape->eye_radius * 0.45f));
		if (side == 0) {
			shape->eye_pos_l = rg_v3_add(shape->centre, centre_local);
			shape->eye_dir_l = normal;
		} else {
			shape->eye_pos_r = rg_v3_add(shape->centre, centre_local);
			shape->eye_dir_r = normal;
		}
	}

	{
		float mouth_theta = 0.0f;
		rg_vec3 mouth = head_surface(shape, look, mouth_theta, shape->mouth_phi, 0.0f);

		shape->mouth_centre = mouth;
		shape->mouth_right = rg_v3_normalize(
			rg_v3_sub(head_surface(shape, look, 0.35f, shape->mouth_phi, 0.0f), mouth));
		shape->mouth_up = rg_v3_normalize(rg_v3_cross(shape->mouth_right,
							     rg_v3_normalize(rg_v3_sub(mouth, shape->centre))));
		shape->mouth_half_width = shape->rx * (0.30f + 0.14f * face->mouth_width);
	}
}

/* --- the skull loft -------------------------------------------------------- */

static void build_skull(const rg_sci_frame *frame, const head_shape *shape, rg_mb *mb)
{
	rg_vec3 rings[HEAD_RINGS * HEAD_SEGMENTS];
	rg_vec2 uvs[HEAD_RINGS * HEAD_SEGMENTS];
	rg_arena_mark mark;
	rg_scratch *scratch;
	uint32_t r;
	uint32_t j;

	scratch = rg_scratch_thread();
	mark = rg_scratch_mark_save(scratch);

	for (r = 0; r < HEAD_RINGS; r++) {
		float v = (float)r / (float)(HEAD_RINGS - 1);
		float phi = phi_of(v);

		for (j = 0; j < HEAD_SEGMENTS; j++) {
			float u = (float)j / (float)HEAD_SEGMENTS;
			float theta = theta_of(u);
			uint32_t index = r * HEAD_SEGMENTS + j;

			rings[index] = head_surface(shape, frame->look, theta, phi, 0.0f);
			/* Uniform uv despite the warped spacing: the texture layout has to be
			   stable, the vertex density has to follow the anatomy. One tile around
			   the head, so a 1k skin texture lands at about half a millimetre per
			   texel on a 55 cm circumference and the pores read as pores rather than
			   as aliasing. */
			uvs[index] = rg_v2(u, v);
		}
	}

	rg_mb_loft_uv(mb, rings, uvs, HEAD_RINGS, HEAD_SEGMENTS, false, false);
	rg_scratch_mark_restore(scratch, mark);
}

/* --- eyes ------------------------------------------------------------------ */

static void build_eye_white(rg_mb *mb, rg_vec3 centre, rg_vec3 direction, float radius)
{
	rg_quat rotation = rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), direction);

	rg_mb_ellipsoid(mb, centre, rg_v3(radius, radius, radius * 0.94f), rotation, 28, 20);
}

static void build_iris(rg_mb *mb, const head_shape *shape, rg_vec3 centre, rg_vec3 direction,
		       float radius_scale, float pupil_scale)
{
	/* A shallow cap, not a disc: the cornea has curvature, and a flat disc catches
	   a hard specular highlight that reads as a sticker. */
	rg_quat rotation = rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), direction);
	rg_vec3 right;
	rg_vec3 up;
	uint32_t ring_count = 5;
	uint32_t segments = 32;
	rg_vec3 rings[5 * 32];
	uint32_t r;
	uint32_t j;
	float iris_radius = shape->eye_radius * 0.50f * radius_scale;

	rg_quat_basis(rotation, &right, &up, NULL);
	for (r = 0; r < ring_count; r++) {
		float t = (float)r / (float)(ring_count - 1);
		float ring_radius = iris_radius * t;
		float bulge = shape->eye_radius * 0.055f * (1.0f - t * t);

		for (j = 0; j < segments; j++) {
			float angle = RG_TAU * (float)j / (float)segments;
			rg_vec3 offset = rg_v3_add(rg_v3_scale(right, cosf(angle) * ring_radius),
						   rg_v3_scale(up, sinf(angle) * ring_radius));
			rings[r * segments + j] = rg_v3_add(
				centre, rg_v3_add(offset, rg_v3_scale(direction,
								     shape->eye_radius * 0.90f + bulge)));
		}
	}
	rg_mb_loft(mb, rings, ring_count, segments, true, true);
	(void)pupil_scale;
}

/* --- lids ------------------------------------------------------------------ */

/* An almond aperture: upper lid arc high and peaked towards the outer third, lower
 * lid arc shallow. Returns a point on the aperture outline for parameter s in
 * [0, 1] going once around. */
static rg_vec3 aperture_point(const head_shape *shape, const rg_sci_appearance *look,
			      uint32_t side, float s, float out_scale, float push)
{
	const rg_sci_face *face = &look->face;
	float sign = side == 0 ? 1.0f : -1.0f;
	rg_vec3 eye = side == 0 ? shape->eye_pos_l : shape->eye_pos_r;
	rg_vec3 direction = side == 0 ? shape->eye_dir_l : shape->eye_dir_r;
	rg_vec3 right;
	rg_vec3 up;
	float width = shape->eye_radius * (1.55f + 0.55f * face->eye_width) * out_scale;
	float height = shape->eye_radius * (0.72f + 0.50f * face->eye_height) * out_scale;
	float x;
	float y;
	float lid_lift;
	rg_vec3 offset;

	rg_quat_basis(rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), direction), &right, &up, NULL);
	/* Mirror the horizontal axis so the canthal tilt is anatomical on both sides. */
	right = rg_v3_scale(right, sign);

	x = cosf(RG_TAU * s) * width;
	y = sinf(RG_TAU * s) * height;
	/* Upper lid is heavier and lifts towards the outer corner; the lower lid sits
	   almost flat. */
	lid_lift = y > 0.0f ? y * (0.78f + 0.30f * x / rg_max_f(width, 1e-5f)) : y * 0.86f;
	y = lid_lift + shape->eye_radius * 0.18f * (face->orbit_tilt - 0.5f) * (x / rg_max_f(width, 1e-5f));

	offset = rg_v3_add(rg_v3_scale(right, x), rg_v3_scale(up, y));
	return rg_v3_add(eye, rg_v3_add(offset, rg_v3_scale(direction, push)));
}

static void build_lids(const head_shape *shape, const rg_sci_appearance *look, rg_mb *mb)
{
	uint32_t side;
	uint32_t j;
	uint32_t segments = 40;
	rg_vec3 aperture[40];
	rg_vec3 outer[40];
	rg_vec3 rings[2 * 40];

	for (side = 0; side < 2; side++) {
		rg_vec3 direction = side == 0 ? shape->eye_dir_l : shape->eye_dir_r;
		rg_vec3 eye = side == 0 ? shape->eye_pos_l : shape->eye_pos_r;

		for (j = 0; j < segments; j++) {
			float s = (float)j / (float)segments;
			aperture[j] = aperture_point(shape, look, side, s, 1.0f,
						     shape->eye_radius * 0.92f);
			/* The outer rim rolls back onto the face, which is what gives the lid
			   its thickness. */
			outer[j] = rg_v3_add(
				aperture_point(shape, look, side, s, 1.62f, shape->eye_radius * 0.30f),
				rg_v3_scale(direction, shape->eye_radius * 0.24f));
			(void)eye;
		}

		memcpy(rings, aperture, sizeof(aperture));
		memcpy(rings + 40, outer, sizeof(outer));
		rg_mb_loft(mb, rings, 2, segments, false, false);
	}
}

/* --- brows ----------------------------------------------------------------- */

static void build_brows(const rg_sci_frame *frame, const head_shape *shape, rg_mb *mb)
{
	const rg_sci_face *face = &frame->look->face;
	uint32_t side;
	uint32_t j;
	uint32_t steps = 14;
	rg_vec3 points[14];
	float radii[14];

	for (side = 0; side < 2; side++) {
		float sign = side == 0 ? 1.0f : -1.0f;
		float inner = shape->eye_theta - 0.30f;
		float outer = shape->eye_theta + 0.34f;

		for (j = 0; j < steps; j++) {
			float t = (float)j / (float)(steps - 1);
			float theta = sign * rg_lerp_f(inner, outer, t);
			float phi = shape->brow_phi - 0.05f + 0.06f * t * t;

			points[j] = head_surface(shape, frame->look, theta, phi, 0.0035f);
			/* Thick at the inner third, tapering out: a brow that is a uniform
			   bar reads as a drawn shape. */
			radii[j] = 0.0045f + 0.0055f * frame->look->brow_thickness *
						   sinf(rg_clamp01(t * 1.15f) * RG_PI);
		}
		rg_mb_tube(mb, points, radii, steps, 8, true, true);
		(void)face;
	}
}

/* --- lips ------------------------------------------------------------------ */

static void build_lips(const head_shape *shape, const rg_sci_appearance *look, rg_mb *mb)
{
	const rg_sci_face *face = &look->face;
	uint32_t segments = 48;
	uint32_t cross = 8;
	rg_vec3 rings[48 * 8];
	rg_vec3 normal = rg_v3_normalize(rg_v3_sub(shape->mouth_centre, shape->centre));
	uint32_t j;
	uint32_t k;
	float upper = 0.0026f + 0.0046f * face->upper_lip;
	float lower = 0.0030f + 0.0056f * face->lower_lip;

	for (j = 0; j < segments; j++) {
		float s = (float)j / (float)segments;
		float angle = RG_TAU * s;
		/* The mouth outline: a lens with a slight downturn at the corners. */
		float x = cosf(angle) * shape->mouth_half_width;
		float y = sinf(angle);
		float centre_y = -0.0016f * y * y;
		float thickness;

		if (y >= 0.0f) {
			thickness = upper * (0.35f + 0.65f * powf(sinf(angle), 0.6f));
			centre_y += y * upper * 0.55f;
		} else {
			thickness = lower * (0.35f + 0.65f * powf(-sinf(angle), 0.6f));
			centre_y += y * lower * 0.55f;
		}
		thickness *= 1.0f - 0.55f * powf(fabsf(x) / rg_max_f(shape->mouth_half_width, 1e-5f), 3.0f);
		/* Lip curl: how much the vermilion border rolls outward. */
		thickness *= 0.75f + 0.5f * face->lip_curl;

		for (k = 0; k < cross; k++) {
			float a = RG_TAU * (float)k / (float)cross;
			rg_vec3 offset = rg_v3_add(
				rg_v3_scale(shape->mouth_up, centre_y + cosf(a) * thickness),
				rg_v3_scale(normal, (sinf(a) * thickness) * 0.70f - 0.0022f));
			rings[j * cross + k] = rg_v3_add(
				rg_v3_add(shape->mouth_centre, rg_v3_scale(shape->mouth_right, x)),
				offset);
		}
	}

	/* Join the cross-section rings into a torus. */
	{
		uint32_t first = mb->vertex_count;
		for (j = 0; j < segments; j++) {
			for (k = 0; k < cross; k++) {
				uint32_t index = j * cross + k;
				rg_mb_vertex(mb, rings[index], normal, rg_v2((float)k / (float)cross,
									    (float)j / (float)segments));
			}
		}
		for (j = 0; j < segments; j++) {
			uint32_t next = (j + 1) % segments;
			for (k = 0; k < cross; k++) {
				uint32_t knext = (k + 1) % cross;
				uint32_t a = first + j * cross + k;
				uint32_t b = first + next * cross + k;
				uint32_t c = first + next * cross + knext;
				uint32_t d = first + j * cross + knext;
				rg_mb_triangle(mb, a, b, c);
				rg_mb_triangle(mb, a, c, d);
			}
		}
	}
}

/* --- ears ------------------------------------------------------------------ */

static void build_ears(const head_shape *shape, const rg_sci_appearance *look, rg_mb *mb)
{
	const rg_sci_face *face = &look->face;
	uint32_t side;
	uint32_t j;
	float scale = 0.55f + 0.55f * face->ear_size;

	for (side = 0; side < 2; side++) {
		float sign = side == 0 ? 1.0f : -1.0f;
		rg_vec3 anchor = rg_v3_add(
			shape->centre,
			rg_v3(sign * shape->rx * 0.96f, shape->ry * (0.02f - 0.10f * (face->ear_size - 0.5f)),
			      shape->rz * 0.14f));
		rg_vec3 outward = rg_v3_normalize(rg_v3(sign * 0.94f, 0.03f, 0.34f));
		rg_vec3 ring[16 * 6];
		uint32_t rings = 6;
		float half_height = shape->ry * 0.30f * scale;
		float half_depth = shape->rz * 0.16f * scale;
		float protrusion = shape->rx * (0.06f + 0.16f * face->ear_protrusion);

		for (j = 0; j < rings; j++) {
			float t = (float)j / (float)(rings - 1);
			uint32_t k;
			for (k = 0; k < 16; k++) {
				float a = RG_TAU * (float)k / 16.0f;
				float rim = 0.72f + 0.28f * cosf(a * 2.0f);
				rg_vec3 point = rg_v3_add(
					anchor,
					rg_v3_add(rg_v3_scale(outward, protrusion * t),
						  rg_v3_add(
							  rg_v3_scale(rg_v3(0.0f, 1.0f, 0.0f),
								      sinf(a) * half_height * (1.0f - 0.25f * t)),
							  rg_v3_scale(rg_v3(0.0f, 0.0f, 1.0f),
								      cosf(a) * half_depth * (1.0f - 0.2f * t) *
									      rim))));
				/* Tilt the ear back along the skull. */
				float tilt = (face->ear_angle - 0.5f) * 0.5f;
				point.y += point.z * tilt;
				ring[j * 16 + k] = point;
			}
		}
		rg_mb_loft(mb, ring, rings, 16, true, true);
	}
}

/* --- hair ------------------------------------------------------------------ */

static void build_hair(const rg_sci_frame *frame, const head_shape *shape, rg_mb *mb)
{
	const rg_sci_appearance *look = frame->look;
	uint32_t style = look->hair_style;
	float volume;
	float hairline;
	float length;

	if (style == 0 && look->hair_density < 0.25f) {
		return;
	}

	volume = 0.006f + 0.020f * look->hair_density;
	/* The hairline is a curve, not a latitude: high across the forehead and low at the
	   nape. 0.38 of pi puts the front hairline about a third of the way down the skull,
	   which is where a real forehead is. */
	hairline = style >= 6 ? 0.40f : 0.34f;
	length = style == 0 ? 0.12f : (style <= 2 ? 0.25f : (style <= 5 ? 0.55f : 0.90f));

	/* The cap: the skull surface pushed out by the hair's volume, from the crown
	   down to the hairline, with the hairline receding at the temples with age and
	   with male pattern variance. */
	{
		uint32_t ring_count = 18;
		uint32_t segments = 48;
		rg_vec3 rings[18 * 48];
		uint32_t r;
		uint32_t j;

		for (r = 0; r < ring_count; r++) {
			float v = (float)r / (float)(ring_count - 1);
			for (j = 0; j < segments; j++) {
				float u = (float)j / (float)segments;
				float theta = theta_of(u);
				float behind = smooth01(0.6f, 1.8f, fabsf(theta));
				/* Down to the nape at the back, held high at the brow at the front. */
				float phi = RG_PI * v * ((hairline + 0.012f * style) + 0.30f * behind);
				float temple_recession =
					0.10f * look->age *
					smooth01(0.7f, 1.5f, fabsf(theta)) * smooth01(0.2f, 0.5f, v);
				float thickness = volume * (1.0f - 0.55f * v * v) *
						  (1.0f - temple_recession) ;
				rg_vec3 point = head_surface(shape, look, theta, phi, thickness);

				/* Styles that sit off the skull: curls ruffled outward, a tied back
				   mass pulled in behind. */
				if (style == 9 || style == 10) {
					float ruffle = 0.004f * sinf(theta * 9.0f + v * 12.0f);
					point = rg_v3_add(point,
							  rg_v3_scale(rg_v3_normalize(rg_v3_sub(point, shape->centre)),
								      ruffle));
				}
				rings[r * segments + j] = point;
			}
		}
		rg_mb_loft(mb, rings, ring_count, segments, false, false);
	}

	/* Long styles: a mass down the back of the head and neck. */
	if (length > 0.3f) {
		uint32_t ring_count = 10;
		uint32_t segments = 24;
		rg_vec3 rings[10 * 24];
		uint32_t r;
		uint32_t j;
		float top = shape->centre.y + shape->ry * 0.20f;
		float bottom = shape->centre.y - shape->ry * (0.30f + 0.75f * (length - 0.3f));

		for (r = 0; r < ring_count; r++) {
			float v = (float)r / (float)(ring_count - 1);
			float y = rg_lerp_f(top, bottom, v);
			float widen = 0.85f + 0.35f * sinf(v * RG_PI);
			for (j = 0; j < segments; j++) {
				float a = RG_TAU * (float)j / (float)segments;
				float radius = (shape->rx * 0.86f + volume * 2.0f) * widen;
				rg_vec3 point = rg_v3(
					shape->centre.x + cosf(a) * radius * (0.85f + 0.2f * v),
					y,
					shape->centre.z + shape->rz * 0.35f + sinf(a) * radius * 0.85f);
				rings[r * segments + j] = point;
			}
		}
		rg_mb_loft(mb, rings, ring_count, segments, true, true);
	}

	/* Tied styles: a bun at the back, or a tail falling from the nape. */
	if (style == 6 || style == 7) {
		rg_vec3 bun = rg_v3(shape->centre.x, shape->centre.y - shape->ry * 0.10f,
				    shape->centre.z + shape->rz * 1.02f);
		rg_mb_ellipsoid(mb, bun, rg_v3(volume * 3.4f, volume * 3.0f, volume * 2.6f),
				rg_quat_identity(), 18, 12);
		if (style == 7) {
			rg_vec3 points[6];
			float radii[6];
			uint32_t k;
			for (k = 0; k < 6; k++) {
				float t = (float)k / 5.0f;
				points[k] = rg_v3(bun.x + shape->rx * 0.10f * t,
						  bun.y - shape->ry * (0.15f + 1.5f * t),
						  bun.z + shape->rz * 0.18f * t);
				radii[k] = volume * (1.5f - 0.9f * t);
			}
			rg_mb_tube(mb, points, radii, 6, 10, true, true);
		}
	}

	/* A fringe for the short styles, so the hairline is not a clean edge. */
	if (style >= 2 && style <= 5) {
		uint32_t j;
		uint32_t strands = 9;
		for (j = 0; j < strands; j++) {
			float t = (float)j / (float)(strands - 1);
			float theta = rg_lerp_f(-0.95f, 0.95f, t);
			rg_vec3 points[3];
			float radii[3];

			points[0] = head_surface(shape, look, theta, RG_PI * 0.20f, volume * 0.9f);
			points[1] = head_surface(shape, look, theta * 0.98f, RG_PI * 0.30f, volume * 0.75f);
			points[2] = head_surface(shape, look, theta * 0.92f, RG_PI * 0.38f, volume * 0.15f);
			radii[0] = volume * 0.55f;
			radii[1] = volume * 0.45f;
			radii[2] = volume * 0.12f;
			rg_mb_tube(mb, points, radii, 3, 6, true, true);
		}
	}
}

void rg_sci_build_head(const rg_sci_frame *frame, rg_mb *head_skin, rg_mb *eye_whites,
		       rg_mb *irises, rg_mb *brows, rg_mb *hair)
{
	head_shape shape;

	if (!frame) {
		return;
	}
	shape_init(&shape, frame);
	build_eye_placements(&shape, frame->look);

	if (head_skin) {
		build_skull(frame, &shape, head_skin);
		build_lids(&shape, frame->look, head_skin);
		build_lips(&shape, frame->look, head_skin);
		build_ears(&shape, frame->look, head_skin);
	}

	if (eye_whites) {
		build_eye_white(eye_whites, shape.eye_pos_l, shape.eye_dir_l, shape.eye_radius);
		build_eye_white(eye_whites, shape.eye_pos_r, shape.eye_dir_r, shape.eye_radius);
	}
	if (irises) {
		build_iris(irises, &shape, shape.eye_pos_l, shape.eye_dir_l,
			   frame->look->iris_size_scale, frame->look->pupil_scale);
		build_iris(irises, &shape, shape.eye_pos_r, shape.eye_dir_r,
			   frame->look->iris_size_scale, frame->look->pupil_scale);
	}
	if (brows) {
		build_brows(frame, &shape, brows);
	}
	if (hair) {
		build_hair(frame, &shape, hair);
	}
}
