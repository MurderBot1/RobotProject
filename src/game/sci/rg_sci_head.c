#include "rg_sci_parts.h"

#include <math.h>
#include <string.h>

/* The head.
 *
 * One warped loft carries the whole skull: rings run from the crown to under the
 * chin, segments run around the head, and both parameterisations are warped so the
 * vertex budget lands where the eye reads it â€” 44 of 64 segments across the front
 * 120 degrees, and the densest rings across the brow, eyes, nose and mouth. Every
 * facial structure is then a displacement field over that one surface, so the nose
 * grows out of the face rather than being a piece bolted onto it.
 *
 * The eye opening is real geometry: the socket is recessed, an almond lid shell
 * closes over an eyeball whose cornea pushes through the aperture, and the lid
 * crease is a depression above it. That is the difference between an eye and a
 * painted circle at close range.
 */

#define HEAD_SEGMENTS 72
#define HEAD_RINGS 84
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
	   curve of an ellipsoid. Negative is inward. The nose is exempt — the plane is
	   what makes a face a face, and it is also what buried the nose, because a
	   ridge added on top of a flat plane that has pulled the middle in by a
	   centimetre is a ridge with a centimetre to make up before it shows. */
	{
		float nose_gap = expf(-powf(angle_delta(theta, 0.0f) / 0.34f, 2.0f)) *
				 smooth01(shape->brow_phi - 0.10f, shape->mouth_phi - 0.10f, phi);

		out -= rz * shape->face_flat * 0.85f * smooth01(0.10f, 0.55f, phi) *
		       (1.0f - smooth01(0.74f, 0.96f, phi)) *
		       expf(-powf(angle_delta(theta, 0.0f) / 1.10f, 2.0f)) *
		       (1.0f - 0.92f * nose_gap);
	}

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
		float ridge = lobe(theta, (float)side * 0.46f, 0.42f, phi, shape->brow_phi, 0.135f);

		out += rz * 0.085f * face->brow_ridge * ridge;
	}

	/* Glabella: the ridge between the eyebrows. It is what joins the brow to the
	   nose as one form instead of two features staged next to each other, so it is
	   a bump here rather than the groove two overlapping brow lobes would make. */
	out += rz * (0.035f + 0.030f * face->brow_ridge) *
	       lobe(theta, 0.0f, 0.17f, phi, shape->brow_phi + 0.10f, 0.13f);

	/* Eye sockets: recessed, deeper with orbit_depth, and the canthal tilt lifts the
	   outer corner. */
	for (side = -1; side <= 1; side += 2) {
		float t0 = (float)side * shape->eye_theta;
		float socket = lobe(theta, t0, 0.38f, phi, shape->eye_phi, 0.165f);

		out -= rz * (0.072f + 0.040f * face->orbit_depth) * socket;
		lateral += rx * 0.02f * (face->orbit_tilt - 0.5f) * socket * (float)side;
	}

	/* The lid crease is a groove, and the hood above it a pad: between them they are
	   most of what makes an eye look like an eye in a render. */
	for (side = -1; side <= 1; side += 2) {
		float t0 = (float)side * shape->eye_theta;

		out -= rz * 0.022f * (0.5f + 0.9f * face->lid_crease) *
		       lobe(theta, t0, 0.30f, phi, shape->eye_phi - 0.115f, 0.055f);
		out += rz * 0.016f * (1.0f - face->lid_crease) *
		       lobe(theta, t0, 0.32f, phi, shape->eye_phi - 0.185f, 0.075f);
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
	 * a bridge that leaves the glabella, a dorsal line, a tip and alar wings. The
	 * lobes overlap along phi on purpose — the bridge runs from the brow with no
	 * gap, and the tip grows out of the dorsal line — because a nose modelled as
	 * three separate bumps reads as three separate bumps.
	 *
	 * Amplitude is deliberately modest: these displacements run along the surface
	 * normal on a skull only 140 mm deep, and a ridge that adds 30 mm folds the loft
	 * through itself, which is a tear down the face rather than a nose. */
	{
		float bridge_phi = RG_PI * (0.445f + 0.03f * face->midface_length);
		float tip_phi = shape->nose_tip_phi;
		float root_phi = shape->brow_phi + 0.06f;
		float half_w = 0.22f + 0.18f * face->nasal_bridge_width;
		float bridge = 0.075f + 0.065f * face->nasal_bridge_height;
		float span = rg_max_f(tip_phi - root_phi, 0.2f);

		out += rz * bridge * 0.45f *
		       lobe(theta, 0.0f, half_w * 0.85f, phi, root_phi + span * 0.10f, span * 0.26f);
		out += rz * bridge *
		       lobe(theta, 0.0f, half_w, phi, bridge_phi + span * 0.30f, span * 0.34f);
		out += rz * 0.040f * (face->nasal_dorsal - 0.5f) *
		       lobe(theta, 0.0f, half_w * 0.9f, phi, bridge_phi + span * 0.34f, span * 0.30f);
		out += rz * (0.060f + 0.055f * face->nose_tip_projection) *
		       lobe(theta, 0.0f, 0.26f, phi, tip_phi, 0.085f);
		out += rz * 0.022f * (face->nose_tip_rotation - 0.5f) *
		       lobe(theta, 0.0f, 0.28f, phi, tip_phi + 0.06f, 0.07f);
		for (side = -1; side <= 1; side += 2) {
			float t0 = (float)side * (0.15f + 0.12f * face->nose_width);
			float wing = lobe(theta, t0, 0.135f, phi, tip_phi + 0.035f, 0.062f);

			out += rz * 0.050f * wing;
			lateral += rx * 0.05f * face->nostril_flare * wing * (float)side;
			out -= rz * 0.018f *
			       lobe(theta, t0 * 1.55f, 0.075f, phi, tip_phi + 0.075f, 0.075f);
		}
		/* Underside: a crease under the tip, not a crater. */
		out -= rz * 0.030f * lobe(theta, 0.0f, 0.17f, phi, tip_phi + 0.115f, 0.055f);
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

/* The eye opening, measured on the face: half-width and half-height of the almond
 * the lids are drawn around. One place decides it, because the eyeball, the lids
 * and the aperture all have to agree about how big the eye is. */
static void eye_aperture(const head_shape *shape, const rg_sci_appearance *look, float *out_half_w,
			 float *out_half_h)
{
	const rg_sci_face *face = &look->face;

	*out_half_w = shape->eye_radius * (0.94f + 0.26f * face->eye_width);
	*out_half_h = shape->eye_radius * (0.46f + 0.22f * face->eye_height);
}

/* Angular position of the eye on the skull, per side: theta measured from the
 * face towards the character's left. */
static float eye_theta_of(const head_shape *shape, uint32_t side)
{
	return (side == 0 ? 1.0f : -1.0f) * shape->eye_theta;
}

static void build_eye_placements(head_shape *shape, const rg_sci_appearance *look)
{
	const rg_sci_face *face = &look->face;
	int side;

	for (side = 0; side < 2; side++) {
		float theta = eye_theta_of(shape, (uint32_t)side);
		float half_w;
		float half_h;
		float dtheta;
		float dphi;
		rg_vec3 rim_sum = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 normal;
		rg_vec3 socket;
		rg_vec3 centre_local;

		eye_aperture(shape, look, &half_w, &half_h);
		/* The rim is where the lids meet the skin: outside the socket, just above
		   and below the opening. Averaging four of those points gives the plane the
		   eye sits behind, which is the only way the cornea ends up flush with the
		   face instead of standing off it like a marble. */
		dtheta = half_w * 1.75f / rg_max_f(shape->rx * sinf(shape->eye_phi), 1e-4f);
		dphi = half_h * 2.1f / rg_max_f(shape->ry, 1e-4f);
		rim_sum = rg_v3_add(rim_sum, head_surface(shape, look, theta + dtheta,
							 shape->eye_phi, 0.0f));
		rim_sum = rg_v3_add(rim_sum, head_surface(shape, look, theta - dtheta,
							 shape->eye_phi, 0.0f));
		rim_sum = rg_v3_add(rim_sum, head_surface(shape, look, theta,
							 shape->eye_phi - dphi, 0.0f));
		rim_sum = rg_v3_add(rim_sum, head_surface(shape, look, theta,
							 shape->eye_phi + dphi, 0.0f));
		rim_sum = rg_v3_scale(rim_sum, 0.25f);

		socket = head_surface(shape, look, theta, shape->eye_phi, 0.0f);
		/* The local surface normal, not the direction from the skull's centre: at
		   eye level that radial line leans fifteen degrees upward, which aimed the
		   iris at the forehead. */
		normal = rg_v3_normalize(rg_v3(socket.x / (shape->rx * shape->rx),
					       socket.y / (shape->ry * shape->ry),
					       socket.z / (shape->rz * shape->rz)));
		if (!(rg_v3_length_sq(normal) > 1e-8f)) {
			normal = rg_v3_normalize(rg_v3_sub(socket, shape->centre));
		}

		/* The skull is a closed surface with no eye holes, so the ball has to come
		   through it: what decides whether the eye reads as set in or stuck on is
		   how far it comes through. Its apex is placed half a millimetre behind the
		   *furthest* of the four rim samples, so the cornea never stands proud of
		   the face it belongs to, and the lids land on top of the intersection. */
		{
			rg_vec3 rim_high = rim_sum;
			float reach = -1e30f;
			int k;

			for (k = -1; k <= 1; k += 2) {
				rg_vec3 probe = head_surface(shape, look, theta + (float)k * dtheta,
							     shape->eye_phi, 0.0f);
				float along = rg_v3_dot(rg_v3_sub(probe, shape->centre), normal);

				if (along > reach) {
					reach = along;
					rim_high = probe;
				}
				probe = head_surface(shape, look, theta,
						     shape->eye_phi + (float)k * dphi, 0.0f);
				along = rg_v3_dot(rg_v3_sub(probe, shape->centre), normal);
				if (along > reach) {
					reach = along;
					rim_high = probe;
				}
			}
			centre_local = rg_v3_sub(rim_high, rg_v3_scale(normal, shape->eye_radius -
									      0.0005f));
		}
		{
			rg_vec3 depth = rg_v3_sub(centre_local, socket);

			/* Never in front of the socket floor: an eye that stands proud of its
			   own socket is the mannequin look. */
			if (rg_v3_dot(depth, normal) < shape->eye_radius * 0.10f) {
				centre_local = rg_v3_add(socket, rg_v3_scale(normal,
									     shape->eye_radius * 0.10f));
			}
		}
		if (side == 0) {
			shape->eye_pos_l = centre_local;
			shape->eye_dir_l = normal;
		} else {
			shape->eye_pos_r = centre_local;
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
	/* A cap cut from a sphere a millimetre larger than the eyeball: the cornea
	 * bulges over the iris in life, and a cap that shares the sclera's own radius
	 * has no depth separation at all, which is a permanently shimmering iris. */
	const float cornea_lift = 0.0009f;
	rg_quat rotation = rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), direction);
	rg_vec3 right;
	rg_vec3 up;
	uint32_t ring_count = 6;
	uint32_t segments = 32;
	rg_vec3 rings[6 * 32];
	uint32_t r;
	uint32_t j;
	float sphere = shape->eye_radius + cornea_lift;
	float iris_radius = shape->eye_radius * 0.52f * radius_scale;
	float half_angle = asinf(rg_clamp_f(iris_radius / sphere, 0.0f, 1.0f));

	rg_quat_basis(rotation, &right, &up, NULL);
	for (r = 0; r < ring_count; r++) {
		float t = (float)r / (float)(ring_count - 1);
		float angle = half_angle * t;
		float ring_radius = sinf(angle) * sphere;
		float axial = cosf(angle) * sphere;

		for (j = 0; j < segments; j++) {
			float a = RG_TAU * (float)j / (float)segments;
			rg_vec3 offset = rg_v3_add(rg_v3_scale(right, cosf(a) * ring_radius),
						   rg_v3_scale(up, sinf(a) * ring_radius));

			rings[r * segments + j] = rg_v3_add(
				centre, rg_v3_add(offset, rg_v3_scale(direction, axial)));
		}
	}
	rg_mb_loft(mb, rings, ring_count, segments, true, true);
	(void)pupil_scale;
}

/* --- lids ------------------------------------------------------------------ */

/* One point of the lid ring: `s` runs once round the opening, `reach` is how far
 * out from the eye axis it sits as a fraction of the aperture, and `depth` is the
 * offset along the eye's own axis. The ring is built in the eye's plane, so the
 * upper lid arc can be heavier than the lower without either leaving the surface. */
static rg_vec3 lid_point(const head_shape *shape, const rg_sci_appearance *look, uint32_t side,
			 float s, float reach_w, float reach_h, float depth)
{
	float theta_eye = eye_theta_of(shape, side);
	float half_w;
	float half_h;
	float theta;
	float phi;

	eye_aperture(shape, look, &half_w, &half_h);
	/* Reach is angular, not metric: at eye level a centimetre of lid is about eight
	   degrees of theta, and only the angular offset lands the outer edge on the
	   skin the head was actually built from. */
	{
		float local_x = rg_max_f(shape->rx * sinf(shape->eye_phi), 1e-4f);

		/* phi runs from the crown down, so the upper lid's rim is a *smaller*
		   phi. Getting this sign wrong folds the two lids through each other and
		   the eye comes out as a spray of spikes. */
		theta = theta_eye + (half_w * reach_w / local_x) * cosf(RG_TAU * s);
		phi = shape->eye_phi - (half_h * reach_h / rg_max_f(shape->ry, 1e-4f)) *
					      sinf(RG_TAU * s);
	}
	return head_surface(shape, look, theta, phi, depth);
}

/* The lids: a ring loft that starts on the eyeball at the aperture and ends on the
 * skin at the rim, so the eye is closed over by its own lid and the lid is welded
 * to the face. Both ends are on a real surface; nothing floats. */
static void build_lids(const head_shape *shape, const rg_sci_appearance *look, rg_mb *mb)
{
	const uint32_t steps = 5;
	const uint32_t segments = 44;
	uint32_t side;
	uint32_t k;
	uint32_t j;
	rg_vec3 rings[(5 + 1) * 44];

	for (side = 0; side < 2; side++) {
		rg_vec3 eye = side == 0 ? shape->eye_pos_l : shape->eye_pos_r;
		rg_vec3 direction = side == 0 ? shape->eye_dir_l : shape->eye_dir_r;
		rg_vec3 right;
		rg_vec3 up;
		float half_w;
		float half_h;

		eye_aperture(shape, look, &half_w, &half_h);
		rg_quat_basis(rg_quat_from_to(rg_v3(0.0f, 0.0f, -1.0f), direction), &right, &up,
			      NULL);
		right = rg_v3_scale(right, side == 0 ? 1.0f : -1.0f);

		for (k = 0; k <= steps; k++) {
			float t = (float)k / (float)steps;

			for (j = 0; j < segments; j++) {
				float s = (float)j / (float)segments;
				float sy = sinf(RG_TAU * s);
				float reach_w = rg_lerp_f(1.0f, 2.05f, t);
				float reach_h = rg_lerp_f(1.0f, sy > 0.0f ? 3.10f : 2.05f, t);
				rg_vec3 rim = lid_point(shape, look, side, s, reach_w, reach_h,
							rg_lerp_f(0.0f, -0.0012f, t));
				rg_vec3 axis_point;
				float px;
				float py;

				/* Ring 0 rides the eyeball itself: the aperture is where the lid
				   and the sclera meet. */
				px = cosf(RG_TAU * s) * half_w;
				py = sy * half_h;
				axis_point = rg_v3_add(
					eye, rg_v3_add(
						     rg_v3_add(rg_v3_scale(right, px),
							       rg_v3_scale(up, py)),
						     rg_v3_scale(direction,
								 sqrtf(rg_max_f(shape->eye_radius *
											    shape->eye_radius -
										    px * px - py * py,
										0.0f)))));
				if (k == 0) {
					rings[j] = axis_point;
				} else {
					rg_vec3 lid = rg_v3_lerp(axis_point, rim, t);
					float swell = 0.42f * shape->eye_radius * sinf(t * RG_PI) *
						      (sy > 0.0f ? 1.30f : 0.80f);

					rings[k * segments + j] =
						rg_v3_add(lid, rg_v3_scale(direction, swell));
				}
			}
		}
		rg_mb_loft(mb, rings, steps + 1, segments, false, false);
	}
}

/* --- brows ----------------------------------------------------------------- */

/* The brow is a ridge in the skin (see face_displacement), not a tube stuck on
 * top of it: the form is part of the face. What goes in the hair material is only
 * the hair itself — a strip four tenths of a millimetre thick that follows the
 * ridge it sits on, so it cannot peel away or float no matter how the head is
 * shaped. */
static void build_brows(const rg_sci_frame *frame, const head_shape *shape, rg_mb *mb)
{
	const rg_sci_face *face = &frame->look->face;
	uint32_t side;
	uint32_t j;
	uint32_t steps = 16;
	rg_vec3 rings[16 * 4];
	uint32_t cross = 4;

	for (side = 0; side < 2; side++) {
		float sign = side == 0 ? 1.0f : -1.0f;
		float inner = shape->eye_theta - 0.26f;
		float outer = shape->eye_theta + 0.34f;

		for (j = 0; j < steps; j++) {
			float t = (float)j / (float)(steps - 1);
			float theta = sign * rg_lerp_f(inner, outer, t);
			/* The brow sits on the ridge, and arches: low at the glabella, high
			   over the outer third, tapering down again at the tail. */
			float phi = shape->brow_phi + 0.055f - 0.085f * sinf(t * RG_PI * 0.92f);
			float half_width = (0.0022f + 0.0032f * frame->look->brow_thickness) *
					   sinf(rg_clamp01(0.12f + t * 0.96f) * RG_PI);
			uint32_t k;

			for (k = 0; k < cross; k++) {
				float u = -1.0f + 2.0f * (float)k / (float)(cross - 1);
				float across = u * half_width /
					       rg_max_f(shape->rx * sinf(phi), 1e-4f);

				rings[j * cross + k] =
					head_surface(shape, frame->look, theta + across * sign, phi,
						     0.0004f * (1.0f - u * u) - 0.0003f);
			}
		}
		(void)face;
		/* Two rows of quads, open at both ends and sunk into the skin. */
		{
			uint32_t first = mb->vertex_count;

			for (j = 0; j < steps; j++) {
				uint32_t k;

				for (k = 0; k < cross; k++) {
					rg_vec3 point = rings[j * cross + k];
					rg_vec3 normal =
						rg_v3_normalize(rg_v3_sub(point, shape->centre));

					rg_mb_vertex(mb, point, normal,
						     rg_v2((float)k / (float)(cross - 1),
							   (float)j / (float)(steps - 1)));
				}
			}
			for (j = 0; j + 1 < steps; j++) {
				uint32_t k;

				for (k = 0; k + 1 < cross; k++) {
					uint32_t i0 = first + j * cross + k;
					uint32_t i1 = first + (j + 1) * cross + k;
					uint32_t i2 = first + (j + 1) * cross + k + 1;
					uint32_t i3 = first + j * cross + k + 1;
					rg_vec3 p0 = rings[j * cross + k];
					rg_vec3 p1 = rings[(j + 1) * cross + k];
					rg_vec3 p3 = rings[j * cross + k + 1];
					rg_vec3 normal = rg_v3_normalize(rg_v3_sub(p0, shape->centre));

					if (rg_v3_dot(rg_v3_cross(rg_v3_sub(p1, p0), rg_v3_sub(p3, p0)),
						      normal) >= 0.0f) {
						rg_mb_triangle(mb, i0, i1, i2);
						rg_mb_triangle(mb, i0, i2, i3);
					} else {
						rg_mb_triangle(mb, i0, i2, i1);
						rg_mb_triangle(mb, i0, i3, i2);
					}
				}
			}
		}
	}
}

/* --- lips ------------------------------------------------------------------ */

/* Lips laid on the face. They used to be a torus built in the plane of the mouth
 * centre, which is a ring floating a centimetre off the chin: the skin behind it is
 * a surface, so the lips have to be a band that follows that surface, sunk at its
 * own edges, or they read as a separate object. */
static void build_lips(const head_shape *shape, const rg_sci_appearance *look, rg_mb *mb)
{
	const rg_sci_face *face = &look->face;
	const uint32_t segments = 48;
	const uint32_t cross = 3;
	rg_vec3 rings[48 * 3];
	uint32_t j;
	uint32_t k;
	float half_w = shape->mouth_half_width / rg_max_f(shape->rx * sinf(shape->mouth_phi), 1e-4f);
	float upper = 0.0022f + 0.0038f * face->upper_lip;
	float lower = 0.0026f + 0.0048f * face->lower_lip;
	float half_h = (upper + lower) * 2.6f / rg_max_f(shape->ry, 1e-4f);

	for (j = 0; j < segments; j++) {
		float s = (float)j / (float)segments;
		float a = RG_TAU * s;
		float x = cosf(a);
		float y = sinf(a);
		/* Philtral dip in the middle of the upper lip and a fuller lower lip: the
		   two curves are what make a mouth rather than an oval. */
		float point_y = y * (y > 0.0f ? 1.0f : 1.12f) - 0.10f * (1.0f - x * x);
		float theta = half_w * x;
		float phi = half_h * point_y;
		float thick = (y > 0.0f ? upper : lower) *
			      (0.35f + 0.65f * fabsf(y)) *
			      (1.0f - 0.55f * powf(fabsf(x), 3.0f)) *
			      (0.75f + 0.5f * face->lip_curl);

		for (k = 0; k < cross; k++) {
			/* sunk, crest, sunk: the crest is the lip, the other two are under the
			   skin where the lip meets the face. */
			float off = k == 0 ? -0.0012f : (k == 1 ? thick : -0.0012f);

			rings[j * cross + k] =
				head_surface(shape, look, theta, shape->mouth_phi + phi, off);
		}
	}

	{
		uint32_t first = mb->vertex_count;

		for (j = 0; j < segments; j++) {
			for (k = 0; k < cross; k++) {
				uint32_t index = j * cross + k;
				rg_vec3 normal = rg_v3_normalize(
					rg_v3_sub(rings[index], shape->centre));

				rg_mb_vertex(mb, rings[index], normal,
					     rg_v2((float)k / (float)(cross - 1),
						   (float)j / (float)segments));
			}
		}
		for (j = 0; j < segments; j++) {
			uint32_t next = (j + 1) % segments;

			for (k = 0; k + 1 < cross; k++) {
				uint32_t a = first + j * cross + k;
				uint32_t b = first + next * cross + k;
				uint32_t c = first + next * cross + k + 1;
				uint32_t d = first + j * cross + k + 1;
				rg_vec3 normal = rg_v3_normalize(
					rg_v3_sub(rings[j * cross + k], shape->centre));

				if (rg_v3_dot(rg_v3_cross(rg_v3_sub(rings[next * cross + k],
								    rings[j * cross + k]),
							  rg_v3_sub(rings[j * cross + k + 1],
								    rings[j * cross + k])),
					      normal) >= 0.0f) {
					rg_mb_triangle(mb, a, b, c);
					rg_mb_triangle(mb, a, c, d);
				} else {
					rg_mb_triangle(mb, a, c, b);
					rg_mb_triangle(mb, a, d, c);
				}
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

/* The hairline as a curve, not a latitude. `theta` measured from the face: the
 * line dips into a widow's peak at the middle, lifts at the temples, and falls
 * away to the nape at the back. Returns phi, so a bigger number is lower down. */
static float hairline_phi(const rg_sci_appearance *look, float theta)
{
	float at = fabsf(theta);
	float base = RG_PI * (0.315f + 0.012f * (float)look->hair_style);
	float peak = 0.055f * expf(-powf(theta / 0.30f, 2.0f));
	float temple = -0.16f * expf(-powf((at - 1.02f) / 0.34f, 2.0f));
	float side_burn = 0.10f * smooth01(1.15f, 2.35f, at);
	float nape = 0.62f * smooth01(1.75f, 3.05f, at);
	float recede = -0.20f * look->age * smooth01(0.55f, 1.25f, at);

	return rg_clamp_f(base + peak + temple + side_burn + nape + recede, 0.10f,
			  RG_PI * 0.95f);
}

static void build_hair(const rg_sci_frame *frame, const head_shape *shape, rg_mb *mb)
{
	const rg_sci_appearance *look = frame->look;
	uint32_t style = look->hair_style;
	float volume;
	float length;

	if (style == 0 && look->hair_density < 0.25f) {
		return;
	}
	/* A helmet is drawn over the skull, so hair under it is a second surface at the
	   same place as the first: it z-fights through the shell and leaves the fringe
	   poking out of the brow. Let the headgear be the head. */
	if (look->helmet != 0u) {
		return;
	}

	volume = 0.006f + 0.020f * look->hair_density;
	length = style == 0 ? 0.12f : (style <= 2 ? 0.25f : (style <= 5 ? 0.55f : 0.90f));

	/* The cap: the skull surface pushed out by the hair's volume, from the crown
	   down to the hairline, with one extra ring that folds back onto the skull so
	   the edge is a rounded lip rather than a cut sheet of paper. */
	{
		uint32_t ring_count = 20;
		uint32_t segments = 56;
		rg_vec3 rings[20 * 56];
		uint32_t r;
		uint32_t j;

		for (r = 0; r < ring_count; r++) {
			float v = (float)r / (float)(ring_count - 1);
			/* The last two rings are the fold: past the hairline, thickness falls
			   to nothing and the hair meets the skin. */
			float fold = v > 0.90f ? (v - 0.90f) / 0.10f : 0.0f;

			for (j = 0; j < segments; j++) {
				float u = (float)j / (float)segments;
				float theta = theta_of(u);
				float phi = hairline_phi(look, theta) * rg_min_f(v / 0.90f, 1.0f);
				float thickness = volume * (1.0f - 0.45f * v * v);

				if (fold > 0.0f) {
					phi = hairline_phi(look, theta) +
					      0.035f * fold * fold;
					thickness *= (1.0f - fold) * 0.5f;
				}
				rings[(size_t)r * segments + j] =
					head_surface(shape, look, theta, phi,
						     rg_max_f(thickness, 0.0004f));
			}
		}
		rg_mb_loft(mb, rings, ring_count, segments, false, false);
	}

	/* Long styles: a mass down the back of the head and neck. Its centre line sits
	   behind the skull and every ring is clamped outside the skull's back, because
	   a cylinder placed at the head's centre passes straight through the face. */
	if (length > 0.3f) {
		uint32_t ring_count = 12;
		uint32_t segments = 28;
		rg_vec3 rings[12 * 28];
		uint32_t r;
		uint32_t j;
		float top = shape->centre.y + shape->ry * 0.30f;
		float bottom = shape->centre.y - shape->ry * (0.45f + 1.05f * (length - 0.3f));

		for (r = 0; r < ring_count; r++) {
			float v = (float)r / (float)(ring_count - 1);
			float y = rg_lerp_f(top, bottom, v);
			float widen = 0.92f + 0.28f * sinf(v * RG_PI);
			float rx = shape->rx * (0.78f + 0.16f * v) * widen + volume;
			float rz = shape->rz * (0.52f + 0.22f * v) * widen + volume;
			float cz = shape->centre.z + shape->rz * (0.52f + 0.10f * v);

			for (j = 0; j < segments; j++) {
				float a = RG_TAU * (float)j / (float)segments;
				rg_vec3 point = rg_v3(shape->centre.x + cosf(a) * rx, y,
						      cz + sinf(a) * rz);

				/* Never in front of the skull's own front face. */
				if (point.z < shape->centre.z - shape->rz * 0.05f) {
					point.z = shape->centre.z - shape->rz * 0.05f;
				}
				rings[(size_t)r * segments + j] = point;
			}
		}
		rg_mb_loft(mb, rings, ring_count, segments, true, true);
	}

	/* Tied styles: a bun at the back, or a tail falling from the nape. */
	if (style == 6 || style == 7) {
		rg_vec3 bun = rg_v3(shape->centre.x, shape->centre.y - shape->ry * 0.10f,
				    shape->centre.z + shape->rz * 1.10f);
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

	/* A fringe for the short styles, crossing the hairline so the edge is broken
	   up instead of being a clean line across the forehead. */
	if (style >= 2 && style <= 5) {
		uint32_t j;
		uint32_t strands = 11;

		for (j = 0; j < strands; j++) {
			float t = (float)j / (float)(strands - 1);
			float theta = rg_lerp_f(-0.95f, 0.95f, t);
			float wander = 0.18f * sinf(t * 9.0f + (float)style);
			rg_vec3 points[3];
			float radii[3];

			points[0] = head_surface(shape, look, theta, RG_PI * 0.20f, volume * 1.05f);
			points[1] = head_surface(shape, look, theta * 0.98f,
						 hairline_phi(look, theta) - 0.12f, volume * 0.80f);
			points[2] = head_surface(shape, look, theta * 0.94f + wander * 0.1f,
						 hairline_phi(look, theta) + 0.06f +
							 0.05f * sinf(t * 7.0f),
						 volume * 0.30f);
			radii[0] = volume * 0.55f;
			radii[1] = volume * 0.45f;
			radii[2] = volume * 0.10f;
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

/* --- the surface other parts are built against ----------------------------- */

void rg_sci_head_point(const rg_sci_frame *frame, float theta, float phi, float offset,
		       rg_vec3 *out_point, rg_vec3 *out_normal)
{
	head_shape shape;
	rg_vec3 point;
	rg_vec3 normal = rg_v3(0.0f, 0.0f, 0.0f);

	if (!frame || !frame->look) {
		if (out_point) {
			*out_point = rg_v3(0.0f, 0.0f, 0.0f);
		}
		if (out_normal) {
			*out_normal = rg_v3(0.0f, 0.0f, -1.0f);
		}
		return;
	}
	shape_init(&shape, frame);
	point = head_surface(&shape, frame->look, theta, phi, offset);

	if (out_normal) {
		/* The true normal of the displaced surface: the two tangents of the loft
		   the skull is made of, not the direction from the skull's centre, which
		   leans twenty degrees off it over the brow. */
		const float e = 1e-3f;
		rg_vec3 a = head_surface(&shape, frame->look, theta + e, phi, offset);
		rg_vec3 b = head_surface(&shape, frame->look, theta - e, phi, offset);
		rg_vec3 c = head_surface(&shape, frame->look, theta, phi + e, offset);
		rg_vec3 d = head_surface(&shape, frame->look, theta, phi - e, offset);
		rg_vec3 tangent_theta = rg_v3_sub(a, b);
		rg_vec3 tangent_phi = rg_v3_sub(c, d);
		rg_vec3 cross = rg_v3_cross(tangent_theta, tangent_phi);
		rg_vec3 radial = rg_v3_sub(point, shape.centre);

		if (rg_v3_length_sq(cross) > 1e-16f) {
			normal = rg_v3_normalize(cross);
			if (rg_v3_dot(normal, radial) < 0.0f) {
				normal = rg_v3_neg(normal);
			}
		} else if (rg_v3_length_sq(radial) > 1e-12f) {
			normal = rg_v3_normalize(radial);
		}
		*out_normal = normal;
	}
	if (out_point) {
		*out_point = point;
	}
}

void rg_sci_head_eye(const rg_sci_frame *frame, float *out_theta, float *out_phi,
		     float *out_radius)
{
	head_shape shape;

	if (out_theta) {
		*out_theta = 0.0f;
	}
	if (out_phi) {
		*out_phi = RG_PI * 0.445f;
	}
	if (out_radius) {
		*out_radius = 0.0118f;
	}
	if (!frame || !frame->look) {
		return;
	}
	shape_init(&shape, frame);
	if (out_theta) {
		*out_theta = shape.eye_theta;
	}
	if (out_phi) {
		*out_phi = shape.eye_phi;
	}
	if (out_radius) {
		*out_radius = shape.eye_radius;
	}
}

float rg_sci_head_relief(const rg_sci_frame *frame, float theta, float phi, float radius)
{
	head_shape shape;
	float relief = 0.0f;
	uint32_t ring;
	uint32_t spoke;

	if (!frame || !frame->look) {
		return 0.0f;
	}
	shape_init(&shape, frame);
	radius = rg_max_f(radius, 0.0f);

	/* How far the surface stands off its own base ellipsoid, sampled over the disc
	   a shell of that angular size would bridge. A visor laid at a constant offset
	   from the ellipsoid is a visor the nose comes through. */
	for (ring = 0; ring <= 2; ring++) {
		float r = radius * (float)ring / 2.0f;

		for (spoke = 0; spoke < (ring == 0 ? 1u : 12u); spoke++) {
			float a = RG_TAU * (float)spoke / 12.0f;
			float t = theta + r * cosf(a);
			float p = phi + r * sinf(a);
			rg_vec3 base = base_point(&shape, t, p);
			rg_vec3 outward = rg_v3_normalize(rg_v3(base.x / (shape.rx * shape.rx),
								base.y / (shape.ry * shape.ry),
								base.z / (shape.rz * shape.rz)));
			rg_vec3 displaced = rg_v3_add(base, face_displacement(&shape, frame->look, t, p));
			float out = rg_v3_dot(rg_v3_sub(displaced, base), outward);

			relief = rg_max_f(relief, out);
		}
	}
	return relief;
}
