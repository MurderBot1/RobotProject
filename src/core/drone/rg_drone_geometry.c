#include "drone/rg_drone.h"

#include "drone/rg_drone_internal.h"

#include <math.h>

/* Procedural part list and audio parameters.
 *
 * Primitive axis convention, fixed here because the mesh generator consumes it: a
 * box is axis-aligned in the part's local frame with `size` as its full extents, a
 * cylinder and a cone stand along local +Y with a cone's base at -Y and its tip at
 * +Y, and a sphere is centred with `size.x` as its radius. A part therefore aims
 * its primitive by rotating local +Y onto the real axis, which is why the camera
 * pods, the turret barrel and its brake carry a from-to quaternion while the
 * nacelles and the drum stay upright.
 *
 * Every dimension below is stated against the default airframe (0.62 m across the
 * hull, rotor hubs on a 0.62 m square) so the machine reads as a cinematography
 * quadrotor: a plated hull on four arms, four motors under thin props, a skid
 * frame that is the lowest thing on the drone, and a gimbal ball per camera.
 */

/* 0.19 m blade radius: a 15-inch prop, the size a 0.62 m motor-bolt square flies.
   Adjacent hubs are 0.62 m apart, so two discs of this radius leave 0.24 m of tip
   clearance and cannot clip each other at any rotor phase. */
/* A 0.30 m disc on a 0.40 m hub: with the hull at 0.20 x 0.24 half-extents the disc
   has to clear the corner, and a 0.19 m blade at a 0.34 m hub swept straight through
   it. The props are the loudest part of the silhouette and they must not cut the
   body. */
#define RG_DRONE_BLADE_RADIUS 0.18f
/* Chord and thickness of a thin glass-fibre prop at that diameter. The chord is
   what makes the disc read as a blade rather than a bar at 1440p. */
#define RG_DRONE_BLADE_CHORD 0.036f
/* Degrees of bank about the span: 12 degrees is what a props pitch reads as. */
#define RG_DRONE_BLADE_PITCH 0.21f
#define RG_DRONE_BLADE_THICKNESS 0.006f

/* 22 mm: an avionics and battery tray thick enough to read as a separate plate
   under the hull, thin enough that the arms still dominate the silhouette. It is
   78% of the hull footprint on both axes so the hull's corner radius stays visible
   above it. */
#define RG_DRONE_DECK_THICKNESS 0.022f
#define RG_DRONE_DECK_FOOTPRINT 0.78f

/* The hull is a stack, not a slab: the shell box, an inset avionics deck proud of
   its top face, and four 45-degree corner chamfers. A single box reads as a brick
   at close range, and the chamfer is what catches the key light along the whole
   leading edge.
   0.30 of the half-width is the chamfer leg, which is a 22 mm flat on a 0.40 m
   hull: enough to hold a highlight, not enough to round the machine off. */
#define RG_DRONE_CHAMFER 0.055f
#define RG_DRONE_TOP_DECK_INSET 0.72f
#define RG_DRONE_TOP_DECK_HEIGHT 0.020f

/* The nose is a 0.15 m cone on a 0.085 m base: just proud of the hull's 0.075 m
   half-height, so it reads as a fairing that grows out of the hull's front face
   instead of a pin stuck onto it. */
/* A chin fairing, not an axial nose: the forward camera pod sits on the centreline
   at the same station, so the cone is dropped clear of it. At the lens station the
   fairing's top is 5 mm below the bottom of the lens, which is what stops the
   primary feed from starting inside its own drone. */
#define RG_DRONE_NOSE_RADIUS 0.052f
#define RG_DRONE_NOSE_LENGTH 0.115f
#define RG_DRONE_NOSE_DROP (-0.078f)

/* Arm section and the socket overlap at each end. 0.055 x 0.05 m is a tube that
   carries a 4.6 kg airframe's bending moment without looking like a stick, and
   0.03 m of overlap (0.015 m per end) closes the seam against the hull and the
   nacelle without a gap at any tolerance. */
#define RG_DRONE_ARM_WIDTH 0.062f
#define RG_DRONE_ARM_HEIGHT 0.054f
#define RG_DRONE_ARM_SOCKET 0.03f
/* The arm root sits half way out to the hub, inside the hull footprint: a root at
   the hull edge would leave the corner of the box floating beside the arm. The arm
   runs at 0.015 m, which puts its top face inside the motor bell. */
#define RG_DRONE_ARM_ROOT_FRACTION 0.5f
#define RG_DRONE_ARM_HEIGHT_OFFSET 0.015f

/* Motor bell: a squat drum around the hub, tall enough to reach down to the arm's
   top face. The blade plane sits on the bell's top face, which lifts the discs
   15 mm clear of the hull's top plate: at hub height the inner half of every blade
   would be buried inside the hull. */
#define RG_DRONE_NACELLE_RADIUS 0.040f
#define RG_DRONE_NACELLE_HEIGHT 0.06f
#define RG_DRONE_BLADE_LIFT (RG_DRONE_NACELLE_HEIGHT * 0.5f + RG_DRONE_BLADE_THICKNESS * 0.5f)

/* Skid frame. The soles sit 0.058 m below the turret's muzzle brake, which is the
   lowest thing a fully fitted drone carries, so the machine lands on its skids and
   never on its gun. The skids are 0.62 m long, matching the hull, and 0.40 m apart
   so they straddle the turret and the rear camera. */
#define RG_DRONE_SKID_HALF_SPAN 0.20f
#define RG_DRONE_SKID_WIDTH 0.062f
#define RG_DRONE_SKID_THICKNESS 0.028f
#define RG_DRONE_SKID_LENGTH 0.54f
/* 0.10 m of leg under the deck: enough to sit the gun clear of the ground, short
   enough that the skids do not read as landing legs of their own. */
#define RG_DRONE_SKID_DEPTH 0.105f
#define RG_DRONE_STRUT_SIZE 0.030f
#define RG_DRONE_STRUT_OFFSET 0.19f

/* Camera pods: a 0.05 m gimbal ball per feed with a 0.026 m lens disc on its face.
   The disc clears the pod by half its own thickness, so the lens is a visible ring
   of glass rather than a coplanar z-fighting face. */
#define RG_DRONE_POD_RADIUS 0.028f
#define RG_DRONE_POD_LENGTH 0.05f
#define RG_DRONE_POD_LENS_RADIUS 0.021f
#define RG_DRONE_POD_LENS_THICKNESS 0.006f

/* Status lamps: 0.026 m spheres set 0.045 m in from the hull corners and sunk
   0.004 m, so each reads as a lamp lens in the plate and not a floating ball. */
#define RG_DRONE_LAMP_RADIUS 0.010f
#define RG_DRONE_LAMP_INSET 0.045f
#define RG_DRONE_LAMP_SINK 0.007f

/* Scanner. The drum is a 0.148 m housing lifted clear of the hull on two gimbal
   cheeks; the lens band's 0.09 m radius is not arbitrary: it puts the band's front
   surface exactly on the lens point the module reports (mount - 0.09 m in z), so
   the scanner's optical axis starts on the geometry instead of inside it. */
#define RG_DRONE_SCANNER_DRUM_RADIUS 0.080f
#define RG_DRONE_SCANNER_DRUM_HEIGHT 0.092f
#define RG_DRONE_SCANNER_DRUM_RISE 0.022f
#define RG_DRONE_SCANNER_BAND_RADIUS 0.085f
#define RG_DRONE_SCANNER_BAND_HEIGHT 0.032f
#define RG_DRONE_SCANNER_BAND_PITCH 0.0f
/* The window sits in the drum's upper third, not at its base: a saturated collar at
   the bottom read as a paint tin, a dark glass band high up reads as a sensor. */
#define RG_DRONE_SCANNER_BAND_RISE 0.050f
#define RG_DRONE_SCANNER_DOME_RADIUS 0.062f
#define RG_DRONE_SCANNER_DOME_HEIGHT 0.030f
#define RG_DRONE_SCANNER_LENS_OFFSET 0.09f
#define RG_DRONE_SCANNER_BASE_RADIUS 0.052f
#define RG_DRONE_SCANNER_CHEEK_X 0.05f
#define RG_DRONE_SCANNER_CHEEK_THICKNESS 0.016f
#define RG_DRONE_SCANNER_CHEEK_DEPTH 0.05f
#define RG_DRONE_SCANNER_CHEEK_HEIGHT 0.06f
#define RG_DRONE_SCANNER_CHEEK_DROP 0.037f
#define RG_DRONE_SCANNER_ANTENNA_RADIUS 0.006f
#define RG_DRONE_SCANNER_ANTENNA_HEIGHT 0.036f
#define RG_DRONE_SCANNER_ANTENNA_X 0.058f

/* Turret. A 0.09 m yoke takes the gimbal bearings, a 0.072 m magazine block holds
   the rounds against the deck behind it, and a 0.016 m barrel reaches the muzzle
   brake whose front face is the muzzle point the module fires from. */
#define RG_DRONE_TURRET_YOKE 0.128f
#define RG_DRONE_TURRET_YOKE_HEIGHT 0.055f
#define RG_DRONE_TURRET_MAGAZINE 0.092f
#define RG_DRONE_TURRET_MAGAZINE_DEPTH 0.09f
#define RG_DRONE_TURRET_MAGAZINE_Z 0.09f
/* 24 mm bore shroud on a 0.34 m barrel: at 1440p a 16 mm barrel disappeared between
   the skid legs and the whole module read as a grey crate. */
#define RG_DRONE_TURRET_BARREL_RADIUS 0.026f
#define RG_DRONE_TURRET_BRAKE_RADIUS 0.038f
#define RG_DRONE_TURRET_BRAKE_LENGTH 0.062f
/* Zero: the barrel is the gun line. A visually depressed barrel made the drawn
   muzzle and the point the module fires from disagree by 50 mm, which started every
   shot that far off the crosshair. The barrel reaches past the nose instead, which
   is what breaks the silhouette. */
#define RG_DRONE_TURRET_MUZZLE_DROP 0.0f
#define RG_DRONE_TURRET_MUZZLE_REACH RG_DRONE_MUZZLE_REACH

/* A camera's lens point, relative to the mount, along the boresight. */
#define RG_DRONE_POD_LENS_OFFSET                                                                    \
	(RG_DRONE_POD_LENGTH * 0.5f + RG_DRONE_POD_LENS_THICKNESS * 0.5f)

/* Blade-pass tone: 40 Hz at idle to 220 Hz flat out. A 12-inch prop at 900 rad/s
   is around 143 Hz once the two blades are counted, so the band the module sweeps
   brackets the real thing and stays clear of the mixer's noise floor at the ends. */
#define RG_DRONE_AUDIO_BASE_HZ 40.0f
#define RG_DRONE_AUDIO_SPAN_HZ 180.0f
/* Idle is audible but leaves 0.85 of the range for throttle: four props ticking
   over on the pads should be present, not the loudest thing in the scene. */
#define RG_DRONE_AUDIO_BASE_AMPLITUDE 0.15f
#define RG_DRONE_AUDIO_SPAN_AMPLITUDE 0.85f

#define RG_DRONE_GEOMETRY_NO_CAMERA 0xffu

static rg_drone_part *push_part(rg_drone_geometry *out, rg_drone_part_kind kind,
				uint32_t material)
{
	rg_drone_part *part;

	if (out->count >= RG_DRONE_MAX_PARTS) {
		return NULL;
	}

	part = &out->parts[out->count++];
	part->kind = kind;
	part->transform = rg_transform_identity();
	part->size = rg_v3(0.0f, 0.0f, 0.0f);
	part->radius = 0.0f;
	part->height = 0.0f;
	part->material = material;
	part->requires = RG_DRONE_MODULE_NONE;
	part->camera_index = (uint8_t)RG_DRONE_GEOMETRY_NO_CAMERA;
	part->rotor = -1;
	return part;
}

/* Rotor hubs in the order the flight model mixes them: front-left, front-right,
   rear-left, rear-right, with front along -Z. */
static rg_vec3 hub_of(const rg_drone_config *config, int index)
{
	float right = (index & 1) ? 1.0f : -1.0f;
	float front = index < 2 ? -1.0f : 1.0f;

	return rg_v3(right * config->rotor_arm, config->rotor_height, front * config->rotor_arm);
}

/* A quad's counter-rotation is diagonal: front-left and rear-right turn one way,
   front-right and rear-left the other. Without the alternation the yaw axis has
   nothing to push against, so it is visible as well as physical. */
static float rotor_spin_sign(int index)
{
	return (index == 0 || index == 3) ? 1.0f : -1.0f;
}

/* The quaternion that takes a primitive's local +Y axis onto `direction`. */
static rg_quat aim_along(rg_vec3 direction)
{
	return rg_quat_from_to(rg_v3(0.0f, 1.0f, 0.0f), direction);
}

static rg_vec3 primitive_half_extents(const rg_drone_part *part)
{
	switch (part->kind) {
	case RG_DRONE_PART_BOX:
		return rg_v3(part->size.x * 0.5f, part->size.y * 0.5f, part->size.z * 0.5f);
	case RG_DRONE_PART_CYLINDER:
	case RG_DRONE_PART_CONE:
		return rg_v3(part->radius, part->height * 0.5f, part->radius);
	case RG_DRONE_PART_SPHERE:
		return rg_v3(part->size.x, part->size.x, part->size.x);
	case RG_DRONE_PART_CAPSULE:
	default:
		return rg_v3(part->radius, part->height * 0.5f + part->radius, part->radius);
	}
}

/* Body-space AABB over the parts actually emitted, from their eight transformed
   corners, so a rotated arm or a boresighted pod is enclosed rather than clipped. */
static rg_aabb geometry_bounds(const rg_drone_geometry *geometry)
{
	rg_aabb box = rg_aabb_empty();
	int index;

	for (index = 0; index < geometry->count; ++index) {
		const rg_drone_part *part = &geometry->parts[index];
		rg_vec3 half = primitive_half_extents(part);
		int corner;

		if (part->rotor >= 0) {
			/* A blade's rotation is animation, not shape: taking its corners would
			   make the drone's own bounding box breathe at blade frequency, and
			   anything that caches a cull record would pop. Enclose the swept disc
			   instead. */
			float swept = half.x > half.z ? half.x : half.z;

			box = rg_aabb_expand_point(
				box, rg_v3_add(part->transform.position,
					       rg_v3(-swept, -half.y, -swept)));
			box = rg_aabb_expand_point(
				box, rg_v3_add(part->transform.position,
					       rg_v3(swept, half.y, swept)));
			continue;
		}

		for (corner = 0; corner < 8; ++corner) {
			rg_vec3 local = rg_v3((corner & 1) ? half.x : -half.x,
					      (corner & 2) ? half.y : -half.y,
					      (corner & 4) ? half.z : -half.z);

			box = rg_aabb_expand_point(box, rg_transform_point(part->transform, local));
		}
	}
	return box;
}

/* --- authoring helpers ---
 *
 * The airframe is a hard-surface model written as primitives: the shell, its plates,
 * seams, vents, fasteners, cable runs, hinges and bezels are all boxes, cylinders and
 * cones at sizes a person would actually model. These helpers exist so each feature
 * is one line and its dimensions are readable. */

static rg_drone_part *emit_box(rg_drone_geometry *out, uint32_t material, rg_vec3 position,
			       rg_vec3 size, rg_quat rotation)
{
	rg_drone_part *part = push_part(out, RG_DRONE_PART_BOX, material);

	if (part) {
		part->transform.position = position;
		part->transform.rotation = rotation;
		part->size = size;
	}
	return part;
}

static rg_drone_part *emit_box_at(rg_drone_geometry *out, uint32_t material, rg_vec3 position,
				  rg_vec3 size)
{
	return emit_box(out, material, position, size, rg_quat_identity());
}

static rg_drone_part *emit_cylinder(rg_drone_geometry *out, uint32_t material, rg_vec3 position,
				    float radius, float height)
{
	rg_drone_part *part = push_part(out, RG_DRONE_PART_CYLINDER, material);

	if (part) {
		part->transform.position = position;
		part->radius = radius;
		part->height = height;
	}
	return part;
}

/* A cylinder aimed along an arbitrary axis, for barrels, pivots and cable runs. */
static rg_drone_part *emit_cyl_axis(rg_drone_geometry *out, uint32_t material, rg_vec3 position,
				    float radius, float height, rg_vec3 axis)
{
	rg_drone_part *part = push_part(out, RG_DRONE_PART_CYLINDER, material);

	if (part) {
		part->transform.position = position;
		part->transform.rotation = aim_along(axis);
		part->radius = radius;
		part->height = height;
	}
	return part;
}

static rg_drone_part *emit_cone_axis(rg_drone_geometry *out, uint32_t material, rg_vec3 position,
				     float radius, float height, rg_vec3 axis)
{
	rg_drone_part *part = push_part(out, RG_DRONE_PART_CONE, material);

	if (part) {
		part->transform.position = position;
		part->transform.rotation = aim_along(axis);
		part->radius = radius;
		part->height = height;
	}
	return part;
}

/* A row of small identical boxes, which is what vents, seams and fastener rows are. */
static void emit_run(rg_drone_geometry *out, uint32_t material, rg_vec3 first, rg_vec3 step,
		     rg_vec3 size, int count)
{
	for (int i = 0; i < count; ++i) {
		if (!emit_box_at(out, material, rg_v3_add(first, rg_v3_scale(step, (float)i)), size)) {
			return;
		}
	}
}

static void build_hull(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	float hx = c->hull_half_extents.x;
	float hy = c->hull_half_extents.y;
	float hz = c->hull_half_extents.z;

	/* Shell: four walls around a core rather than one solid block, so the panels can
	   stand proud of the shell and the seams between them are real geometry. */
	emit_box_at(out, RG_DRONE_MATERIAL_HULL, rg_v3(0.0f, 0.0f, 0.0f),
		    rg_v3(hx * 2.0f - 0.024f, hy * 2.0f, hz * 2.0f - 0.024f));

	/* Side panels, 1 mm proud on each face: the seam line catches a highlight and the
	   hull stops reading as a single slab. */
	for (int side = -1; side <= 1; side += 2) {
		float x = (float)side * (hx - 0.004f);
		float z = (float)side * (hz - 0.004f);

		emit_box_at(out, RG_DRONE_MATERIAL_PAINT, rg_v3(x, 0.0f, 0.0f),
			    rg_v3(0.008f, hy * 1.30f, hz * 1.48f));
		emit_box_at(out, RG_DRONE_MATERIAL_PAINT, rg_v3(0.0f, 0.0f, z),
			    rg_v3(hx * 1.48f, hy * 1.30f, 0.008f));
	}

	/* Upper and lower decks: machined alloy above, painted below. */
	emit_box_at(out, RG_DRONE_MATERIAL_ALLOY, rg_v3(0.0f, hy - 0.006f, 0.0f),
		    rg_v3(hx * 1.52f, 0.014f, hz * 1.52f));
	emit_box_at(out, RG_DRONE_MATERIAL_PAINT, rg_v3(0.0f, -hy + 0.006f, 0.0f),
		    rg_v3(hx * 1.30f, 0.012f, hz * 1.30f));

	/* Chamfered vertical corners: a 45-degree strip per corner, which is what makes a
	   box read as machined rather than extruded. */
	for (int corner = 0; corner < 4; ++corner) {
		float sign_x = (corner & 1) ? 1.0f : -1.0f;
		float sign_z = (corner & 2) ? 1.0f : -1.0f;
		float reach = RG_DRONE_CHAMFER * 0.7071f;

		emit_box(out, RG_DRONE_MATERIAL_ALLOY,
			 rg_v3(sign_x * (hx - reach), 0.0f, sign_z * (hz - reach)),
			 rg_v3(0.010f, hy * 2.0f + 0.001f, RG_DRONE_CHAMFER * 1.42f),
			 rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f),
					    (sign_x * sign_z > 0.0f ? -1.0f : 1.0f) * RG_PI * 0.25f));
	}

	/* Panel seams: two vertical hairlines per side, inset in dark rubber. */
	for (int side = -1; side <= 1; side += 2) {
		for (int seam = -1; seam <= 1; seam += 2) {
			emit_box_at(out, RG_DRONE_MATERIAL_RUBBER,
				    rg_v3((float)side * (hx + 0.001f), 0.0f,
					  (float)seam * hz * 0.30f),
				    rg_v3(0.004f, hy * 1.10f, 0.004f));
		}
	}

	/* Cooling vents on both flanks: six slats each, recessed dark. */
	for (int side = -1; side <= 1; side += 2) {
		emit_run(out, RG_DRONE_MATERIAL_RUBBER,
			 rg_v3((float)side * (hx + 0.002f), hy * 0.34f, -0.052f),
			 rg_v3(0.0f, 0.0f, 0.019f), rg_v3(0.004f, 0.013f, 0.010f), 6);
	}

	/* Fasteners round the top deck. Eight 4 mm heads, which is what tells the eye the
	   deck is a removable plate. */
	{
		float fx = hx * 0.70f;
		float fz = hz * 0.70f;

		for (int corner = 0; corner < 4; ++corner) {
			float sign_x = (corner & 1) ? 1.0f : -1.0f;
			float sign_z = (corner & 2) ? 1.0f : -1.0f;

			emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
				      rg_v3(sign_x * fx, hy + 0.001f, sign_z * fz), 0.0045f,
				      0.004f);
			emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
				      rg_v3(sign_x * fx, hy + 0.001f, sign_z * fz * 0.34f),
				      0.0045f, 0.004f);
		}
	}

	/* Chin fairing: a chin, not an axial nose, so the forward camera pod clears it. */
	emit_cone_axis(out, RG_DRONE_MATERIAL_PAINT,
		       rg_v3(0.0f, RG_DRONE_NOSE_DROP, -hz - RG_DRONE_NOSE_LENGTH * 0.5f),
		       RG_DRONE_NOSE_RADIUS, RG_DRONE_NOSE_LENGTH, rg_v3(0.0f, 0.0f, -1.0f));

	/* Sensor blister and its cable run along the top plate. */
	{
		rg_drone_part *part = push_part(out, RG_DRONE_PART_SPHERE,
						RG_DRONE_MATERIAL_ALLOY);

		if (part) {
			part->transform.position = rg_v3(0.0f, hy * 0.55f, hz * 0.62f);
			part->size = rg_v3(0.022f, 0.022f, 0.022f);
		}
	}
	emit_cyl_axis(out, RG_DRONE_MATERIAL_RUBBER, rg_v3(hx * 0.42f, hy + 0.004f, -hz * 0.20f),
		      0.0035f, hz * 0.70f, rg_v3(0.0f, 0.0f, -1.0f));
	emit_cyl_axis(out, RG_DRONE_MATERIAL_RUBBER,
		      rg_v3(-hx * 0.42f, hy + 0.004f, hz * 0.10f), 0.0035f, hz * 0.55f,
		      rg_v3(0.0f, 0.0f, 1.0f));
}

/* Surface interest on a shell that was reading clean rather than machined: a proud
   hatch plate on the deck with its own seam, tie-down lugs at the corners, drip rails
   along the flanks and rubber bumper blocks where a scout drone would actually get
   knocked about. Judged in the engine at 2560x1440 - the vents and fasteners already
   there read as specks past 1.5 m, so these are the sizes that survive at frame scale. */
static void build_shell_details(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	float deck = c->hull_half_extents.y;
	float half_x = c->hull_half_extents.x;
	float half_z = c->hull_half_extents.z;

	emit_box_at(out, RG_DRONE_MATERIAL_HULL, rg_v3(0.0f, deck + 0.007f, 0.02f),
		    rg_v3(0.150f, 0.014f, 0.190f));
	emit_box_at(out, RG_DRONE_MATERIAL_ARM, rg_v3(0.0f, deck + 0.015f, 0.02f),
		    rg_v3(0.118f, 0.004f, 0.156f));

	for (int side = -1; side <= 1; side += 2) {
		emit_box_at(out, RG_DRONE_MATERIAL_ALLOY,
			    rg_v3((float)side * 0.155f, deck + 0.004f, 0.02f),
			    rg_v3(0.030f, 0.016f, 0.030f));

		/* Drip rail down each flank, just under the deck line. */
		emit_box_at(out, RG_DRONE_MATERIAL_ARM,
			    rg_v3((float)side * (half_x - 0.002f), -0.008f, 0.0f),
			    rg_v3(0.010f, 0.014f, half_z * 0.86f));

		for (int end = -1; end <= 1; end += 2) {
			emit_box_at(out, RG_DRONE_MATERIAL_RUBBER,
				    rg_v3((float)side * (half_x - 0.010f), 0.0f,
					  (float)end * (half_z - 0.010f)),
				    rg_v3(0.022f, 0.052f, 0.022f));
		}
	}
}

static void build_arms(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		rg_vec3 hub = hub_of(c, index);
		rg_vec3 root = rg_v3(hub.x * RG_DRONE_ARM_ROOT_FRACTION, 0.0f,
				     hub.z * RG_DRONE_ARM_ROOT_FRACTION);
		rg_vec3 spine = rg_v3(hub.x - root.x, 0.0f, hub.z - root.z);
		float length = rg_v3_length(spine);
		rg_quat yaw = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), atan2f(spine.x, spine.z));
		rg_vec3 mid = rg_v3((root.x + hub.x) * 0.5f, RG_DRONE_ARM_HEIGHT_OFFSET,
				    (root.z + hub.z) * 0.5f);

		/* The arm proper, then a gusset where it leaves the hull: the taper is what
		   stops a thin bar meeting a fat motor in a mush. */
		/* The spar tapers toward the motor: half the arm is a deep section leaving
		   the hull, the outer half a shallower one meeting the nacelle, so the arm
		   reads as a structure rather than a bar with an engine bolted on. */
		{
			rg_vec3 direction = rg_v3_normalize(spine);
			rg_vec3 inner_mid = rg_v3_add(
				root, rg_v3_scale(direction, length * 0.25f + RG_DRONE_ARM_SOCKET * 0.5f));
			rg_vec3 outer_mid = rg_v3_add(root, rg_v3_scale(direction, length * 0.75f));

			inner_mid.y = RG_DRONE_ARM_HEIGHT_OFFSET + RG_DRONE_ARM_HEIGHT * 0.10f;
			outer_mid.y = RG_DRONE_ARM_HEIGHT_OFFSET + RG_DRONE_ARM_HEIGHT * 0.22f;

			emit_box(out, RG_DRONE_MATERIAL_ARM, inner_mid,
				 rg_v3(RG_DRONE_ARM_WIDTH, RG_DRONE_ARM_HEIGHT,
				       length * 0.5f + RG_DRONE_ARM_SOCKET),
				 yaw);
			emit_box(out, RG_DRONE_MATERIAL_ARM, outer_mid,
				 rg_v3(RG_DRONE_ARM_WIDTH * 0.66f, RG_DRONE_ARM_HEIGHT * 0.62f,
				       length * 0.5f + 0.02f),
				 yaw);
		}
		emit_box(out, RG_DRONE_MATERIAL_ARM,
			 rg_v3_add(mid, rg_v3_scale(rg_v3_normalize(spine),
						    -(length * 0.5f - RG_DRONE_ARM_SOCKET))),
			 rg_v3(RG_DRONE_ARM_WIDTH * 1.45f, RG_DRONE_ARM_HEIGHT * 1.30f, 0.075f),
			 yaw);

		/* Cable run along the underside of the arm, in rubber. */
		emit_cyl_axis(out, RG_DRONE_MATERIAL_RUBBER,
			      rg_v3(mid.x, mid.y - RG_DRONE_ARM_HEIGHT * 0.62f, mid.z), 0.0045f,
			      length * 0.78f, rg_v3_normalize(spine));

		/* A mounting collar where the arm lands on the motor. */
		emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
			      rg_v3(hub.x, hub.y - RG_DRONE_NACELLE_HEIGHT * 0.5f - 0.004f, hub.z),
			      RG_DRONE_NACELLE_RADIUS * 0.85f, 0.010f);
	}
}

static void build_rotors(const rg_drone *drone, rg_drone_geometry *out)
{
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		float spin = rotor_spin_sign(index);
		rg_vec3 hub = hub_of(&drone->config, index);

		/* Motor bell, its anodised ring and the hub cap. */
		emit_cylinder(out, RG_DRONE_MATERIAL_ARM, hub, RG_DRONE_NACELLE_RADIUS,
			      RG_DRONE_NACELLE_HEIGHT);
		emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
			      rg_v3(hub.x, hub.y + RG_DRONE_NACELLE_HEIGHT * 0.34f, hub.z),
			      RG_DRONE_NACELLE_RADIUS * 1.06f, 0.010f);
		emit_cylinder(out, RG_DRONE_MATERIAL_ROTOR,
			      rg_v3(hub.x, hub.y + RG_DRONE_NACELLE_HEIGHT * 0.5f + 0.006f, hub.z),
			      RG_DRONE_NACELLE_RADIUS * 0.58f, 0.012f);

		for (int blade = 0; blade < 2; ++blade) {
			float phase = spin * drone->state.rotor_angle[index] +
				      (float)blade * RG_HALF_PI;
			rg_quat spin_rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), phase);
			/* Prop blades are pitched, not flat plates: bank each blade about its own
			   span so the leading edge cuts the air at an angle. Without it a rotor
			   reads as a pair of sticks laid across a can. */
			rg_quat pitch = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f),
							 RG_DRONE_BLADE_PITCH * spin);
			rg_quat rotation = rg_quat_mul(spin_rotation, pitch);
			float inner = RG_DRONE_BLADE_RADIUS * 0.45f;
			float outer = RG_DRONE_BLADE_RADIUS * 0.62f;
			rg_drone_part *part;

			/* Two span segments: a wide inboard section with most of the thrust and a
			   narrower outboard one, so the disc has a taper rather than one rectangle. */
			part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ROTOR);
			if (!part) {
				return;
			}
			part->transform.position =
				rg_v3(hub.x + cosf(phase) * inner, hub.y + RG_DRONE_BLADE_LIFT,
				      hub.z + sinf(phase) * inner);
			part->transform.rotation = rotation;
			part->size = rg_v3(inner * 2.0f, RG_DRONE_BLADE_THICKNESS,
					   RG_DRONE_BLADE_CHORD);
			part->rotor = (int8_t)index;

			/* Outboard of the inboard section the blade tapers, thins and washes
			   out: chord and thickness fall along the span and the pitch eases off
			   toward the tip, so the disc has a profile rather than a rectangular
			   planform. Two segments carry it, because one step reads as a kink. */
			for (int span = 0; span < 2; ++span) {
				float reach = inner + outer * (0.5f + (float)span * 0.5f);
				float chord = RG_DRONE_BLADE_CHORD * (span == 0 ? 0.78f : 0.50f);
				float thick = RG_DRONE_BLADE_THICKNESS * (span == 0 ? 0.85f : 0.62f);
				rg_quat washout = rg_quat_axis_angle(
					rg_v3(1.0f, 0.0f, 0.0f),
					RG_DRONE_BLADE_PITCH * (0.18f + 0.16f * (float)span) * spin);

				part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ROTOR);
				if (!part) {
					return;
				}
				part->transform.position =
					rg_v3(hub.x + cosf(phase) * reach, hub.y + RG_DRONE_BLADE_LIFT,
					      hub.z + sinf(phase) * reach);
				part->transform.rotation = rg_quat_mul(rotation, washout);
				part->size = rg_v3(outer * 0.5f, thick, chord);
				part->rotor = (int8_t)index;
			}

			/* Blade root: a thicker shank where it leaves the hub, which reads as a
			   bolted joint instead of a stick laid across a can. */
			part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ROTOR);
			if (!part) {
				return;
			}
			part->transform.position = rg_v3(
				hub.x + cosf(phase) * RG_DRONE_NACELLE_RADIUS * 0.55f,
				hub.y + RG_DRONE_BLADE_LIFT,
				hub.z + sinf(phase) * RG_DRONE_NACELLE_RADIUS * 0.55f);
			part->transform.rotation = spin_rotation;
			part->size = rg_v3(RG_DRONE_NACELLE_RADIUS * 1.1f, RG_DRONE_BLADE_THICKNESS,
					   0.026f);
			part->rotor = (int8_t)index;
		}
	}
}

static void build_landing_gear(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	float skid_y = -c->hull_half_extents.y - RG_DRONE_SKID_DEPTH;
	float strut_bottom = skid_y + RG_DRONE_SKID_THICKNESS * 0.5f;
	float strut_top = -c->hull_half_extents.y - RG_DRONE_DECK_THICKNESS;
	int side;

	for (side = -1; side <= 1; side += 2) {
		float x = (float)side * RG_DRONE_SKID_HALF_SPAN;

		/* The skid tube, a painted cuff at each end and rubber pads underneath. */
		emit_box_at(out, RG_DRONE_MATERIAL_ARM, rg_v3(x, skid_y, 0.0f),
			    rg_v3(RG_DRONE_SKID_WIDTH, RG_DRONE_SKID_THICKNESS,
				  RG_DRONE_SKID_LENGTH));
		emit_box_at(out, RG_DRONE_MATERIAL_PAINT,
			    rg_v3(x, skid_y, -RG_DRONE_SKID_LENGTH * 0.34f),
			    rg_v3(RG_DRONE_SKID_WIDTH * 1.12f, RG_DRONE_SKID_THICKNESS * 1.10f,
				  0.055f));
		for (int pad = -1; pad <= 1; pad += 2) {
			emit_box_at(out, RG_DRONE_MATERIAL_RUBBER,
				    rg_v3(x, skid_y - RG_DRONE_SKID_THICKNESS * 0.5f - 0.003f,
					  (float)pad * RG_DRONE_SKID_LENGTH * 0.34f),
				    rg_v3(RG_DRONE_SKID_WIDTH * 0.86f, 0.006f, 0.075f));
		}

		for (int end = 0; end < 2; ++end) {
			float z = end == 0 ? -RG_DRONE_STRUT_OFFSET : RG_DRONE_STRUT_OFFSET;
			float mid_y = (strut_top + strut_bottom) * 0.5f;
			float height = strut_top - strut_bottom;

			emit_cyl_axis(out, RG_DRONE_MATERIAL_ARM, rg_v3(x, mid_y, z),
				      RG_DRONE_STRUT_SIZE * 0.5f, height, rg_v3(0.0f, 1.0f, 0.0f));
			/* Hinge hardware at both ends: small enough to read as a fitting and not
			   as a white block on a stick. */
			emit_cyl_axis(out, RG_DRONE_MATERIAL_ALLOY,
				      rg_v3(x, strut_top - 0.007f, z), RG_DRONE_STRUT_SIZE * 0.72f,
				      0.012f, rg_v3(1.0f, 0.0f, 0.0f));
			emit_cyl_axis(out, RG_DRONE_MATERIAL_ALLOY,
				      rg_v3(x, strut_bottom + 0.006f, z),
				      RG_DRONE_STRUT_SIZE * 0.66f, 0.011f, rg_v3(1.0f, 0.0f, 0.0f));
		}
	}
}

static void build_cameras(rg_drone_geometry *out)
{
	int index;

	for (index = 0; index < RG_DRONE_CAMERA_COUNT; ++index) {
		rg_vec3 mount = rg_drone_camera_mount[index];
		rg_vec3 boresight = rg_drone_camera_boresight[index];
		rg_vec3 lens = rg_v3_add(mount, rg_v3_scale(boresight, RG_DRONE_POD_LENS_OFFSET));
		rg_drone_part *part;

		/* Bracket, housing, bezel, glass: four parts, so a sensor reads as an
		   instrument and not as another motor can. */
		emit_box(out, RG_DRONE_MATERIAL_ARM,
			 rg_v3_add(mount, rg_v3_scale(boresight, -RG_DRONE_POD_LENGTH * 0.55f)),
			 rg_v3(0.030f, 0.014f, 0.020f),
			 aim_along(rg_v3(boresight.x, 0.0f, boresight.z)));

		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_PAINT);
		if (!part) {
			return;
		}
		part->transform.position = mount;
		part->transform.rotation = aim_along(boresight);
		part->radius = RG_DRONE_POD_RADIUS;
		part->height = RG_DRONE_POD_LENGTH;
		part->camera_index = (uint8_t)index;

		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_ALLOY);
		if (!part) {
			return;
		}
		part->transform.position = rg_v3_add(
			mount, rg_v3_scale(boresight, RG_DRONE_POD_LENGTH * 0.5f - 0.002f));
		part->transform.rotation = aim_along(boresight);
		part->radius = RG_DRONE_POD_RADIUS * 0.92f;
		part->height = 0.008f;
		part->camera_index = (uint8_t)index;

		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_LENS);
		if (!part) {
			return;
		}
		part->transform.position = lens;
		part->transform.rotation = aim_along(boresight);
		part->radius = RG_DRONE_POD_LENS_RADIUS;
		part->height = RG_DRONE_POD_LENS_THICKNESS;
		part->camera_index = (uint8_t)index;

		out->camera_lens[index] = lens;
	}
}

static void build_lamps(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;

	/* Four indicator beads in their own recessed sockets, one per corner: they are the
	   only saturated thing on the machine, so they have to be small and deliberate. */
	for (int corner = 0; corner < 4; ++corner) {
		float sign_x = (corner & 1) ? 1.0f : -1.0f;
		float sign_z = (corner & 2) ? 1.0f : -1.0f;
		rg_vec3 at = rg_v3(sign_x * (c->hull_half_extents.x - RG_DRONE_LAMP_INSET),
				   c->hull_half_extents.y - RG_DRONE_LAMP_SINK,
				   sign_z * (c->hull_half_extents.z - RG_DRONE_LAMP_INSET));
		rg_drone_part *part;

		emit_cylinder(out, RG_DRONE_MATERIAL_RUBBER,
			      rg_v3(at.x, at.y - 0.002f, at.z), RG_DRONE_LAMP_RADIUS * 1.6f, 0.004f);
		part = push_part(out, RG_DRONE_PART_SPHERE, RG_DRONE_MATERIAL_GLOW);
		if (!part) {
			return;
		}
		part->transform.position = at;
		part->size = rg_v3(RG_DRONE_LAMP_RADIUS, RG_DRONE_LAMP_RADIUS,
				   RG_DRONE_LAMP_RADIUS);
	}
}

static void build_scanner(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_vec3 base = drone->config.scanner_mount;
	float drum_y = base.y + RG_DRONE_SCANNER_DRUM_RISE;

	out->scanner_lens = rg_v3_add(base, rg_v3(0.0f, 0.0f, -RG_DRONE_SCANNER_LENS_OFFSET));

	/* Turntable and its collar: the drum must sit on something, or it floats. */
	emit_cylinder(out, RG_DRONE_MATERIAL_ARM, base, RG_DRONE_SCANNER_BASE_RADIUS, 0.012f);
	emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
		      rg_v3(base.x, base.y + 0.010f, base.z), RG_DRONE_SCANNER_BASE_RADIUS * 0.86f,
		      0.010f);

	/* Drum body in dark anodised structure with a painted collar at its foot, so the
	   sensor head reads as hardware rather than a painted can. */
	emit_cylinder(out, RG_DRONE_MATERIAL_ARM, rg_v3(base.x, drum_y, base.z),
		      RG_DRONE_SCANNER_DRUM_RADIUS, RG_DRONE_SCANNER_DRUM_HEIGHT);
	emit_cylinder(out, RG_DRONE_MATERIAL_PAINT,
		      rg_v3(base.x, drum_y - RG_DRONE_SCANNER_DRUM_HEIGHT * 0.42f, base.z),
		      RG_DRONE_SCANNER_DRUM_RADIUS * 1.04f, 0.016f);

	/* Glass window band high on the drum, framed by two alloy rings. */
	emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
		      rg_v3(base.x, drum_y + RG_DRONE_SCANNER_BAND_RISE - 0.016f, base.z),
		      RG_DRONE_SCANNER_BAND_RADIUS, 0.008f);
	emit_cylinder(out, RG_DRONE_MATERIAL_LENS,
		      rg_v3(base.x, drum_y + RG_DRONE_SCANNER_BAND_RISE, base.z),
		      RG_DRONE_SCANNER_BAND_RADIUS, RG_DRONE_SCANNER_BAND_HEIGHT);
	emit_cylinder(out, RG_DRONE_MATERIAL_ALLOY,
		      rg_v3(base.x, drum_y + RG_DRONE_SCANNER_BAND_RISE + 0.016f, base.z),
		      RG_DRONE_SCANNER_BAND_RADIUS, 0.008f);

	/* Dome, its seam and the antenna with an emissive tip. */
	emit_cone_axis(out, RG_DRONE_MATERIAL_PAINT,
		       rg_v3(base.x, drum_y + RG_DRONE_SCANNER_DRUM_HEIGHT * 0.5f +
					     RG_DRONE_SCANNER_DOME_HEIGHT * 0.5f,
			     base.z),
		       RG_DRONE_SCANNER_DOME_RADIUS, RG_DRONE_SCANNER_DOME_HEIGHT,
		       rg_v3(0.0f, 1.0f, 0.0f));
	emit_cyl_axis(out, RG_DRONE_MATERIAL_ALLOY,
		      rg_v3(base.x + RG_DRONE_SCANNER_ANTENNA_X,
			    drum_y + RG_DRONE_SCANNER_DRUM_HEIGHT * 0.5f +
				    RG_DRONE_SCANNER_ANTENNA_HEIGHT * 0.5f,
			    base.z),
		      RG_DRONE_SCANNER_ANTENNA_RADIUS, RG_DRONE_SCANNER_ANTENNA_HEIGHT,
		      rg_v3(0.0f, 1.0f, 0.0f));
	{
		rg_drone_part *part = push_part(out, RG_DRONE_PART_SPHERE, RG_DRONE_MATERIAL_GLOW);

		if (part) {
			part->transform.position =
				rg_v3(base.x + RG_DRONE_SCANNER_ANTENNA_X,
				      drum_y + RG_DRONE_SCANNER_DRUM_HEIGHT * 0.5f +
					      RG_DRONE_SCANNER_ANTENNA_HEIGHT + 0.004f,
				      base.z);
			part->size = rg_v3(0.006f, 0.006f, 0.006f);
		}
	}

	/* Three emitter ports on the drum's forward face. */
	for (int port = -1; port <= 1; ++port) {
		emit_cyl_axis(out, RG_DRONE_MATERIAL_LENS,
			      rg_v3(base.x + (float)port * 0.026f, drum_y - 0.006f,
				    base.z - RG_DRONE_SCANNER_DRUM_RADIUS),
			      0.009f, 0.010f, rg_v3(0.0f, 0.0f, -1.0f));
	}

	/* Gimbal cheeks tying the drum to the hull. */
	for (int side = -1; side <= 1; side += 2) {
		emit_box_at(out, RG_DRONE_MATERIAL_ARM,
			    rg_v3(base.x + (float)side * RG_DRONE_SCANNER_CHEEK_X,
				  base.y - RG_DRONE_SCANNER_CHEEK_DROP, base.z),
			    rg_v3(RG_DRONE_SCANNER_CHEEK_THICKNESS,
				  RG_DRONE_SCANNER_CHEEK_HEIGHT, RG_DRONE_SCANNER_CHEEK_DEPTH));
	}
}

static void build_turret(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_vec3 base = drone->config.turret_mount;
	rg_vec3 forward = rg_v3(0.0f, 0.0f, -1.0f);
	float brake_front = base.z - RG_DRONE_MUZZLE_REACH;
	float brake_rear = brake_front + RG_DRONE_TURRET_BRAKE_LENGTH;
	float barrel_rear = base.z - RG_DRONE_TURRET_YOKE * 0.5f;

	out->muzzle = rg_v3(base.x, base.y, brake_front);

	/* Cradle: a yoke box, two cheeks, and the elevation pivot that runs between them. */
	emit_box_at(out, RG_DRONE_MATERIAL_TURRET, base,
		    rg_v3(RG_DRONE_TURRET_YOKE, RG_DRONE_TURRET_YOKE_HEIGHT,
			  RG_DRONE_TURRET_YOKE));
	for (int side = -1; side <= 1; side += 2) {
		emit_box_at(out, RG_DRONE_MATERIAL_ARM,
			    rg_v3(base.x + (float)side * RG_DRONE_TURRET_YOKE * 0.5f, base.y,
				  base.z - 0.010f),
			    rg_v3(0.014f, RG_DRONE_TURRET_YOKE_HEIGHT * 0.9f, 0.055f));
	}
	emit_cyl_axis(out, RG_DRONE_MATERIAL_ALLOY, rg_v3(base.x, base.y, base.z - 0.010f),
		      0.011f, RG_DRONE_TURRET_YOKE * 1.16f, rg_v3(1.0f, 0.0f, 0.0f));

	/* Magazine block behind the cradle, with two rounds of belt showing. */
	emit_box_at(out, RG_DRONE_MATERIAL_TURRET,
		    rg_v3(base.x, base.y, base.z + RG_DRONE_TURRET_MAGAZINE_Z),
		    rg_v3(RG_DRONE_TURRET_MAGAZINE, RG_DRONE_TURRET_MAGAZINE,
			  RG_DRONE_TURRET_MAGAZINE_DEPTH));
	for (int link = 0; link < 2; ++link) {
		emit_box_at(out, RG_DRONE_MATERIAL_ALLOY,
			    rg_v3(base.x, base.y - RG_DRONE_TURRET_MAGAZINE * 0.5f - 0.006f,
				  base.z + RG_DRONE_TURRET_MAGAZINE_Z + 0.010f * (float)link),
			    rg_v3(0.030f, 0.010f, 0.024f));
	}

	/* Barrel, its shroud and the muzzle brake with cut slots. */
	emit_cyl_axis(out, RG_DRONE_MATERIAL_TURRET,
		      rg_v3(base.x, base.y, (barrel_rear + brake_rear) * 0.5f),
		      RG_DRONE_TURRET_BARREL_RADIUS, barrel_rear - brake_rear, forward);
	emit_cyl_axis(out, RG_DRONE_MATERIAL_ARM,
		      rg_v3(base.x, base.y, barrel_rear - 0.055f), 0.031f, 0.085f, forward);
	emit_cyl_axis(out, RG_DRONE_MATERIAL_TURRET,
		      rg_v3(base.x, base.y, brake_front + RG_DRONE_TURRET_BRAKE_LENGTH * 0.5f),
		      RG_DRONE_TURRET_BRAKE_RADIUS, RG_DRONE_TURRET_BRAKE_LENGTH, forward);
	for (int slot = -1; slot <= 1; ++slot) {
		emit_box_at(out, RG_DRONE_MATERIAL_RUBBER,
			    rg_v3(base.x, base.y + (float)slot * 0.010f,
				  brake_front + RG_DRONE_TURRET_BRAKE_LENGTH * 0.5f),
			    rg_v3(RG_DRONE_TURRET_BRAKE_RADIUS * 2.05f, 0.004f, 0.022f));
	}
}

void rg_drone_geometry_build(const rg_drone *drone, rg_drone_geometry *out)
{
	int index;

	if (!drone || !out) {
		return;
	}

	/* Zeroing the whole list first makes the output bit-identical for identical
	   input, padding included, and leaves no stale part past count for a renderer
	   that walks the array by capacity. It is one 4.6 KB clear once per frame. */
	*out = (rg_drone_geometry){0};
	out->muzzle = rg_v3(0.0f, 0.0f, 0.0f);
	out->scanner_lens = rg_v3(0.0f, 0.0f, 0.0f);

	/* Hard points are reported before the parts so a full part list still leaves
	   the module's muzzle and lens valid. */
	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		out->rotor_hubs[index] = hub_of(&drone->config, index);
	}

	build_hull(drone, out);
	build_shell_details(drone, out);
	build_arms(drone, out);
	build_rotors(drone, out);
	build_landing_gear(drone, out);
	build_cameras(out);
	build_lamps(drone, out);

	/* Module parts are stamped with the module they belong to, so a renderer can
	   filter the list by fitted state and a test can count what a module added. */
	if (rg_drone_has_module(drone, RG_DRONE_MODULE_SCANNER)) {
		int start = out->count;

		build_scanner(drone, out);
		for (int i = start; i < out->count; ++i) {
			out->parts[i].requires = RG_DRONE_MODULE_SCANNER;
		}
	}
	if (rg_drone_has_module(drone, RG_DRONE_MODULE_TURRET)) {
		int start = out->count;

		build_turret(drone, out);
		for (int i = start; i < out->count; ++i) {
			out->parts[i].requires = RG_DRONE_MODULE_TURRET;
		}
	}

	out->bounds = geometry_bounds(out);
}

void rg_drone_audio_params(const rg_drone *drone, rg_drone_audio *out)
{
	float loudest = 0.0f;
	float quietest = 1.0f;
	float total = 0.0f;
	float mean;
	int index;

	if (!drone || !out) {
		return;
	}

	out->position = drone->state.position;
	out->velocity = drone->state.velocity;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		float rotor = rg_clamp01(drone->state.rotor[index]);

		total += rotor;
		loudest = rg_max_f(loudest, rotor);
		quietest = rg_min_f(quietest, rotor);
	}
	mean = total / (float)RG_DRONE_ROTOR_COUNT;

	out->rotor_mean = mean;
	out->fundamental = RG_DRONE_AUDIO_BASE_HZ + RG_DRONE_AUDIO_SPAN_HZ * mean;
	out->amplitude = RG_DRONE_AUDIO_BASE_AMPLITUDE + RG_DRONE_AUDIO_SPAN_AMPLITUDE * mean;
	/* Throttles are already normalised to 0..1, so the spread between the loudest
	   and quietest rotor is the differential the synth turns into noise. */
	out->roughness = rg_clamp01(loudest - quietest);
}
