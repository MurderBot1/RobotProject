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
#define RG_DRONE_BLADE_CHORD 0.03f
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
#define RG_DRONE_NOSE_RADIUS 0.075f
#define RG_DRONE_NOSE_LENGTH 0.16f
#define RG_DRONE_NOSE_DROP (-0.060f)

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
#define RG_DRONE_SKID_WIDTH 0.055f
#define RG_DRONE_SKID_THICKNESS 0.028f
#define RG_DRONE_SKID_LENGTH 0.62f
#define RG_DRONE_SKID_DEPTH 0.16f
#define RG_DRONE_STRUT_SIZE 0.018f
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
#define RG_DRONE_SCANNER_BAND_RADIUS 0.083f
#define RG_DRONE_SCANNER_BAND_HEIGHT 0.024f
/* The window sits in the drum's upper third, not at its base: a saturated collar at
   the bottom read as a paint tin, a dark glass band high up reads as a sensor. */
#define RG_DRONE_SCANNER_BAND_RISE 0.050f
#define RG_DRONE_SCANNER_DOME_RADIUS 0.062f
#define RG_DRONE_SCANNER_DOME_HEIGHT 0.030f
#define RG_DRONE_SCANNER_LENS_OFFSET 0.09f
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
#define RG_DRONE_TURRET_YOKE 0.115f
#define RG_DRONE_TURRET_YOKE_HEIGHT 0.055f
#define RG_DRONE_TURRET_MAGAZINE 0.085f
#define RG_DRONE_TURRET_MAGAZINE_DEPTH 0.09f
#define RG_DRONE_TURRET_MAGAZINE_Z 0.09f
/* 24 mm bore shroud on a 0.34 m barrel: at 1440p a 16 mm barrel disappeared between
   the skid legs and the whole module read as a grey crate. */
#define RG_DRONE_TURRET_BARREL_RADIUS 0.024f
#define RG_DRONE_TURRET_BRAKE_RADIUS 0.034f
#define RG_DRONE_TURRET_BRAKE_LENGTH 0.05f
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

static void build_hull(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	rg_drone_part *part;

	part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_HULL);
	if (part) {
		part->transform.position = rg_v3(0.0f, 0.0f, 0.0f);
		part->size = rg_v3(c->hull_half_extents.x * 2.0f, c->hull_half_extents.y * 2.0f,
				   c->hull_half_extents.z * 2.0f);
	}

	part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
	if (part) {
		part->transform.position =
			rg_v3(0.0f, -c->hull_half_extents.y - RG_DRONE_DECK_THICKNESS * 0.5f, 0.0f);
		part->size = rg_v3(c->hull_half_extents.x * 2.0f * RG_DRONE_DECK_FOOTPRINT,
				   RG_DRONE_DECK_THICKNESS,
				   c->hull_half_extents.z * 2.0f * RG_DRONE_DECK_FOOTPRINT);
	}

	/* A raised avionics deck on top of the shell: it breaks the flat lid into two
	   planes and gives the scanner something to sit on instead of floating. */
	part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
	if (part) {
		part->transform.position =
			rg_v3(0.0f, c->hull_half_extents.y + RG_DRONE_TOP_DECK_HEIGHT * 0.5f, 0.0f);
		part->size = rg_v3(c->hull_half_extents.x * 2.0f * RG_DRONE_TOP_DECK_INSET,
				   RG_DRONE_TOP_DECK_HEIGHT,
				   c->hull_half_extents.z * 2.0f * RG_DRONE_TOP_DECK_INSET);
	}

	/* Four corner chamfers, each a flat rotated 45 degrees about Y so it cuts the
	   sharp vertical corner and catches the key light along the diagonal. */
	for (int corner = 0; corner < 4; ++corner) {
		float sign_x = (corner & 1) ? 1.0f : -1.0f;
		float sign_z = (corner & 2) ? 1.0f : -1.0f;
		float reach = RG_DRONE_CHAMFER * 0.7071f;

		part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_HULL);
		if (!part) {
			break;
		}
		part->transform.position =
			rg_v3(sign_x * (c->hull_half_extents.x - reach), 0.0f,
			      sign_z * (c->hull_half_extents.z - reach));
		part->transform.rotation =
			rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f),
					   (sign_x * sign_z > 0.0f ? -1.0f : 1.0f) * RG_PI * 0.25f);
		/* Slightly taller than the shell so it cannot z-fight with it, and long
		   enough that its ends bury inside the shell's face. */
		part->size = rg_v3(0.012f, c->hull_half_extents.y * 2.0f + 0.002f,
				   RG_DRONE_CHAMFER * 1.42f);
	}

	/* Base at the hull's front face, tip forward: the from-to quaternion maps local
	   +Y to -Z, which puts the cone's -Y base against the hull. It is a chin fairing
	   rather than an axial nose: the forward camera pod sits on the centreline at the
	   same station, and an axial cone would swallow its lens. */
	part = push_part(out, RG_DRONE_PART_CONE, RG_DRONE_MATERIAL_HULL);
	if (part) {
		part->transform.position =
			rg_v3(0.0f, RG_DRONE_NOSE_DROP,
			      -c->hull_half_extents.z - RG_DRONE_NOSE_LENGTH * 0.5f);
		part->transform.rotation = aim_along(rg_v3(0.0f, 0.0f, -1.0f));
		part->radius = RG_DRONE_NOSE_RADIUS;
		part->height = RG_DRONE_NOSE_LENGTH;
	}
}

static void build_arms(rg_drone_geometry *out)
{
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		rg_vec3 hub = out->rotor_hubs[index];
		rg_vec3 root = rg_v3(hub.x * RG_DRONE_ARM_ROOT_FRACTION, 0.0f,
				     hub.z * RG_DRONE_ARM_ROOT_FRACTION);
		rg_vec3 spine = rg_v3(hub.x - root.x, 0.0f, hub.z - root.z);
		rg_drone_part *part;

		/* Local +Z is the box's long axis and a yaw of atan2(x, z) maps it onto the
		   root-to-hub diagonal, which is the only rotation an arm needs. */
		part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
		if (part) {
			part->transform.position =
				rg_v3((root.x + hub.x) * 0.5f, RG_DRONE_ARM_HEIGHT_OFFSET,
				      (root.z + hub.z) * 0.5f);
			part->transform.rotation =
				rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), atan2f(spine.x, spine.z));
			part->size = rg_v3(RG_DRONE_ARM_WIDTH, RG_DRONE_ARM_HEIGHT,
					   rg_v3_length(spine) + RG_DRONE_ARM_SOCKET);
		}

		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_ARM);
		if (part) {
			part->transform.position = hub;
			part->radius = RG_DRONE_NACELLE_RADIUS;
			part->height = RG_DRONE_NACELLE_HEIGHT;
		}

		/* A cap on the bell: without it the motor reads as a bare tube and the blades
		   look like they are stuck on at random. */
		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_ROTOR);
		if (part) {
			part->transform.position =
				rg_v3(hub.x, hub.y + RG_DRONE_NACELLE_HEIGHT * 0.5f + 0.004f, hub.z);
			part->radius = RG_DRONE_NACELLE_RADIUS * 0.55f;
			part->height = 0.010f;
		}
	}
}

static void build_rotors(const rg_drone *drone, rg_drone_geometry *out)
{
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		float spin = rotor_spin_sign(index);
		int blade;

		for (blade = 0; blade < 2; ++blade) {
			rg_drone_part *part =
				push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ROTOR);

			if (!part) {
				return;
			}

			/* The spin is the part transform, so the renderer only has to draw what
			   the flight model's accumulated rotor_angle says. */
			part->transform.position =
				rg_v3_add(out->rotor_hubs[index], rg_v3(0.0f, RG_DRONE_BLADE_LIFT, 0.0f));
			part->transform.rotation = rg_quat_axis_angle(
				rg_v3(0.0f, 1.0f, 0.0f),
				spin * drone->state.rotor_angle[index] + (float)blade * RG_HALF_PI);
			part->size = rg_v3(RG_DRONE_BLADE_RADIUS * 2.0f, RG_DRONE_BLADE_THICKNESS,
					   RG_DRONE_BLADE_CHORD);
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
		rg_drone_part *part;

		part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
		if (part) {
			part->transform.position = rg_v3(x, skid_y, 0.0f);
			part->size = rg_v3(RG_DRONE_SKID_WIDTH, RG_DRONE_SKID_THICKNESS,
					   RG_DRONE_SKID_LENGTH);
		}

		for (int end = 0; end < 2; ++end) {
			float z = end == 0 ? -RG_DRONE_STRUT_OFFSET : RG_DRONE_STRUT_OFFSET;

			part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
			if (!part) {
				return;
			}
			/* Struts span the deck plate's underside to the skid's top face, so the
			   frame is one closed shape with no floating gap. */
			part->transform.position = rg_v3(x, (strut_top + strut_bottom) * 0.5f, z);
			part->size = rg_v3(RG_DRONE_STRUT_SIZE, strut_top - strut_bottom,
					   RG_DRONE_STRUT_SIZE);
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

		out->camera_lens[index] = lens;

		/* Both pod and lens carry the camera index so a feed can be hidden with its
		   hardware, which is what the index is for; the modules never gate them. */
		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_ARM);
		if (part) {
			part->transform.position = mount;
			part->transform.rotation = aim_along(boresight);
			part->radius = RG_DRONE_POD_RADIUS;
			part->height = RG_DRONE_POD_LENGTH;
			part->camera_index = (uint8_t)index;
		}

		part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_LENS);
		if (part) {
			part->transform.position = lens;
			part->transform.rotation = aim_along(boresight);
			part->radius = RG_DRONE_POD_LENS_RADIUS;
			part->height = RG_DRONE_POD_LENS_THICKNESS;
			part->camera_index = (uint8_t)index;
		}
	}
}

static void build_lamps(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_drone_config *c = &drone->config;
	int index;

	for (index = 0; index < RG_DRONE_ROTOR_COUNT; ++index) {
		float x = (index & 1) ? 1.0f : -1.0f;
		float z = index < 2 ? -1.0f : 1.0f;
		rg_drone_part *part = push_part(out, RG_DRONE_PART_SPHERE, RG_DRONE_MATERIAL_GLOW);

		if (!part) {
			return;
		}

		part->transform.position =
			rg_v3(x * (c->hull_half_extents.x - RG_DRONE_LAMP_INSET),
			      c->hull_half_extents.y - RG_DRONE_LAMP_SINK,
			      z * (c->hull_half_extents.z - RG_DRONE_LAMP_INSET));
		part->size = rg_v3_splat(RG_DRONE_LAMP_RADIUS);
		part->radius = RG_DRONE_LAMP_RADIUS;
	}
}

static void build_scanner(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_vec3 base = drone->config.scanner_mount;
	rg_drone_part *part;
	int side;

	out->scanner_lens = rg_v3_add(base, rg_v3(0.0f, 0.0f, -RG_DRONE_SCANNER_LENS_OFFSET));

	part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_HULL);
	if (part) {
		part->transform.position =
			rg_v3_add(base, rg_v3(0.0f, RG_DRONE_SCANNER_DRUM_RISE, 0.0f));
		part->radius = RG_DRONE_SCANNER_DRUM_RADIUS;
		part->height = RG_DRONE_SCANNER_DRUM_HEIGHT;
		part->requires = RG_DRONE_MODULE_SCANNER;
	}

	part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_LENS);
	if (part) {
		part->transform.position =
			rg_v3_add(base, rg_v3(0.0f, RG_DRONE_SCANNER_BAND_RISE, 0.0f));
		part->radius = RG_DRONE_SCANNER_BAND_RADIUS;
		part->height = RG_DRONE_SCANNER_BAND_HEIGHT;
		part->requires = RG_DRONE_MODULE_SCANNER;
	}

	/* Dome cap: a drum with a flat lid has no top, so the eye reads it as a bin. */
	part = push_part(out, RG_DRONE_PART_CONE, RG_DRONE_MATERIAL_ARM);
	if (part) {
		part->transform.position =
			rg_v3_add(base, rg_v3(0.0f, RG_DRONE_SCANNER_DRUM_RISE +
							    RG_DRONE_SCANNER_DRUM_HEIGHT * 0.5f +
							    RG_DRONE_SCANNER_DOME_HEIGHT * 0.5f,
					      0.0f));
		part->radius = RG_DRONE_SCANNER_DOME_RADIUS;
		part->height = RG_DRONE_SCANNER_DOME_HEIGHT;
		part->requires = RG_DRONE_MODULE_SCANNER;
	}

	for (side = -1; side <= 1; side += 2) {
		part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
		if (!part) {
			return;
		}
		part->transform.position = rg_v3(base.x + (float)side * RG_DRONE_SCANNER_CHEEK_X,
						 base.y - RG_DRONE_SCANNER_CHEEK_DROP, base.z);
		part->size = rg_v3(RG_DRONE_SCANNER_CHEEK_THICKNESS,
				   RG_DRONE_SCANNER_CHEEK_HEIGHT, RG_DRONE_SCANNER_CHEEK_DEPTH);
		part->requires = RG_DRONE_MODULE_SCANNER;
	}

	part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_ARM);
	if (part) {
		part->transform.position =
			rg_v3(base.x + RG_DRONE_SCANNER_ANTENNA_X,
			      base.y + RG_DRONE_SCANNER_DRUM_RISE + RG_DRONE_SCANNER_DRUM_HEIGHT * 0.5f +
				      RG_DRONE_SCANNER_ANTENNA_HEIGHT * 0.5f,
			      base.z);
		part->radius = RG_DRONE_SCANNER_ANTENNA_RADIUS;
		part->height = RG_DRONE_SCANNER_ANTENNA_HEIGHT;
		part->requires = RG_DRONE_MODULE_SCANNER;
	}
}

static void build_turret(const rg_drone *drone, rg_drone_geometry *out)
{
	const rg_vec3 base = drone->config.turret_mount;
	rg_quat forward = aim_along(rg_v3(0.0f, 0.0f, -1.0f));
	float muzzle_y = base.y - RG_DRONE_TURRET_MUZZLE_DROP;
	float brake_front = base.z - RG_DRONE_TURRET_MUZZLE_REACH;
	float brake_rear = brake_front + RG_DRONE_TURRET_BRAKE_LENGTH;
	float barrel_rear = base.z - RG_DRONE_TURRET_YOKE * 0.5f;
	rg_drone_part *part;

	out->muzzle = rg_v3(base.x, muzzle_y, brake_front);

	part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_TURRET);
	if (part) {
		part->transform.position = base;
		part->size = rg_v3(RG_DRONE_TURRET_YOKE, RG_DRONE_TURRET_YOKE_HEIGHT,
				   RG_DRONE_TURRET_YOKE);
		part->requires = RG_DRONE_MODULE_TURRET;
	}

	part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_TURRET);
	if (part) {
		part->transform.position = rg_v3(base.x, base.y, base.z + RG_DRONE_TURRET_MAGAZINE_Z);
		part->size = rg_v3(RG_DRONE_TURRET_MAGAZINE, RG_DRONE_TURRET_MAGAZINE,
				   RG_DRONE_TURRET_MAGAZINE_DEPTH);
		part->requires = RG_DRONE_MODULE_TURRET;
	}

	/* Yoke cheeks: the barrel has to hang in a cradle, or the module still reads as a
	   box with a stick poking out of it. */
	for (int side = -1; side <= 1; side += 2) {
		part = push_part(out, RG_DRONE_PART_BOX, RG_DRONE_MATERIAL_ARM);
		if (!part) {
			return;
		}
		part->transform.position =
			rg_v3(base.x + (float)side * RG_DRONE_TURRET_YOKE * 0.5f, muzzle_y,
			      base.z - 0.010f);
		part->size = rg_v3(0.014f, RG_DRONE_TURRET_YOKE_HEIGHT * 0.9f, 0.055f);
		part->requires = RG_DRONE_MODULE_TURRET;
	}

	part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_TURRET);
	if (part) {
		part->transform.position =
			rg_v3(base.x, muzzle_y, (barrel_rear + brake_rear) * 0.5f);
		part->transform.rotation = forward;
		part->radius = RG_DRONE_TURRET_BARREL_RADIUS;
		part->height = barrel_rear - brake_rear;
		part->requires = RG_DRONE_MODULE_TURRET;
	}

	part = push_part(out, RG_DRONE_PART_CYLINDER, RG_DRONE_MATERIAL_TURRET);
	if (part) {
		part->transform.position =
			rg_v3(base.x, muzzle_y, brake_front + RG_DRONE_TURRET_BRAKE_LENGTH * 0.5f);
		part->transform.rotation = forward;
		part->radius = RG_DRONE_TURRET_BRAKE_RADIUS;
		part->height = RG_DRONE_TURRET_BRAKE_LENGTH;
		part->requires = RG_DRONE_MODULE_TURRET;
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
	build_arms(out);
	build_rotors(drone, out);
	build_landing_gear(drone, out);
	build_cameras(out);
	build_lamps(drone, out);

	if (rg_drone_has_module(drone, RG_DRONE_MODULE_SCANNER)) {
		build_scanner(drone, out);
	}
	if (rg_drone_has_module(drone, RG_DRONE_MODULE_TURRET)) {
		build_turret(drone, out);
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
