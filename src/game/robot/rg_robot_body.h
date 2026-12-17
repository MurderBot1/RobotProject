#ifndef RG_GAME_ROBOT_BODY_H
#define RG_GAME_ROBOT_BODY_H

/* The robot's body as data: a table of primitives attached to bones.
 *
 * The mesh generator turns this table into geometry; nothing here knows what a
 * vertex is. That keeps the silhouette reviewable as numbers — part counts, the
 * bounding volume, which bone owns the highest point, how far the barrels stick
 * out past the fists — which is what the headless tests check.
 *
 * Contract
 *  - Built once at start-up, deterministic for a given seed.
 *  - Parts are rigidly attached to one bone; this robot has no smooth skinning,
 *    so each bone gets its own merged mesh and its own draw.
 *  - Every offset is in the bone's own frame, which at rest is world-aligned
 *    (see rg_rig.h), so a part offset reads as "0.2 m forward of the elbow".
 *  - No allocation, no device, no I/O.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_rig.h"

#define RG_ROBOT_MAX_PARTS 192

typedef enum {
	RG_PRIM_BOX = 0,
	RG_PRIM_CYLINDER,
	RG_PRIM_CAPSULE,
	RG_PRIM_SPHERE,
	RG_PRIM_CONE,
	RG_PRIM_TORUS,
} rg_prim_kind;

typedef enum {
	/* Painted armour plate. */
	RG_ROBOT_MAT_HULL = 0,
	/* Exposed joint, piston or cable: darker, rougher, metallic. */
	RG_ROBOT_MAT_ACTUATOR,
	/* Weapon housing, either hand. */
	RG_ROBOT_MAT_WEAPON,
	/* Emissive: sensor bar, emitter mouth, heat vents. */
	RG_ROBOT_MAT_EMITTER,
	/* Bright accent trim that carries the squad colour. */
	RG_ROBOT_MAT_TRIM,
	/* Lens and sensor glass. */
	RG_ROBOT_MAT_GLASS,
	RG_ROBOT_MAT_COUNT
} rg_robot_material;

enum {
	/* Anchors a muzzle or a light; the renderer may cull it separately. */
	RG_PART_FLAG_SOCKET = 1u << 0,
	RG_PART_FLAG_EMISSIVE = 1u << 1,
	/* Part is part of the first-person presentation and can be drawn in the near
	   pass at a coarser LOD. */
	RG_PART_FLAG_FIRST_PERSON = 1u << 2,
};

typedef struct {
	rg_prim_kind kind;
	rg_robot_material material;
	uint8_t bone;
	uint8_t flags;
	/* Extents: x is always the radius or half-width; the rest depends on kind —
	   box: full x/y/z extents; cylinder/cone/capsule: radius x, length y;
	   sphere: radius x; torus: ring radius x, tube radius y. */
	rg_vec3 size;
	/* Position in the bone's frame. */
	rg_vec3 offset;
	rg_quat rotation;
	/* Multiplies the material's base colour; 1,1,1 means "as authored". */
	rg_vec3 tint;
} rg_robot_part;

typedef struct {
	rg_robot_part parts[RG_ROBOT_MAX_PARTS];
	uint32_t count;
	/* Parts per bone, filled by the builder so the mesh path can size its batches
	   without walking the table. */
	uint16_t per_bone[RG_BONE_COUNT];
	uint32_t per_bone_start[RG_BONE_COUNT];
} rg_robot_body;

/* Fills the table. Deterministic: the same call produces the same bytes. */
void rg_robot_body_build(rg_robot_body *body);

/* Bounding volume of every part, posed by world transforms from rg_rig_evaluate.
   Capsules, boxes and toruses are measured by their transformed corners, so the
   result is a conservative box around the real geometry. */
rg_aabb rg_robot_body_bounds(const rg_robot_body *body,
			     const rg_transform world[RG_BONE_COUNT]);

/* Bounding volume of the parts on one bone, in that bone's own frame. */
rg_aabb rg_robot_body_bone_bounds(const rg_robot_body *body, rg_bone_id bone);

/* Index of the part with the highest point in the posed body, or 0xFFFFFFFF. */
uint32_t rg_robot_body_highest_part(const rg_robot_body *body,
				    const rg_transform world[RG_BONE_COUNT],
				    rg_vec3 *out_point);

/* Number of parts carrying a material, for the renderer's batch sizing and for
   the tests. */
uint32_t rg_robot_body_material_count(const rg_robot_body *body, rg_robot_material material);

#endif
