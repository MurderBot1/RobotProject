#ifndef RG_GAME_ROBOT_MESH_H
#define RG_GAME_ROBOT_MESH_H

/* The robot's body table turned into things the renderer draws.
 *
 * Two steps, both headless:
 *   1. `rg_robot_mesh_build` asks the asset layer for one mesh per body part. The
 *      request goes through `rg_assets_request_mesh`, so identical parts collapse
 *      onto one GPU mesh: the armour plates are all one cube, the pistons all one
 *      cylinder. A 117-part body is a handful of assets.
 *   2. `rg_robot_draw_list_build` poses those parts with the bone transforms from
 *      `rg_rig_evaluate` and sorts them so a renderer sets material state a few
 *      times per frame instead of per part.
 *
 * Contract
 *  - Main thread, no device calls, no allocation after build; the arena and the
 *    asset registry own the meshes.
 *  - A part is a rigid child of one bone, so its draw matrix is the bone's world
 *    transform times the part's authored offset, rotation and extent scale.
 *  - Extents are per-axis, so box and cylinder parts scale a unit primitive; the
 *    other kinds are authored at their real size and scale 1. A renderer must use
 *    an inverse-transpose for normals when the scale is not uniform.
 *  - Bone transforms are assumed to have uniform scale, as they do in this rig: a
 *    non-uniformly scaled bone would skew its children's offsets.
 *  - Bone transforms are assumed to have uniform scale (they are 1 in practice):
 *    a non-uniformly scaled bone would skew its children's offsets.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_asset.h"
#include "rg_gfx_types.h"
#include "rg_robot_body.h"

/* Detail tiers. The first-person arms and weapons keep the high tier; a robot
   seen across the map does not need 24 segments around a hydraulic line. */
typedef enum {
	RG_ROBOT_LOD_HIGH = 0,
	RG_ROBOT_LOD_MEDIUM,
	RG_ROBOT_LOD_LOW,
	RG_ROBOT_LOD_COUNT
} rg_robot_lod;

typedef struct {
	/* One asset per part, in body order. */
	rg_asset_id parts[RG_ROBOT_MAX_PARTS];
	/* Parts on each bone are contiguous, so a renderer can draw a whole limb. */
	uint16_t bone_start[RG_BONE_COUNT + 1];
	uint32_t count;
	/* Distinct assets after deduplication, for the stats line and the tests. */
	uint32_t asset_count;
	rg_robot_lod lod;
} rg_robot_mesh;

/* Descriptor for one part at one detail tier. Exposed so the tests can check the
   extent mapping without a device. Returns false for a part kind with no mapping. */
bool rg_robot_part_primitive(const rg_robot_part *part, rg_robot_lod lod,
			     rg_primitive_desc *out_desc);

/* Asks the asset layer for every part's mesh. Parts whose descriptor is identical
   share one asset. Returns false if the asset layer refused a request, in which
   case the mesh is left with no valid assets. */
bool rg_robot_mesh_build(rg_assets *assets, const rg_robot_body *body, rg_robot_lod lod,
			 rg_robot_mesh *out_mesh);

/* Releases every reference the build took. */
void rg_robot_mesh_destroy(rg_assets *assets, rg_robot_mesh *mesh);

/* The material the renderer binds for a robot material: colour, roughness,
 * metallic and emissive. `squad_tint` multiplies the trim colour so squads read
 * apart at a glance. */
rg_material_desc rg_robot_material_desc(rg_robot_material material, rg_vec3 squad_tint);

typedef struct {
	/* Bone world transform times the part's local transform. */
	rg_transform xform;
	rg_asset_id mesh;
	/* The mesh's index among the distinct meshes this body uses, so sorting by it
	   groups draws that share a mesh without depending on asset-id numbering. */
	uint16_t mesh_ordinal;
	uint8_t material;
	uint8_t flags;
	uint8_t bone;
} rg_robot_draw_item;

typedef struct {
	rg_robot_draw_item items[RG_ROBOT_MAX_PARTS];
	uint32_t count;
	/* Items [0, first_person_count) are the first-person presentation and go in
	   the near pass; the rest are the world body. */
	uint32_t first_person_count;
} rg_robot_draw_list;

/* Poses and sorts. Order is: first-person items first, then by material, then by
   bone, then by mesh, so the draw is a small number of state changes. */
void rg_robot_draw_list_build(const rg_robot_body *body, const rg_robot_mesh *mesh,
			      const rg_transform world[RG_BONE_COUNT],
			      rg_robot_draw_list *out_list);

/* World-space origin of one draw item, for muzzle flashes and the audio listener. */
rg_vec3 rg_robot_draw_item_position(const rg_robot_draw_item *item);

/* The item's transform as the matrix the renderer takes, which is what
   `rg_gfx_draw(gfx, view, mesh, material, transform)` is handed per part. */
rg_mat4 rg_robot_draw_item_matrix(const rg_robot_draw_item *item);

#endif
