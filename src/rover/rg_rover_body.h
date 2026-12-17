#ifndef RG_ROVER_BODY_H
#define RG_ROVER_BODY_H

/* The rover's body as data: a table of primitives attached to seven nodes — the
 * chassis and six wheel hubs — plus the code that composes them into geometry.
 *
 * Same contract as the robot's body table: nothing here knows what a vertex is
 * until asked, so the silhouette stays reviewable as numbers. The offsets are the
 * model's own, taken from `rg_rover.c`'s wheel specs and belly line, so the drawn
 * rover sits exactly on the wheels that carry it: hub at 0.28 m, wheel radius
 * 0.52 m, tracks at +-1.05 m, axles at -1.80, 0 and 1.80 m.
 *
 * Every number is metres in body space, which is +Y up and -Z forward.
 */

#include <stdbool.h>
#include <stdint.h>

#include "asset/rg_asset.h"
#include "core/mem/rg_mem.h"
#include "math/rg_math.h"

#define RG_ROVER_MAX_PARTS 128

typedef enum {
	RG_ROVER_PRIM_BOX = 0,
	RG_ROVER_PRIM_CYLINDER,
	RG_ROVER_PRIM_CAPSULE,
	RG_ROVER_PRIM_SPHERE,
	RG_ROVER_PRIM_CONE,
	RG_ROVER_PRIM_TORUS
} rg_rover_prim;

typedef enum {
	/* Painted hull plate: the large surfaces that read as a silhouette. */
	RG_ROVER_MAT_HULL = 0,
	/* Darker structural panel, belly plate, rack. */
	RG_ROVER_MAT_PANEL,
	/* Tyre rubber. */
	RG_ROVER_MAT_TYRE,
	/* Hubs, suspension arms, pistons: metal, rougher. */
	RG_ROVER_MAT_ACTUATOR,
	/* Headlights and the mast beacon. */
	RG_ROVER_MAT_EMISSIVE,
	/* Sensor glass on the mast head. */
	RG_ROVER_MAT_GLASS,
	/* Painted accent stripe and hazard chevrons. */
	RG_ROVER_MAT_TRIM,
	RG_ROVER_MAT_COUNT
} rg_rover_material;

typedef enum {
	RG_ROVER_NODE_CHASSIS = 0,
	RG_ROVER_NODE_WHEEL_FRONT_LEFT,
	RG_ROVER_NODE_WHEEL_FRONT_RIGHT,
	RG_ROVER_NODE_WHEEL_MID_LEFT,
	RG_ROVER_NODE_WHEEL_MID_RIGHT,
	RG_ROVER_NODE_WHEEL_REAR_LEFT,
	RG_ROVER_NODE_WHEEL_REAR_RIGHT,
	RG_ROVER_NODE_COUNT
} rg_rover_node;

typedef struct {
	rg_rover_prim kind;
	rg_rover_material material;
	uint8_t node;
	/* box: full x/y/z extents; cylinder, cone, capsule: diameter x, length y;
	   sphere: diameter x; torus: ring diameter x, tube diameter y. */
	rg_vec3 size;
	/* Centre of the part in its node's frame. */
	rg_vec3 offset;
	rg_quat rotation;
} rg_rover_part;

typedef struct {
	rg_rover_part parts[RG_ROVER_MAX_PARTS];
	uint32_t count;
	/* Parts per node, so the mesh path can size batches without walking twice. */
	uint16_t per_node[RG_ROVER_NODE_COUNT];
} rg_rover_body;

/* Fills the table. Deterministic: the same call produces the same bytes. */
void rg_rover_body_build(rg_rover_body *body);

/* Centre of a node in body space: the body origin for the chassis, the hub centre
 * for a wheel. */
rg_vec3 rg_rover_body_node_offset(rg_rover_node node);

/* Wheel radius and width, as the model defines them. */
float rg_rover_body_wheel_radius(void);
float rg_rover_body_wheel_width(void);

/* Bounding box of every part of one node, in body space. */
rg_aabb rg_rover_body_node_bounds(const rg_rover_body *body, rg_rover_node node);

/* Bounding box of the whole rover with the wheels at rest, in body space. */
rg_aabb rg_rover_body_bounds(const rg_rover_body *body);

uint32_t rg_rover_body_material_count(const rg_rover_body *body, rg_rover_material material);

/* Bit for one material, for the masks below. */
#define RG_ROVER_MAT_BIT(material) (1u << (uint32_t)(material))

/* Composes one node's parts into a single mesh in that node's frame, with tangents,
 * normals and UVs from the primitive generator. `scratch` is wiped per part, so any
 * arena of a few hundred kilobytes does. Returns false if the arena runs out.
 *
 * The `_material` form takes only the parts whose material has its bit set in
 * `material_mask`, so one node can be split across the handful of draws a material needs. */
bool rg_rover_body_node_mesh(const rg_rover_body *body, rg_rover_node node,
			     rg_mesh_data *out_data, rg_arena *arena, rg_arena *scratch);

bool rg_rover_body_node_mesh_material(const rg_rover_body *body, rg_rover_node node,
				      uint32_t material_mask, rg_mesh_data *out_data,
				      rg_arena *arena, rg_arena *scratch);

#endif
