#ifndef RG_PHYS_H
#define RG_PHYS_H

/* Physics foundation: shapes, broadphase, and the integration hooks the drone
 * and rover threads consume. This is a game physics layer, not a simulator:
 * spheres, capsules and boxes, swept collision, and a uniform grid broadphase
 * over the terrain plane. Nothing here allocates after rg_phys_world_create.
 *
 * Provided by this layer, consumed by the feature threads:
 *  - rg_phys_body: rigid bodies with mass, damping, gravity, forces, impulses.
 *  - rg_phys_character: a capsule that slides along terrain and geometry, with
 *    ground snapping and step-up limits, for the robot and the scientists.
 *  - rg_phys_raycast / rg_phys_overlap_sphere: ground probes, line of sight.
 *  - rg_phys_suspension_force: the rover's spring/damper from a downward ray.
 *  - rg_phys_thrust_force: the drone's lift from attitude and thrust.
 *  - a terrain height callback so the terrain thread can plug in any heightfield.
 *
 * Determinism: the same world state and the same dt sequence produce bit-identical
 * results on one machine, so tests can assert exact values. Fixed step only.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"

typedef uint32_t rg_body;
#define RG_BODY_NONE ((rg_body)0)

typedef enum {
	RG_SHAPE_SPHERE = 0,
	RG_SHAPE_CAPSULE = 1,
	RG_SHAPE_BOX = 2
} rg_shape_kind;

typedef struct {
	rg_shape_kind kind;
	float radius;	  /* sphere, capsule, and half-extent for box XY fallback */
	rg_vec3 half_extents; /* box only */
	float height;	  /* capsule: total height including caps, >= 2 * radius */
} rg_shape;

typedef struct {
	rg_shape shape;
	rg_vec3 position;
	rg_quat rotation;
	rg_vec3 velocity;
	float mass;		/* 0 = static */
	float friction;
	float restitution;
	float linear_damping;
	bool use_gravity;
	bool kinematic;
	uint32_t layer;		/* 1u << n, one bit per layer */
	uint32_t collides_with;
} rg_phys_body_desc;

typedef struct {
	rg_vec3 position;
	rg_quat rotation;
	rg_vec3 velocity;
	rg_vec3 angular_velocity;
	bool grounded;
	bool sleeping;
} rg_phys_body_state;

typedef struct {
	bool hit;
	float distance;
	rg_vec3 point;
	rg_vec3 normal;
	rg_body body;
} rg_phys_hit;

/* Terrain heightfield query, supplied by whatever owns the terrain. */
typedef bool (*rg_phys_terrain_fn)(void *user, float x, float z, float *out_height,
				   rg_vec3 *out_normal);

typedef struct {
	uint32_t max_bodies;
	uint32_t cell_size; /* broadphase grid cell in metres, 8 default */
	uint32_t hash_size; /* power of two, 4096 default */
	rg_vec3 gravity;
} rg_phys_config;

typedef struct rg_phys_world rg_phys_world;

bool rg_phys_world_create(rg_phys_world **out_world, const rg_phys_config *config);
void rg_phys_world_destroy(rg_phys_world *world);
void rg_phys_set_terrain(rg_phys_world *world, rg_phys_terrain_fn query, void *user);

rg_body rg_phys_add(rg_phys_world *world, const rg_phys_body_desc *desc);
void rg_phys_remove(rg_phys_world *world, rg_body body);
bool rg_phys_alive(const rg_phys_world *world, rg_body body);
bool rg_phys_state(const rg_phys_world *world, rg_body body, rg_phys_body_state *out_state);
bool rg_phys_teleport(rg_phys_world *world, rg_body body, rg_vec3 position, rg_quat rotation);
bool rg_phys_set_velocity(rg_phys_world *world, rg_body body, rg_vec3 velocity);
void rg_phys_apply_force(rg_phys_world *world, rg_body body, rg_vec3 force);
void rg_phys_apply_impulse(rg_phys_world *world, rg_body body, rg_vec3 impulse);
void rg_phys_apply_force_at(rg_phys_world *world, rg_body body, rg_vec3 force, rg_vec3 world_point);
uint32_t rg_phys_body_count(const rg_phys_world *world);

/* One fixed step. Sub-step count is chosen from the fastest body so nothing
   tunnels through the terrain at speed. */
void rg_phys_step(rg_phys_world *world, float dt);

/* --- queries --- */
bool rg_phys_raycast(const rg_phys_world *world, rg_ray ray, float max_distance,
		     uint32_t layer_mask, rg_phys_hit *out_hit);
uint32_t rg_phys_overlap_sphere(const rg_phys_world *world, rg_sphere sphere, uint32_t layer_mask,
				rg_body *out_bodies, uint32_t max_bodies);
/* Height and normal of the ground below a point, terrain callback plus bodies. */
bool rg_phys_ground_probe(const rg_phys_world *world, rg_vec3 point, float max_distance,
			  rg_phys_hit *out_hit);

/* --- character controller --- */
typedef struct {
	rg_capsule shape;     /* world-space; the controller moves it */
	rg_vec3 velocity;
	bool grounded;
	bool was_grounded;
	rg_vec3 ground_normal;
	float ground_time;    /* seconds since the capsule last touched ground */
	float step_height;    /* 0.45 default */
	float max_slope_radians;
	float gravity_scale;
	float push_force;     /* mass-equivalent push applied to dynamic bodies */
} rg_phys_character;

void rg_phys_character_init(rg_phys_character *character, rg_vec3 position, float radius,
			    float height);
/* Moves the capsule by `displacement` with collision response and returns the
   displacement actually applied. Also applies gravity when the character is not
   grounded, and reports contact state in the struct. */
rg_vec3 rg_phys_character_move(rg_phys_world *world, rg_phys_character *character,
			       rg_vec3 displacement, float dt);
/* Keeps the capsule glued to ground within a small snap distance after stepping
   off a ledge. Call once per step after move. */
void rg_phys_character_snap_ground(rg_phys_world *world, rg_phys_character *character,
				   float snap_distance);

/* --- feature-thread hooks --- */
/* Spring/damper force for one wheel: compression is (rest_length - hit distance).
   Returns the force magnitude to apply along the contact normal. Terrain-aware. */
float rg_phys_suspension_force(float rest_length, float current_length, float stiffness,
			       float damping, float velocity_along_normal, float mass);
/* Drone lift: thrust along the body's up axis, thrust in newtons. */
rg_vec3 rg_phys_thrust_force(rg_quat attitude, float thrust);
/* Aerodynamic drag on a body: -0.5 * rho * Cd * A * v * |v|. */
rg_vec3 rg_phys_drag_force(rg_vec3 velocity, float coefficient, float cross_section_area);
/* Raycast suspension probe used by the rover: fills a hit and returns the
   contact point in world space. */
bool rg_phys_wheel_probe(const rg_phys_world *world, rg_vec3 hub, rg_vec3 down,
			 float rest_length, float radius, rg_phys_hit *out_hit);

#endif
