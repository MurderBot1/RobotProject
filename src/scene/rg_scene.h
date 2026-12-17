#ifndef RG_SCENE_H
#define RG_SCENE_H

/* Entity/component scene.
 *
 * Entities are 64-bit generational handles. Components live in typed stores: a
 * dense array plus a sparse index from entity slot, so iteration over a store is
 * contiguous and allocation-free after the first reserve. Systems ask for a view
 * and walk it.
 *
 * Deliberate choice: a sparse-set ECS rather than an archetype ECS. Iteration is
 * equally cache-friendly for the one-component-at-a-time access pattern every
 * system in this game uses, while add/remove stays O(1) with no archetype churn.
 * The five feature threads must not add components from inside a system loop;
 * spawn and destroy through the deferred queue.
 *
 * Every store is preallocated from the scene's arena: the frame loop never
 * allocates.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"

#define RG_ENTITY_NONE ((rg_entity)0)
#define RG_SCENE_MAX_COMPONENTS 32
#define RG_SCENE_INVALID_COMPONENT 0xffffffffu

typedef uint64_t rg_entity;
typedef uint32_t rg_component_type;

typedef struct rg_scene rg_scene;

/* Dense view over one component store: entities[i] owns data[i]. */
typedef struct {
	rg_entity *entities;
	unsigned char *data;
	uint32_t count;
	uint32_t stride;
	rg_component_type type;
} rg_component_view;

typedef struct {
	uint32_t max_entities;
	uint32_t max_components;
	uint32_t deferred_capacity;
} rg_scene_config;

/* --- the components every thread shares --- */
typedef struct {
	rg_transform local; /* relative to parent */
	rg_transform world; /* resolved by rg_scene_update_hierarchy */
	rg_entity parent;
	/* Scratch: rg_scene_update_hierarchy overwrites it each pass; setting it by
	   hand has no effect. */
	uint32_t dirty;
} rg_transform_component;

typedef struct {
	rg_mat4 view;
	rg_mat4 projection;
	float fov_y;
	float z_near;
	float z_far;
} rg_camera_component;

typedef enum {
	RG_LIGHT_DIRECTIONAL = 0,
	RG_LIGHT_POINT = 1,
	RG_LIGHT_SPOT = 2
} rg_light_kind;

typedef struct {
	rg_light_kind kind;
	rg_vec3 color;
	float intensity;
	float range;
	float spot_angle;
	float spot_falloff;
} rg_light_component;

/* Ties an entity to the renderer: mesh and material are renderer handles. */
typedef struct {
	uint64_t mesh;
	uint64_t material;
	uint32_t visible;
	float fade_distance;
} rg_renderable_component;

/* Physics body handle plus the interpolation pair the renderer needs. */
typedef struct {
	uint32_t body;
	uint32_t flags;
	rg_vec3 previous_position;
	rg_quat previous_rotation;
} rg_body_component;

typedef struct {
	rg_vec3 velocity;
	rg_vec3 angular_velocity;
	float drag;
} rg_motion_component;

typedef struct {
	rg_vec3 half_extents;
	rg_vec3 offset;
	uint32_t layer_mask;
} rg_collider_component;

typedef struct {
	const char *name;
	uint32_t tag;
	uint32_t layer;
} rg_identity_component;

/* --- lifecycle --- */
bool rg_scene_create(rg_scene **out_scene, const rg_scene_config *config);
/* Tears the whole scene down and frees its arena. */
void rg_scene_free(rg_scene *scene);
void rg_scene_clear(rg_scene *scene);
uint32_t rg_scene_entity_count(const rg_scene *scene);

/* Registers a component store. Called during start-up only. */
rg_component_type rg_scene_register(rg_scene *scene, const char *name, uint32_t stride,
				    uint32_t capacity);

rg_entity rg_scene_spawn(rg_scene *scene);
/* Deferred: the entity stays alive until rg_scene_flush_destroys. If the deferred
   queue is full the entity is destroyed immediately and the error is reported,
   which only happens when a subsystem defers more destroys in one tick than the
   configured capacity. */
void rg_scene_destroy(rg_scene *scene, rg_entity entity);
void rg_scene_destroy_deferred(rg_scene *scene, rg_entity entity);
void rg_scene_flush_destroys(rg_scene *scene);
bool rg_scene_alive(const rg_scene *scene, rg_entity entity);
uint32_t rg_scene_live_count(const rg_scene *scene);

/* Adds (or returns the existing) component. NULL when the store is full. */
void *rg_scene_add(rg_scene *scene, rg_entity entity, rg_component_type type);
void *rg_scene_get(rg_scene *scene, rg_entity entity, rg_component_type type);
const void *rg_scene_get_const(const rg_scene *scene, rg_entity entity, rg_component_type type);
bool rg_scene_has(const rg_scene *scene, rg_entity entity, rg_component_type type);
void rg_scene_remove(rg_scene *scene, rg_entity entity, rg_component_type type);
uint32_t rg_scene_count(const rg_scene *scene, rg_component_type type);
rg_component_view rg_scene_view(rg_scene *scene, rg_component_type type);

/* Resolves world transforms for every entity with a parent chain. */
void rg_scene_update_hierarchy(rg_scene *scene);
/* Looks up by name among entities that carry an identity component. */
rg_entity rg_scene_find(const rg_scene *scene, const char *name);

/* --- registered component types, available to every subsystem --- */
rg_component_type rg_scene_transform_type(const rg_scene *scene);
rg_component_type rg_scene_camera_type(const rg_scene *scene);
rg_component_type rg_scene_light_type(const rg_scene *scene);
rg_component_type rg_scene_renderable_type(const rg_scene *scene);
rg_component_type rg_scene_motion_type(const rg_scene *scene);
rg_component_type rg_scene_collider_type(const rg_scene *scene);
rg_component_type rg_scene_body_type(const rg_scene *scene);
rg_component_type rg_scene_identity_type(const rg_scene *scene);

#endif
