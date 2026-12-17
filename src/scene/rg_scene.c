#include "rg_scene.h"

#include <stdio.h>
#include <string.h>

#include "../core/mem/rg_mem.h"

/* --- storage ---------------------------------------------------------------- */

#define RG_SCENE_SPARSE_NONE 0xffffffffu

/* The arena is sized once at create, so stores registered after the built-ins
   share one budget instead of making create guess every future stride. A
   registration that does not fit fails cleanly; the game registers its custom
   components during start-up, where that failure is visible. */
#define RG_SCENE_CUSTOM_BYTES_PER_ENTITY 256u

/* Sparse set: dense entity and value arrays with a slot-indexed sparse array.
   Values are stored as raw bytes so one store type serves every component. */
typedef struct {
	unsigned char *data;
	rg_entity *entities;
	uint32_t *sparse;
	uint32_t count;
	uint32_t capacity;
	uint32_t stride;
	const char *name;
} rg_store;

enum {
	RG_BUILTIN_TRANSFORM = 0,
	RG_BUILTIN_CAMERA,
	RG_BUILTIN_LIGHT,
	RG_BUILTIN_RENDERABLE,
	RG_BUILTIN_MOTION,
	RG_BUILTIN_COLLIDER,
	RG_BUILTIN_BODY,
	RG_BUILTIN_IDENTITY,
	RG_BUILTIN_COUNT
};

struct rg_scene {
	rg_arena arena;

	uint32_t max_entities;
	uint32_t slot_count;
	uint32_t live;
	uint32_t *generations;
	unsigned char *live_slots;
	uint32_t *free_slots;
	uint32_t free_count;

	rg_store stores[RG_SCENE_MAX_COMPONENTS];
	uint32_t store_count;
	rg_component_type builtin[RG_BUILTIN_COUNT];

	rg_entity *deferred;
	unsigned char *deferred_queued;
	uint32_t deferred_count;
	uint32_t deferred_capacity;

	/* Preallocated scratch for the hierarchy walk: an explicit ancestor stack
	   plus a per-pass visit stamp so a cycle is detected instead of walked. */
	uint32_t *chain_stack;
	uint32_t *chain_stamp;
	uint32_t chain_pass;
};

/* --- arena sizing ----------------------------------------------------------- */

static size_t scene_buffer_bytes(uint32_t max_entities, uint32_t max_components,
				 uint32_t deferred_capacity)
{
	size_t per_entity = sizeof(uint32_t) /* generations */
			    + 1u		 /* live slots */
			    + sizeof(uint32_t) /* free stack */
			    + 2u * sizeof(uint32_t); /* hierarchy stack + stamps */
	size_t builtin_values = 0;
	size_t total;

	builtin_values += sizeof(rg_transform_component);
	builtin_values += sizeof(rg_camera_component);
	builtin_values += sizeof(rg_light_component);
	builtin_values += sizeof(rg_renderable_component);
	builtin_values += sizeof(rg_motion_component);
	builtin_values += sizeof(rg_collider_component);
	builtin_values += sizeof(rg_body_component);
	builtin_values += sizeof(rg_identity_component);

	/* Dense entity array plus sparse index, for every store the scene may hold. */
	per_entity += (size_t)max_components * (sizeof(rg_entity) + sizeof(uint32_t));
	per_entity += builtin_values + RG_SCENE_CUSTOM_BYTES_PER_ENTITY;

	total = (size_t)max_entities * per_entity;
	total += (size_t)deferred_capacity * (sizeof(rg_entity) + 1u);
	total += 8u * RG_KIB; /* store descriptors, names, alignment slack */

	return total;
}

/* --- slots and handles ------------------------------------------------------ */

static uint32_t entity_slot(rg_entity entity)
{
	return (uint32_t)entity - 1u;
}

static uint32_t entity_generation(rg_entity entity)
{
	return (uint32_t)(entity >> 32);
}

bool rg_scene_alive(const rg_scene *scene, rg_entity entity)
{
	uint32_t index;

	if (!scene || entity == RG_ENTITY_NONE) {
		return false;
	}

	index = entity_slot(entity);
	if (index >= scene->slot_count) {
		return false;
	}

	return scene->live_slots[index] != 0 && scene->generations[index] == entity_generation(entity);
}

/* --- component stores ------------------------------------------------------- */

static rg_store *store_at(rg_scene *scene, rg_component_type type)
{
	if (type >= scene->store_count) {
		return NULL;
	}
	return &scene->stores[type];
}

static const rg_store *store_at_const(const rg_scene *scene, rg_component_type type)
{
	if (type >= scene->store_count) {
		return NULL;
	}
	return &scene->stores[type];
}

static void *store_element(rg_store *store, uint32_t dense_index)
{
	return store->data + (size_t)dense_index * store->stride;
}

/* Dense position of a slot, or RG_SCENE_SPARSE_NONE when it has no component. */
static uint32_t store_find(const rg_store *store, uint32_t slot)
{
	return store->sparse[slot];
}

static void store_remove_slot(rg_store *store, uint32_t slot)
{
	uint32_t dense = store->sparse[slot];
	uint32_t last;

	if (dense == RG_SCENE_SPARSE_NONE) {
		return;
	}

	last = store->count - 1u;
	if (dense != last) {
		/* Swap the tail into the hole: removal is O(1) and iteration stays dense. */
		store->entities[dense] = store->entities[last];
		memcpy(store->data + (size_t)dense * store->stride,
		       store->data + (size_t)last * store->stride, store->stride);
		store->sparse[entity_slot(store->entities[dense])] = dense;
	}

	store->count = last;
	store->sparse[slot] = RG_SCENE_SPARSE_NONE;
}

static bool store_reserve(rg_scene *scene, rg_store *store, const char *name, uint32_t stride,
			  uint32_t capacity)
{
	uint32_t entries = capacity < scene->max_entities ? capacity : scene->max_entities;

	if (stride == 0 || entries == 0) {
		return false;
	}

	store->entities = (rg_entity *)rg_arena_alloc(&scene->arena,
						      (size_t)entries * sizeof(rg_entity),
						      RG_ARENA_DEFAULT_ALIGN);
	store->data = (unsigned char *)rg_arena_alloc(&scene->arena,
						      (size_t)entries * stride,
						      RG_ARENA_DEFAULT_ALIGN);
	store->sparse = (uint32_t *)rg_arena_alloc(&scene->arena,
						   (size_t)scene->max_entities * sizeof(uint32_t),
						   RG_ARENA_DEFAULT_ALIGN);
	store->name = rg_arena_strdup(&scene->arena, name ? name : "");

	if (!store->entities || !store->data || !store->sparse || !store->name) {
		return false;
	}

	memset(store->sparse, 0xff, (size_t)scene->max_entities * sizeof(uint32_t));
	store->count = 0;
	store->capacity = entries;
	store->stride = stride;

	return true;
}

/* --- lifecycle -------------------------------------------------------------- */

bool rg_scene_create(rg_scene **out_scene, const rg_scene_config *config)
{
	static const char *const builtin_names[RG_BUILTIN_COUNT] = {
		"transform", "camera", "light", "renderable", "motion", "collider", "body", "identity"
	};
	static const uint32_t builtin_strides[RG_BUILTIN_COUNT] = {
		(uint32_t)sizeof(rg_transform_component), (uint32_t)sizeof(rg_camera_component),
		(uint32_t)sizeof(rg_light_component),	  (uint32_t)sizeof(rg_renderable_component),
		(uint32_t)sizeof(rg_motion_component),	  (uint32_t)sizeof(rg_collider_component),
		(uint32_t)sizeof(rg_body_component),	  (uint32_t)sizeof(rg_identity_component)
	};
	rg_scene *scene;
	uint32_t max_components;
	uint32_t i;

	if (!out_scene) {
		return false;
	}
	*out_scene = NULL;

	if (!config || config->max_entities == 0) {
		return false;
	}

	max_components = config->max_components;
	if (max_components == 0 || max_components > RG_SCENE_MAX_COMPONENTS) {
		max_components = RG_SCENE_MAX_COMPONENTS;
	}

	scene = (rg_scene *)rg_calloc(1, sizeof *scene);
	if (!scene) {
		return false;
	}

	scene->max_entities = config->max_entities;
	scene->deferred_capacity = config->deferred_capacity;
	scene->chain_pass = 1;

	if (!rg_arena_create(&scene->arena,
			     scene_buffer_bytes(config->max_entities, max_components,
						config->deferred_capacity),
			     "scene")) {
		rg_free(scene);
		return false;
	}

	scene->generations = (uint32_t *)rg_arena_alloc_zero(
		&scene->arena, (size_t)config->max_entities * sizeof(uint32_t), RG_ARENA_DEFAULT_ALIGN);
	scene->live_slots = (unsigned char *)rg_arena_alloc_zero(
		&scene->arena, config->max_entities, RG_ARENA_DEFAULT_ALIGN);
	scene->free_slots = (uint32_t *)rg_arena_alloc(
		&scene->arena, (size_t)config->max_entities * sizeof(uint32_t), RG_ARENA_DEFAULT_ALIGN);
	scene->chain_stack = (uint32_t *)rg_arena_alloc(
		&scene->arena, (size_t)config->max_entities * sizeof(uint32_t), RG_ARENA_DEFAULT_ALIGN);
	scene->chain_stamp = (uint32_t *)rg_arena_alloc_zero(
		&scene->arena, (size_t)config->max_entities * sizeof(uint32_t), RG_ARENA_DEFAULT_ALIGN);

	scene->deferred_queued = (unsigned char *)rg_arena_alloc_zero(
		&scene->arena, config->max_entities, RG_ARENA_DEFAULT_ALIGN);
	if (config->deferred_capacity > 0) {
		scene->deferred = (rg_entity *)rg_arena_alloc(
			&scene->arena, (size_t)config->deferred_capacity * sizeof(rg_entity),
			RG_ARENA_DEFAULT_ALIGN);
	}

	if (!scene->generations || !scene->live_slots || !scene->free_slots || !scene->chain_stack ||
	    !scene->chain_stamp || !scene->deferred_queued ||
	    (config->deferred_capacity > 0 && !scene->deferred)) {
		rg_scene_free(scene);
		return false;
	}

	for (i = 0; i < RG_BUILTIN_COUNT; i++) {
		rg_component_type type = rg_scene_register(scene, builtin_names[i], builtin_strides[i],
							   config->max_entities);

		if (type == RG_SCENE_INVALID_COMPONENT) {
			rg_scene_free(scene);
			return false;
		}
		scene->builtin[i] = type;
	}

	*out_scene = scene;
	return true;
}

void rg_scene_free(rg_scene *scene)
{
	if (!scene) {
		return;
	}

	rg_arena_release(&scene->arena);
	rg_free(scene);
}

void rg_scene_clear(rg_scene *scene)
{
	uint32_t i;

	if (!scene) {
		return;
	}

	for (i = 0; i < scene->store_count; i++) {
		rg_store *store = &scene->stores[i];

		store->count = 0;
		memset(store->sparse, 0xff, (size_t)scene->max_entities * sizeof(uint32_t));
	}

	/* Generations are never reset: a handle taken before the clear must stay dead
	   even though its slot is handed out again. Wrapping is fine because the
	   comparison is on the whole 64-bit handle. */
	for (i = 0; i < scene->slot_count; i++) {
		scene->generations[i]++;
	}
	memset(scene->live_slots, 0, scene->max_entities);
	memset(scene->chain_stamp, 0, (size_t)scene->max_entities * sizeof(uint32_t));
	memset(scene->deferred_queued, 0, scene->max_entities);

	scene->slot_count = 0;
	scene->live = 0;
	scene->free_count = 0;
	scene->deferred_count = 0;
	scene->chain_pass = 1;
}

uint32_t rg_scene_entity_count(const rg_scene *scene)
{
	return scene ? scene->slot_count : 0;
}

uint32_t rg_scene_live_count(const rg_scene *scene)
{
	return scene ? scene->live : 0;
}

/* --- components ------------------------------------------------------------- */

rg_component_type rg_scene_register(rg_scene *scene, const char *name, uint32_t stride,
				    uint32_t capacity)
{
	rg_store *store;
	rg_component_type type;

	if (!scene || scene->store_count >= RG_SCENE_MAX_COMPONENTS) {
		return RG_SCENE_INVALID_COMPONENT;
	}

	type = scene->store_count;
	store = &scene->stores[type];

	if (!store_reserve(scene, store, name, stride, capacity)) {
		/* Start-up only, so a message here is read once and means the arena
		   budget or one of the arguments is wrong. */
		fprintf(stderr, "rg_scene: cannot register component '%s' (stride %u, capacity %u)\n",
			name ? name : "", stride, capacity);
		return RG_SCENE_INVALID_COMPONENT;
	}

	scene->store_count = type + 1u;

	return type;
}

rg_entity rg_scene_spawn(rg_scene *scene)
{
	uint32_t slot;

	if (!scene) {
		return RG_ENTITY_NONE;
	}

	if (scene->free_count > 0) {
		slot = scene->free_slots[--scene->free_count];
	} else if (scene->slot_count < scene->max_entities) {
		slot = scene->slot_count++;
		scene->generations[slot] = 1;
	} else {
		return RG_ENTITY_NONE;
	}

	scene->live_slots[slot] = 1;
	scene->deferred_queued[slot] = 0;
	scene->live++;

	return ((rg_entity)scene->generations[slot] << 32) | (rg_entity)(slot + 1u);
}

void rg_scene_destroy(rg_scene *scene, rg_entity entity)
{
	uint32_t slot;
	uint32_t i;

	if (!rg_scene_alive(scene, entity)) {
		return;
	}

	slot = entity_slot(entity);
	for (i = 0; i < scene->store_count; i++) {
		store_remove_slot(&scene->stores[i], slot);
	}

	scene->live_slots[slot] = 0;
	scene->deferred_queued[slot] = 0;
	scene->live--;

	/* Bumping the generation is what kills stale handles. Skipping zero keeps a
	   zeroed handle from ever matching a recycled slot. */
	scene->generations[slot]++;
	if (scene->generations[slot] == 0) {
		scene->generations[slot] = 1;
	}

	scene->free_slots[scene->free_count++] = slot;
}

void rg_scene_destroy_deferred(rg_scene *scene, rg_entity entity)
{
	uint32_t slot;

	if (!rg_scene_alive(scene, entity)) {
		return;
	}

	slot = entity_slot(entity);
	if (scene->deferred_capacity == 0) {
		rg_scene_destroy(scene, entity);
		return;
	}

	if (scene->deferred_queued[slot]) {
		return;
	}

	if (scene->deferred_count == scene->deferred_capacity) {
		/* The queue is the caller's budget to size; leaking an entity would be
		   worse than destroying one batch early. */
		fprintf(stderr, "rg_scene: deferred queue full, destroying entity immediately\n");
		rg_scene_destroy(scene, entity);
		return;
	}

	scene->deferred[scene->deferred_count++] = entity;
	scene->deferred_queued[slot] = 1;
}

void rg_scene_flush_destroys(rg_scene *scene)
{
	uint32_t i;

	if (!scene) {
		return;
	}

	/* Destroying can recycle a slot and queue it again next frame, so the queue
	   is consumed in order against its own length, not the live count. */
	for (i = 0; i < scene->deferred_count; i++) {
		rg_scene_destroy(scene, scene->deferred[i]);
	}
	scene->deferred_count = 0;
}

void *rg_scene_add(rg_scene *scene, rg_entity entity, rg_component_type type)
{
	rg_store *store;
	uint32_t slot;
	uint32_t dense;
	void *element;

	if (!rg_scene_alive(scene, entity)) {
		return NULL;
	}

	store = store_at(scene, type);
	if (!store) {
		return NULL;
	}

	slot = entity_slot(entity);
	dense = store->sparse[slot];
	if (dense != RG_SCENE_SPARSE_NONE) {
		return store_element(store, dense);
	}

	if (store->count == store->capacity) {
		return NULL;
	}

	dense = store->count++;
	store->entities[dense] = entity;
	store->sparse[slot] = dense;

	element = store_element(store, dense);
	/* A fresh component starts zeroed so a system that reads before writing sees
	   a defined value rather than whatever the arena held. */
	memset(element, 0, store->stride);

	return element;
}

void *rg_scene_get(rg_scene *scene, rg_entity entity, rg_component_type type)
{
	rg_store *store;
	uint32_t dense;

	if (!rg_scene_alive(scene, entity)) {
		return NULL;
	}

	store = store_at(scene, type);
	if (!store) {
		return NULL;
	}

	dense = store->sparse[entity_slot(entity)];
	if (dense == RG_SCENE_SPARSE_NONE) {
		return NULL;
	}

	return store_element(store, dense);
}

const void *rg_scene_get_const(const rg_scene *scene, rg_entity entity, rg_component_type type)
{
	const rg_store *store;
	uint32_t dense;

	if (!rg_scene_alive(scene, entity)) {
		return NULL;
	}

	store = store_at_const(scene, type);
	if (!store) {
		return NULL;
	}

	dense = store->sparse[entity_slot(entity)];
	if (dense == RG_SCENE_SPARSE_NONE) {
		return NULL;
	}

	return store->data + (size_t)dense * store->stride;
}

bool rg_scene_has(const rg_scene *scene, rg_entity entity, rg_component_type type)
{
	return rg_scene_get_const(scene, entity, type) != NULL;
}

void rg_scene_remove(rg_scene *scene, rg_entity entity, rg_component_type type)
{
	rg_store *store;

	if (!rg_scene_alive(scene, entity)) {
		return;
	}

	store = store_at(scene, type);
	if (!store) {
		return;
	}

	store_remove_slot(store, entity_slot(entity));
}

uint32_t rg_scene_count(const rg_scene *scene, rg_component_type type)
{
	const rg_store *store = store_at_const(scene, type);

	return store ? store->count : 0;
}

rg_component_view rg_scene_view(rg_scene *scene, rg_component_type type)
{
	rg_component_view view = { NULL, NULL, 0, 0, RG_SCENE_INVALID_COMPONENT };
	rg_store *store = store_at(scene, type);

	if (!store) {
		return view;
	}

	view.entities = store->entities;
	view.data = store->data;
	view.count = store->count;
	view.stride = store->stride;
	view.type = type;

	return view;
}

/* --- hierarchy -------------------------------------------------------------- */

/* Resolves one entity's chain. The walk ascends to a root or an already
   resolved ancestor and then applies world = parent.world * local downwards, so
   every link is touched once per pass. */
static void scene_resolve_chain(rg_scene *scene, uint32_t start)
{
	rg_store *store = &scene->stores[scene->builtin[RG_BUILTIN_TRANSFORM]];
	rg_transform_component *values = (rg_transform_component *)store->data;
	uint32_t depth = 0;
	uint32_t index = start;
	bool closed = false;

	for (;;) {
		rg_transform_component *component = &values[index];
		uint32_t parent;

		scene->chain_stack[depth++] = index;
		scene->chain_stamp[index] = scene->chain_pass;

		if (component->parent == RG_ENTITY_NONE || !rg_scene_alive(scene, component->parent)) {
			break;
		}

		parent = store_find(store, entity_slot(component->parent));
		if (parent == RG_SCENE_SPARSE_NONE || !values[parent].dirty) {
			/* No transform above this entity, or that ancestor is already
			   resolved: its world transform is current. */
			break;
		}

		if (scene->chain_stamp[parent] == scene->chain_pass) {
			closed = true;
			break;
		}

		index = parent;
	}

	if (closed) {
		/* A cycle would never settle. Cut the link where the chain closes so the
		   next pass resolves that entity as a root instead of spinning. */
		rg_transform_component *top = &values[scene->chain_stack[depth - 1u]];

		fprintf(stderr, "rg_scene: transform cycle broken above entity %llu\n",
			(unsigned long long)store->entities[scene->chain_stack[depth - 1u]]);
		top->parent = RG_ENTITY_NONE;
	}

	while (depth > 0) {
		uint32_t dense = scene->chain_stack[--depth];
		rg_transform_component *component = &values[dense];
		uint32_t parent = RG_SCENE_SPARSE_NONE;

		if (component->parent != RG_ENTITY_NONE && rg_scene_alive(scene, component->parent)) {
			parent = store_find(store, entity_slot(component->parent));
		}

		if (parent != RG_SCENE_SPARSE_NONE) {
			component->world = rg_transform_mul(values[parent].world, component->local);
		} else {
			component->world = component->local;
		}
		component->dirty = 0;
	}
}

void rg_scene_update_hierarchy(rg_scene *scene)
{
	rg_store *store;
	rg_transform_component *values;
	uint32_t i;

	if (!scene || scene->builtin[RG_BUILTIN_TRANSFORM] == RG_SCENE_INVALID_COMPONENT) {
		return;
	}

	store = &scene->stores[scene->builtin[RG_BUILTIN_TRANSFORM]];
	values = (rg_transform_component *)store->data;

	if (store->count == 0) {
		return;
	}

	scene->chain_pass++;
	if (scene->chain_pass == 0) {
		memset(scene->chain_stamp, 0, (size_t)scene->max_entities * sizeof(uint32_t));
		scene->chain_pass = 1;
	}

	for (i = 0; i < store->count; i++) {
		values[i].dirty = 1;
	}

	for (i = 0; i < store->count; i++) {
		if (values[i].dirty) {
			scene_resolve_chain(scene, i);
		}
	}
}

rg_entity rg_scene_find(const rg_scene *scene, const char *name)
{
	const rg_store *store;
	const rg_identity_component *identities;
	uint32_t i;

	if (!scene || !name) {
		return RG_ENTITY_NONE;
	}

	store = store_at_const(scene, scene->builtin[RG_BUILTIN_IDENTITY]);
	if (!store) {
		return RG_ENTITY_NONE;
	}

	identities = (const rg_identity_component *)store->data;
	for (i = 0; i < store->count; i++) {
		if (identities[i].name && strcmp(identities[i].name, name) == 0) {
			return store->entities[i];
		}
	}

	return RG_ENTITY_NONE;
}

/* --- built-in type ids ------------------------------------------------------ */

static rg_component_type builtin_type(const rg_scene *scene, uint32_t which)
{
	return scene ? scene->builtin[which] : RG_SCENE_INVALID_COMPONENT;
}

rg_component_type rg_scene_transform_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_TRANSFORM);
}

rg_component_type rg_scene_camera_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_CAMERA);
}

rg_component_type rg_scene_light_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_LIGHT);
}

rg_component_type rg_scene_renderable_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_RENDERABLE);
}

rg_component_type rg_scene_motion_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_MOTION);
}

rg_component_type rg_scene_collider_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_COLLIDER);
}

rg_component_type rg_scene_body_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_BODY);
}

rg_component_type rg_scene_identity_type(const rg_scene *scene)
{
	return builtin_type(scene, RG_BUILTIN_IDENTITY);
}
