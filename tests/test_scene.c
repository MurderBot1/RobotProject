#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_scene.h"
#include "tests.h"

typedef struct {
	rg_vec3 position;
	float radius;
} test_orb;

static rg_scene *make_scene(uint32_t max_entities)
{
	rg_scene_config config;
	rg_scene *scene = NULL;

	memset(&config, 0, sizeof config);
	config.max_entities = max_entities;
	config.max_components = RG_SCENE_MAX_COMPONENTS;
	config.deferred_capacity = 16;

	RG_CHECK(rg_scene_create(&scene, &config));
	return scene;
}

static bool near_f(float actual, float expected)
{
	return fabsf(actual - expected) < 1e-4f;
}

RG_TEST(test_scene_spawn_destroy)
{
	rg_scene *scene = make_scene(64);
	rg_entity first;
	rg_entity second;
	rg_entity third;
	rg_entity recycled;
	rg_entity stale;
	uint32_t i;

	if (!scene) {
		return;
	}

	RG_CHECK(!rg_scene_alive(scene, RG_ENTITY_NONE));
	RG_CHECK_INT(rg_scene_live_count(scene), 0);

	first = rg_scene_spawn(scene);
	second = rg_scene_spawn(scene);
	third = rg_scene_spawn(scene);

	RG_CHECK(first != RG_ENTITY_NONE);
	RG_CHECK(second != RG_ENTITY_NONE);
	RG_CHECK(third != RG_ENTITY_NONE);
	RG_CHECK(first != second && second != third && first != third);
	RG_CHECK_INT(rg_scene_live_count(scene), 3);
	RG_CHECK_INT(rg_scene_entity_count(scene), 3);

	RG_CHECK(rg_scene_alive(scene, first));
	RG_CHECK(rg_scene_alive(scene, second));
	RG_CHECK(rg_scene_alive(scene, third));

	stale = second;
	rg_scene_destroy(scene, second);

	RG_CHECK(!rg_scene_alive(scene, stale));
	RG_CHECK_INT(rg_scene_live_count(scene), 2);
	RG_CHECK(rg_scene_alive(scene, first));
	RG_CHECK(rg_scene_alive(scene, third));

	/* Destroying twice must be a no-op, not a double free of the slot. */
	rg_scene_destroy(scene, stale);
	RG_CHECK_INT(rg_scene_live_count(scene), 2);

	recycled = rg_scene_spawn(scene);
	RG_CHECK(recycled != RG_ENTITY_NONE);
	/* The slot is reused with a new generation, so the old handle stays dead. */
	RG_CHECK_INT((uint32_t)recycled, (uint32_t)stale);
	RG_CHECK(recycled != stale);
	RG_CHECK(!rg_scene_alive(scene, stale));
	RG_CHECK(rg_scene_alive(scene, recycled));
	RG_CHECK_INT(rg_scene_live_count(scene), 3);

	/* Exhaustion is reported, not asserted on. */
	for (i = rg_scene_live_count(scene); i < 64; i++) {
		RG_CHECK(rg_scene_spawn(scene) != RG_ENTITY_NONE);
	}
	RG_CHECK_INT(rg_scene_live_count(scene), 64);
	RG_CHECK(rg_scene_spawn(scene) == RG_ENTITY_NONE);

	rg_scene_clear(scene);
	RG_CHECK_INT(rg_scene_live_count(scene), 0);
	RG_CHECK_INT(rg_scene_entity_count(scene), 0);
	RG_CHECK(!rg_scene_alive(scene, first));

	rg_scene_free(scene);
	rg_scene_free(NULL);
}

RG_TEST(test_scene_components)
{
	rg_scene *scene = make_scene(64);
	rg_component_type transform_type;
	rg_component_type orb_type;
	rg_component_type small_type;
	rg_entity a;
	rg_entity b;
	rg_entity c;
	rg_entity crowded[5];
	rg_transform_component *transform;
	test_orb *orb;
	test_orb *again;
	test_orb *moved;
	rg_component_view view;
	rg_identity_component *identity;
	uint32_t i;

	if (!scene) {
		return;
	}

	transform_type = rg_scene_transform_type(scene);
	RG_CHECK(transform_type != RG_SCENE_INVALID_COMPONENT);
	RG_CHECK_INT(rg_scene_camera_type(scene), transform_type + 1u);
	RG_CHECK_INT(rg_scene_identity_type(scene) - transform_type, 7);

	orb_type = rg_scene_register(scene, "orb", (uint32_t)sizeof(test_orb), 16);
	RG_CHECK(orb_type != RG_SCENE_INVALID_COMPONENT);

	a = rg_scene_spawn(scene);
	b = rg_scene_spawn(scene);

	RG_CHECK(!rg_scene_has(scene, a, transform_type));
	transform = (rg_transform_component *)rg_scene_add(scene, a, transform_type);
	RG_CHECK(transform != NULL);
	RG_CHECK(rg_scene_has(scene, a, transform_type));

	transform->local.position = rg_v3(1.0f, 2.0f, 3.0f);
	RG_CHECK(rg_scene_get(scene, a, transform_type) == transform);

	/* Adding twice hands back the component already there, not a fresh one. */
	again = (test_orb *)rg_scene_add(scene, a, orb_type);
	RG_CHECK(again != NULL);
	again->position = rg_v3(4.0f, 5.0f, 6.0f);
	again->radius = 2.5f;
	RG_CHECK(rg_scene_add(scene, a, orb_type) == again);
	orb = (test_orb *)rg_scene_get(scene, a, orb_type);
	RG_CHECK(orb == again);
	RG_CHECK(near_f(orb->radius, 2.5f));
	RG_CHECK(near_f(orb->position.x, 4.0f));
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 1);

	/* A fresh component is zeroed. */
	RG_CHECK(rg_scene_add(scene, b, orb_type) != NULL);
	orb = (test_orb *)rg_scene_get(scene, b, orb_type);
	RG_CHECK(near_f(orb->radius, 0.0f));

	/* Stale and empty handles are rejected by every accessor. */
	RG_CHECK(rg_scene_add(scene, RG_ENTITY_NONE, orb_type) == NULL);
	RG_CHECK(rg_scene_get(scene, RG_ENTITY_NONE, orb_type) == NULL);
	RG_CHECK(rg_scene_get_const(scene, RG_ENTITY_NONE, orb_type) == NULL);
	RG_CHECK(!rg_scene_has(scene, RG_ENTITY_NONE, orb_type));
	RG_CHECK(rg_scene_get(scene, a, RG_SCENE_INVALID_COMPONENT) == NULL);

	/* The view walks the dense arrays the getters index into. */
	view = rg_scene_view(scene, orb_type);
	RG_CHECK_INT(view.count, 2);
	RG_CHECK_INT(view.stride, (uint32_t)sizeof(test_orb));
	RG_CHECK_INT(view.type, orb_type);
	RG_CHECK(view.entities[0] == a);
	RG_CHECK(view.entities[1] == b);
	RG_CHECK((void *)view.data == rg_scene_get(scene, a, orb_type));
	RG_CHECK((void *)(view.data + view.stride) == rg_scene_get(scene, b, orb_type));

	/* Removal swaps the tail into the hole and keeps the view contiguous. */
	((test_orb *)rg_scene_get(scene, a, orb_type))->radius = 9.0f;
	((test_orb *)rg_scene_get(scene, b, orb_type))->radius = 1.0f;
	rg_scene_remove(scene, a, orb_type);
	RG_CHECK(!rg_scene_has(scene, a, orb_type));
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 1);
	moved = (test_orb *)rg_scene_get(scene, b, orb_type);
	RG_CHECK(near_f(moved->radius, 1.0f));
	view = rg_scene_view(scene, orb_type);
	RG_CHECK_INT(view.count, 1);
	RG_CHECK(view.entities[0] == b);
	RG_CHECK((void *)view.data == (void *)moved);

	rg_scene_remove(scene, a, orb_type);
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 1);

	/* A store that fills returns NULL instead of growing. */
	small_type = rg_scene_register(scene, "small", (uint32_t)sizeof(float), 4);
	RG_CHECK(small_type != RG_SCENE_INVALID_COMPONENT);
	for (i = 0; i < 5; i++) {
		crowded[i] = rg_scene_spawn(scene);
	}
	for (i = 0; i < 4; i++) {
		RG_CHECK(rg_scene_add(scene, crowded[i], small_type) != NULL);
	}
	RG_CHECK(rg_scene_add(scene, crowded[4], small_type) == NULL);
	RG_CHECK_INT(rg_scene_count(scene, small_type), 4);

	/* Name lookup goes through the identity store. */
	c = crowded[4];
	identity = (rg_identity_component *)rg_scene_add(scene, c, rg_scene_identity_type(scene));
	RG_CHECK(identity != NULL);
	identity->name = "player";
	identity->tag = 7;
	RG_CHECK(rg_scene_find(scene, "player") == c);
	RG_CHECK(rg_scene_find(scene, "robot") == RG_ENTITY_NONE);

	rg_scene_free(scene);
}

RG_TEST(test_scene_hierarchy)
{
	rg_scene *scene = make_scene(64);
	rg_component_type transform_type;
	rg_entity parent;
	rg_entity child;
	rg_entity grandchild;
	rg_entity orphan;
	rg_entity loop_a;
	rg_entity loop_b;
	rg_transform_component *component;
	rg_component_view view;
	uint32_t i;

	if (!scene) {
		return;
	}

	transform_type = rg_scene_transform_type(scene);
	parent = rg_scene_spawn(scene);
	child = rg_scene_spawn(scene);
	grandchild = rg_scene_spawn(scene);

	component = (rg_transform_component *)rg_scene_add(scene, parent, transform_type);
	component->local.position = rg_v3(10.0f, 0.0f, 0.0f);
	component->local.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), RG_HALF_PI);
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = RG_ENTITY_NONE;

	component = (rg_transform_component *)rg_scene_add(scene, child, transform_type);
	component->local.position = rg_v3(0.0f, 0.0f, -5.0f);
	component->local.rotation = rg_quat_identity();
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = parent;

	component = (rg_transform_component *)rg_scene_add(scene, grandchild, transform_type);
	component->local.position = rg_v3(0.0f, 2.0f, 0.0f);
	component->local.rotation = rg_quat_identity();
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = child;

	rg_scene_update_hierarchy(scene);

	/* A quarter turn about +Y maps local -Z onto world -X, so the child's five
	   metres behind the parent end up five metres to the left of it. */
	component = (rg_transform_component *)rg_scene_get(scene, parent, transform_type);
	RG_CHECK(near_f(component->world.position.x, 10.0f));
	RG_CHECK(near_f(component->world.position.y, 0.0f));
	RG_CHECK(near_f(component->world.position.z, 0.0f));

	component = (rg_transform_component *)rg_scene_get(scene, child, transform_type);
	RG_CHECK(near_f(component->world.position.x, 5.0f));
	RG_CHECK(near_f(component->world.position.y, 0.0f));
	RG_CHECK(near_f(component->world.position.z, 0.0f));
	RG_CHECK_INT(component->dirty, 0);

	component = (rg_transform_component *)rg_scene_get(scene, grandchild, transform_type);
	RG_CHECK(near_f(component->world.position.x, 5.0f));
	RG_CHECK(near_f(component->world.position.y, 2.0f));
	RG_CHECK(near_f(component->world.position.z, 0.0f));

	/* Moving the parent moves everything below it on the next pass. */
	component = (rg_transform_component *)rg_scene_get(scene, parent, transform_type);
	component->local.position = rg_v3(0.0f, 0.0f, 0.0f);
	rg_scene_update_hierarchy(scene);
	component = (rg_transform_component *)rg_scene_get(scene, child, transform_type);
	RG_CHECK(near_f(component->world.position.x, -5.0f));
	component = (rg_transform_component *)rg_scene_get(scene, grandchild, transform_type);
	RG_CHECK(near_f(component->world.position.x, -5.0f));
	RG_CHECK(near_f(component->world.position.y, 2.0f));

	/* A parent that has gone away leaves the child standing on its own. */
	orphan = rg_scene_spawn(scene);
	component = (rg_transform_component *)rg_scene_add(scene, orphan, transform_type);
	component->local.position = rg_v3(3.0f, 4.0f, 5.0f);
	component->local.rotation = rg_quat_identity();
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = child;
	rg_scene_destroy(scene, child);
	rg_scene_update_hierarchy(scene);
	component = (rg_transform_component *)rg_scene_get(scene, orphan, transform_type);
	RG_CHECK(near_f(component->world.position.x, 3.0f));
	RG_CHECK(near_f(component->world.position.y, 4.0f));

	/* A cycle has to terminate: the pass cuts one link and resolves both ends. */
	loop_a = rg_scene_spawn(scene);
	loop_b = rg_scene_spawn(scene);
	component = (rg_transform_component *)rg_scene_add(scene, loop_a, transform_type);
	component->local.position = rg_v3(1.0f, 0.0f, 0.0f);
	component->local.rotation = rg_quat_identity();
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = loop_b;
	component = (rg_transform_component *)rg_scene_add(scene, loop_b, transform_type);
	component->local.position = rg_v3(0.0f, 1.0f, 0.0f);
	component->local.rotation = rg_quat_identity();
	component->local.scale = rg_v3(1.0f, 1.0f, 1.0f);
	component->parent = loop_a;

	rg_scene_update_hierarchy(scene);

	{
		rg_transform_component *loop =
			(rg_transform_component *)rg_scene_get(scene, loop_a, transform_type);
		rg_transform_component *other =
			(rg_transform_component *)rg_scene_get(scene, loop_b, transform_type);

		RG_CHECK(rg_isfinite_f(loop->world.position.y));
		RG_CHECK(rg_isfinite_f(other->world.position.x));
		RG_CHECK(loop->parent == RG_ENTITY_NONE || other->parent == RG_ENTITY_NONE);
	}

	/* The cut is stable, so a second pass is a no-op rather than another break. */
	rg_scene_update_hierarchy(scene);
	view = rg_scene_view(scene, transform_type);
	for (i = 0; i < view.count; i++) {
		const rg_transform_component *each =
			(const rg_transform_component *)(view.data + (size_t)i * view.stride);

		RG_CHECK_INT(each->dirty, 0);
		RG_CHECK(rg_isfinite_f(each->world.position.x));
	}

	rg_scene_free(scene);
}

RG_TEST(test_scene_deferred)
{
	rg_scene *scene = make_scene(32);
	rg_component_type orb_type;
	rg_entity a;
	rg_entity b;
	rg_entity c;
	rg_entity spare;

	if (!scene) {
		return;
	}

	orb_type = rg_scene_register(scene, "orb", (uint32_t)sizeof(test_orb), 32);
	RG_CHECK(orb_type != RG_SCENE_INVALID_COMPONENT);

	a = rg_scene_spawn(scene);
	b = rg_scene_spawn(scene);
	c = rg_scene_spawn(scene);
	RG_CHECK(rg_scene_add(scene, a, orb_type) != NULL);
	RG_CHECK(rg_scene_add(scene, b, orb_type) != NULL);

	rg_scene_destroy_deferred(scene, a);
	/* Deferred means still alive and still iterable until the flush. */
	RG_CHECK(rg_scene_alive(scene, a));
	RG_CHECK_INT(rg_scene_live_count(scene), 3);
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 2);

	/* Queueing twice must not destroy twice. */
	rg_scene_destroy_deferred(scene, a);

	rg_scene_flush_destroys(scene);
	RG_CHECK(!rg_scene_alive(scene, a));
	RG_CHECK_INT(rg_scene_live_count(scene), 2);
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 1);
	RG_CHECK(rg_scene_alive(scene, b));
	RG_CHECK(rg_scene_alive(scene, c));

	/* An immediate destroy followed by a flush is safe too. */
	rg_scene_destroy(scene, b);
	rg_scene_flush_destroys(scene);
	RG_CHECK(!rg_scene_alive(scene, b));
	RG_CHECK_INT(rg_scene_live_count(scene), 1);

	/* A queued handle that dies before the flush is skipped, not mismatched onto
	   the slot's next occupant. */
	spare = rg_scene_spawn(scene);
	rg_scene_destroy_deferred(scene, spare);
	rg_scene_destroy(scene, spare);
	RG_CHECK(rg_scene_spawn(scene) != RG_ENTITY_NONE);
	rg_scene_flush_destroys(scene);
	RG_CHECK_INT(rg_scene_live_count(scene), 2);

	rg_scene_clear(scene);
	RG_CHECK_INT(rg_scene_live_count(scene), 0);
	RG_CHECK_INT(rg_scene_count(scene, orb_type), 0);

	rg_scene_free(scene);
}
