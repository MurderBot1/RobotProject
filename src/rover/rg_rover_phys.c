#include "rover/rg_rover_phys.h"

#include <string.h>

#include "math/rg_math.h"

static bool finite_vec3(rg_vec3 v)
{
	return rg_isfinite_f(v.x) && rg_isfinite_f(v.y) && rg_isfinite_f(v.z);
}

static bool bridge_raycast(void *user, rg_vec3 origin, rg_vec3 direction, float max_distance,
			   rg_rover_hit *out)
{
	rg_rover_phys *bridge = (rg_rover_phys *)user;
	rg_phys_hit hit;
	rg_ray ray;
	float length;

	if (!bridge || !bridge->world || !out || !(max_distance > 0.0f)) {
		return false;
	}
	if (!finite_vec3(origin) || !finite_vec3(direction)) {
		return false;
	}
	length = rg_v3_length(direction);
	if (!(length > 1e-6f) || !rg_isfinite_f(length)) {
		return false;
	}

	ray.origin = origin;
	ray.direction = rg_v3_scale(direction, 1.0f / length);
	memset(out, 0, sizeof(*out));

	if (!rg_phys_raycast(bridge->world, ray, max_distance, bridge->probe_mask, &hit) || !hit.hit) {
		return false;
	}
	if (!(hit.distance >= 0.0f) || !(hit.distance <= max_distance) || !finite_vec3(hit.point) ||
	    !finite_vec3(hit.normal)) {
		return false;
	}

	out->hit = true;
	out->distance = hit.distance;
	out->point = hit.point;
	out->normal = hit.normal;
	/* The model solves contact along the normal, so it has to face the ray's origin
	   even if a body's face winding gives it the other way. */
	if (rg_v3_dot(out->normal, ray.direction) > 0.0f) {
		out->normal = rg_v3_scale(out->normal, -1.0f);
	}
	out->ground = bridge->classify ? bridge->classify(bridge->classify_user, hit.point, out->normal)
				       : rg_rover_ground_default(hit.point, out->normal);
	return true;
}

bool rg_rover_phys_bind(rg_rover_phys *bridge, rg_phys_world *world, rg_vec3 position,
			rg_quat orientation)
{
	rg_phys_body_desc desc;

	if (!bridge) {
		return false;
	}
	memset(bridge, 0, sizeof(*bridge));
	if (!world) {
		return false;
	}

	desc.shape.kind = RG_SHAPE_BOX;
	desc.shape.radius = 0.0f;
	desc.shape.half_extents =
		rg_v3(RG_ROVER_PHYS_HALF_WIDTH, RG_ROVER_PHYS_HALF_HEIGHT, RG_ROVER_PHYS_HALF_LENGTH);
	desc.shape.height = 0.0f;
	desc.position = rg_v3_add(position, rg_quat_rotate_vec3(orientation,
							      rg_v3(0.0f, RG_ROVER_PHYS_CENTER_Y, 0.0f)));
	desc.rotation = orientation;
	desc.velocity = rg_v3(0.0f, 0.0f, 0.0f);
	desc.mass = 0.0f;
	desc.friction = 0.9f;
	desc.restitution = 0.0f;
	desc.linear_damping = 0.0f;
	desc.use_gravity = false;
	desc.kinematic = true;
	desc.layer = RG_ROVER_PHYS_LAYER_CHASSIS;
	desc.collides_with = 0xffffffffu;

	bridge->body = rg_phys_add(world, &desc);
	if (bridge->body == RG_BODY_NONE) {
		memset(bridge, 0, sizeof(*bridge));
		return false;
	}

	bridge->world = world;
	bridge->probe_mask = 0xffffffffu & ~RG_ROVER_PHYS_LAYER_CHASSIS;
	bridge->query.user = bridge;
	bridge->query.raycast = bridge_raycast;
	return true;
}

void rg_rover_phys_unbind(rg_rover_phys *bridge)
{
	if (!bridge || !bridge->world) {
		return;
	}
	rg_phys_remove(bridge->world, bridge->body);
	memset(bridge, 0, sizeof(*bridge));
}

void rg_rover_phys_sync(rg_rover_phys *bridge, const rg_rover *rover)
{
	rg_vec3 centre;
	rg_vec3 velocity;

	if (!bridge || !bridge->world || !rover || bridge->body == RG_BODY_NONE) {
		return;
	}
	if (!finite_vec3(rover->position) || !finite_vec3(rover->velocity)) {
		return;
	}

	centre = rg_v3_add(rover->position,
			   rg_quat_rotate_vec3(rover->orientation,
					       rg_v3(0.0f, RG_ROVER_PHYS_CENTER_Y, 0.0f)));
	rg_phys_teleport(bridge->world, bridge->body, centre, rover->orientation);

	/* A kinematic body's velocity is what other bodies are pushed by, so it has to
	   be the rover's real one, not a derived step. The model keeps it in world space. */
	velocity = rover->velocity;
	if (!finite_vec3(velocity)) {
		velocity = rg_v3(0.0f, 0.0f, 0.0f);
	}
	rg_phys_set_velocity(bridge->world, bridge->body, velocity);
}

void rg_rover_phys_set_probe_mask(rg_rover_phys *bridge, uint32_t mask)
{
	if (bridge) {
		bridge->probe_mask = mask;
	}
}

void rg_rover_phys_set_classifier(rg_rover_phys *bridge,
				  rg_rover_ground (*classify)(void *user, rg_vec3 point,
							      rg_vec3 normal),
				  void *user)
{
	if (bridge) {
		bridge->classify = classify;
		bridge->classify_user = user;
	}
}
