#ifndef RG_ROVER_PHYS_H
#define RG_ROVER_PHYS_H

/* Binds the rover's device-free world seam to the game's one physics world.
 *
 * The model (`rg_rover.h`) talks to the world only through `rg_rover_world`, a
 * raycast callback. This file is the thing that supplies it in the game: every
 * wheel probe, belly probe and camera occlusion ray becomes an `rg_phys_raycast`
 * against the same `rg_phys_world` the drones, the robot and the scientists live
 * in, so a drone aiming at a rover hits the rover's actual body rather than a
 * separate copy of it.
 *
 * The rover still owns its own integration and contact solve: the body registered
 * here is kinematic, a box that follows the model's pose and carries its velocity,
 * so other bodies collide with the rover and can push it through impulses without
 * two solvers fighting over the same mass.
 *
 * No allocation, no device, no window; the whole binding is testable headless.
 */

#include <stdbool.h>
#include <stdint.h>

#include "math/rg_math.h"
#include "phys/rg_phys.h"
#include "rover/rg_rover.h"

/* Layer bit the rover's chassis body occupies, so probes can skip it and weapons
   can aim at it by name instead of by magic number. */
#define RG_ROVER_PHYS_LAYER_CHASSIS (1u << 6)

/* Chassis box, in body space: it spans the wheels' footprint and the belly. */
#define RG_ROVER_PHYS_HALF_WIDTH 1.15f
#define RG_ROVER_PHYS_HALF_HEIGHT 0.55f
#define RG_ROVER_PHYS_HALF_LENGTH 1.95f
#define RG_ROVER_PHYS_CENTER_Y 0.10f

typedef struct {
	rg_phys_world *world; /* borrowed, not owned */
	rg_body body;
	rg_rover_world query; /* pass this to rg_rover_step */
	uint32_t probe_mask;  /* layers the rover's own rays may hit */
	rg_rover_ground (*classify)(void *user, rg_vec3 point, rg_vec3 normal);
	void *classify_user;
} rg_rover_phys;

/* Registers the kinematic chassis body and fills `query`. Returns false and leaves
 * `bridge` zeroed if the world is missing or full. */
bool rg_rover_phys_bind(rg_rover_phys *bridge, rg_phys_world *world, rg_vec3 position,
			rg_quat orientation);

/* Removes the chassis body. Safe on an unbound bridge. */
void rg_rover_phys_unbind(rg_rover_phys *bridge);

/* Publishes the model's pose and velocity into the world. Call after every
 * rg_rover_step so the body other queries see matches where the rover actually is. */
void rg_rover_phys_sync(rg_rover_phys *bridge, const rg_rover *rover);

/* Which layers the rover's own probes may hit. Default is every layer but the
 * chassis, so a wheel never lands on the body that carries it. */
void rg_rover_phys_set_probe_mask(rg_rover_phys *bridge, uint32_t mask);

/* Surface classification for the tyre model. Default is rg_rover_ground_default. */
void rg_rover_phys_set_classifier(rg_rover_phys *bridge,
				  rg_rover_ground (*classify)(void *user, rg_vec3 point,
							      rg_vec3 normal),
				  void *user);

#endif
