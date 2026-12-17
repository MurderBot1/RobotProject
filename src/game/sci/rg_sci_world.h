#ifndef RG_SCI_WORLD_H
#define RG_SCI_WORLD_H

/* The squad in the world: where each scientist is, what they are doing, whether
 * they are hurt or dead, and the queries the robot, the aliens and the mission
 * tracker make of them.
 *
 * Contract
 *  - Fixed pool. Everything is allocated at create (bodies, animation state, route
 *    progress) and nothing allocates afterwards, per the no-per-frame-allocation
 *    rule.
 *  - The world is the single source of truth for a person's transform, health and
 *    animation mode. The robot's HUD, the aliens' attack logic and the renderer all
 *    read this record; nothing duplicates it.
 *  - Round-tripping the roster produces the same trajectories from the same seed:
 *    routes are a function of the roster, not of a separate RNG stream.
 *  - Deaths are recorded, not deleted: a dead scientist remains in the world as a
 *    body on the ground so the mission can count them and the renderer can draw
 *    them.
 *
 * Threading: update runs on the main thread inside the fixed tick. The pose/skin
 * extraction may be read by the render path on the main thread; no other thread.
 *
 * Allocation: the arena passed to create.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"
#include "rg_mem.h"
#include "rg_sci_anim.h"
#include "rg_sci_humanoid.h"
#include "rg_sci_identity.h"
#include "rg_skeleton.h"

#define RG_SCI_MAX_WAYPOINTS 24
#define RG_SCI_MAX_STATIONS 12
#define RG_SCI_STATION_NONE 0xffffffffu

typedef struct {
	rg_vec3 position;
	float radius;
	char name[24];
} rg_sci_station;

typedef struct {
	rg_sci_station stations[RG_SCI_MAX_STATIONS];
	uint32_t station_count;
	rg_vec3 route[RG_SCI_MAX_WAYPOINTS];
	float route_dwell[RG_SCI_MAX_WAYPOINTS]; /* seconds to stand at each waypoint */
	uint32_t route_count;
	uint32_t person_count;
	uint32_t mission_seed;
	/* Terrain under the squad; also the ground the feet are planted on. */
	float (*height)(void *user, float x, float z);
	void *height_user;
	float walk_speed;
	float run_speed;
	float awareness_radius; /* how far away a threat starts to matter */
	float interaction_radius; /* how close the robot must be to help */
	rg_vec3 spawn_center;
	float spawn_radius;
} rg_sci_world_config;

/* What the world needs to know about the rest of the game each tick. */
typedef struct {
	rg_vec3 robot_position;
	/* Nearest hostile, for the flee/flinch decision. `threat` false means clear. */
	bool threat;
	rg_vec3 threat_position;
	float threat_radius;
	/* Where the robot wants the squad to go, if the mission says so. */
	bool rally;
	rg_vec3 rally_point;
} rg_sci_world_input;

/* Per-person readout for the renderer and the HUD. */
typedef struct {
	bool visible;
	bool alive;
	float health;
	uint32_t mode;
	rg_vec3 position;
	float yaw;
	const char *name;
	const char *role_name;
	const char *speciality;
	const rg_sci_humanoid *body;
	/* Skinning matrices for the current pose, ready for rg_skin_deform. */
	const rg_mat4 *skin;
	rg_pose pose;
} rg_sci_draw_state;

typedef struct rg_sci_world rg_sci_world;

bool rg_sci_world_create(rg_sci_world **out_world, const rg_sci_world_config *config,
			 rg_arena *arena);
void rg_sci_world_update(rg_sci_world *world, const rg_sci_world_input *input, float dt);

uint32_t rg_sci_world_count(const rg_sci_world *world);
uint32_t rg_sci_world_alive_count(const rg_sci_world *world);
const rg_sci_draw_state *rg_sci_world_draw(const rg_sci_world *world, uint32_t index);
const rg_sci_roster *rg_sci_world_roster(const rg_sci_world *world);

/* --- interaction --- */
/* Applies damage and returns the person's remaining health. A lethal hit moves
 * them into the death state and records the death; further damage is ignored. */
float rg_sci_world_damage(rg_sci_world *world, uint32_t index, float amount, rg_vec3 from);
/* Index of the nearest living scientist within `max_distance`, or -1. */
int32_t rg_sci_world_nearest(const rg_sci_world *world, rg_vec3 point, float max_distance);
/* Ray against the person capsules; nearest hit. Returns false when nothing is hit. */
bool rg_sci_world_raycast(const rg_sci_world *world, rg_ray ray, float max_distance,
			  uint32_t *out_index, float *out_t);
/* Number of living scientists inside a sphere, and the nearest one's index. */
uint32_t rg_sci_world_in_radius(const rg_sci_world *world, rg_vec3 center, float radius,
				int32_t *out_nearest);

/* Re-evaluates this person's pose from their animation state into their draw
 * record. Called by the render path once per visible person per frame; no
 * allocation. */
void rg_sci_world_evaluate_pose(rg_sci_world *world, uint32_t index);

/* Total people lost so far, and the last recorded death. */
uint32_t rg_sci_world_deaths(const rg_sci_world *world);
bool rg_sci_world_last_death(const rg_sci_world *world, uint32_t *out_index, rg_vec3 *out_position);

#endif
