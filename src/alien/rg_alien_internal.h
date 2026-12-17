#ifndef RG_ALIEN_INTERNAL_H
#define RG_ALIEN_INTERNAL_H

/* Shared internals between the alien behaviour, population and event code.
 * Not part of the module's public contract: only src/alien includes this. */

#include "rg_alien.h"

#define ALIEN_NONE 0xFFFFFFFFu
#define ALIEN_MAX_EVENTS_PER_CREATURE 2u

/* Slot flags. */
enum {
	ALIEN_FLAG_ALIVE = 1u << 0,
	ALIEN_FLAG_CORPSE = 1u << 1,
	ALIEN_FLAG_MIGRATING = 1u << 2,
	ALIEN_FLAG_STRIKE_DONE = 1u << 3
};

typedef struct {
	rg_vec3 position;   /* feet on the ground */
	rg_vec3 velocity;   /* metres per second, planar plus vertical for flyers */
	float yaw;          /* radians, 0 faces -Z */
	float health;
	float max_health;
	float speed;        /* the individual's run speed */
	float state_time;   /* seconds in the current state */
	float memory;       /* seconds of last-known-position freshness left */
	float attack_timer;
	float phase_timer;  /* windup / recovery / stun countdown */
	float panic;        /* seconds of contagious panic left */
	float wander_timer;
	float wander_yaw;
	float home_x;
	float home_z;
	float vocal_cooldown;
	float death_timer;
	float vertical_speed;
	float footstep_accum;
	float last_hit_time;
	uint16_t planted;   /* bit per limb: foot on the ground this tick */
	uint8_t state;
	uint8_t previous_state;
	uint8_t species;
	uint8_t flags;
	uint8_t herd;
	uint8_t _pad[3];
	uint32_t target_id; /* stimulus id, ALIEN_NONE when none */
	rg_vec3 target_position;
	rg_vec3 threat_position; /* last hostile that caused flight */
	rg_alien_stimulus const *target;
	rg_alien_anim anim;
	uint32_t seed;
} alien_slot;

typedef struct {
	rg_vec3 *positions;    /* start-of-tick snapshot, capacity entries */
	uint32_t *entries;     /* slot indices, capacity entries */
	uint32_t *cell_start;  /* cells + 1 entries */
	uint32_t *cell_cursor; /* cells entries, build scratch */
	uint32_t cell_count;
	int32_t dim;
	float cell_size;
	float origin_x;
	float origin_z;
} alien_grid;

typedef struct {
	uint32_t index;
	uint8_t state;
	uint8_t previous;
} alien_event_slot;

struct rg_alien_population {
	rg_alien_population_desc desc;
	rg_alien_species_def const *species[RG_ALIEN_SPECIES_COUNT];

	rg_arena *arena;
	uint32_t capacity;
	uint32_t count;      /* slots handed out, alive plus corpses */
	uint32_t alive;
	uint32_t free_head;
	uint32_t *free_next;
	uint32_t spawn_counter;
	uint32_t herd_count[RG_ALIEN_SPECIES_COUNT];
	uint32_t tick;

	alien_slot *slots;
	rg_alien_genome *genomes;
	uint8_t *previous_state; /* last tick's state, for panic propagation */
	float spawn_weight[RG_ALIEN_SPECIES_COUNT]; /* cumulative species weights */

	alien_grid grid;
	rg_vec3 migration_target;

	/* Poses: budget-sized arena, plus a slot -> pose index map. */
	uint32_t pose_capacity;
	uint32_t posed;
	rg_alien_pose *poses;
	/* One skeleton per (species, morph variant): the mesh is shared, so the
	 * skeleton that skins to it is too, and rebuilding it for every posed
	 * creature was the pose budget's biggest cost. */
	rg_alien_skeleton *skeletons;
	uint8_t *skeleton_ready;
	uint32_t *pose_slots;
	int32_t *pose_index; /* per slot, -1 when not posed */

	/* Events, all preallocated at capacity. */
	rg_alien_attack *attacks;
	uint8_t *attack_valid;
	rg_alien_vocal_event *vocals;
	uint8_t *vocal_valid;
	rg_vec3 *footsteps;
	uint8_t *footstep_species;
	uint32_t footstep_count;

	rg_alien_stats stats;
	double tick_ms_total;
};

/* Grid lifecycle and queries (population.c). */
bool alien_grid_init(alien_grid *grid, rg_arena *arena, uint32_t capacity, float cell_size,
		     float world_extent);
void alien_grid_build(alien_grid *grid, const alien_slot *slots, uint32_t capacity);
uint32_t alien_grid_query(const alien_grid *grid, float x, float z, uint32_t max_results,
			  uint32_t *out_index);

/* Behaviour (rg_alien_behaviour.c). Called per creature from a job batch. */
typedef struct {
	rg_alien_population *population;
	const rg_alien_stimulus *stimuli;
	uint32_t stimulus_count;
	uint32_t batch_end;
	float dt;
	uint32_t tick;
	/* Events are written at the creature's own index and flagged, so batches
	 * never share a counter and the serial compaction stays deterministic. */
	rg_alien_attack *attacks;
	uint8_t *attack_valid;
	rg_alien_vocal_event *vocals;
	uint8_t *vocal_valid;
} alien_batch;

void alien_behaviour_tick(alien_batch *batch, uint32_t index);
void alien_behaviour_batch(void *data, uint32_t begin, uint32_t end);
float alien_slot_yaw_towards(rg_vec3 from, rg_vec3 to);
uint32_t alien_pick_species(const rg_alien_population *population, uint32_t draw);

#endif
