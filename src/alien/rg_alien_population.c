/* The population: one preallocated store, a neighbour grid, the job-parallel
 * tick, spawning and the pose budget.
 *
 * Capacity is fixed at create and nothing allocates afterwards: spawn hands back
 * a recycled slot, despawn pushes it on a free list, the grid reuses its bucket
 * arrays, and events are written at the creature's own index so no two batches
 * share a counter. That is the §11.5 guarantee that thousands of creatures tick
 * without a frame-time spike, made mechanical instead of aspirational.
 *
 * Tick shape:
 *   1. serial   - rebuild the neighbour grid from a start-of-tick snapshot;
 *   2. parallel - behaviour over index batches, each writing only its own slots;
 *   3. serial   - compact events in index order, spawn, retire corpses, statistics.
 * The serial parts are linear in capacity, so the parallel section is what scales
 * with the creature count.
 */

#include <math.h>
#include <string.h>

#include "rg_alien_internal.h"

#define ALIEN_GRID_CELL 7.0f
#define ALIEN_BATCH 128u
#define ALIEN_DEFAULT_HERDS 6u
#define ALIEN_RETIRE_SECONDS 9.0f

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

/* ------------------------------------------------------------------- grid -- */

bool alien_grid_init(alien_grid *grid, rg_arena *arena, uint32_t capacity, float cell_size,
		     float world_extent)
{
	float span = world_extent > 1.0f ? world_extent * 2.2f : 900.0f;
	uint64_t cells_wide = (uint64_t)(span / cell_size) + 1u;
	uint64_t cells;
	int32_t dim;

	/* A planet-scale extent would overflow int32 in dim*dim; cap the grid and let
	 * far-apart creatures simply share a cell. */
	if (cells_wide > 2048u) {
		cells_wide = 2048u;
		span = (float)cells_wide * cell_size;
	}
	dim = (int32_t)cells_wide;
	cells = cells_wide * cells_wide;

	memset(grid, 0, sizeof(*grid));
	grid->cell_size = cell_size;
	grid->dim = dim;
	grid->cell_count = cells;
	grid->origin_x = -span * 0.5f;
	grid->origin_z = -span * 0.5f;
	grid->positions = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(rg_vec3),
					      RG_ARENA_DEFAULT_ALIGN);
	grid->entries = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint32_t),
					    RG_ARENA_DEFAULT_ALIGN);
	grid->cell_start =
		rg_arena_alloc_zero(arena, ((size_t)cells + 1u) * sizeof(uint32_t),
				    RG_ARENA_DEFAULT_ALIGN);
	grid->cell_cursor = rg_arena_alloc_zero(arena, (size_t)cells * sizeof(uint32_t),
						RG_ARENA_DEFAULT_ALIGN);
	return grid->positions && grid->entries && grid->cell_start && grid->cell_cursor;
}

static int32_t grid_cell(const alien_grid *grid, rg_vec3 position)
{
	int32_t x = (int32_t)floorf((position.x - grid->origin_x) / grid->cell_size);
	int32_t z = (int32_t)floorf((position.z - grid->origin_z) / grid->cell_size);

	x = x < 0 ? 0 : (x >= grid->dim ? grid->dim - 1 : x);
	z = z < 0 ? 0 : (z >= grid->dim ? grid->dim - 1 : z);
	return z * grid->dim + x;
}

/* Counting sort with ascending slot order inside every cell: the neighbour list a
 * creature sees depends only on the population, never on a worker schedule. */
void alien_grid_build(alien_grid *grid, const alien_slot *slots, uint32_t capacity)
{
	uint32_t cells = grid->cell_count;

	memset(grid->cell_start, 0, ((size_t)cells + 1u) * sizeof(uint32_t));
	grid->cell_start[0] = 0;
	for (uint32_t i = 0; i < capacity; i++) {
		if (!(slots[i].flags & ALIEN_FLAG_ALIVE)) {
			continue;
		}
		grid->positions[i] = slots[i].position;
		grid->cell_start[(uint32_t)grid_cell(grid, slots[i].position) + 1u]++;
	}
	for (uint32_t cell = 0; cell < cells; cell++) {
		grid->cell_start[cell + 1] += grid->cell_start[cell];
	}
	memcpy(grid->cell_cursor, grid->cell_start, (size_t)cells * sizeof(uint32_t));
	for (uint32_t i = 0; i < capacity; i++) {
		uint32_t cell;

		if (!(slots[i].flags & ALIEN_FLAG_ALIVE)) {
			continue;
		}
		cell = (uint32_t)grid_cell(grid, slots[i].position);
		grid->entries[grid->cell_cursor[cell]++] = i;
	}
}

uint32_t alien_grid_query(const alien_grid *grid, float x, float z, uint32_t max_results,
			  uint32_t *out_index)
{
	uint32_t count = 0;
	int32_t cx = (int32_t)floorf((x - grid->origin_x) / grid->cell_size);
	int32_t cz = (int32_t)floorf((z - grid->origin_z) / grid->cell_size);

	for (int32_t dz = -1; dz <= 1; dz++) {
		for (int32_t dx = -1; dx <= 1; dx++) {
			int32_t cell_x = cx + dx;
			int32_t cell_z = cz + dz;
			uint32_t cell;

			if (cell_x < 0 || cell_z < 0 || cell_x >= grid->dim || cell_z >= grid->dim) {
				continue;
			}
			cell = (uint32_t)(cell_z * grid->dim + cell_x);
			for (uint32_t e = grid->cell_start[cell]; e < grid->cell_start[cell + 1]; e++) {
				if (count >= max_results) {
					return count;
				}
				out_index[count++] = grid->entries[e];
			}
		}
	}
	return count;
}

/* ------------------------------------------------------------- population -- */

rg_alien_population_desc rg_alien_population_default_desc(void)
{
	rg_alien_population_desc desc;

	memset(&desc, 0, sizeof(desc));
	desc.weight[RG_ALIEN_SPECIES_STALKER] = 0.16f;
	desc.weight[RG_ALIEN_SPECIES_SWARMER] = 0.34f;
	desc.weight[RG_ALIEN_SPECIES_BURROWER] = 0.10f;
	desc.weight[RG_ALIEN_SPECIES_SERPENT] = 0.10f;
	desc.weight[RG_ALIEN_SPECIES_WINGED] = 0.12f;
	desc.weight[RG_ALIEN_SPECIES_GRAZER] = 0.14f;
	desc.weight[RG_ALIEN_SPECIES_TITAN] = 0.04f;
	desc.capacity = 4096u;
	desc.target = 1200u;
	desc.max_spawns_per_tick = 24u;
	desc.pose_budget = 256u;
	desc.seed = 20261217u;
	desc.migration_speed = 1.4f;
	desc.world_extent = 420.0f;
	return desc;
}

uint32_t alien_pick_species(const rg_alien_population *population, uint32_t draw)
{
	float unit = (float)(draw >> 8) * (1.0f / 16777216.0f);
	float total = population->spawn_weight[RG_ALIEN_SPECIES_COUNT - 1u];

	if (total <= 0.0f) {
		return RG_ALIEN_SPECIES_SWARMER;
	}
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		if (unit <= population->spawn_weight[species] / total) {
			return species;
		}
	}
	return RG_ALIEN_SPECIES_COUNT - 1u;
}

rg_alien_population *rg_alien_population_create(rg_arena *arena,
						const rg_alien_population_desc *desc)
{
	rg_alien_population *population;
	rg_alien_population_desc settings = desc ? *desc : rg_alien_population_default_desc();
	uint32_t capacity;
	float weight_total = 0.0f;

	if (!arena) {
		return NULL;
	}
	if (settings.capacity == 0) {
		settings.capacity = 1024u;
	}
	capacity = settings.capacity;
	if (settings.pose_budget == 0 || settings.pose_budget > capacity) {
		settings.pose_budget = capacity < 256u ? capacity : 256u;
	}

	population = rg_arena_alloc_zero(arena, sizeof(*population), RG_ARENA_DEFAULT_ALIGN);
	if (!population) {
		return NULL;
	}
	population->arena = arena;
	population->desc = settings;
	population->capacity = capacity;
	population->tick = 0;
	population->free_head = ALIEN_NONE;

	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		population->species[species] = settings.species && settings.species[species]
						       ? settings.species[species]
						       : rg_alien_species_info(species);
		weight_total += settings.weight[species] > 0.0f ? settings.weight[species] : 0.0f;
	}
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		population->spawn_weight[species] =
			(settings.weight[species] > 0.0f ? settings.weight[species] : 0.0f) +
			(species > 0 ? population->spawn_weight[species - 1] : 0.0f);
		population->herd_count[species] = ALIEN_DEFAULT_HERDS;
	}
	if (weight_total <= 0.0f) {
		/* An empty weight table means "an even mix", not "nothing spawns". */
		for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
			population->spawn_weight[species] = (float)(species + 1u);
		}
	}

	population->slots = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(alien_slot),
						RG_ARENA_DEFAULT_ALIGN);
	population->genomes = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(rg_alien_genome),
						  RG_ARENA_DEFAULT_ALIGN);
	population->free_next = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint32_t),
						    RG_ARENA_DEFAULT_ALIGN);
	population->previous_state =
		rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint8_t), RG_ARENA_DEFAULT_ALIGN);
	population->pose_slots = rg_arena_alloc_zero(arena,
						     (size_t)settings.pose_budget * sizeof(uint32_t),
						     RG_ARENA_DEFAULT_ALIGN);
	population->pose_index = rg_arena_alloc(arena, (size_t)capacity * sizeof(int32_t),
						RG_ARENA_DEFAULT_ALIGN);
	population->poses = rg_arena_alloc_zero(arena,
						(size_t)settings.pose_budget * sizeof(rg_alien_pose),
						RG_ARENA_DEFAULT_ALIGN);
	population->skeletons = rg_arena_alloc_zero(
		arena,
		(size_t)RG_ALIEN_SPECIES_COUNT * RG_ALIEN_MORPH_VARIANTS *
			sizeof(rg_alien_skeleton),
		RG_ARENA_DEFAULT_ALIGN);
	population->skeleton_ready = rg_arena_alloc_zero(
		arena, (size_t)RG_ALIEN_SPECIES_COUNT * RG_ALIEN_MORPH_VARIANTS,
		RG_ARENA_DEFAULT_ALIGN);
	population->attacks = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(rg_alien_attack),
						  RG_ARENA_DEFAULT_ALIGN);
	population->attack_valid =
		rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint8_t), RG_ARENA_DEFAULT_ALIGN);
	population->vocals = rg_arena_alloc_zero(arena,
						 (size_t)capacity * sizeof(rg_alien_vocal_event),
						 RG_ARENA_DEFAULT_ALIGN);
	population->vocal_valid =
		rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint8_t), RG_ARENA_DEFAULT_ALIGN);
	population->footsteps = rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(rg_vec3),
						    RG_ARENA_DEFAULT_ALIGN);
	population->footstep_species =
		rg_arena_alloc_zero(arena, (size_t)capacity * sizeof(uint8_t), RG_ARENA_DEFAULT_ALIGN);

	if (!population->slots || !population->genomes || !population->free_next ||
	    !population->previous_state || !population->pose_slots || !population->pose_index ||
	    !population->poses || !population->skeletons || !population->skeleton_ready ||
	    !population->attacks ||
	    !population->attack_valid || !population->vocals || !population->vocal_valid ||
	    !population->footsteps || !population->footstep_species) {
		return NULL;
	}
	for (uint32_t i = 0; i < capacity; i++) {
		population->pose_index[i] = -1;
		/* Every slot starts free, chained in order so the first spawn is slot 0. */
		population->free_next[i] = i + 1u < capacity ? i + 1u : ALIEN_NONE;
	}
	population->free_head = 0;
	population->pose_capacity = settings.pose_budget;
	if (!alien_grid_init(&population->grid, arena, capacity, ALIEN_GRID_CELL,
			     settings.world_extent)) {
		return NULL;
	}
	population->migration_target = rg_v3(1.0f, 0.0f, 0.0f);
	return population;
}

void rg_alien_population_destroy(rg_alien_population *population)
{
	/* Arena-owned: the handle simply stops being used. */
	(void)population;
}

uint32_t rg_alien_population_capacity(const rg_alien_population *population)
{
	return population ? population->capacity : 0u;
}

uint32_t rg_alien_population_count(const rg_alien_population *population)
{
	return population ? population->count : 0u;
}

uint32_t rg_alien_population_alive(const rg_alien_population *population)
{
	return population ? population->alive : 0u;
}

static rg_vec3 default_spawn_point(const rg_alien_population *population, uint32_t seed)
{
	float extent = population->desc.world_extent > 1.0f ? population->desc.world_extent : 400.0f;
	float u = (float)(rg_hash_u32(seed) >> 8) * (1.0f / 16777216.0f);
	float v = (float)(rg_hash_u32(seed * 7u + 13u) >> 8) * (1.0f / 16777216.0f);
	rg_vec3 point = rg_v3((u * 2.0f - 1.0f) * extent, 0.0f, (v * 2.0f - 1.0f) * extent);

	if (population->desc.ground.height) {
		point.y = population->desc.ground.height(population->desc.ground.user, point.x,
							 point.z);
	}
	return point;
}

uint32_t rg_alien_population_spawn(rg_alien_population *population, uint8_t species,
				   rg_vec3 position)
{
	uint32_t slot_index;
	alien_slot *slot;
	rg_alien_genome *genome;
	uint32_t seed;
	const rg_alien_species_def *def;

	if (!population || species >= RG_ALIEN_SPECIES_COUNT) {
		return ALIEN_NONE;
	}
	if (population->free_head == ALIEN_NONE) {
		return ALIEN_NONE;
	}
	slot_index = population->free_head;
	population->free_head = population->free_next[slot_index];
	if (population->free_head == ALIEN_NONE) {
		population->free_head = ALIEN_NONE;
	}

	seed = rg_hash_u32(population->desc.seed ^ (population->spawn_counter * 0x9E3779B9u) ^
			   ((uint32_t)species << 20));
	population->spawn_counter++;
	genome = &population->genomes[slot_index];
	rg_alien_genome_make(species, seed, genome);
	def = population->species[species];

	slot = &population->slots[slot_index];
	memset(slot, 0, sizeof(*slot));
	slot->flags = ALIEN_FLAG_ALIVE;
	slot->species = species;
	slot->state = RG_ALIEN_STATE_SPAWN;
	slot->previous_state = RG_ALIEN_STATE_SPAWN;
	slot->health = genome->health;
	slot->max_health = genome->health;
	slot->speed = genome->speed;
	slot->seed = seed;
	slot->position = position;
	slot->home_x = position.x;
	slot->home_z = position.z;
	slot->yaw = (float)(rg_hash_u32(seed + 99u) % 628u) * 0.01f;
	slot->wander_timer = 0.0f;
	slot->memory = 0.0f;
	slot->attack_timer = def->attack_cooldown *
			     (0.5f + (float)(rg_hash_u32(seed + 7u) >> 8) * (1.0f / 16777216.0f));
	slot->vocal_cooldown = 1.0f + (float)(rg_hash_u32(seed + 3u) % 500u) * 0.01f;
	slot->target_id = ALIEN_NONE;
	slot->target = NULL;
	slot->herd = (uint8_t)(rg_hash_u32(seed ^ 0xA5A5u) % population->herd_count[species]);
	slot->phase_timer = 0.9f;
	rg_alien_anim_init(genome, seed, &slot->anim);

	population->alive++;
	population->count++;
	population->previous_state[slot_index] = slot->state;
	population->stats.spawned++;
	return slot_index;
}

void rg_alien_population_despawn(rg_alien_population *population, uint32_t index)
{
	alien_slot *slot;

	if (!population || index >= population->capacity) {
		return;
	}
	slot = &population->slots[index];
	if (!(slot->flags & (ALIEN_FLAG_ALIVE | ALIEN_FLAG_CORPSE))) {
		/* Already free: despawning twice used to self-link the free list and hand
		 * the same slot out to two creatures. */
		return;
	}
	if (slot->flags & ALIEN_FLAG_ALIVE) {
		population->alive--;
	}
	if (population->attack_valid) {
		population->attack_valid[index] = 0;
	}
	if (population->vocal_valid) {
		population->vocal_valid[index] = 0;
	}
	slot->flags = 0;
	slot->state = RG_ALIEN_STATE_DEAD;
	population->free_next[index] = population->free_head;
	population->free_head = index;
	if (population->pose_index) {
		population->pose_index[index] = -1;
	}
	if (population->count > 0) {
		population->count--;
	}
}

bool rg_alien_population_damage(rg_alien_population *population, uint32_t index, float damage,
				rg_vec3 impulse, rg_vec3 hit_direction)
{
	alien_slot *slot;
	rg_alien_genome *genome;

	if (!population || index >= population->capacity) {
		return false;
	}
	slot = &population->slots[index];
	if (!(slot->flags & ALIEN_FLAG_ALIVE) || slot->state == RG_ALIEN_STATE_DEAD) {
		return false;
	}
	genome = &population->genomes[index];
	slot->health -= damage;
	slot->velocity = rg_v3_add(
		slot->velocity, rg_v3_scale(impulse, 1.0f / rg_max_f(genome->mass, 1.0f)));

	if (slot->health <= 0.0f) {
		slot->health = 0.0f;
		slot->state = RG_ALIEN_STATE_DEAD;
		slot->previous_state = RG_ALIEN_STATE_HUNT;
		slot->death_timer = 0.0f;
		slot->velocity = rg_v3_scale(slot->velocity, 0.25f);
		/* A corpse is not alive: leaving the ALIVE bit set made retirement
		 * decrement the count a second time and let corpses steer the living. */
		slot->previous_state = slot->state;
		slot->flags = ALIEN_FLAG_CORPSE;
		rg_alien_anim_die(genome, &slot->anim);
		population->alive--;
		population->stats.died++;
		{
			rg_alien_vocal_event *event = &population->vocals[index];
			event->creature = index;
			event->position = slot->position;
			event->kind = RG_ALIEN_VOCAL_DEATH;
			event->species = slot->species;
			event->seed = slot->seed;
			event->pitch = genome->pitch;
			event->volume = clampf(0.6f + genome->scale * 0.3f, 0.2f, 1.0f);
			population->vocal_valid[index] = 1;
		}
		return true;
	}

	rg_alien_anim_react(genome, &slot->anim, hit_direction,
			    clampf(damage / rg_max_f(slot->max_health * 0.25f, 1.0f), 0.2f, 1.2f));
	if (slot->state != RG_ALIEN_STATE_ATTACK && slot->state != RG_ALIEN_STATE_DEAD) {
		slot->state = RG_ALIEN_STATE_STUNNED;
		slot->previous_state = RG_ALIEN_STATE_PATROL;
		slot->phase_timer = 0.22f + genome->mass * 0.0008f;
	}
	/* Heavy hits from something that hurts make a creature reconsider. */
	if (slot->health < slot->max_health *
				   population->species[slot->species]->flee_health) {
		slot->panic = 2.5f;
		slot->threat_position = rg_v3_sub(slot->position, rg_v3_scale(hit_direction, 2.0f));
	}
	return false;
}

/* --------------------------------------------------------------- the tick -- */

typedef struct {
	float distance;
	uint32_t index;
} pose_candidate;

/* Nearest-first selection for the pose budget: keep the list sorted ascending and
 * reject anything further than the current worst, so the cost is linear in the
 * population plus the (small) number of creatures that get promoted. */
static uint32_t select_nearest(pose_candidate *list, uint32_t limit, const alien_slot *slots,
			       uint32_t capacity, rg_vec3 viewer)
{
	uint32_t count = 0;

	for (uint32_t i = 0; i < capacity; i++) {
		const alien_slot *slot = &slots[i];
		pose_candidate candidate;
		uint32_t position;

		if (!(slot->flags & (ALIEN_FLAG_ALIVE | ALIEN_FLAG_CORPSE))) {
			continue;
		}
		{
			rg_vec3 delta = rg_v3_sub(slot->position, viewer);

			candidate.distance = rg_v3_length_sq(delta);
		}
		if (!rg_isfinite_f(candidate.distance)) {
			continue;
		}
		candidate.index = i;
		if (count < limit) {
			count++;
		} else if (candidate.distance >= list[count - 1u].distance) {
			continue;
		}
		position = count - 1u;
		while (position > 0 && list[position - 1u].distance > candidate.distance) {
			list[position] = list[position - 1u];
			position--;
		}
		list[position] = candidate;
	}
	return count;
}

static uint32_t compact_events(rg_alien_population *population)
{
	uint32_t attacks = 0;
	uint32_t vocals = 0;

	for (uint32_t i = 0; i < population->capacity; i++) {
		if (population->attack_valid[i]) {
			population->attacks[attacks++] = population->attacks[i];
			population->attack_valid[i] = 0;
		}
		if (population->vocal_valid[i]) {
			population->vocals[vocals++] = population->vocals[i];
			population->vocal_valid[i] = 0;
		}
	}
	population->stats.attacks = attacks;
	population->stats.vocals = vocals;
	return attacks;
}

static void spawn_toward_target(rg_alien_population *population)
{
	uint32_t budget = population->desc.max_spawns_per_tick;
	uint32_t target = population->desc.target;
	uint32_t attempts = 0;
	uint32_t attempt_limit = budget * 3u + 4u;

	if (target > population->capacity) {
		target = population->capacity;
	}
	while (population->alive < target && budget > 0 && attempts < attempt_limit) {
		uint32_t draw = rg_hash_u32(population->desc.seed + population->spawn_counter * 31u +
					    population->tick);
		uint32_t species = alien_pick_species(population, draw);
		rg_vec3 position;
		uint32_t seed = population->spawn_counter;
		bool accepted = true;

		if (population->desc.spawn_point) {
			accepted = population->desc.spawn_point(population->desc.spawn_user,
								(uint8_t)species, seed, &position);
		} else {
			position = default_spawn_point(population, seed ^ population->desc.seed);
		}
		attempts++;
		if (!accepted) {
			continue;
		}
		/* Herds spawn together: bias toward the species' migration side of the map. */
		if (population->species[species]->migration_weight > 0.5f) {
			rg_vec3 drift = population->migration_target;
			position.x += drift.x * population->desc.world_extent * 0.35f;
			position.z += drift.z * population->desc.world_extent * 0.35f;
			if (population->desc.ground.height) {
				position.y = population->desc.ground.height(
					population->desc.ground.user, position.x, position.z);
			}
		}
		if (rg_alien_population_spawn(population, (uint8_t)species, position) != ALIEN_NONE) {
			budget--;
		}
	}
}

static void retire_corpses(rg_alien_population *population, float dt)
{
	for (uint32_t i = 0; i < population->capacity; i++) {
		alien_slot *slot = &population->slots[i];

		if (!(slot->flags & ALIEN_FLAG_CORPSE)) {
			continue;
		}
		slot->death_timer += dt;
		if (slot->death_timer > ALIEN_RETIRE_SECONDS) {
			rg_alien_population_despawn(population, i);
		}
	}
}

void rg_alien_population_tick(rg_alien_population *population,
			      const rg_alien_stimulus *stimuli, uint32_t stimulus_count,
			      rg_vec3 viewer_position, float dt)
{
	alien_batch batch;
	double started = 0.0;
	uint32_t state_counts[RG_ALIEN_STATE_DEAD + 1];

	(void)viewer_position;
	if (!population || dt <= 0.0f) {
		return;
	}
	if (population->desc.now_seconds) {
		started = population->desc.now_seconds(population->desc.time_user);
	}
	population->tick++;

	/* Migration drifts slowly, driven by the noise field so it wanders instead of
	 * running in a straight line off the map. */
	{
		float time = (float)population->tick * dt;
		float angle = rg_gradient2(time * 0.012f, (float)(population->desc.seed % 97u),
					   population->desc.seed) * 2.4f;
		population->migration_target = rg_v3(cosf(angle), 0.0f, sinf(angle));
	}

	alien_grid_build(&population->grid, population->slots, population->capacity);

	memset(&batch, 0, sizeof(batch));
	batch.population = population;
	batch.stimuli = stimuli;
	batch.stimulus_count = stimulus_count;
	batch.dt = dt;
	batch.tick = population->tick;
	batch.attacks = population->attacks;
	batch.attack_valid = population->attack_valid;
	batch.vocals = population->vocals;
	batch.vocal_valid = population->vocal_valid;

	if (population->desc.jobs) {
		rg_job_parallel_for(population->desc.jobs, population->capacity, ALIEN_BATCH,
				    alien_behaviour_batch, &batch);
	} else {
		alien_behaviour_batch(&batch, 0u, population->capacity);
	}

	compact_events(population);
	retire_corpses(population, dt);
	spawn_toward_target(population);

	memset(state_counts, 0, sizeof(state_counts));
	for (uint32_t i = 0; i < population->capacity; i++) {
		alien_slot *slot = &population->slots[i];

		population->previous_state[i] = slot->state;
		if (slot->flags & ALIEN_FLAG_ALIVE) {
			if (slot->state <= RG_ALIEN_STATE_DEAD) {
				state_counts[slot->state]++;
			}
		}
	}
	memcpy(population->stats.state_counts, state_counts, sizeof(state_counts));
	population->stats.alive = population->alive;
	population->stats.ticks = population->tick;

	if (population->desc.now_seconds) {
		double elapsed = population->desc.now_seconds(population->desc.time_user) - started;
		double ms = elapsed * 1000.0;

		population->stats.last_tick_ms = ms;
		population->tick_ms_total += ms;
		if (ms > population->stats.max_tick_ms) {
			population->stats.max_tick_ms = ms;
		}
		population->stats.average_tick_ms =
			population->tick_ms_total / (double)population->tick;
	}
}

/* ------------------------------------------------------------------ poses -- */

uint32_t rg_alien_population_pose(rg_alien_population *population, rg_vec3 viewer_position,
				  const rg_alien_ground *ground)
{
	pose_candidate heap[512];
	uint32_t candidates = 0;
	uint32_t limit;
	const rg_alien_ground *terrain;

	if (!population) {
		return 0;
	}
	terrain = ground ? ground : &population->desc.ground;
	limit = population->pose_capacity;
	if (limit > 512u) {
		limit = 512u;
	}
	for (uint32_t i = 0; i < population->posed; i++) {
		population->pose_index[population->pose_slots[i]] = -1;
	}
	population->posed = 0;

	if (limit == 0) {
		return 0;
	}
	candidates = select_nearest(heap, limit, population->slots, population->capacity,
				    viewer_position);

	for (uint32_t i = 0; i < candidates; i++) {
		uint32_t index = heap[i].index;
		alien_slot *slot = &population->slots[index];
		rg_alien_genome *genome = &population->genomes[index];
		uint32_t variant_slot =
			(uint32_t)genome->species * RG_ALIEN_MORPH_VARIANTS + genome->variant;
		rg_alien_skeleton *skeleton = &population->skeletons[variant_slot];
		rg_alien_pose *pose = &population->poses[i];
		rg_transform root;
		uint16_t planted = 0;

		if (!population->skeleton_ready[variant_slot]) {
			rg_alien_skeleton_build(genome, skeleton);
			population->skeleton_ready[variant_slot] = 1;
		}
		root.position = slot->position;
		root.rotation = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), slot->yaw);
		root.scale = rg_v3(1.0f, 1.0f, 1.0f);
		rg_alien_pose_solve(genome, skeleton, &slot->anim, terrain, root, pose);

		for (uint32_t limb = 0; limb < skeleton->limb_count && limb < RG_ALIEN_MAX_LIMBS;
		     limb++) {
			bool grounded = pose->foot_planted[limb];

			if (grounded) {
				planted |= (uint16_t)(1u << limb);
			}
			if (grounded && (slot->planted & (uint16_t)(1u << limb)) == 0 &&
			    population->footstep_count < population->capacity) {
				rg_vec3 local = pose->foot_local[limb];
				rg_vec3 world = rg_v3_add(
					slot->position,
					rg_quat_rotate_vec3(root.rotation,
							    rg_v3_scale(local, root.scale.y)));

				population->footsteps[population->footstep_count] = world;
				population->footstep_species[population->footstep_count] =
					slot->species;
				population->footstep_count++;
			}
		}
		slot->planted = planted;
		population->pose_slots[i] = index;
		population->pose_index[index] = (int32_t)i;
	}
	population->posed = candidates;
	population->stats.posed = candidates;
	return candidates;
}

/* -------------------------------------------------------------- accessors -- */

uint32_t rg_alien_population_posed_slot(const rg_alien_population *population,
					uint32_t pose_index)
{
	if (!population || pose_index >= population->posed) {
		return ALIEN_NONE;
	}
	return population->pose_slots[pose_index];
}

const rg_alien_pose *rg_alien_population_pose_at(const rg_alien_population *population,
						 uint32_t index)
{
	int32_t pose;

	if (!population || index >= population->capacity) {
		return NULL;
	}
	pose = population->pose_index[index];
	if (pose < 0 || (uint32_t)pose >= population->posed) {
		return NULL;
	}
	return &population->poses[pose];
}

const rg_alien_skeleton *rg_alien_population_skeleton(const rg_alien_population *population,
						      uint32_t index)
{
	int32_t pose;

	if (!population || index >= population->capacity) {
		return NULL;
	}
	pose = population->pose_index[index];
	if (pose < 0 || (uint32_t)pose >= population->posed) {
		return NULL;
	}
	{
		const rg_alien_genome *genome = &population->genomes[index];
		uint32_t variant_slot =
			(uint32_t)genome->species * RG_ALIEN_MORPH_VARIANTS + genome->variant;

		if (!population->skeleton_ready[variant_slot]) {
			return NULL;
		}
		return &population->skeletons[variant_slot];
	}
}

bool rg_alien_population_result(const rg_alien_population *population, uint32_t index,
				rg_alien_result *out)
{
	const alien_slot *slot;

	if (!population || !out || index >= population->capacity) {
		return false;
	}
	slot = &population->slots[index];
	if (!(slot->flags & (ALIEN_FLAG_ALIVE | ALIEN_FLAG_CORPSE))) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	out->state = slot->state;
	out->previous = slot->previous_state;
	out->species = slot->species;
	out->index = index;
	out->position = slot->position;
	out->velocity = slot->velocity;
	out->yaw = slot->yaw;
	out->speed = rg_v3_length(rg_v3(slot->velocity.x, 0.0f, slot->velocity.z));
	out->gait_phase = slot->anim.gait_phase;
	out->health = slot->health;
	out->vertical = slot->vertical_speed;
	return true;
}

bool rg_alien_population_alive_at(const rg_alien_population *population, uint32_t index)
{
	if (!population || index >= population->capacity) {
		return false;
	}
	return (population->slots[index].flags & ALIEN_FLAG_ALIVE) != 0;
}

const rg_alien_genome *rg_alien_population_genome_at(const rg_alien_population *population,
						     uint32_t index)
{
	if (!population || index >= population->capacity) {
		return NULL;
	}
	if (!(population->slots[index].flags & (ALIEN_FLAG_ALIVE | ALIEN_FLAG_CORPSE))) {
		return NULL;
	}
	return &population->genomes[index];
}

rg_alien_state rg_alien_population_state_at(const rg_alien_population *population,
					    uint32_t index)
{
	if (!population || index >= population->capacity) {
		return RG_ALIEN_STATE_DEAD;
	}
	return (rg_alien_state)population->slots[index].state;
}

float rg_alien_population_health_at(const rg_alien_population *population, uint32_t index)
{
	if (!population || index >= population->capacity) {
		return 0.0f;
	}
	return population->slots[index].health;
}

rg_vec3 rg_alien_population_position_at(const rg_alien_population *population, uint32_t index)
{
	if (!population || index >= population->capacity) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return population->slots[index].position;
}

uint32_t rg_alien_population_attacks(const rg_alien_population *population,
				     const rg_alien_attack **out_attacks)
{
	if (!population || !out_attacks) {
		return 0;
	}
	*out_attacks = population->attacks;
	return population->stats.attacks;
}

uint32_t rg_alien_population_vocals(const rg_alien_population *population,
				    const rg_alien_vocal_event **out_vocals)
{
	if (!population || !out_vocals) {
		return 0;
	}
	*out_vocals = population->vocals;
	return population->stats.vocals;
}

uint32_t rg_alien_population_footsteps(const rg_alien_population *population,
				       const rg_vec3 **out_positions, const uint8_t **out_species)
{
	if (!population) {
		return 0;
	}
	if (out_positions) {
		*out_positions = population->footsteps;
	}
	if (out_species) {
		*out_species = population->footstep_species;
	}
	return population->footstep_count;
}

void rg_alien_population_clear_footsteps(rg_alien_population *population)
{
	if (population) {
		population->footstep_count = 0;
	}
}

const rg_alien_stats *rg_alien_population_stats(const rg_alien_population *population)
{
	static const rg_alien_stats empty;
	return population ? &population->stats : &empty;
}

rg_vec3 rg_alien_population_migration_target(const rg_alien_population *population)
{
	return population ? population->migration_target : rg_v3(0.0f, 0.0f, 0.0f);
}
