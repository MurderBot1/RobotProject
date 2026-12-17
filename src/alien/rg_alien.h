#ifndef RG_ALIEN_H
#define RG_ALIEN_H

/* Aliens: procedural creatures, their animation, their behaviour and their
 * voices. Architecture §11.5.
 *
 * Threading rules:
 *  - Everything here is pure simulation. No device, no window, no scene store.
 *  - The population tick may run on workers: each batch touches only its own
 *    index range for writes and reads the start-of-tick snapshot of everything
 *    else, so results are identical for any worker count.
 *  - `rg_alien_population_pose` and the spawn/despawn path are main-thread only.
 *
 * Allocation rules:
 *  - A population owns one arena block sized from its capacity at create. After
 *    that, spawn, tick, pose, vocal scheduling and destroy-free slot reuse
 *    allocate nothing. `rg_job_parallel_for` is the only outside call that may
 *    touch memory, and it does not allocate.
 *  - Mesh generation takes a caller arena and allocates from it, once per
 *    variant and LOD; that is start-up work and belongs to the asset layer.
 *
 * Everything is deterministic in the genome seed: the same seed and the same
 * stimulus sequence produce the same creatures, the same choices and the same
 * positions. Tests rely on it.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_job.h"
#include "rg_math.h"
#include "rg_mem.h"
#include "rg_noise.h"

#define RG_ALIEN_MAX_JOINTS 48
#define RG_ALIEN_MAX_LIMBS 8

/* A leg stands at this fraction of full extension at rest: the IK clamps a
 * target to 0.995 of the two bones, so a leg sized to exactly its own
 * shoulder height has no margin left and no foot ever plants. */
#define RG_ALIEN_LIMB_STAND 0.95f
#define RG_ALIEN_MORPH_VARIANTS 8u
#define RG_ALIEN_SPECIES_COUNT 7u
#define RG_ALIEN_NO_JOINT 0xFFu
#define RG_ALIEN_NO_INDEX 0xFFFFFFFFu

/* ---------------------------------------------------------------- species -- */

typedef enum {
	RG_ALIEN_SPECIES_STALKER = 0, /* tall biped ambusher, circles before committing */
	RG_ALIEN_SPECIES_SWARMER,     /* small hexapod pack hunter */
	RG_ALIEN_SPECIES_BURROWER,    /* plated low crawler, territorial */
	RG_ALIEN_SPECIES_SERPENT,     /* limbless slitherer, coils then strikes */
	RG_ALIEN_SPECIES_WINGED,      /* flying harasser, swoops */
	RG_ALIEN_SPECIES_GRAZER,      /* herd migrator, flees, never attacks */
	RG_ALIEN_SPECIES_TITAN        /* heavy quadruped siege beast */
} rg_alien_species;

typedef enum {
	RG_ALIEN_LOCOMOTION_WALK = 0, /* legs with a contact schedule */
	RG_ALIEN_LOCOMOTION_CRAWL,    /* low body, dragged limbs, plate ripple */
	RG_ALIEN_LOCOMOTION_SLITHER,  /* travelling wave, no limbs */
	RG_ALIEN_LOCOMOTION_FLY       /* wings, altitude hold, hover */
} rg_alien_locomotion;

typedef enum {
	RG_ALIEN_STATE_SPAWN = 0, /* emerging, cannot act yet */
	RG_ALIEN_STATE_PATROL,    /* wandering inside its home radius */
	RG_ALIEN_STATE_MIGRATE,   /* crossing the planet with a herd */
	RG_ALIEN_STATE_HUNT,      /* closing on a last-known target position */
	RG_ALIEN_STATE_APPROACH,  /* circling at its approach radius */
	RG_ALIEN_STATE_ATTACK,    /* windup, lunge, contact, recovery */
	RG_ALIEN_STATE_FLEE,      /* running away, panic timer */
	RG_ALIEN_STATE_STUNNED,   /* knocked back, cannot act */
	RG_ALIEN_STATE_DEAD       /* collapsed, corpse timer */
} rg_alien_state;

/* What a creature thinks about. The game feeds these in; a creature only ever
 * reads them, so behaviour cannot depend on who produced them. */
typedef struct {
	rg_vec3 position;
	float radius;   /* the stimulus' own size, for reach maths */
	float hostility; /* > 0 means it attacks the creature, < 0 means prey */
	uint32_t id;    /* stable identity for last-known-position bookkeeping */
} rg_alien_stimulus;

/* ----------------------------------------------------------------- genome -- */

typedef struct {
	uint32_t seed;      /* this individual's seed */
	uint32_t variant;   /* 0..RG_ALIEN_MORPH_VARIANTS-1; picks the shared mesh */
	uint8_t species;    /* rg_alien_species */
	uint8_t locomotion; /* rg_alien_locomotion */
	uint8_t limbs;      /* 0..RG_ALIEN_MAX_LIMBS */
	uint8_t segments;   /* spine segments, 1..4 */
	uint8_t tail;       /* tail joints, 0..3 */
	uint8_t eyes;       /* 1..6 */
	uint8_t spines;     /* dorsal spine rows, 0..7 */
	uint8_t _pad0;

	float scale;        /* overall size multiplier */
	float body_length;  /* metres, before scale */
	float body_radius;  /* metres, before scale */
	float limb_length;  /* metres, before scale */
	float hip_height;   /* rest height of the root joint above the feet */
	float mass;         /* kg, drives knockback */

	float aggression;   /* 0 timid .. 1 relentless */
	float sensory;      /* sense radius multiplier */
	float speed;        /* metres per second, run speed */
	float health;       /* hit points */
	float damage;       /* damage per completed lunge */
	float reach;        /* attack reach in metres */

	float pitch;        /* vocal base frequency, Hz */
	rg_vec3 skin_albedo;
	rg_vec3 shell_albedo;
	rg_vec3 accent;     /* knife/glow markings and eyes */
	float roughness;
	float pattern_scale;
} rg_alien_genome;

/* Species definition: the ranges a genome is pulled from. */
typedef struct {
	const char *name;
	uint8_t locomotion;
	float scale_min, scale_max;
	float body_length_min, body_length_max;
	float body_radius_min, body_radius_max;
	float limb_length_min, limb_length_max;
	float hip_height_min, hip_height_max;
	uint8_t limbs_min, limbs_max;
	uint8_t segments_min, segments_max;
	uint8_t tail_min, tail_max;
	uint8_t eyes_min, eyes_max;
	uint8_t spines_min, spines_max;
	float mass_min, mass_max;
	float aggression_min, aggression_max;
	float sensory_min, sensory_max;
	float speed_min, speed_max;
	float health_min, health_max;
	float damage_min, damage_max;
	float reach_min, reach_max;
	float pitch_min, pitch_max;
	rg_vec3 skin_dark, skin_light;
	rg_vec3 shell_dark, shell_light;
	rg_vec3 accent_dark, accent_light;
	float roughness_min, roughness_max;
	float pattern_min, pattern_max;
	/* Behaviour tuning, per species. */
	float approach_radius;  /* circling distance, metres */
	float sense_radius;     /* base vision radius, metres */
	float flee_health;      /* fraction of max health that triggers flight */
	float attack_cooldown;  /* seconds between attacks */
	float windup_seconds;
	float recovery_seconds;
	float migration_weight; /* 0 never migrates, 1 always does */
	/* Trunk angle above horizontal: 0 is a flat lizard, ~0.95 a raptor standing
	 * up over its hips. This is what makes a biped read as a biped. */
	float posture;
} rg_alien_species_def;

const rg_alien_species_def *rg_alien_species_info(uint32_t species);
const char *rg_alien_species_name(uint32_t species);
const char *rg_alien_state_name(rg_alien_state state);
const char *rg_alien_locomotion_name(uint32_t locomotion);

/* Deterministic genome from (species, individual seed). */
void rg_alien_genome_make(uint32_t species, uint32_t seed, rg_alien_genome *out);
/* Same genome, forced onto a given morph variant. The variant index also derives
 * the individual seed, so variant 3 of a species is always the same creature. */
void rg_alien_genome_variant(uint32_t species, uint32_t population_seed, uint32_t variant,
			     rg_alien_genome *out);
float rg_alien_genome_max_health(const rg_alien_genome *genome);
float rg_alien_genome_sense_radius(const rg_alien_genome *genome);

/* --------------------------------------------------------------- skeleton -- */

typedef enum {
	RG_ALIEN_JOINT_ROOT = 0,
	RG_ALIEN_JOINT_SPINE,
	RG_ALIEN_JOINT_NECK,
	RG_ALIEN_JOINT_HEAD,
	RG_ALIEN_JOINT_JAW,
	RG_ALIEN_JOINT_LIMB_UPPER,
	RG_ALIEN_JOINT_LIMB_LOWER,
	RG_ALIEN_JOINT_FOOT,
	RG_ALIEN_JOINT_WING_UPPER,
	RG_ALIEN_JOINT_WING_LOWER,
	RG_ALIEN_JOINT_WING_TIP,
	RG_ALIEN_JOINT_TAIL
} rg_alien_joint_kind;

typedef struct {
	rg_vec3 offset; /* rest position in parent joint space */
	float radius;   /* visual radius at this joint */
	uint8_t parent; /* joint index, always < own index */
	uint8_t kind;   /* rg_alien_joint_kind */
	uint8_t limb;   /* limb index, or RG_ALIEN_NO_JOINT for spine/tail */
} rg_alien_joint;

typedef struct {
	uint8_t anchor; /* joint the limb hangs from (spine or root) */
	uint8_t upper;
	uint8_t lower;
	uint8_t tip;
	uint8_t side; /* 0 left, 1 right, 2 centre */
	uint8_t _pad[3];
	float upper_length;
	float lower_length;
	float phase;      /* gait phase offset, 0..1 */
	float splay;      /* rest yaw out from the body, radians */
	float radius;     /* limb thickness at the upper joint */
	rg_vec3 anchor_offset; /* rest offset from the anchor joint, model space */
} rg_alien_limb;

typedef struct {
	rg_alien_joint joints[RG_ALIEN_MAX_JOINTS];
	rg_alien_limb limbs[RG_ALIEN_MAX_LIMBS];
	uint8_t joint_count;
	uint8_t limb_count;
	uint8_t spine_count;
	uint8_t tail_count;
	uint8_t wing_count;
	uint8_t head_joint;
	uint8_t jaw_joint;
	uint8_t root_joint;
	uint8_t tail_first; /* first tail joint, contiguous chain, or NO_JOINT */
	uint8_t wing_limb[2]; /* limb indices of the two wings, or NO_JOINT */
	float body_radius;
	float hip_height;
	float stride_length; /* metres at run speed, from limb length */
	rg_vec3 joint_rest[RG_ALIEN_MAX_JOINTS]; /* rest pose in model space */
	float half_width;    /* model half extents, for culling */
	float half_length;
	float height;
} rg_alien_skeleton;

void rg_alien_skeleton_build(const rg_alien_genome *genome, rg_alien_skeleton *out);

/* ------------------------------------------------------------------- mesh -- */

/* The renderer's vertex, minus skin data (architecture §4.4). */
typedef struct {
	rg_vec3 position;
	rg_vec3 normal;
	rg_vec2 uv;
	rg_vec4 tangent;
} rg_alien_vertex;

typedef struct {
	uint16_t joint[4];
	float weight[4]; /* normalised, sums to 1 */
} rg_alien_skin;

typedef struct {
	rg_alien_vertex *vertices;
	rg_alien_skin *skin;
	uint32_t *indices;
	uint32_t vertex_count;
	uint32_t index_count;
	uint32_t lod;
	uint32_t species;
	uint32_t variant;
	rg_vec3 bounds_min;
	rg_vec3 bounds_max;
	rg_vec3 *scratch_bitangents; /* generation scratch, arena-owned */
} rg_alien_mesh;

/* Generates the mesh for one morph variant into `arena`. LOD 0 is the full
 * creature, each further level roughly quarters the triangles. */
bool rg_alien_mesh_build(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			 rg_alien_mesh *out);
/* The eyes alone, as their own mesh, weighted to the head joint: drawn with a
 * lens material while the rest of the creature keeps its hide. */
bool rg_alien_mesh_build_eyes(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			      rg_alien_mesh *out);
/* The body without its eyes, for a renderer that draws them as a lens. */
bool rg_alien_mesh_build_body(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			      rg_alien_mesh *out);
uint32_t rg_alien_mesh_lod_count(uint32_t lod);

typedef struct {
	rg_vec3 skin_albedo;
	rg_vec3 shell_albedo;
	rg_vec3 accent;
	float roughness;
	float metallic;
	float glow;
	float pattern_scale;
	uint32_t pattern_seed;
} rg_alien_surface;

void rg_alien_surface_from_genome(const rg_alien_genome *genome, rg_alien_surface *out);

/* -------------------------------------------------------------- animation -- */

/* Terrain the creature stands on. Either callback may be NULL, in which case
 * the ground is flat at y = 0. */
typedef struct {
	float (*height)(void *user, float x, float z);
	rg_vec3 (*normal)(void *user, float x, float z);
	void *user;
} rg_alien_ground;

typedef struct {
	float gait_phase;   /* 0..1, advances with distance travelled */
	float planar_speed; /* metres per second this tick */
	float turn_rate;    /* radians per second, signed */
	float reaction;     /* hit recoil envelope, 1 at impact, decays to 0 */
	float death;        /* 0 alive .. 1 fully collapsed */
	float jaw_open;     /* 0..1 */
	float vocal;        /* 0..1, mouth opens with it */
	float breathe;      /* idle breathing phase, radians */
	float fly_glide;    /* 0 flapping .. 1 gliding */
	float stagger;      /* sideways stumble after a hit, -1..1 */
	rg_vec3 reaction_dir; /* model-space direction the hit came from */
	rg_vec3 look_target;  /* world position to turn the head towards */
	bool look_active;
	bool airborne;
	bool startled;
} rg_alien_anim;

typedef struct {
	rg_quat rotation[RG_ALIEN_MAX_JOINTS];
	rg_vec3 scale[RG_ALIEN_MAX_JOINTS];
	rg_vec3 root_offset; /* model-space offset of the root, for bob and collapse */
	float foot_height[RG_ALIEN_MAX_LIMBS]; /* foot clearance above ground, metres */
	bool foot_planted[RG_ALIEN_MAX_LIMBS];
	rg_vec3 foot_local[RG_ALIEN_MAX_LIMBS]; /* foot position in model space */
	rg_vec3 head_forward;                  /* unit, model space */
	float body_pitch;
} rg_alien_pose;

void rg_alien_anim_init(const rg_alien_genome *genome, uint32_t seed, rg_alien_anim *out);
void rg_alien_anim_tick(const rg_alien_genome *genome, rg_alien_anim *anim, float dt,
			float planar_speed, float turn_rate);
void rg_alien_anim_react(const rg_alien_genome *genome, rg_alien_anim *anim, rg_vec3 world_dir,
			 float strength);
void rg_alien_anim_look(const rg_alien_genome *genome, rg_alien_anim *anim, rg_vec3 world_point);
void rg_alien_anim_die(const rg_alien_genome *genome, rg_alien_anim *anim);

/* Solves the pose for this instant. Root is the creature's world transform, with
 * the scale already folded in. Costs O(joints) and allocates nothing. */
void rg_alien_pose_solve(const rg_alien_genome *genome, const rg_alien_skeleton *skeleton,
			 const rg_alien_anim *anim, const rg_alien_ground *ground,
			 rg_transform root, rg_alien_pose *out);

/* Joint matrices in model space, ready for skinning: out[i] = world_joint_i. */
void rg_alien_pose_palette(const rg_alien_skeleton *skeleton, const rg_alien_pose *pose,
			   rg_mat4 *out_matrices);

/* Applies a palette to a mesh's vertices in place, into `out_vertices`. Normals
 * are transformed with the same matrix (uniform scale assumption). */
void rg_alien_skin_cpu(const rg_alien_mesh *mesh, const rg_mat4 *palette,
		       rg_alien_vertex *out_vertices);

/* ------------------------------------------------------------- behaviour -- */

/* A per-creature decision the tick produces; the integration layer applies it to
 * physics and the scene. Positions are in world space. */
typedef struct {
	uint8_t state;
	uint8_t previous;
	uint8_t species;
	uint8_t _pad;
	uint32_t index;
	rg_vec3 position;
	rg_vec3 velocity;
	float yaw;
	float speed;
	float gait_phase;
	float health;
	float vertical; /* vertical velocity for flyers, 0 for walkers */
} rg_alien_result;

typedef struct {
	uint32_t index;      /* creature index */
	rg_vec3 position;    /* where the strike landed */
	rg_vec3 direction;   /* unit, from attacker to target */
	float damage;
	uint32_t target_id;  /* stimulus id the creature believed it struck */
} rg_alien_attack;

typedef enum {
	RG_ALIEN_VOCAL_IDLE = 0,
	RG_ALIEN_VOCAL_ALERT,
	RG_ALIEN_VOCAL_ATTACK,
	RG_ALIEN_VOCAL_HIT,
	RG_ALIEN_VOCAL_DEATH
} rg_alien_vocal_kind;

typedef struct {
	uint32_t creature;
	rg_vec3 position;
	uint8_t kind;      /* rg_alien_vocal_kind */
	uint8_t species;
	uint16_t _pad;
	uint32_t seed;
	float pitch;
	float volume;
} rg_alien_vocal_event;

typedef struct {
	uint32_t ticks;
	uint32_t alive;
	uint32_t posed;
	uint32_t spawned;
	uint32_t died;
	uint32_t attacks;
	uint32_t vocals;
	uint32_t state_counts[RG_ALIEN_STATE_DEAD + 1];
	double last_tick_ms;
	double average_tick_ms;
	double max_tick_ms;
} rg_alien_stats;

/* ------------------------------------------------------------ population -- */

typedef struct rg_alien_population rg_alien_population;

/* Picks a spawn position for a species. Return false to refuse the spawn. */
typedef bool (*rg_alien_spawn_point_fn)(void *user, uint8_t species, uint32_t seed,
					rg_vec3 *out_position);
/* Per-species share of the population; the sum need not be 1, it is normalised. */
typedef struct {
	float weight[RG_ALIEN_SPECIES_COUNT];
	uint32_t capacity;   /* hard limit on live creatures */
	uint32_t target;     /* desired live count, clamped to capacity */
	uint32_t max_spawns_per_tick;
	uint32_t pose_budget; /* creatures animated per frame */
	uint32_t seed;
	float migration_speed; /* metres per second of the drift field */
	float world_extent;    /* half-size of the playable square, metres */
	rg_alien_ground ground;
	rg_alien_spawn_point_fn spawn_point;
	void *spawn_user;
	rg_job_system *jobs; /* NULL runs the tick inline */
	const rg_alien_species_def **species; /* NULL uses the built-in table */
	/* Monotonic seconds, for the tick timings in the stats. Optional; the app
	 * passes QueryPerformanceCounter, the tests pass clock(). */
	double (*now_seconds)(void *user);
	void *time_user;
} rg_alien_population_desc;

rg_alien_population_desc rg_alien_population_default_desc(void);

rg_alien_population *rg_alien_population_create(rg_arena *arena,
						const rg_alien_population_desc *desc);
/* Arena-owned: this only invalidates the handle. */
void rg_alien_population_destroy(rg_alien_population *population);

uint32_t rg_alien_population_capacity(const rg_alien_population *population);
uint32_t rg_alien_population_count(const rg_alien_population *population);
uint32_t rg_alien_population_alive(const rg_alien_population *population);

/* Spawns one creature and returns its index, or RG_ALIEN_NO_INDEX when the
 * population is full or the spawn point refused. */
uint32_t rg_alien_population_spawn(rg_alien_population *population, uint8_t species,
				   rg_vec3 position);
/* Applies damage and knockback. Returns true when this hit killed it. */
bool rg_alien_population_damage(rg_alien_population *population, uint32_t index, float damage,
				rg_vec3 impulse, rg_vec3 hit_direction);
void rg_alien_population_despawn(rg_alien_population *population, uint32_t index);

/* One fixed 1/60 s tick. Main thread. */
void rg_alien_population_tick(rg_alien_population *population,
			      const rg_alien_stimulus *stimuli, uint32_t stimulus_count,
			      rg_vec3 viewer_position, float dt);

/* Solves poses for the nearest creatures within the pose budget and returns how
 * many were solved. Call once per frame, after the tick. */
uint32_t rg_alien_population_pose(rg_alien_population *population, rg_vec3 viewer_position,
				  const rg_alien_ground *ground);
/* The slot a pose belongs to, for a renderer walking the pose list in order. */
uint32_t rg_alien_population_posed_slot(const rg_alien_population *population,
					uint32_t pose_index);
/* The pose for creature `index`, or NULL when it is outside the budget. */
const rg_alien_pose *rg_alien_population_pose_at(const rg_alien_population *population,
						 uint32_t index);
const rg_alien_skeleton *rg_alien_population_skeleton(const rg_alien_population *population,
						      uint32_t index);

/* Presentation state for one creature. */
bool rg_alien_population_result(const rg_alien_population *population, uint32_t index,
				rg_alien_result *out);
bool rg_alien_population_alive_at(const rg_alien_population *population, uint32_t index);
const rg_alien_genome *rg_alien_population_genome_at(const rg_alien_population *population,
						     uint32_t index);
rg_alien_state rg_alien_population_state_at(const rg_alien_population *population,
					    uint32_t index);
float rg_alien_population_health_at(const rg_alien_population *population, uint32_t index);
rg_vec3 rg_alien_population_position_at(const rg_alien_population *population, uint32_t index);

/* Events produced by the last tick. The arrays stay valid until the next tick. */
uint32_t rg_alien_population_attacks(const rg_alien_population *population,
				     const rg_alien_attack **out_attacks);
uint32_t rg_alien_population_vocals(const rg_alien_population *population,
				    const rg_alien_vocal_event **out_vocals);
/* Footsteps that landed this tick, for dust, decals and scuttle audio. */
uint32_t rg_alien_population_footsteps(const rg_alien_population *population,
				       const rg_vec3 **out_positions, const uint8_t **out_species);
void rg_alien_population_clear_footsteps(rg_alien_population *population);

const rg_alien_stats *rg_alien_population_stats(const rg_alien_population *population);

/* Migration waypoint of a species' population-scale drift, for the map view. */
rg_vec3 rg_alien_population_migration_target(const rg_alien_population *population);

/* ------------------------------------------------------------------ voice -- */

/* Renders one vocalisation into `frames` mono samples. Deterministic in the
 * event's seed. Peaks at `volume` times the call's own loudness (0.35-1.0 by
 * state and species), so a death cry is louder than idle chatter at the same
 * mixer volume. */
void rg_alien_voice_render(const rg_alien_vocal_event *event, uint32_t sample_rate,
			   float *samples, uint32_t frames);
/* One footstep/scuttle click, same contract. */
void rg_alien_step_render(uint32_t species, uint32_t seed, uint32_t sample_rate, float *samples,
			  uint32_t frames);

#endif
