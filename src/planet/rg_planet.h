#ifndef RG_PLANET_H
#define RG_PLANET_H

/* Alien planet generator.
 *
 * A mission happens on one planet. This module owns that planet: its surface
 * function, its climate and biomes, the chunked terrain that streams around the
 * player, the water and vegetation growing on it, its sky and its weather.
 *
 * Geometry model. The planet is a sphere. The playable patch is a spherical cap
 * anchored at a per-planet latitude/longitude; local coordinates are metres in
 * that anchor's tangent frame, x east, z south, y up along the anchor normal.
 * Curvature is not decorated on top of a flat world, it *is* the surface: the
 * terrain at horizontal distance d sits
 *
 *     y = displacement(x, z) - (radius - sqrt(radius^2 - d^2)) + datum
 *
 * so ground falls away exactly as on a sphere and the horizon is a real horizon.
 * The streaming radius must stay well inside `RG_PLANET_CURVATURE_LIMIT * radius`.
 *
 * One function, one surface. `rg_planet_sample_at` is the planet. The physics
 * heightfield calls `rg_planet_height`, which is that function's height field;
 * chunk meshes evaluate it at their vertices. The only difference between the
 * two is the piecewise-linear interpolation across a mesh triangle, which
 * `rg_planet_mesh_height` reproduces exactly for anything that needs to agree to
 * the centimetre (the player's own chunk is always level 0; see
 * docs/design/planet.md).
 *
 * Determinism and purity. Every function marked pure is a pure function of its
 * arguments only: no globals, no allocation, no logging, no thread affinity. The
 * same seed produces the same planet on every machine, forever. That is what
 * makes planets reproducible from a single number and what the tests assert.
 *
 * Threading. `rg_planet_sample_*`, `rg_planet_build_chunk`, `rg_planet_sky_*` and
 * `rg_planet_weather_*` may run on any thread, including jobs. The streaming
 * manager is main-thread-only (`rg_planet_stream_update`/`_pump` stateless with
 * respect to the device) and is the single owner of chunk memory.
 *
 * Allocation. Nothing here allocates per frame. `rg_planet_stream_create` takes
 * an arena it owns for its whole lifetime and preallocates every node, buffer and
 * generation slot at create time; the chunk builder writes into caller-provided
 * buffers. The per-thread scratch stack is used for transient generation state
 * and always restored.
 *
 * Device independence. The streaming manager reaches the GPU through
 * `rg_planet_mesh_sink`, so `rgcore` owns this file, `rgtests` links it without a
 * renderer, and the app binds the sink to the renderer's terrain material.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rg_job.h"
#include "rg_math.h"
#include "rg_mem.h"
#include "rg_noise.h"

#define RG_PLANET_BIOME_MAX 8
#define RG_PLANET_MAX_LOD 7

/* Base chunk edge in metres. Level L covers base << L. */
#define RG_PLANET_BASE_CHUNK_SIZE 32.0f
/* Quads per chunk edge, at every level: halving triangle density per level comes
   from doubling the chunk, which is what keeps the vertex count flat. */
#define RG_PLANET_CHUNK_QUADS 64
/* Chunks nearer than split_factor * size are subdivided. 2.0 means a leaf is at
   most twice as wide as its distance from the viewer. */
#define RG_PLANET_DEFAULT_SPLIT_FACTOR 2.0f

/* Past this fraction of the planet radius the spherical cap formula loses
   precision, so streaming never reaches it. sqrt(2*R*h) is the horizon. */
#define RG_PLANET_CURVATURE_LIMIT 0.25f

/* ------------------------------------------------------------------------- */
/* Planets                                                                   */
/* ------------------------------------------------------------------------- */

typedef enum {
	RG_PLANET_ARCH_ROCKY = 0, /* ochre and grey desert, mesas, dry canyons */
	RG_PLANET_ARCH_VOLCANIC,  /* basalt, ash, lava fissures, violent relief */
	RG_PLANET_ARCH_GLACIAL,   /* ice sheets, blue crevasses, wind sastrugi */
	RG_PLANET_ARCH_FUNGAL,    /* humid, spore haze, tall growths, wet ground */
	RG_PLANET_ARCH_CRYSTAL,   /* prismatic fields, glittering dust, thin air */
	RG_PLANET_ARCH_OCEANIC,   /* shallow seas, archipelagos, salt spray */
	RG_PLANET_ARCH_COUNT
} rg_planet_archetype;

/* Surface materials, in the order the shader sees them. Weight vectors over
   these drive both the splat stream on the mesh and the vegetation rules. */
typedef enum {
	RG_BIOME_REGOLITH = 0, /* grey basalt plains, gravel */
	RG_BIOME_DUST,         /* deep ochre dust and dunes */
	RG_BIOME_SALT,         /* alkali flats, cracked white crust */
	RG_BIOME_BASALT,       /* dark volcanic fields, glassy */
	RG_BIOME_MOSS,         /* low lichen and moss mat */
	RG_BIOME_FUNGAL,       /* growths on stalks, spore-coloured */
	RG_BIOME_CRYSTAL,      /* crystalline shards and glints */
	RG_BIOME_ICE,          /* ice sheet and packed snow */
	RG_BIOME_COUNT
} rg_planet_biome;

/* Growth shapes planted per chunk. A planet allows a subset, so a glacial world
   grows ice spikes and a fungal one grows stalks, from the same instance path. */
typedef enum {
	RG_GROWTH_TUFT = 0, /* low clump: lichen, moss, dry grass */
	RG_GROWTH_STALK,    /* tall thin stalk with a cap */
	RG_GROWTH_SHARD,    /* faceted spike, crystalline */
	RG_GROWTH_SHRUB,    /* branching bush */
	RG_GROWTH_KIND_COUNT
} rg_planet_growth;

/* Linear-light colours, gathered per role so a palette reads as a design. */
typedef struct {
	rg_vec3 rock_deep;    /* strata at the base of a cliff */
	rg_vec3 rock_light;   /* sunlit strata cap */
	rg_vec3 soil;         /* loose ground between rock */
	rg_vec3 dust;         /* the fine material wind moves */
	rg_vec3 salt;         /* evaporite crust */
	rg_vec3 flora_a;      /* dominant growth colour */
	rg_vec3 flora_b;      /* secondary growth colour */
	rg_vec3 ice;          /* snow and ice */
	rg_vec3 water_shallow;
	rg_vec3 water_deep;
	rg_vec3 foam;         /* shoreline and wave crests */
	rg_vec3 emissive;     /* lava, crystal light, bioluminescence */
	float emissive_strength;
} rg_planet_palette;

/* One biome's climate envelope and material response. */
typedef struct {
	float temperature_low;
	float temperature_high;
	float moisture_low;
	float moisture_high;
	float weight;         /* priority when envelopes overlap */
	float vegetation;     /* 0..1 growth density at full weight */
	float roughness;      /* 0..1 micro-relief in the shading normal */
	float specular;       /* 0..1, crystalline and icy surfaces trade roughness for this */
} rg_planet_biome_rule;

/* Everything that makes one planet that planet. Built by
   rg_planet_def_from_seed, never hand-written outside the archetype tables. */
typedef struct {
	uint32_t seed;
	char name[40];
	rg_planet_archetype archetype;

	/* Geometry. */
	float radius;         /* metres; 900 km to 6400 km gives real curvature */
	float datum;          /* world y of the reference surface at the anchor */
	float sea_level;      /* displacement above datum that water fills to, or a
	                         large negative number for a dry planet */
	float gravity;        /* m/s^2 */
	double day_length;    /* seconds */
	float axial_tilt;     /* radians */
	float anchor_latitude;/* radians, for the sky's sun path */

	/* Shaping, all in metres unless named otherwise. */
	float continent_frequency; /* 1/m, large landmass scale */
	float continent_amplitude;
	float continent_bias;      /* raises or lowers the whole surface vs sea level */
	float mountain_amplitude;
	float mountain_frequency;
	float mountain_sharpness;  /* ridged exponent: 1 soft hills, 4 knife ridges */
	float tectonic_scale;      /* how belt-like ranges are rather than uniform */
	float canyon_depth;
	float canyon_frequency;
	float canyon_width;        /* 0..1, wider carves bigger valleys */
	float terrace_step;        /* metres per stratum, 0 disables terracing */
	float terrace_strength;    /* 0..1 */
	float crater_density;      /* 0..1 */
	float crater_scale;        /* metres across a typical crater */
	float roughness_amplitude; /* metres of fine detail */
	float roughness_frequency; /* 1/m */
	float roughness_gain;      /* octave falloff; low gain is smooth, high is noisy */
	float dune_strength;       /* 0..1 wind-aligned ripples */
	float dune_wavelength;

	/* Climate. */
	float temperature_base;    /* 0..1 at sea level */
	float temperature_lapse;   /* lost per metre of altitude, scaled by 1/1000 */
	float temperature_variance;
	float moisture_base;       /* 0..1 away from water */
	float moisture_variance;
	float water_evaporation;   /* how much standing water humidifies the air */

	/* Life. */
	float vegetation_density;  /* global scale, 0 for a sterile planet */
	float vegetation_height;   /* metres, the largest growth */
	float vegetation_colour_jitter;
	uint32_t growth_mask;      /* bit per rg_planet_growth this planet grows */
	float growth_weights[RG_GROWTH_KIND_COUNT];

	rg_planet_palette palette;
	rg_planet_biome_rule biomes[RG_PLANET_BIOME_MAX];

	/* Sky and atmosphere (see rg_planet_sky_state for the per-frame form). */
	rg_vec3 sky_rayleigh;      /* 1/m per channel; alien atmospheres shift the hue */
	rg_vec3 sky_mie;
	float sky_rayleigh_height;
	float sky_mie_height;
	float sky_mie_g;
	rg_vec3 sun_colour;
	float sun_intensity;
	float sun_angular_radius;  /* radians; the sun's disc, which sets shadow softness */
	float sky_ambient;
	float sky_exposure;        /* EV applied by the tonemap */
	float fog_density;         /* 1/m at datum */
	float fog_falloff;         /* 1/m, exponential height fog */
	rg_vec3 fog_colour;
	float cloud_coverage;
	float cloud_altitude;
	float cloud_speed;
	float cloud_sharpness;
	rg_vec3 cloud_colour;
	float star_brightness;
	float aurora;
	float horizon_haze;

	/* Weather behaviour. */
	float weather_volatility;  /* 0..1 how often storms brew */
	float wind_base;           /* m/s */
	float dust_susceptibility; /* 0..1 how much dry ground lifts */
} rg_planet_def;

const char *rg_planet_archetype_name(rg_planet_archetype archetype);
const char *rg_planet_biome_name(rg_planet_biome biome);
/* Fills *def from a seed and an archetype. Every field is derived from the seed,
   so two planets differ in relief, climate, palette, atmosphere, gravity and day
   length, not just in noise phase. Returns false only for a null pointer. */
bool rg_planet_def_from_seed(rg_planet_def *def, uint32_t seed, rg_planet_archetype archetype);
/* Seed chosen by name, so `--planet=Tarsis` is stable across runs. */
uint32_t rg_planet_seed_from_name(const char *name);
/* Clamps and repairs a definition so sampling cannot divide by zero or invert
   an envelope. safe on any input. */
void rg_planet_def_validate(rg_planet_def *def);

/* ------------------------------------------------------------------------- */
/* Surface                                                                   */
/* ------------------------------------------------------------------------- */

typedef struct {
	float height;          /* world y of the ground */
	float displacement;    /* relief above the datum, before curvature */
	float curvature;       /* sphere drop at this point, >= 0 */
	rg_vec3 normal;        /* unit, world space */
	float slope;           /* tan of the steepest ground angle, 0 flat */
	float water_depth;     /* metres of water above the ground, 0 when dry */
	float temperature;     /* 0..1 */
	float moisture;        /* 0..1 */
	float weights[RG_PLANET_BIOME_MAX]; /* normalised biome blend, sums to 1 */
	uint32_t biome;        /* dominant biome */
	float vegetation;      /* 0..1 growth density at this point */
	float strata;          /* 0..1 position within the local stratum band */
	float rock;            /* 0..1 exposed rock against loose material */
	float wetness;         /* 0..1, standing water plus recent precipitation soak */
} rg_planet_sample;

/* The planet. Pure.

   Cost matters: a full sample costs five relief evaluations because the normal is
   a central difference of the same relief (~5 us), while a height alone is one
   (~0.9 us). Anything sampling thousands of points -- chunk meshes, shadow rays,
   bulk physics queries -- should use `rg_planet_height` plus
   `rg_planet_climate_at`, which is the same climate for the cost of two noise
   fields instead of five relief evaluations. */
void rg_planet_sample_at(const rg_planet_def *def, float x, float z, rg_planet_sample *out);

/* Climate without relief: temperature, moisture, biome weights, the dominant
   biome and vegetation density at a point. Pure. */
typedef struct {
	float temperature;
	float moisture;
	float weights[RG_PLANET_BIOME_MAX];
	uint32_t biome;
	float vegetation;
} rg_planet_climate;

void rg_planet_climate_at(const rg_planet_def *def, float x, float z, rg_planet_climate *out);

/* The single height field the physics terrain callback wraps. Identical to
   rg_planet_sample_at(def, x, z, &s).height. */
float rg_planet_height(const rg_planet_def *def, float x, float z);
rg_vec3 rg_planet_normal(const rg_planet_def *def, float x, float z);
/* Height of the piecewise-linear surface a level-`lod` chunk mesh draws, which is
   what a mesh vertex at this position would interpolate to. Agrees with
   rg_planet_height to centimetres at lod 0. */
float rg_planet_mesh_height(const rg_planet_def *def, uint32_t lod, float x, float z);
/* The sphere drop at a horizontal distance from the anchor. */
float rg_planet_curvature_drop(const rg_planet_def *def, float x, float z);
/* World y of the water surface at this point; -inf when the planet is dry. */
float rg_planet_water_height(const rg_planet_def *def, float x, float z);
/* Distance at which the ground vanishes over the horizon for an eye at height
   `eye_height` above the ground at the origin. */
float rg_planet_horizon_distance(const rg_planet_def *def, float eye_height);
/* Finds a landing site: above water, gentle, away from cave-like overhangs.
   Deterministic in salt. Returns false if none exists in the search area. */
bool rg_planet_find_landing(const rg_planet_def *def, uint32_t salt, rg_vec3 *out_ground);

/* ------------------------------------------------------------------------- */
/* Sky and weather                                                           */
/* ------------------------------------------------------------------------- */

/* Weather kinds. Which ones a planet can produce, and how often, comes from the
   seed, the archetype and the biome underfoot: a dust storm needs dust to lift, a
   snow squall needs cold ground, an ash fall needs a volcano. */
typedef enum {
	RG_WEATHER_CLEAR = 0,
	RG_WEATHER_HAZE,      /* still air, suspended dust, long light */
	RG_WEATHER_DUST,      /* driving dust: visibility down, grit in everything */
	RG_WEATHER_STORM,     /* the electrical kind: wind, rain, thunder */
	RG_WEATHER_RAIN,      /* steady rain, ground wetness climbs */
	RG_WEATHER_ASH,       /* volcanic fall: dark, acrid, settles */
	RG_WEATHER_SNOW,      /* driven snow, cold */
	RG_WEATHER_FOG,       /* a ground fog bank: no wind, no distance */
	RG_WEATHER_KIND_COUNT
} rg_planet_weather_kind;

typedef struct {
	rg_planet_weather_kind kind;
	float intensity;      /* 0..1 */
	float wind_speed;     /* m/s */
	rg_vec2 wind_direction; /* unit, x east, z south */
	float visibility;     /* metres */
	float dust;           /* 0..1 suspended dust */
	float precipitation;  /* 0..1 */
	float lightning;      /* strikes per second at full intensity */
	float elapsed;        /* seconds in the current state */
	float duration;       /* how long this state lasts, fixed when it began */
	float ground_wetness; /* 0..1, integrated from precipitation */
	float local;          /* 0..1, this point's share of the weather */
} rg_planet_weather;

typedef struct {
	rg_vec3 sun_direction;  /* unit, pointing from the ground to the sun */
	rg_vec3 sun_colour;     /* radiance, already scaled by intensity */
	float sun_intensity;
	float day_fraction;     /* 0 = midnight, 0.5 = noon */
	float sun_elevation;    /* radians above the horizon */
	rg_vec3 zenith_colour;
	rg_vec3 horizon_colour;
	rg_vec3 fog_colour;
	float fog_density;      /* 1/m at datum, after weather */
	float exposure;         /* EV for the tonemap */
	float star_visibility;
	float cloud_coverage;   /* 0..1 after weather */
	rg_vec3 cloud_colour;
	rg_vec2 cloud_offset;   /* metres, for the cloud shader's scroll */
	float aurora;
	float lightning_flash;  /* 0..1, this frame's flash */
	float wetness;          /* 0..1, global ground wetness from rain */
} rg_planet_sky_state;

/* What the audio thread needs from the weather, and nothing else. The mixer turns
   these into wind, rain, thunder and grit beds; the planet never synthesises. */
typedef struct {
	float wind;    /* 0..1 */
	float rain;    /* 0..1 */
	float thunder; /* 0..1, chance this frame */
	float rumble;  /* 0..1, the low bed under dust and ash storms */
	float grit;    /* 0..1, particles driven against the suit */
	float gust;    /* 0..1, fast variation for the wind bed */
} rg_planet_weather_audio;

void rg_planet_weather_init(rg_planet_weather *weather, const rg_planet_def *def);
/* Advances the state machine at the point the player is standing, so the biome
   underfoot decides which weather this planet can brew. A state's duration is
   fixed when it begins, so intensity ramps in and out smoothly instead of
   twitching, and the result is deterministic in (seed, position, tick) for a
   fixed dt sequence. Pure apart from `weather`. */
void rg_planet_weather_advance(rg_planet_weather *weather, const rg_planet_def *def,
			       rg_vec3 position, double dt, uint64_t tick);
/* The weather's strength at a point: the global state modulated by the biome
   there, so a dust storm rages on the dust flats and dies on the ice. Pure. */
float rg_planet_weather_local(const rg_planet_def *def, const rg_planet_weather *weather,
			      float x, float z);
/* Wind velocity in m/s at a world point: prevailing direction, gust structure,
   vertical shear above the ground, and shelter in a hollow. This is what pushes
   drones and rovers and drives the dust. Pure. */
rg_vec3 rg_planet_wind_at(const rg_planet_def *def, const rg_planet_weather *weather,
			  rg_vec3 position);
/* Suspended dust load at a point, 0..1: what thickens the air and what the
   particle and material systems read. Pure. */
float rg_planet_weather_dust_at(const rg_planet_def *def, const rg_planet_weather *weather, float x,
				float z);
/* Whether a thunderclap lands in this frame: 1.0 or 0.0, at the planet's strike
   rate. Pure, so the mixer and the sky never disagree about a strike. */
float rg_planet_sky_thunder_chance(const rg_planet_def *def, const rg_planet_weather *weather,
				   uint64_t tick);
/* Levels for the audio thread. Pure. */
void rg_planet_weather_audio_state(const rg_planet_def *def, const rg_planet_weather *weather,
				   rg_vec3 position, uint64_t tick, rg_planet_weather_audio *out);
/* Where the sun is at a given planet time. Pure. */
void rg_planet_sun(const rg_planet_def *def, double planet_time, rg_vec3 *out_direction,
		   float *out_elevation, float *out_day_fraction);
/* Everything the sky, fog, exposure and cloud shaders need this frame. Pure. */
void rg_planet_sky_evaluate(const rg_planet_def *def, const rg_planet_weather *weather,
			    double planet_time, uint64_t tick, rg_planet_sky_state *out);

/* ------------------------------------------------------------------------- */
/* Chunk geometry                                                            */
/* ------------------------------------------------------------------------- */

/* Exactly the renderer's 48-byte vertex layout: position, normal, uv, tangent. */
typedef struct {
	rg_vec3 position;
	rg_vec3 normal;
	rg_vec2 uv;
	rg_vec4 tangent; /* xyz unit, w handedness */
} rg_planet_vertex;

/* Second vertex stream: what the terrain shader needs beyond a plain PBR vertex.
   Four dominant biome weights (normalised, quantised) plus the scalars that pick
   strata banding, rock exposure, wetness and baked sky occlusion. */
typedef struct {
	uint8_t weight[4];
	uint8_t strata;
	uint8_t rock;
	uint8_t wetness;
	uint8_t sky_ao;
} rg_planet_surface_vertex;

/* One growth: a mushroom stalk, a crystal shard, a shrub. `kind` indexes the
   planet's growth table so an instanced draw can batch by type. */
typedef struct {
	rg_vec3 position;
	float scale;
	float yaw;
	uint8_t kind;
	uint8_t variant;
	uint8_t pad[2];
} rg_planet_instance;

typedef struct {
	int32_t x;
	int32_t z;
	uint32_t level;
} rg_planet_node_id;

/* One chunk's complete draw payload. `bounds` is in world space. */
typedef struct {
	const rg_planet_vertex *vertices;
	const rg_planet_surface_vertex *surface;
	const uint32_t *indices;
	uint32_t vertex_count;
	uint32_t index_count;

	const rg_planet_vertex *water_vertices;
	const uint32_t *water_indices;
	uint32_t water_vertex_count;
	uint32_t water_index_count;

	const rg_planet_instance *instances;
	uint32_t instance_count;

	rg_aabb bounds;
	rg_planet_node_id id;
} rg_planet_node_mesh;

typedef struct {
	rg_planet_vertex *vertices;
	rg_planet_surface_vertex *surface;
	uint32_t *indices;
	uint32_t vertex_capacity;
	uint32_t index_capacity;

	rg_planet_vertex *water_vertices;
	uint32_t *water_indices;
	uint32_t water_vertex_capacity;
	uint32_t water_index_capacity;

	rg_planet_instance *instances;
	uint32_t instance_capacity;
} rg_planet_mesh_buffers;

/* Buffer sizes a chunk at this level needs, including the seam skirt and the
   growth instances. Pure. */
void rg_planet_chunk_capacity(uint32_t level, uint32_t *out_vertices, uint32_t *out_indices,
			      uint32_t *out_water_vertices, uint32_t *out_water_indices,
			      uint32_t *out_instances);
/* Fills buffers with one chunk. Pure, allocation-free, any thread. Returns false
   when the buffers are too small or the node id is out of range. */
bool rg_planet_build_chunk(const rg_planet_def *def, rg_planet_node_id id,
			   rg_planet_mesh_buffers *buffers, rg_planet_node_mesh *out);

/* ------------------------------------------------------------------------- */
/* Streaming                                                                 */
/* ------------------------------------------------------------------------- */

/* Where generated chunks go. Both calls are made on the main thread from
   rg_planet_stream_pump. `upload` copies what it needs (the buffers are reused the
   moment it returns) and returns a handle the renderer understands, or 0 on
   failure. `release` frees everything behind a handle. */
typedef struct {
	void *user;
	uint64_t (*upload)(void *user, const rg_planet_node_mesh *mesh);
	void (*release)(void *user, uint64_t handle);
} rg_planet_mesh_sink;

/* One chunk to draw. The renderer draws `mesh_handle` (terrain, water and growth
   instances in one payload). */
typedef struct {
	uint64_t mesh_handle;
	rg_aabb bounds;
	rg_planet_node_id id;
} rg_planet_draw_item;

typedef struct {
	uint64_t nodes;            /* nodes in the tree */
	uint64_t ready;            /* nodes with uploaded geometry */
	uint64_t pending;          /* nodes in flight */
	uint64_t resident_bytes;   /* uploaded bytes the sink reports */
	uint64_t uploads;          /* chunks uploaded since create */
	uint64_t evictions;
	uint64_t uploads_this_frame;
	uint64_t build_nanos_this_frame;
	uint64_t peak_resident_bytes;
} rg_planet_stream_stats;

typedef struct {
	const rg_planet_def *planet;
	rg_job_system *jobs;              /* NULL runs every build inline, for tests */
	rg_planet_mesh_sink sink;
	/* Uploaded geometry the sink may hold, in bytes. Nodes are evicted furthest
	   first when a new upload would exceed it. */
	size_t geometry_budget_bytes;
	float view_distance;              /* metres; clamped to the horizon */
	float split_factor;
	uint32_t max_nodes;               /* hard capacity of the tree */
	uint32_t max_builds_in_flight;
	uint32_t max_uploads_per_frame;   /* amortises the seam on a LOD band shift */
	/* The chunk under the player is forced to this level so the ground they walk
	   on is the ground the mesh draws. */
	uint32_t player_level;
	rg_arena *arena;                  /* owned by the caller; the stream never frees */
} rg_planet_stream_desc;

typedef struct rg_planet_stream rg_planet_stream;

rg_planet_stream *rg_planet_stream_create(const rg_planet_stream_desc *desc);
/* Releases every sink handle and returns the arena to its create-time state. */
void rg_planet_stream_destroy(rg_planet_stream *stream);

/* Selects the node set for a viewer and submits builds for whatever is missing,
   within the per-frame build allowance. Returns how many builds it submitted. */
uint32_t rg_planet_stream_update(rg_planet_stream *stream, rg_vec3 viewer);
/* Uploads finished builds and evicts what the last update no longer wants.
   Main thread. Returns how many chunks were uploaded. */
uint32_t rg_planet_stream_pump(rg_planet_stream *stream);
/* Blocks until every in-flight build has been uploaded. For tests and for
   transitioning between levels of detail without a visible hole. */
void rg_planet_stream_finish(rg_planet_stream *stream);

/* Copies the current draw list. Every entry's handle is valid until the next
   update, so the renderer may keep the list for one frame. */
uint32_t rg_planet_stream_draw_list(const rg_planet_stream *stream, rg_planet_draw_item *items,
				    uint32_t capacity);
/* Node the shadow cascades or a map view should treat as the coverage centre. */
rg_vec3 rg_planet_stream_viewer(const rg_planet_stream *stream);
rg_planet_stream_stats rg_planet_stream_get_stats(const rg_planet_stream *stream);
/* Bytes one node of this level costs uploaded, used for the budget estimate. */
size_t rg_planet_node_bytes(uint32_t level);

#endif
