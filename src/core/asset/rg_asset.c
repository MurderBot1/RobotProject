#include "rg_asset.h"

#include <string.h>
#include <windows.h>

#include "../core/math/rg_noise.h"
#include "../core/mem/rg_mem.h"

/* Asset registry.
 *
 * One table of entries keyed by a hash of the descriptor. A request either hits
 * an entry (bumping its reference count and the hit counter) or claims a free
 * slot, starts an arena sized for the payload and submits exactly one generation
 * job. Jobs never upload: they fill the arena and flip a flag, and
 * rg_assets_pump on the main thread turns that flag into a device handle. That
 * split is why the cache can be exercised with a recorder instead of a device.
 *
 * Keys hash the descriptor field by field, not its raw bytes: callers fill
 * descriptors member by member, so padding is indeterminate, and a key that
 * depended on it would miss for byte-identical requests.
 */

#define RG_ASSET_DEFAULT_ENTRIES 256u
#define RG_ASSET_DEFAULT_BUDGET ((uint32_t)RG_MIB * 256u)
#define RG_ASSET_MAX_TEXTURE_SIZE 4096u
#define RG_ASSET_MAX_ENTRIES 65535u
#define RG_ASSET_KEY_SALT 0x9e3779b97f4a7c15ull
#define RG_ASSET_ARENA_SLACK (RG_KIB * 16u)
#define RG_ASSET_MAX_SUBDIVISIONS 5u
#define RG_ASSET_MAX_SEGMENTS 256u
#define RG_ASSET_MAX_RINGS 256u

typedef enum {
	RG_ASSET_KIND_MESH = 1,
	RG_ASSET_KIND_TERRAIN = 2,
	RG_ASSET_KIND_TEXTURE = 3
} rg_asset_kind;

typedef struct rg_asset_entry rg_asset_entry;

typedef union {
	rg_primitive_desc primitive;
	rg_terrain_chunk_desc terrain;
	rg_texture_gen_desc texture;
} rg_asset_descriptor;

typedef struct {
	rg_asset_entry *entry;
} rg_asset_job;

struct rg_asset_entry {
	uint64_t key;
	uint64_t handle;
	uint64_t last_used;
	size_t bytes;
	uint32_t generation;
	uint32_t refs;
	rg_asset_kind kind;
	rg_asset_state state;
	rg_mesh_bounds bounds;
	rg_arena arena;
	rg_mesh_data mesh;
	rg_texture_data texture;
	rg_asset_descriptor descriptor;
	rg_asset_job job;
	volatile LONG generated; /* 0 running, 1 ok, 2 failed: written by the job */
	bool live;
	bool resident;
};

struct rg_assets {
	rg_asset_entry *entries;
	uint32_t capacity;
	rg_job_system *jobs;
	rg_asset_sink sink;
	uint32_t budget;
	uint64_t clock;
	uint64_t total_bytes;
	uint64_t uploads;
	uint64_t cache_hits;
	uint64_t evictions;
	CRITICAL_SECTION lock;
};

static const char *const kind_debug_names[RG_TEXGEN_KIND_COUNT] = {
	"albedo", "normal", "orm", "grass", "sand", "cracked", "sky", "glow", "rust"
};

static uint32_t clamp_u32(uint32_t value, uint32_t lo, uint32_t hi)
{
	if (value < lo) {
		return lo;
	}
	if (value > hi) {
		return hi;
	}
	return value;
}

static uint32_t float_bits(float value)
{
	uint32_t bits;

	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static uint64_t key_from_words(const uint32_t *words, uint32_t count, rg_asset_kind kind)
{
	uint64_t hash = rg_hash_bytes(words, (size_t)count * sizeof(uint32_t));

	return rg_hash_u64(hash ^ ((uint64_t)kind * RG_ASSET_KEY_SALT));
}

static uint64_t key_primitive(const rg_primitive_desc *desc)
{
	uint32_t words[5];

	words[0] = (uint32_t)desc->kind;
	words[1] = desc->segments;
	words[2] = desc->rings;
	words[3] = float_bits(desc->radius);
	words[4] = float_bits(desc->height);
	return key_from_words(words, 5, RG_ASSET_KIND_MESH);
}

static uint64_t key_terrain(const rg_terrain_chunk_desc *desc)
{
	uint32_t words[11];

	words[0] = float_bits(desc->origin_x);
	words[1] = float_bits(desc->origin_z);
	words[2] = float_bits(desc->size);
	words[3] = desc->resolution;
	words[4] = desc->lod;
	words[5] = desc->seed;
	words[6] = float_bits(desc->amplitude);
	words[7] = float_bits(desc->frequency);
	words[8] = (uint32_t)desc->octaves;
	words[9] = float_bits(desc->ridged_mix);
	words[10] = float_bits(desc->warp);
	return key_from_words(words, 11, RG_ASSET_KIND_TERRAIN);
}

static uint64_t key_texture(const rg_texture_gen_desc *desc)
{
	uint32_t words[15];

	words[0] = (uint32_t)desc->kind;
	words[1] = desc->width;
	words[2] = desc->height;
	words[3] = desc->seed;
	words[4] = float_bits(desc->scale);
	words[5] = (uint32_t)desc->octaves;
	words[6] = float_bits(desc->color_a.x);
	words[7] = float_bits(desc->color_a.y);
	words[8] = float_bits(desc->color_a.z);
	words[9] = float_bits(desc->color_b.x);
	words[10] = float_bits(desc->color_b.y);
	words[11] = float_bits(desc->color_b.z);
	words[12] = float_bits(desc->roughness_base);
	words[13] = float_bits(desc->metallic_base);
	words[14] = float_bits(desc->detail_strength);
	return key_from_words(words, 15, RG_ASSET_KIND_TEXTURE);
}

/* Generous upper bounds: an arena that runs out mid-generation would turn a
 * cache miss into a failed asset, so the slack is cheaper than the risk. */
static size_t estimate_mesh_bytes(uint32_t vertices, uint32_t indices)
{
	return ((size_t)vertices * sizeof(rg_vertex) + (size_t)indices * sizeof(uint32_t)) +
	       RG_ASSET_ARENA_SLACK;
}

static size_t estimate_primitive_bytes(const rg_primitive_desc *desc)
{
	uint32_t segments = desc->segments ? clamp_u32(desc->segments, 3u, RG_ASSET_MAX_SEGMENTS)
					   : 24u;
	uint32_t rings = desc->rings ? clamp_u32(desc->rings, 1u, RG_ASSET_MAX_RINGS) : 12u;
	uint32_t subdivisions = desc->segments
					? clamp_u32(desc->segments, 1u, RG_ASSET_MAX_SUBDIVISIONS)
					: 2u;
	uint32_t cells = desc->segments ? clamp_u32(desc->segments, 1u, RG_ASSET_MAX_SEGMENTS) : 1u;
	uint32_t vertices = 0;
	uint32_t indices = 0;

	switch (desc->kind) {
	case RG_PRIMITIVE_CUBE:
		vertices = 24;
		indices = 36;
		break;
	case RG_PRIMITIVE_SPHERE: {
		uint32_t triangles = 20u;
		uint32_t level;
		for (level = 0; level < subdivisions; level++) {
			triangles *= 4u;
		}
		vertices = triangles * 3u;
		indices = triangles * 3u;
		break;
	}
	case RG_PRIMITIVE_UV_SPHERE:
		vertices = (rings + 1u) * (segments + 1u) + 2u;
		indices = (rings + 1u) * segments * 6u;
		break;
	case RG_PRIMITIVE_CAPSULE:
		vertices = (rings + 4u) * (segments + 1u) + 4u;
		indices = (rings + 3u) * segments * 6u;
		break;
	case RG_PRIMITIVE_CYLINDER:
	case RG_PRIMITIVE_CONE:
		vertices = 4u * (segments + 2u);
		indices = segments * 12u;
		break;
	case RG_PRIMITIVE_PLANE:
		vertices = (cells + 1u) * (cells + 1u);
		indices = cells * cells * 6u;
		break;
	case RG_PRIMITIVE_TORUS:
		vertices = (rings + 1u) * (segments + 1u);
		indices = rings * segments * 6u;
		break;
	default:
		return 0;
	}

	return estimate_mesh_bytes(vertices, indices);
}

static size_t estimate_terrain_bytes(const rg_terrain_chunk_desc *desc)
{
	uint32_t resolution = desc->resolution ? desc->resolution : 32u;
	uint32_t side;

	if (desc->lod >= 16u) {
		resolution = 1u;
	} else {
		resolution >>= desc->lod;
	}
	resolution = clamp_u32(resolution, 1u, 1024u);
	side = resolution + 1u;
	return estimate_mesh_bytes(side * side, resolution * resolution * 6u);
}

static size_t estimate_texture_bytes(const rg_texture_gen_desc *desc)
{
	uint32_t width = desc->width ? clamp_u32(desc->width, 1u, RG_ASSET_MAX_TEXTURE_SIZE)
				     : 2048u;
	uint32_t height = desc->height ? clamp_u32(desc->height, 1u, RG_ASSET_MAX_TEXTURE_SIZE)
				       : 2048u;
	uint32_t bpp = desc->kind == RG_TEXGEN_SKY_GRADIENT ? 1u : 4u;
	/* The chain adds a third for a square texture; half again covers the odd
	 * sizes that do not halve cleanly plus the offset table. */
	size_t base = (size_t)width * (size_t)height * bpp;

	return base + base / 2u + RG_ASSET_ARENA_SLACK;
}

/* Resolves an id to a table index and checks its generation, so a recycled slot
 * cannot resurrect a stale id. */
static bool entry_locate(const rg_assets *assets, rg_asset_id id, uint32_t *out_index)
{
	uint32_t index = id & 0xffffu;

	if (index == 0u || index > assets->capacity) {
		return false;
	}
	index -= 1u;
	if (!assets->entries[index].live || assets->entries[index].generation != (id >> 16)) {
		return false;
	}
	*out_index = index;
	return true;
}

static rg_asset_id entry_id(const rg_asset_entry *entry, uint32_t index)
{
	return (entry->generation << 16) | (index + 1u);
}

static uint32_t entry_claim(rg_assets *assets)
{
	uint32_t index;

	for (index = 0; index < assets->capacity; index++) {
		if (!assets->entries[index].live) {
			return index;
		}
	}
	return UINT32_MAX;
}

/* The mesh for a chunk is generated from these params, and every query about the
   ground goes through rg_terrain_height. The two structs are deliberately the
   same seven fields in the same order: base_height was the one this copy missed,
   which built every chunk mesh against a field based at zero. Keep the list
   explicit so a field added to one struct cannot be silently dropped here. */
void rg_terrain_params_from_chunk(const rg_terrain_chunk_desc *chunk,
				  rg_terrain_params *out)
{
	if (!chunk || !out) {
		return;
	}

	memset(out, 0, sizeof *out);
	out->seed = chunk->seed;
	out->amplitude = chunk->amplitude;
	out->frequency = chunk->frequency;
	out->octaves = chunk->octaves;
	out->ridged_mix = chunk->ridged_mix;
	out->warp = chunk->warp;
	out->base_height = chunk->base_height;
}

static void asset_generate_job(void *data)
{
	rg_asset_job *job = (rg_asset_job *)data;
	rg_asset_entry *entry = job->entry;
	bool ok = false;

	switch (entry->kind) {
	case RG_ASSET_KIND_MESH:
		ok = rg_mesh_generate_primitive(&entry->descriptor.primitive, &entry->mesh,
						&entry->arena);
		break;
	case RG_ASSET_KIND_TERRAIN: {
		rg_terrain_params params;
		const rg_terrain_chunk_desc *chunk = &entry->descriptor.terrain;

		rg_terrain_params_from_chunk(chunk, &params);
		ok = rg_mesh_generate_terrain_chunk(chunk, &params, &entry->mesh, &entry->arena);
		break;
	}
	case RG_ASSET_KIND_TEXTURE:
		ok = rg_texture_generate(&entry->descriptor.texture, &entry->texture,
					 &entry->arena);
		break;
	default:
		break;
	}

	InterlockedExchange(&entry->generated, ok ? 1 : 2);
}

static bool asset_upload(rg_assets *assets, rg_asset_entry *entry)
{
	const rg_asset_sink *sink = &assets->sink;

	switch (entry->kind) {
	case RG_ASSET_KIND_MESH:
	case RG_ASSET_KIND_TERRAIN:
		if (!sink->upload_mesh) {
			return false;
		}
		entry->handle = sink->upload_mesh(sink->user, &entry->mesh);
		entry->bounds = entry->mesh.bounds;
		return entry->handle != 0;
	case RG_ASSET_KIND_TEXTURE: {
		rg_texture_desc desc;
		rg_texgen_kind kind = entry->descriptor.texture.kind;

		if (!sink->upload_texture) {
			return false;
		}
		memset(&desc, 0, sizeof(desc));
		desc.width = entry->texture.width;
		desc.height = entry->texture.height;
		desc.format = entry->texture.format;
		desc.generate_mips = entry->texture.mip_count > 1u;
		/* Only the sky is a single painted ramp; everything else is a surface
		 * swatch that must tile. */
		desc.repeat = kind != RG_TEXGEN_SKY_GRADIENT;
		desc.debug_name = (kind >= 0 && kind < RG_TEXGEN_KIND_COUNT)
					  ? kind_debug_names[kind]
					  : "texture";
		entry->handle = 0;
		sink->upload_texture(sink->user, &desc, &entry->texture, &entry->handle);
		return entry->handle != 0;
	}
	default:
		return false;
	}
}

static void entry_unload(rg_assets *assets, rg_asset_entry *entry, bool evicted)
{
	const rg_asset_sink *sink = &assets->sink;

	if (entry->resident) {
		if (entry->kind == RG_ASSET_KIND_TEXTURE) {
			if (sink->release_texture) {
				sink->release_texture(sink->user, entry->handle);
			}
		} else if (sink->release_mesh) {
			sink->release_mesh(sink->user, entry->handle);
		}
		assets->total_bytes -= entry->bytes;
		entry->resident = false;
		entry->bytes = 0;
	}
	if (entry->arena.base) {
		rg_arena_release(&entry->arena);
	}
	entry->live = false;
	if (evicted) {
		assets->evictions++;
	}
}

static void assets_evict_over_budget(rg_assets *assets)
{
	while (assets->total_bytes > assets->budget) {
		uint32_t best = UINT32_MAX;
		uint64_t oldest = UINT64_MAX;
		uint32_t index;

		for (index = 0; index < assets->capacity; index++) {
			const rg_asset_entry *entry = &assets->entries[index];

			if (!entry->live || entry->refs != 0u) {
				continue;
			}
			if (entry->state != RG_ASSET_READY && entry->state != RG_ASSET_FAILED) {
				continue;
			}
			if (entry->last_used < oldest) {
				oldest = entry->last_used;
				best = index;
			}
		}
		if (best == UINT32_MAX) {
			/* Everything left is referenced or still generating: the caller is
			 * asking to keep more live than the budget allows, which is legal. */
			break;
		}
		entry_unload(assets, &assets->entries[best], true);
	}
}

static rg_asset_id asset_request(rg_assets *assets, rg_asset_kind kind, uint64_t key,
				 const void *descriptor, size_t descriptor_size, size_t arena_bytes)
{
	rg_asset_entry *entry;
	rg_asset_id id;
	uint32_t index;
	uint32_t generation;

	if (!assets || arena_bytes == 0u) {
		return RG_ASSET_NONE;
	}

	EnterCriticalSection(&assets->lock);
	for (index = 0; index < assets->capacity; index++) {
		entry = &assets->entries[index];
		if (entry->live && entry->key == key && entry->kind == kind) {
			entry->refs++;
			entry->last_used = ++assets->clock;
			assets->cache_hits++;
			id = entry_id(entry, index);
			LeaveCriticalSection(&assets->lock);
			return id;
		}
	}

	index = entry_claim(assets);
	if (index == UINT32_MAX) {
		LeaveCriticalSection(&assets->lock);
		return RG_ASSET_NONE;
	}

	entry = &assets->entries[index];
	/* The generation shares the id with the slot index in 16 bits, so it wraps
	 * instead of growing past them: otherwise a recycled slot would hand out ids
	 * whose generation field no longer matches and the entry could never be
	 * found again. */
	generation = entry->generation + 1u;
	if (generation > 0xffffu) {
		generation = 1u;
	}
	memset(entry, 0, sizeof(*entry));
	entry->generation = generation;
	entry->key = key;
	entry->kind = kind;
	entry->state = RG_ASSET_PENDING;
	entry->live = true;
	entry->refs = 1u;
	entry->last_used = ++assets->clock;
	entry->job.entry = entry;
	memcpy(&entry->descriptor, descriptor, descriptor_size);

	if (!rg_arena_create(&entry->arena, arena_bytes, "rg_asset")) {
		entry->live = false;
		entry->state = RG_ASSET_FAILED;
		LeaveCriticalSection(&assets->lock);
		return RG_ASSET_NONE;
	}
	id = entry_id(entry, index);
	LeaveCriticalSection(&assets->lock);

	if (assets->jobs) {
		rg_job_desc job;
		job.function = asset_generate_job;
		job.data = &entry->job;
		job.group = RG_JOB_GROUP_ASSET;
		job.counter = NULL;
		rg_job_run(assets->jobs, job);
	} else {
		asset_generate_job(&entry->job);
	}

	return id;
}

bool rg_assets_create(rg_assets **out_assets, const rg_assets_config *config, rg_job_system *jobs,
		      const rg_asset_sink *sink)
{
	rg_assets *assets;

	if (!out_assets || !sink || !sink->upload_mesh || !sink->upload_texture) {
		return false;
	}

	assets = rg_calloc(1, sizeof(*assets));
	if (!assets) {
		return false;
	}

	assets->capacity = config && config->max_entries ? clamp_u32(config->max_entries, 1u,
								    RG_ASSET_MAX_ENTRIES)
							 : RG_ASSET_DEFAULT_ENTRIES;
	assets->budget = config && config->cpu_budget_bytes ? config->cpu_budget_bytes
							   : RG_ASSET_DEFAULT_BUDGET;
	assets->jobs = jobs;
	assets->sink = *sink;
	assets->entries = rg_calloc(assets->capacity, sizeof(rg_asset_entry));
	if (!assets->entries) {
		rg_free(assets);
		return false;
	}

	InitializeCriticalSection(&assets->lock);
	*out_assets = assets;
	return true;
}

void rg_assets_destroy(rg_assets *assets)
{
	uint32_t index;

	if (!assets) {
		return;
	}
	/* Jobs write into their entry, so they have to be finished before the table
	 * goes away. The caller still owns the job system. */
	if (assets->jobs) {
		rg_job_wait_all(assets->jobs);
	}
	for (index = 0; index < assets->capacity; index++) {
		if (assets->entries[index].live) {
			entry_unload(assets, &assets->entries[index], false);
		}
	}
	DeleteCriticalSection(&assets->lock);
	rg_free(assets->entries);
	rg_free(assets);
}

void rg_assets_pump(rg_assets *assets)
{
	uint32_t index;

	if (!assets) {
		return;
	}

	EnterCriticalSection(&assets->lock);
	for (index = 0; index < assets->capacity; index++) {
		rg_asset_entry *entry = &assets->entries[index];
		LONG generated;

		if (!entry->live || entry->state != RG_ASSET_PENDING) {
			continue;
		}
		generated = InterlockedCompareExchange(&entry->generated, 0, 0);
		if (generated == 0) {
			continue;
		}
		/* The fence in the compare-exchange pairs with the one the job used, so
		 * the payload it wrote is visible here. */
		if (generated == 1 && asset_upload(assets, entry)) {
			entry->state = RG_ASSET_READY;
			entry->resident = true;
			entry->bytes = entry->arena.used;
			assets->total_bytes += entry->bytes;
			assets->uploads++;
		} else {
			entry->state = RG_ASSET_FAILED;
		}
	}
	assets_evict_over_budget(assets);
	LeaveCriticalSection(&assets->lock);
}

rg_assets_stats rg_assets_get_stats(const rg_assets *assets)
{
	rg_assets_stats stats;
	uint32_t index;

	memset(&stats, 0, sizeof(stats));
	if (!assets) {
		return stats;
	}

	for (index = 0; index < assets->capacity; index++) {
		const rg_asset_entry *entry = &assets->entries[index];

		if (!entry->live) {
			continue;
		}
		stats.entries++;
		if (entry->state == RG_ASSET_PENDING) {
			stats.pending++;
		} else if (entry->state == RG_ASSET_READY) {
			stats.ready++;
		}
	}

	stats.cpu_bytes = assets->total_bytes;
	stats.uploads = assets->uploads;
	stats.cache_hits = assets->cache_hits;
	stats.evictions = assets->evictions;
	return stats;
}

void rg_assets_set_budget(rg_assets *assets, uint32_t cpu_budget_bytes)
{
	if (!assets) {
		return;
	}
	EnterCriticalSection(&assets->lock);
	assets->budget = cpu_budget_bytes;
	assets_evict_over_budget(assets);
	LeaveCriticalSection(&assets->lock);
}

rg_asset_id rg_assets_request_mesh(rg_assets *assets, const rg_primitive_desc *desc)
{
	if (!desc) {
		return RG_ASSET_NONE;
	}
	return asset_request(assets, RG_ASSET_KIND_MESH, key_primitive(desc), desc, sizeof(*desc),
			     estimate_primitive_bytes(desc));
}

rg_asset_id rg_assets_request_terrain(rg_assets *assets, const rg_terrain_chunk_desc *desc)
{
	if (!desc) {
		return RG_ASSET_NONE;
	}
	return asset_request(assets, RG_ASSET_KIND_TERRAIN, key_terrain(desc), desc, sizeof(*desc),
			     estimate_terrain_bytes(desc));
}

rg_asset_id rg_assets_request_texture(rg_assets *assets, const rg_texture_gen_desc *desc)
{
	if (!desc) {
		return RG_ASSET_NONE;
	}
	return asset_request(assets, RG_ASSET_KIND_TEXTURE, key_texture(desc), desc, sizeof(*desc),
			     estimate_texture_bytes(desc));
}

void rg_assets_retain(rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE) {
		return;
	}
	EnterCriticalSection(&assets->lock);
	if (entry_locate(assets, id, &index)) {
		assets->entries[index].refs++;
		assets->entries[index].last_used = ++assets->clock;
	}
	LeaveCriticalSection(&assets->lock);
}

void rg_assets_release(rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE) {
		return;
	}
	EnterCriticalSection(&assets->lock);
	if (entry_locate(assets, id, &index) && assets->entries[index].refs > 0u) {
		assets->entries[index].refs--;
	}
	LeaveCriticalSection(&assets->lock);
}

rg_asset_state rg_assets_state(const rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE || !entry_locate(assets, id, &index)) {
		return RG_ASSET_FAILED;
	}
	return assets->entries[index].state;
}

uint64_t rg_assets_mesh(const rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE || !entry_locate(assets, id, &index)) {
		return 0;
	}
	if (assets->entries[index].state != RG_ASSET_READY ||
	    assets->entries[index].kind == RG_ASSET_KIND_TEXTURE) {
		return 0;
	}
	return assets->entries[index].handle;
}

uint64_t rg_assets_texture(const rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE || !entry_locate(assets, id, &index)) {
		return 0;
	}
	if (assets->entries[index].state != RG_ASSET_READY ||
	    assets->entries[index].kind != RG_ASSET_KIND_TEXTURE) {
		return 0;
	}
	return assets->entries[index].handle;
}

const rg_mesh_bounds *rg_assets_bounds(const rg_assets *assets, rg_asset_id id)
{
	uint32_t index;

	if (!assets || id == RG_ASSET_NONE || !entry_locate(assets, id, &index)) {
		return NULL;
	}
	if (assets->entries[index].state != RG_ASSET_READY ||
	    assets->entries[index].kind == RG_ASSET_KIND_TEXTURE) {
		return NULL;
	}
	return &assets->entries[index].bounds;
}
