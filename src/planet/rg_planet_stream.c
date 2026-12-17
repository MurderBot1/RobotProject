/* Alien planet chunk streaming scheduler.
 *
 * A quadtree forest over the anchor tangent plane. A node at level L covers a
 * square of `RG_PLANET_BASE_CHUNK_SIZE << L` metres; it subdivides while its
 * distance from the viewer to its own box is under `split_factor * size`, so a
 * leaf is at most twice as wide as it is far. The single node holding the viewer
 * is forced to `player_level` and never subdivided past it, so the ground the
 * player walks on is the ground the mesh draws.
 *
 * Contract.
 *  - Every node, generation slot and buffer is allocated from the caller's arena
 *    at create. Nothing below allocates: `_update` walks preallocated stacks and
 *    result lists, `_pump` uploads through the sink, `_finish` blocks.
 *  - A subdivided node keeps drawing its own mesh until all four children have
 *    uploaded, so refining never opens a hole. Children are drawn all together
 *    or not at all, so a seam never shows two surface levels at once.
 *  - Threading: `_create`, `_update`, `_pump`, `_finish`, `_destroy`, `_draw_list`
 *    and `_get_stats` are main-thread only. Build jobs run on `desc->jobs` in
 *    `RG_JOB_GROUP_ASSET` and touch only their own generation slot; with
 *    `jobs == NULL` the build runs inline on the calling thread, which is what
 *    keeps the tests deterministic and single-threaded.
 *  - `_destroy` releases every sink handle, waits for anything still building and
 *    returns the arena to exactly the mark it had at create.
 *
 * Memory. Node pool `max_nodes` entries, `max_builds_in_flight` generation slots
 * sized for the largest chunk level, and three `max_nodes`-wide index arrays.
 * The caller's arena therefore wants roughly
 *   max_nodes * ~130 B + 12 B * max_nodes
 *     + max_builds_in_flight * bytes of chunk buffers for the coarsest level,
 * which `rg_planet_node_bytes(RG_PLANET_MAX_LOD) * max_builds_in_flight` covers
 * with room to spare.
 */

#include "rg_planet.h"

#include <math.h>
#include <string.h>

#include <windows.h>

#define STREAM_CHILDREN 4
#define STREAM_MAX_ROOTS 1024
#define STREAM_MAX_SLOTS 64
/* Frames a node survives without being wanted before it is torn down, so a view
   that oscillates on a cell boundary does not rebuild the same chunk forever. */
#define STREAM_KEEP_FRAMES 8
/* Frames to wait before retrying a build the budget refused, so a stream whose
   budget cannot fit a chunk never re-uploads the same one every single frame. */
#define STREAM_RETRY_FRAMES 32
#define STREAM_RELIEF_STEPS 8
#define STREAM_DEFAULT_MAX_NODES 4096
#define STREAM_DEFAULT_IN_FLIGHT 4
#define STREAM_DEFAULT_UPLOADS 4
#define STREAM_FINISH_LIMIT 1000000

enum {
	STREAM_BUILD_RUNNING = 0,
	STREAM_BUILD_OK = 1,
	STREAM_BUILD_FAILED = 2
};

typedef struct {
	uint64_t handle;
	size_t bytes;
	rg_aabb cell;
	rg_aabb bounds;
	rg_planet_node_id id;
	float distance;
	int32_t child[STREAM_CHILDREN];
	int32_t parent;
	int32_t slot;
	int32_t next_live;
	int32_t prev_live;
	int32_t next_free;
	uint32_t generation;
	uint32_t wanted_frame;
	uint32_t retry_frame;
	uint8_t has_mesh;
	uint8_t covers;
	uint8_t covers_by_children;
	uint8_t mesh_needed;
	uint8_t fills;
	uint8_t drawn;
	uint8_t hidden;
	uint8_t rejected;
} stream_node;

typedef struct {
	rg_planet_mesh_buffers buffers;
	rg_planet_node_mesh mesh;
	rg_job_counter *counter;
	const rg_planet_def *planet;
	int64_t frequency;
	int32_t node_index;
	uint32_t node_generation;
	uint64_t nanos;
	LONG done;
	uint8_t in_use;
} stream_slot;

struct rg_planet_stream {
	rg_planet_stream_desc desc;
	rg_planet_def planet;
	rg_arena_mark mark;

	stream_node *nodes;
	uint32_t node_capacity;
	uint32_t live_count;
	uint32_t ready_count;
	int32_t live_head;
	int32_t free_head;

	stream_slot *slots;
	uint32_t slot_capacity;
	uint32_t slots_in_use;

	int32_t *visit;
	int32_t *stack;
	int32_t *candidates;
	int32_t *roots;
	uint32_t visit_count;
	uint32_t stack_count;
	uint32_t candidate_count;
	uint32_t candidate_cursor;
	uint32_t root_count;

	rg_aabb player_box;
	rg_vec3 viewer;
	float view_distance;
	float split_factor;
	float y_low;
	float y_high;

	uint64_t resident_bytes;
	uint64_t peak_resident_bytes;
	uint64_t uploads;
	uint64_t evictions;
	uint64_t uploads_this_frame;
	uint64_t build_nanos_this_frame;
	int64_t frequency;
	uint32_t frame;
};

static int64_t stream_now_nanos(int64_t frequency)
{
	LARGE_INTEGER counter;

	QueryPerformanceCounter(&counter);
	if (frequency <= 0) {
		return 0;
	}
	return (int64_t)(((double)counter.QuadPart * 1000000000.0) / (double)frequency);
}

static float stream_level_size(uint32_t level)
{
	return RG_PLANET_BASE_CHUNK_SIZE * (float)(1u << level);
}

static rg_aabb stream_cell_box(const rg_planet_stream *stream, uint32_t level, int32_t cx,
			       int32_t cz)
{
	float size = stream_level_size(level);
	rg_aabb box;

	box.min = rg_v3((float)cx * size, stream->y_low, (float)cz * size);
	box.max = rg_v3((float)cx * size + size, stream->y_high, (float)cz * size + size);
	return box;
}

/* Distance from a point to the nearest point of a box, zero inside. */
static float stream_box_distance(rg_aabb box, rg_vec3 point)
{
	float dx = 0.0f;
	float dy = 0.0f;
	float dz = 0.0f;

	if (point.x < box.min.x) {
		dx = box.min.x - point.x;
	} else if (point.x > box.max.x) {
		dx = point.x - box.max.x;
	}
	if (point.y < box.min.y) {
		dy = box.min.y - point.y;
	} else if (point.y > box.max.y) {
		dy = point.y - box.max.y;
	}
	if (point.z < box.min.z) {
		dz = box.min.z - point.z;
	} else if (point.z > box.max.z) {
		dz = point.z - box.max.z;
	}
	return sqrtf(dx * dx + dy * dy + dz * dz);
}

static bool stream_box_holds(rg_aabb box, rg_vec3 point)
{
	return point.x >= box.min.x && point.x < box.max.x && point.z >= box.min.z &&
	       point.z < box.max.z;
}

/* True when two boxes share any ground, including a single edge or corner. */
static bool stream_boxes_touch(rg_aabb a, rg_aabb b)
{
	return a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.z <= b.max.z && a.max.z >= b.min.z;
}

static stream_node *stream_node_at(rg_planet_stream *stream, int32_t index)
{
	if (index < 0 || (uint32_t)index >= stream->node_capacity) {
		return NULL;
	}
	return &stream->nodes[index];
}

static void stream_release_mesh(rg_planet_stream *stream, stream_node *node)
{
	if (!node->has_mesh) {
		return;
	}
	if (stream->desc.sink.release) {
		stream->desc.sink.release(stream->desc.sink.user, node->handle);
	}
	stream->resident_bytes = stream->resident_bytes > node->bytes
					 ? stream->resident_bytes - node->bytes
					 : 0;
	if (stream->ready_count > 0) {
		stream->ready_count--;
	}
	node->handle = 0;
	node->bytes = 0;
	node->has_mesh = 0;
}

static void stream_root_remove(rg_planet_stream *stream, int32_t index)
{
	uint32_t i;

	for (i = 0; i < stream->root_count; i++) {
		if (stream->roots[i] == index) {
			stream->roots[i] = stream->roots[stream->root_count - 1];
			stream->root_count--;
			return;
		}
	}
}

static void stream_node_free(rg_planet_stream *stream, int32_t index)
{
	stream_node *node = stream_node_at(stream, index);
	uint32_t slot;

	if (!node) {
		return;
	}
	for (slot = 0; slot < STREAM_CHILDREN; slot++) {
		int32_t child = node->child[slot];

		if (child >= 0) {
			stream_node_free(stream, child);
			node = &stream->nodes[index];
			node->child[slot] = -1;
		}
	}
	stream_release_mesh(stream, node);
	if (node->prev_live >= 0) {
		stream->nodes[node->prev_live].next_live = node->next_live;
	} else {
		stream->live_head = node->next_live;
	}
	if (node->next_live >= 0) {
		stream->nodes[node->next_live].prev_live = node->prev_live;
	}
	if (node->parent >= 0) {
		stream_node *parent = &stream->nodes[node->parent];

		for (slot = 0; slot < STREAM_CHILDREN; slot++) {
			if (parent->child[slot] == index) {
				parent->child[slot] = -1;
			}
		}
	}
	node->generation++;
	node->next_free = stream->free_head;
	stream->free_head = index;
	node->prev_live = -1;
	node->next_live = -1;
	if (stream->live_count > 0) {
		stream->live_count--;
	}
}

static int32_t stream_node_alloc(rg_planet_stream *stream, uint32_t level, int32_t cx, int32_t cz,
				 int32_t parent)
{
	int32_t index = stream->free_head;
	stream_node *node;
	uint32_t generation;

	if (index < 0) {
		return -1;
	}
	node = &stream->nodes[index];
	generation = node->generation + 1;
	stream->free_head = node->next_free;
	memset(node, 0, sizeof *node);
	node->generation = generation;
	node->parent = parent;
	node->slot = -1;
	node->child[0] = -1;
	node->child[1] = -1;
	node->child[2] = -1;
	node->child[3] = -1;
	node->id.x = cx;
	node->id.z = cz;
	node->id.level = level;
	node->cell = stream_cell_box(stream, level, cx, cz);
	node->next_live = stream->live_head;
	node->prev_live = -1;
	if (stream->live_head >= 0) {
		stream->nodes[stream->live_head].prev_live = index;
	}
	stream->live_head = index;
	stream->live_count++;
	return index;
}

static int32_t stream_root_get_or_create(rg_planet_stream *stream, int32_t cx, int32_t cz)
{
	uint32_t i;

	for (i = 0; i < stream->root_count; i++) {
		stream_node *node = &stream->nodes[stream->roots[i]];

		if (node->id.x == cx && node->id.z == cz) {
			return stream->roots[i];
		}
	}
	if (stream->root_count >= STREAM_MAX_ROOTS) {
		return -1;
	}
	i = (uint32_t)stream_node_alloc(stream, RG_PLANET_MAX_LOD, cx, cz, -1);
	if ((int32_t)i < 0) {
		return -1;
	}
	stream->roots[stream->root_count++] = (int32_t)i;
	return (int32_t)i;
}

static int32_t stream_child_get_or_create(rg_planet_stream *stream, int32_t parent_index,
					  uint32_t slot)
{
	stream_node *parent = &stream->nodes[parent_index];
	int32_t child = parent->child[slot];
	int32_t cx;
	int32_t cz;

	if (child >= 0) {
		return child;
	}
	cx = parent->id.x * 2 + (int32_t)(slot & 1u);
	cz = parent->id.z * 2 + (int32_t)((slot >> 1) & 1u);
	child = stream_node_alloc(stream, parent->id.level - 1, cx, cz, parent_index);
	if (child >= 0) {
		parent = &stream->nodes[parent_index];
		parent->child[slot] = child;
	}
	return child;
}

static void stream_push(rg_planet_stream *stream, int32_t index, float distance)
{
	stream_node *node = &stream->nodes[index];

	if (node->rejected && stream->frame >= node->retry_frame) {
		node->rejected = 0;
	}
	node->distance = distance;
	node->wanted_frame = stream->frame;
	node->hidden = 0;
	if (stream->visit_count < stream->node_capacity) {
		stream->visit[stream->visit_count++] = index;
	}
	if (stream->stack_count < stream->node_capacity) {
		stream->stack[stream->stack_count++] = index;
	}
}

static rg_aabb stream_mesh_bounds(const stream_slot *slot, rg_aabb fallback)
{
	rg_aabb bounds = slot->mesh.bounds;

	if (!(bounds.max.x > bounds.min.x && bounds.max.y > bounds.min.y &&
	      bounds.max.z > bounds.min.z)) {
		return fallback;
	}
	return bounds;
}

static void stream_build_job(void *data)
{
	stream_slot *slot = (stream_slot *)data;
	rg_planet_node_mesh mesh;
	bool ok;
	int64_t start;

	memset(&mesh, 0, sizeof mesh);
	mesh.id = slot->mesh.id;
	start = stream_now_nanos(slot->frequency);
	ok = rg_planet_build_chunk(slot->planet, slot->mesh.id, &slot->buffers, &mesh);
	slot->nanos = (uint64_t)(stream_now_nanos(slot->frequency) - start);
	slot->mesh = mesh;
	__atomic_store_n(&slot->done, ok ? STREAM_BUILD_OK : STREAM_BUILD_FAILED, __ATOMIC_RELEASE);
}

static bool stream_submit(rg_planet_stream *stream, int32_t node_index)
{
	stream_node *node = stream_node_at(stream, node_index);
	stream_slot *slot = NULL;
	uint32_t i;

	if (!node) {
		return false;
	}
	for (i = 0; i < stream->slot_capacity; i++) {
		if (!stream->slots[i].in_use) {
			slot = &stream->slots[i];
			break;
		}
	}
	if (!slot) {
		return false;
	}
	slot->in_use = 1;
	slot->node_index = node_index;
	slot->node_generation = node->generation;
	slot->nanos = 0;
	slot->mesh.id = node->id;
	slot->planet = &stream->planet;
	slot->frequency = stream->frequency;
	__atomic_store_n(&slot->done, STREAM_BUILD_RUNNING, __ATOMIC_RELAXED);
	stream->slots_in_use++;
	node->slot = (int32_t)(slot - stream->slots);
	if (stream->desc.jobs) {
		rg_job_desc desc;

		rg_job_counter_add(stream->desc.jobs, slot->counter, 1);
		desc.function = stream_build_job;
		desc.data = slot;
		desc.group = RG_JOB_GROUP_ASSET;
		desc.counter = slot->counter;
		rg_job_run(stream->desc.jobs, desc);
	} else {
		stream_build_job(slot);
	}
	return true;
}

/* Furthest resident node the current cut does not need, or -1 when every node
   with geometry is wanted or building. */
static int32_t stream_furthest_spare(rg_planet_stream *stream, int32_t keep)
{
	int32_t index = stream->live_head;
	int32_t best = -1;
	float best_distance = -1.0f;

	while (index >= 0) {
		stream_node *node = &stream->nodes[index];
		int32_t next = node->next_live;

		if (index != keep && node->has_mesh && node->slot < 0) {
			bool spare = node->wanted_frame != stream->frame || !node->mesh_needed;

			if (spare) {
				float distance = stream_box_distance(node->cell, stream->viewer);

				if (distance > best_distance) {
					best_distance = distance;
					best = index;
				}
			}
		}
		index = next;
	}
	return best;
}

static void stream_prune(rg_planet_stream *stream)
{
	int32_t index = stream->live_head;

	while (index >= 0) {
		stream_node *node = &stream->nodes[index];
		int32_t next = node->next_live;

		if (node->wanted_frame != stream->frame &&
		    stream->frame - node->wanted_frame > STREAM_KEEP_FRAMES && node->slot < 0) {
			bool has_child = node->child[0] >= 0 || node->child[1] >= 0 ||
					 node->child[2] >= 0 || node->child[3] >= 0;

			if (!has_child) {
				if (node->parent < 0) {
					stream_root_remove(stream, index);
				}
				stream_node_free(stream, index);
			}
		}
		index = next;
	}
}

uint32_t rg_planet_stream_pump(rg_planet_stream *stream)
{
	uint32_t uploaded = 0;
	uint32_t i;

	if (!stream) {
		return 0;
	}
	stream_prune(stream);
	for (i = 0; i < stream->slot_capacity && uploaded < stream->desc.max_uploads_per_frame; i++) {
		stream_slot *slot = &stream->slots[i];
		stream_node *node;
		LONG state;
		size_t bytes;
		uint64_t handle;

		if (!slot->in_use) {
			continue;
		}
		state = __atomic_load_n(&slot->done, __ATOMIC_ACQUIRE);
		if (state == STREAM_BUILD_RUNNING) {
			continue;
		}
		node = stream_node_at(stream, slot->node_index);
		slot->in_use = 0;
		if (stream->slots_in_use > 0) {
			stream->slots_in_use--;
		}
		stream->build_nanos_this_frame += slot->nanos;
		if (!node || node->generation != slot->node_generation || node->slot != (int32_t)i) {
			continue;
		}
		node->slot = -1;
		if (state == STREAM_BUILD_FAILED) {
			node->rejected = 1;
			node->retry_frame = stream->frame + STREAM_RETRY_FRAMES;
			continue;
		}
		if (node->has_mesh) {
			continue;
		}
		bytes = rg_planet_node_bytes(node->id.level);
		while (stream->resident_bytes + bytes > stream->desc.geometry_budget_bytes) {
			int32_t victim = stream_furthest_spare(stream, slot->node_index);

			if (victim < 0) {
				break;
			}
			stream_release_mesh(stream, &stream->nodes[victim]);
			stream->evictions++;
		}
		if (stream->resident_bytes + bytes > stream->desc.geometry_budget_bytes) {
			node->rejected = 1;
			node->retry_frame = stream->frame + STREAM_RETRY_FRAMES;
			continue;
		}
		handle = stream->desc.sink.upload ? stream->desc.sink.upload(stream->desc.sink.user,
									    &slot->mesh)
						  : 0;
		if (!handle) {
			node->rejected = 1;
			node->retry_frame = stream->frame + STREAM_RETRY_FRAMES;
			continue;
		}
		node->handle = handle;
		node->has_mesh = 1;
		node->bytes = bytes;
		node->bounds = stream_mesh_bounds(slot, node->cell);
		stream->resident_bytes += bytes;
		if (stream->resident_bytes > stream->peak_resident_bytes) {
			stream->peak_resident_bytes = stream->resident_bytes;
		}
		stream->ready_count++;
		stream->uploads++;
		uploaded++;
	}
	stream->uploads_this_frame = uploaded;
	return uploaded;
}

uint32_t rg_planet_stream_update(rg_planet_stream *stream, rg_vec3 viewer)
{
	uint32_t submitted = 0;
	uint32_t allowance;
	uint32_t i;
	float radius;
	float top_size;
	int32_t min_x;
	int32_t max_x;
	int32_t min_z;
	int32_t max_z;
	float player_size;
	float player_x;
	float player_z;
	int32_t cx;
	int32_t cz;

	if (!stream) {
		return 0;
	}
	stream->frame++;
	stream->viewer = viewer;
	stream->visit_count = 0;
	stream->stack_count = 0;
	stream->candidate_count = 0;
	stream->candidate_cursor = 0;
	stream->uploads_this_frame = 0;
	stream->build_nanos_this_frame = 0;

	player_size = stream_level_size(stream->desc.player_level);
	player_x = floorf(viewer.x / player_size) * player_size;
	player_z = floorf(viewer.z / player_size) * player_size;
	stream->player_box.min = rg_v3(player_x, stream->y_low, player_z);
	stream->player_box.max =
		rg_v3(player_x + player_size, stream->y_high, player_z + player_size);

	radius = stream->view_distance;
	top_size = stream_level_size(RG_PLANET_MAX_LOD);
	min_x = (int32_t)floorf((viewer.x - radius) / top_size);
	max_x = (int32_t)floorf((viewer.x + radius) / top_size);
	min_z = (int32_t)floorf((viewer.z - radius) / top_size);
	max_z = (int32_t)floorf((viewer.z + radius) / top_size);

	for (cz = min_z; cz <= max_z; cz++) {
		for (cx = min_x; cx <= max_x; cx++) {
			float distance =
				stream_box_distance(stream_cell_box(stream, RG_PLANET_MAX_LOD, cx, cz),
						    viewer);
			int32_t index;

			if (distance > radius) {
				continue;
			}
			index = stream_root_get_or_create(stream, cx, cz);
			if (index < 0) {
				continue;
			}
			stream_push(stream, index, distance);
		}
	}

	while (stream->stack_count > 0) {
		int32_t index = stream->stack[--stream->stack_count];
		stream_node *node = &stream->nodes[index];
		float size = stream_level_size(node->id.level);
		bool split = false;
		uint32_t slot;

		if (node->id.level > 0) {
			if (stream_box_holds(node->cell, viewer)) {
				/* Every ancestor of the player's chunk must split so the
				   descent reaches it, and the chunk itself is exactly
				   player_level: finer is wasted, coarser breaks the ground
				   the player walks on. */
				split = node->id.level != stream->desc.player_level;
			} else {
				/* A coarse forced player chunk would leave its neighbours
				   two levels finer, so they stop at one level finer. */
				bool capped = stream->desc.player_level > 0 &&
					      node->id.level >= stream->desc.player_level + 1 &&
					      stream_boxes_touch(node->cell, stream->player_box);

				split = !capped &&
					node->distance < stream->split_factor * size;
			}
		}
		if (!split) {
			continue;
		}
		for (slot = 0; slot < STREAM_CHILDREN; slot++) {
			int32_t child_x = node->id.x * 2 + (int32_t)(slot & 1u);
			int32_t child_z = node->id.z * 2 + (int32_t)((slot >> 1) & 1u);
			uint32_t level = node->id.level - 1;
			float distance = stream_box_distance(
				stream_cell_box(stream, level, child_x, child_z), viewer);
			int32_t child;

			if (distance > radius) {
				continue;
			}
			child = stream_child_get_or_create(stream, index, slot);
			if (child < 0) {
				break;
			}
			stream_push(stream, child, distance);
		}
	}

	for (i = stream->visit_count; i-- > 0;) {
		stream_node *node = &stream->nodes[stream->visit[i]];
		bool all_cover = true;
		bool any_child = false;
		uint32_t slot;

		for (slot = 0; slot < STREAM_CHILDREN; slot++) {
			int32_t child = node->child[slot];

			if (child >= 0 && stream->nodes[child].wanted_frame == stream->frame) {
				any_child = true;
				if (!stream->nodes[child].covers) {
					all_cover = false;
				}
				continue;
			}
			/* A child that is missing only matters where its ground is actually
			   visible: quadrants beyond the view distance are never drawn and
			   must not keep a settled parent filling in for them. */
			if (node->id.level > 0) {
				int32_t child_x = node->id.x * 2 + (int32_t)(slot & 1u);
				int32_t child_z = node->id.z * 2 + (int32_t)((slot >> 1) & 1u);
				float distance = stream_box_distance(
					stream_cell_box(stream, node->id.level - 1, child_x, child_z),
					stream->viewer);

				if (distance <= stream->view_distance) {
					all_cover = false;
				}
			}
		}
		if (!any_child) {
			all_cover = false;
		}
		node->covers_by_children = all_cover ? 1 : 0;
		node->mesh_needed = all_cover ? 0 : 1;
		node->fills = node->has_mesh && !all_cover ? 1 : 0;
		node->covers = all_cover || node->has_mesh ? 1 : 0;
		if (!node->mesh_needed) {
			node->rejected = 0;
		}
	}

	for (i = 0; i < stream->visit_count; i++) {
		stream_node *node = &stream->nodes[stream->visit[i]];
		uint32_t slot;

		node->drawn = node->fills && !node->hidden ? 1 : 0;
		for (slot = 0; slot < STREAM_CHILDREN; slot++) {
			int32_t child = node->child[slot];

			if (child >= 0 && stream->nodes[child].wanted_frame == stream->frame) {
				stream->nodes[child].hidden = node->hidden || node->drawn ? 1 : 0;
			}
		}
		if (node->mesh_needed && !node->has_mesh && node->slot < 0 && !node->rejected &&
		    stream->candidate_count < stream->node_capacity) {
			stream->candidates[stream->candidate_count++] = stream->visit[i];
		}
	}

	allowance = stream->slots_in_use < stream->desc.max_builds_in_flight
			    ? stream->desc.max_builds_in_flight - stream->slots_in_use
			    : 0;
	while (submitted < allowance && stream->candidate_cursor < stream->candidate_count) {
		uint32_t cursor = stream->candidate_cursor;
		uint32_t best = cursor;
		int32_t pick;
		int32_t swap;
		uint32_t k;

		for (k = cursor + 1; k < stream->candidate_count; k++) {
			const stream_node *a = &stream->nodes[stream->candidates[k]];
			const stream_node *b = &stream->nodes[stream->candidates[best]];

			if (a->distance < b->distance ||
			    (a->distance == b->distance && a->id.level < b->id.level)) {
				best = k;
			}
		}
		swap = stream->candidates[cursor];
		stream->candidates[cursor] = stream->candidates[best];
		stream->candidates[best] = swap;
		pick = stream->candidates[cursor];
		stream->candidate_cursor = cursor + 1;
		if (stream_submit(stream, pick)) {
			submitted++;
		}
	}
	return submitted;
}

void rg_planet_stream_finish(rg_planet_stream *stream)
{
	uint32_t guard = 0;

	if (!stream) {
		return;
	}
	while (guard++ < STREAM_FINISH_LIMIT) {
		uint32_t i;
		bool waiting = false;

		while (stream->candidate_cursor < stream->candidate_count) {
			int32_t pick = stream->candidates[stream->candidate_cursor];

			if (!stream_submit(stream, pick)) {
				break;
			}
			stream->candidate_cursor++;
		}
		while (rg_planet_stream_pump(stream) > 0) {
		}
		for (i = 0; i < stream->slot_capacity; i++) {
			stream_slot *slot = &stream->slots[i];

			if (!slot->in_use) {
				continue;
			}
			if (__atomic_load_n(&slot->done, __ATOMIC_ACQUIRE) != STREAM_BUILD_RUNNING) {
				continue;
			}
			waiting = true;
			if (stream->desc.jobs && slot->counter) {
				rg_job_counter_wait(stream->desc.jobs, slot->counter);
			}
		}
		if (!waiting && stream->slots_in_use == 0 &&
		    stream->candidate_cursor >= stream->candidate_count) {
			break;
		}
	}
}

uint32_t rg_planet_stream_draw_list(const rg_planet_stream *stream, rg_planet_draw_item *items,
				    uint32_t capacity)
{
	uint32_t count = 0;
	uint32_t i;

	if (!stream || !items) {
		return 0;
	}
	for (i = 0; i < stream->visit_count && count < capacity; i++) {
		const stream_node *node = &stream->nodes[stream->visit[i]];

		if (!node->drawn) {
			continue;
		}
		items[count].mesh_handle = node->handle;
		items[count].bounds = node->bounds;
		items[count].id = node->id;
		count++;
	}
	return count;
}

rg_vec3 rg_planet_stream_viewer(const rg_planet_stream *stream)
{
	if (!stream) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return stream->viewer;
}

rg_planet_stream_stats rg_planet_stream_get_stats(const rg_planet_stream *stream)
{
	rg_planet_stream_stats stats;

	memset(&stats, 0, sizeof stats);
	if (!stream) {
		return stats;
	}
	stats.nodes = stream->live_count;
	stats.ready = stream->ready_count;
	stats.pending = stream->slots_in_use;
	stats.resident_bytes = stream->resident_bytes;
	stats.uploads = stream->uploads;
	stats.evictions = stream->evictions;
	stats.uploads_this_frame = stream->uploads_this_frame;
	stats.build_nanos_this_frame = stream->build_nanos_this_frame;
	stats.peak_resident_bytes = stream->peak_resident_bytes;
	return stats;
}

static uint32_t stream_clamp_level(uint32_t level)
{
	return level > RG_PLANET_MAX_LOD ? RG_PLANET_MAX_LOD : level;
}

/* Conservative height band for the streamed disc, so a node's box has a vertical
   extent to measure distance against before its mesh exists. Narrow is safe: an
   underestimate only makes a node look nearer and split sooner. */
static void stream_measure_relief(rg_planet_stream *stream)
{
	float radius = stream->view_distance;
	float step = radius > 0.0f ? (2.0f * radius) / (float)STREAM_RELIEF_STEPS : 0.0f;
	float low = 0.0f;
	float high = 0.0f;
	int32_t iz;
	int32_t ix;

	for (iz = 0; iz <= STREAM_RELIEF_STEPS; iz++) {
		for (ix = 0; ix <= STREAM_RELIEF_STEPS; ix++) {
			float x = -radius + step * (float)ix;
			float z = -radius + step * (float)iz;
			float height = rg_planet_height(&stream->planet, x, z);

			if (iz == 0 && ix == 0) {
				low = height;
				high = height;
				continue;
			}
			if (height < low) {
				low = height;
			}
			if (height > high) {
				high = height;
			}
		}
	}
	stream->y_low = low - 8.0f;
	stream->y_high = high + 8.0f;
}

static void stream_release_counters(rg_planet_stream *stream)
{
	uint32_t i;

	if (!stream->desc.jobs) {
		return;
	}
	for (i = 0; i < stream->slot_capacity; i++) {
		if (stream->slots[i].counter) {
			rg_job_counter_release(stream->desc.jobs, stream->slots[i].counter);
			stream->slots[i].counter = NULL;
		}
	}
}

rg_planet_stream *rg_planet_stream_create(const rg_planet_stream_desc *desc)
{
	rg_planet_stream *stream;
	rg_arena_mark mark;
	uint32_t capacities_vertices = 0;
	uint32_t capacities_indices = 0;
	uint32_t capacities_water_vertices = 0;
	uint32_t capacities_water_indices = 0;
	uint32_t capacities_instances = 0;
	uint32_t level;
	uint32_t i;

	if (!desc || !desc->planet || !desc->arena || !desc->sink.upload || !desc->sink.release) {
		return NULL;
	}
	mark = rg_arena_mark_save(desc->arena);
	stream = rg_arena_alloc_zero(desc->arena, sizeof *stream, RG_ARENA_DEFAULT_ALIGN);
	if (!stream) {
		return NULL;
	}
	stream->mark = mark;
	stream->desc = *desc;
	stream->planet = *desc->planet;
	stream->desc.planet = &stream->planet;
	stream->desc.player_level = stream_clamp_level(desc->player_level);
	stream->desc.max_nodes = desc->max_nodes ? desc->max_nodes : STREAM_DEFAULT_MAX_NODES;
	stream->desc.max_builds_in_flight =
		desc->max_builds_in_flight ? desc->max_builds_in_flight : STREAM_DEFAULT_IN_FLIGHT;
	stream->desc.max_builds_in_flight = stream->desc.max_builds_in_flight > STREAM_MAX_SLOTS
						    ? STREAM_MAX_SLOTS
						    : stream->desc.max_builds_in_flight;
	stream->desc.max_uploads_per_frame =
		desc->max_uploads_per_frame ? desc->max_uploads_per_frame : STREAM_DEFAULT_UPLOADS;
	/* A zero budget would refuse every upload forever, so read it as "no limit". */
	if (stream->desc.geometry_budget_bytes == 0) {
		stream->desc.geometry_budget_bytes = (size_t)-1;
	}
	stream->split_factor = desc->split_factor >= 1.0f ? desc->split_factor
							 : RG_PLANET_DEFAULT_SPLIT_FACTOR;
	stream->view_distance = rg_min_f(
		desc->view_distance,
		rg_min_f(rg_planet_horizon_distance(&stream->planet, 2.0f),
			 RG_PLANET_CURVATURE_LIMIT * stream->planet.radius));
	if (!(stream->view_distance > RG_PLANET_BASE_CHUNK_SIZE)) {
		stream->view_distance = RG_PLANET_BASE_CHUNK_SIZE * 2.0f;
	}
	stream->node_capacity = stream->desc.max_nodes;
	stream->slot_capacity = stream->desc.max_builds_in_flight;
	stream->live_head = -1;
	stream->free_head = -1;
	stream->viewer = rg_v3(0.0f, 0.0f, 0.0f);

	stream->nodes = rg_arena_alloc_zero(desc->arena,
					    sizeof(stream_node) * stream->node_capacity,
					    RG_ARENA_DEFAULT_ALIGN);
	stream->visit = rg_arena_alloc(desc->arena, sizeof(int32_t) * stream->node_capacity,
				       RG_ARENA_DEFAULT_ALIGN);
	stream->stack = rg_arena_alloc(desc->arena, sizeof(int32_t) * stream->node_capacity,
				       RG_ARENA_DEFAULT_ALIGN);
	stream->candidates = rg_arena_alloc(desc->arena, sizeof(int32_t) * stream->node_capacity,
					    RG_ARENA_DEFAULT_ALIGN);
	stream->roots = rg_arena_alloc(desc->arena, sizeof(int32_t) * STREAM_MAX_ROOTS,
				       RG_ARENA_DEFAULT_ALIGN);
	stream->slots = rg_arena_alloc_zero(desc->arena,
					    sizeof(stream_slot) * stream->slot_capacity,
					    RG_ARENA_DEFAULT_ALIGN);
	if (!stream->nodes || !stream->visit || !stream->stack || !stream->candidates ||
	    !stream->roots || !stream->slots) {
		rg_arena_mark_restore(desc->arena, mark);
		return NULL;
	}

	for (level = 0; level <= RG_PLANET_MAX_LOD; level++) {
		uint32_t vertices = 0;
		uint32_t indices = 0;
		uint32_t water_vertices = 0;
		uint32_t water_indices = 0;
		uint32_t instances = 0;

		rg_planet_chunk_capacity(level, &vertices, &indices, &water_vertices, &water_indices,
					 &instances);
		capacities_vertices = vertices > capacities_vertices ? vertices : capacities_vertices;
		capacities_indices = indices > capacities_indices ? indices : capacities_indices;
		capacities_water_vertices = water_vertices > capacities_water_vertices
						    ? water_vertices
						    : capacities_water_vertices;
		capacities_water_indices = water_indices > capacities_water_indices
						   ? water_indices
						   : capacities_water_indices;
		capacities_instances =
			instances > capacities_instances ? instances : capacities_instances;
	}

	for (i = 0; i < stream->slot_capacity; i++) {
		stream_slot *slot = &stream->slots[i];

		slot->buffers.vertices = rg_arena_alloc(
			desc->arena, (size_t)capacities_vertices * sizeof(rg_planet_vertex),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.surface = rg_arena_alloc(
			desc->arena, (size_t)capacities_vertices * sizeof(rg_planet_surface_vertex),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.indices = rg_arena_alloc(
			desc->arena, (size_t)capacities_indices * sizeof(uint32_t),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.water_vertices = rg_arena_alloc(
			desc->arena, (size_t)capacities_water_vertices * sizeof(rg_planet_vertex),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.water_indices = rg_arena_alloc(
			desc->arena, (size_t)capacities_water_indices * sizeof(uint32_t),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.instances = rg_arena_alloc(
			desc->arena, (size_t)capacities_instances * sizeof(rg_planet_instance),
			RG_ARENA_DEFAULT_ALIGN);
		slot->buffers.vertex_capacity = capacities_vertices;
		slot->buffers.index_capacity = capacities_indices;
		slot->buffers.water_vertex_capacity = capacities_water_vertices;
		slot->buffers.water_index_capacity = capacities_water_indices;
		slot->buffers.instance_capacity = capacities_instances;
		slot->node_index = -1;
		if (!slot->buffers.vertices || !slot->buffers.surface || !slot->buffers.indices ||
		    !slot->buffers.water_vertices || !slot->buffers.water_indices ||
		    !slot->buffers.instances) {
			stream_release_counters(stream);
			rg_arena_mark_restore(desc->arena, mark);
			return NULL;
		}
		if (stream->desc.jobs) {
			slot->counter = rg_job_counter_create(stream->desc.jobs, 0);
			if (!slot->counter) {
				stream_release_counters(stream);
				rg_arena_mark_restore(desc->arena, mark);
				return NULL;
			}
		}
	}

	for (i = 0; i < stream->node_capacity; i++) {
		stream->nodes[i].generation = 0;
		stream->nodes[i].child[0] = -1;
		stream->nodes[i].child[1] = -1;
		stream->nodes[i].child[2] = -1;
		stream->nodes[i].child[3] = -1;
		stream->nodes[i].parent = -1;
		stream->nodes[i].slot = -1;
		stream->nodes[i].next_live = -1;
		stream->nodes[i].prev_live = -1;
		stream->nodes[i].next_free = i + 1 < stream->node_capacity ? (int32_t)(i + 1) : -1;
	}
	stream->free_head = 0;

	{
		LARGE_INTEGER frequency;

		stream->frequency = QueryPerformanceFrequency(&frequency) ? frequency.QuadPart : 0;
	}
	stream_measure_relief(stream);
	return stream;
}

void rg_planet_stream_destroy(rg_planet_stream *stream)
{
	uint32_t i;

	if (!stream) {
		return;
	}
	for (i = 0; i < stream->slot_capacity; i++) {
		stream_slot *slot = &stream->slots[i];

		if (!slot->in_use) {
			continue;
		}
		if (stream->desc.jobs && slot->counter) {
			rg_job_counter_wait(stream->desc.jobs, slot->counter);
		}
		slot->in_use = 0;
	}
	stream_release_counters(stream);
	while (stream->live_head >= 0) {
		stream_node *node = &stream->nodes[stream->live_head];

		stream_release_mesh(stream, node);
		stream->live_head = node->next_live;
	}
	rg_arena_mark_restore(stream->desc.arena, stream->mark);
}

size_t rg_planet_node_bytes(uint32_t level)
{
	uint32_t vertices = 0;
	uint32_t indices = 0;
	uint32_t water_vertices = 0;
	uint32_t water_indices = 0;
	uint32_t instances = 0;

	rg_planet_chunk_capacity(stream_clamp_level(level), &vertices, &indices, &water_vertices,
				 &water_indices, &instances);
	return (size_t)vertices * sizeof(rg_planet_vertex) +
	       (size_t)vertices * sizeof(rg_planet_surface_vertex) +
	       (size_t)indices * sizeof(uint32_t) +
	       (size_t)water_vertices * sizeof(rg_planet_vertex) +
	       (size_t)water_indices * sizeof(uint32_t) +
	       (size_t)instances * sizeof(rg_planet_instance);
}
