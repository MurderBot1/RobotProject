#include "rg_asset.h"

#include <math.h>
#include <string.h>

#include "../core/mem/rg_mem.h"

/* Procedural mesh generation.
 *
 * Conventions, shared with the renderer:
 *  - right-handed, +Y up, counter-clockwise front faces seen from outside;
 *  - every generated mesh is smooth-shaded unless the surface really is faceted
 *    (cube faces, cylinder caps), in which case vertices are split;
 *  - tangents are derived last from UVs, so every primitive costs one pass extra
 *    and normal mapping works on all of them;
 *  - nothing here touches the heap. Buffers come from the caller's arena, which
 *    is sized for the worst case and then trimmed by the reported counts, so a
 *    generator can write with a cursor instead of forecasting exact counts.
 */

#define RG_MESH_DEFAULT_SEGMENTS 24u
#define RG_MESH_DEFAULT_RINGS 12u
#define RG_MESH_MAX_SEGMENTS 256u
#define RG_MESH_MAX_RINGS 256u
#define RG_MESH_MAX_LATHE_ROWS 514u
#define RG_MESH_MAX_SUBDIVISIONS 5u
/* Terrain textures repeat every 8 m of world space. Deriving UVs from world
 * position (not from the patch) keeps rock detail aligned across chunk borders
 * and across LOD transitions. */
#define RG_TERRAIN_UV_METRES 8.0f
#define RG_MESH_MIN_RADIUS 1e-4f

typedef struct {
	rg_mesh_data *mesh;
	rg_arena *arena;
	uint32_t vertex_capacity;
	uint32_t index_capacity;
	uint32_t vertex_cursor;
	uint32_t index_cursor;
} rg_mesh_builder;

typedef struct {
	float y;
	float radius;
	float normal_y; /* vertical part of the unit normal; horizontal part is derived */
	float v;
} rg_lathe_row;

static uint32_t clamp_count(uint32_t value, uint32_t lo, uint32_t hi)
{
	if (value < lo) {
		return lo;
	}
	if (value > hi) {
		return hi;
	}
	return value;
}

static float positive_or(float value, float fallback)
{
	return value > 0.0f ? value : fallback;
}

static bool builder_begin(rg_mesh_builder *builder, rg_mesh_data *mesh, rg_arena *arena,
			  uint32_t vertex_capacity, uint32_t index_capacity)
{
	if (!builder || !mesh || !arena || vertex_capacity == 0 || index_capacity == 0) {
		return false;
	}

	memset(mesh, 0, sizeof(*mesh));
	mesh->vertices = rg_arena_alloc(arena, (size_t)vertex_capacity * sizeof(rg_vertex),
					RG_ARENA_DEFAULT_ALIGN);
	mesh->indices = rg_arena_alloc(arena, (size_t)index_capacity * sizeof(uint32_t),
				       RG_ARENA_DEFAULT_ALIGN);
	if (!mesh->vertices || !mesh->indices) {
		mesh->vertices = NULL;
		mesh->indices = NULL;
		return false;
	}

	builder->mesh = mesh;
	builder->arena = arena;
	builder->vertex_capacity = vertex_capacity;
	builder->index_capacity = index_capacity;
	builder->vertex_cursor = 0;
	builder->index_cursor = 0;
	return true;
}

static uint32_t builder_vertex(rg_mesh_builder *builder, rg_vec3 position, rg_vec3 normal,
			       rg_vec2 uv)
{
	uint32_t index;
	rg_vertex *vertex;

	if (builder->vertex_cursor >= builder->vertex_capacity) {
		return 0;
	}
	index = builder->vertex_cursor++;
	vertex = &builder->mesh->vertices[index];
	vertex->position = position;
	vertex->normal = normal;
	vertex->uv = uv;
	vertex->tangent = rg_v4(0.0f, 0.0f, 0.0f, 1.0f);
	return index;
}

static void builder_triangle(rg_mesh_builder *builder, uint32_t a, uint32_t b, uint32_t c)
{
	if (builder->index_cursor + 3u > builder->index_capacity) {
		return;
	}
	builder->mesh->indices[builder->index_cursor++] = a;
	builder->mesh->indices[builder->index_cursor++] = b;
	builder->mesh->indices[builder->index_cursor++] = c;
}

static void builder_quad(rg_mesh_builder *builder, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
	builder_triangle(builder, a, b, c);
	builder_triangle(builder, a, c, d);
}

/* --- bevelled box ---
 *
 * A box with its twelve edges and eight corners cut back: six inset faces, twelve
 * chamfer strips at 45 degrees and eight corner triangles, 96 vertices and 44
 * triangles. Flat-shaded per facet, so the chamfer catches a highlight along every
 * silhouette edge instead of the surface ending in a hairline. This is the primitive
 * that stops hard-surface boxes reading as primitives, so it lives here for the drone,
 * the rover and the robot alike rather than in any one of them.
 */

#define RG_BEVEL_VERTS (6u * 4u + 12u * 4u + 8u * 3u)
#define RG_BEVEL_INDICES (6u * 6u + 12u * 6u + 8u * 3u)

static rg_vec3 bevel_axis(int axis, float sign)
{
	return rg_v3(axis == 0 ? sign : 0.0f, axis == 1 ? sign : 0.0f,
		     axis == 2 ? sign : 0.0f);
}

/* Emits a quad facing `normal`, centred at `centre`, spanning +/-half_u along u and
 * +/-half_v along v, where v is derived so that u cross v is the normal: that keeps the
 * winding outward for every face, strip and corner without a per-case table. */
static void bevel_quad(rg_mesh_builder *builder, rg_vec3 normal, rg_vec3 u, rg_vec3 centre,
		       float half_u, float half_v)
{
	rg_vec3 v = rg_v3_normalize(rg_v3_cross(normal, u));
	rg_vec3 du = rg_v3_scale(u, half_u);
	rg_vec3 dv = rg_v3_scale(v, half_v);
	uint32_t a;
	uint32_t b;
	uint32_t c;
	uint32_t d;

	a = builder_vertex(builder, rg_v3_sub(rg_v3_sub(centre, du), dv), normal, rg_v2(0.0f, 0.0f));
	b = builder_vertex(builder, rg_v3_add(rg_v3_sub(centre, dv), du), normal, rg_v2(1.0f, 0.0f));
	c = builder_vertex(builder, rg_v3_add(rg_v3_add(centre, du), dv), normal, rg_v2(1.0f, 1.0f));
	d = builder_vertex(builder, rg_v3_sub(rg_v3_add(centre, dv), du), normal, rg_v2(0.0f, 1.0f));
	builder_quad(builder, a, b, c, d);
}

static void bevel_triangle(rg_mesh_builder *builder, rg_vec3 normal, rg_vec3 p0, rg_vec3 p1,
			   rg_vec3 p2)
{
	rg_vec3 face_normal = rg_v3_cross(rg_v3_sub(p1, p0), rg_v3_sub(p2, p0));
	uint32_t a;
	uint32_t b;
	uint32_t c;

	if (rg_v3_dot(face_normal, normal) < 0.0f) {
		rg_vec3 swap = p1;

		p1 = p2;
		p2 = swap;
	}
	a = builder_vertex(builder, p0, normal, rg_v2(0.0f, 0.0f));
	b = builder_vertex(builder, p1, normal, rg_v2(1.0f, 0.0f));
	c = builder_vertex(builder, p2, normal, rg_v2(0.5f, 1.0f));
	builder_triangle(builder, a, b, c);
}

static void generate_bevel_box(rg_mesh_builder *builder, float half_x, float half_y,
			       float half_z, float bevel)
{
	float h[3];
	float a[3];
	float smallest;
	int i;
	int j;
	int axis;

	h[0] = half_x > 1e-5f ? half_x : 1e-5f;
	h[1] = half_y > 1e-5f ? half_y : 1e-5f;
	h[2] = half_z > 1e-5f ? half_z : 1e-5f;
	smallest = h[0] < h[1] ? (h[0] < h[2] ? h[0] : h[2]) : (h[1] < h[2] ? h[1] : h[2]);
	if (!(bevel > 0.0f)) {
		bevel = smallest * 0.06f;
	}
	if (bevel > smallest * 0.45f) {
		bevel = smallest * 0.45f;
	}
	for (axis = 0; axis < 3; ++axis) {
		a[axis] = h[axis] - bevel;
	}

	/* Six inset faces. */
	for (axis = 0; axis < 3; ++axis) {
		int sign;

		for (sign = -1; sign <= 1; sign += 2) {
			rg_vec3 normal = bevel_axis(axis, (float)sign);
			rg_vec3 u = bevel_axis((axis + 1) % 3, 1.0f);
			rg_vec3 centre = rg_v3_scale(normal, h[axis]);

			bevel_quad(builder, normal, u, centre, a[(axis + 1) % 3],
				   a[(axis + 2) % 3]);
		}
	}

	/* Twelve chamfer strips, one per edge, at 45 degrees between the two faces. */
	for (i = 0; i < 3; ++i) {
		for (j = i + 1; j < 3; ++j) {
			int k = 3 - i - j;
			int si;

			for (si = -1; si <= 1; si += 2) {
				int sj;

				for (sj = -1; sj <= 1; sj += 2) {
					rg_vec3 normal = rg_v3_normalize(
						rg_v3_add(bevel_axis(i, (float)si),
							  bevel_axis(j, (float)sj)));
					rg_vec3 u = bevel_axis(k, 1.0f);
					rg_vec3 centre = bevel_axis(i, (float)si * (h[i] + a[i]) * 0.5f);
					centre = rg_v3_add(
						centre,
						bevel_axis(j, (float)sj * (h[j] + a[j]) * 0.5f));
					bevel_quad(builder, normal, u, centre, a[k],
						   bevel * 0.70710678f);
				}
			}
		}
	}

	/* Eight corner triangles, spanning the three inset faces that meet there. */
	for (i = 0; i < 8; ++i) {
		float sx = (i & 1) ? 1.0f : -1.0f;
		float sy = (i & 2) ? 1.0f : -1.0f;
		float sz = (i & 4) ? 1.0f : -1.0f;
		rg_vec3 normal = rg_v3_normalize(rg_v3(sx, sy, sz));
		rg_vec3 p0 = rg_v3(sx * h[0], sy * a[1], sz * a[2]);
		rg_vec3 p1 = rg_v3(sx * a[0], sy * h[1], sz * a[2]);
		rg_vec3 p2 = rg_v3(sx * a[0], sy * a[1], sz * h[2]);

		bevel_triangle(builder, normal, p0, p1, p2);
	}
}

static void builder_finish(rg_mesh_builder *builder)
{
	rg_mesh_data *mesh = builder->mesh;
	rg_vec3 min;
	rg_vec3 max;
	uint32_t index;

	mesh->vertex_count = builder->vertex_cursor;
	mesh->index_count = builder->index_cursor;

	if (mesh->vertex_count == 0) {
		mesh->bounds = (rg_mesh_bounds){ rg_v3_splat(0.0f), rg_v3_splat(0.0f), 0.0f,
						 rg_v3_splat(0.0f) };
		return;
	}

	min = mesh->vertices[0].position;
	max = mesh->vertices[0].position;
	for (index = 1; index < mesh->vertex_count; index++) {
		rg_vec3 p = mesh->vertices[index].position;
		min = rg_v3_min(min, p);
		max = rg_v3_max(max, p);
	}

	mesh->bounds.min = min;
	mesh->bounds.max = max;
	mesh->bounds.center = rg_v3_scale(rg_v3_add(min, max), 0.5f);
	mesh->bounds.radius = rg_v3_length(rg_v3_sub(max, mesh->bounds.center));

	rg_mesh_generate_tangents(mesh);
}

/* Rows run top to bottom. A row whose radius is zero becomes a single pole
 * vertex, which keeps the poles free of the degenerate triangles the naive
 * lat-long grid produces. */
static void lathe(rg_mesh_builder *builder, const rg_lathe_row *rows, uint32_t row_count,
		  uint32_t segments)
{
	uint32_t base[RG_MESH_MAX_LATHE_ROWS];
	uint32_t row;
	uint32_t column;

	if (row_count < 2 || row_count > RG_MESH_MAX_LATHE_ROWS || segments < 3) {
		return;
	}

	for (row = 0; row < row_count; row++) {
		float ny = rg_clamp_f(rows[row].normal_y, -1.0f, 1.0f);
		float hn = sqrtf(rg_max_f(0.0f, 1.0f - ny * ny));

		if (rows[row].radius <= RG_MESH_MIN_RADIUS) {
			base[row] = builder_vertex(builder, rg_v3(0.0f, rows[row].y, 0.0f),
						   rg_v3(0.0f, ny >= 0.0f ? 1.0f : -1.0f, 0.0f),
						   rg_v2(0.5f, rows[row].v));
			continue;
		}

		base[row] = builder->vertex_cursor;
		for (column = 0; column <= segments; column++) {
			float u = (float)column / (float)segments;
			float angle = u * RG_TAU;
			float cs = cosf(angle);
			float sn = sinf(angle);
			builder_vertex(builder,
				       rg_v3(rows[row].radius * cs, rows[row].y, rows[row].radius * sn),
				       rg_v3(hn * cs, ny, hn * sn), rg_v2(u, rows[row].v));
		}
	}

	for (row = 0; row + 1 < row_count; row++) {
		bool upper_pole = rows[row].radius <= RG_MESH_MIN_RADIUS;
		bool lower_pole = rows[row + 1].radius <= RG_MESH_MIN_RADIUS;

		for (column = 0; column < segments; column++) {
			uint32_t upper_a;
			uint32_t upper_b;
			uint32_t lower_a;
			uint32_t lower_b;

			if (upper_pole && lower_pole) {
				continue;
			}
			if (upper_pole) {
				lower_a = base[row + 1] + column;
				lower_b = base[row + 1] + column + 1;
				builder_triangle(builder, base[row], lower_b, lower_a);
				continue;
			}
			if (lower_pole) {
				upper_a = base[row] + column;
				upper_b = base[row] + column + 1;
				builder_triangle(builder, upper_a, upper_b, base[row + 1]);
				continue;
			}

			upper_a = base[row] + column;
			upper_b = base[row] + column + 1;
			lower_a = base[row + 1] + column;
			lower_b = base[row + 1] + column + 1;
			builder_quad(builder, upper_a, upper_b, lower_b, lower_a);
		}
	}
}

static void add_disc(rg_mesh_builder *builder, float y, float radius, float normal_y,
		     uint32_t segments)
{
	uint32_t center;
	uint32_t ring_start;
	uint32_t column;

	if (radius <= RG_MESH_MIN_RADIUS) {
		return;
	}

	center = builder_vertex(builder, rg_v3(0.0f, y, 0.0f), rg_v3(0.0f, normal_y, 0.0f),
				rg_v2(0.5f, 0.5f));
	ring_start = builder->vertex_cursor;
	for (column = 0; column <= segments; column++) {
		float u = (float)column / (float)segments;
		float angle = u * RG_TAU;
		float cs = cosf(angle);
		float sn = sinf(angle);
		builder_vertex(builder, rg_v3(radius * cs, y, radius * sn),
			       rg_v3(0.0f, normal_y, 0.0f),
			       rg_v2(0.5f + 0.5f * cs, 0.5f + 0.5f * sn * normal_y));
	}

	for (column = 0; column < segments; column++) {
		uint32_t a = ring_start + column;
		uint32_t b = ring_start + column + 1;
		if (normal_y > 0.0f) {
			builder_triangle(builder, center, b, a);
		} else {
			builder_triangle(builder, center, a, b);
		}
	}
}

static void generate_cube(rg_mesh_builder *builder, float half_x, float half_y, float half_z)
{
	struct face {
		rg_vec3 center;
		rg_vec3 axis_u;
		rg_vec3 axis_v;
		rg_vec3 normal;
	};
	const struct face faces[6] = {
		{ { 1.0f, 0.0f, 0.0f },
		  { 0.0f, 0.0f, -1.0f },
		  { 0.0f, 1.0f, 0.0f },
		  { 1.0f, 0.0f, 0.0f } },
		{ { -1.0f, 0.0f, 0.0f },
		  { 0.0f, 0.0f, 1.0f },
		  { 0.0f, 1.0f, 0.0f },
		  { -1.0f, 0.0f, 0.0f } },
		{ { 0.0f, 1.0f, 0.0f },
		  { 1.0f, 0.0f, 0.0f },
		  { 0.0f, 0.0f, -1.0f },
		  { 0.0f, 1.0f, 0.0f } },
		{ { 0.0f, -1.0f, 0.0f },
		  { 1.0f, 0.0f, 0.0f },
		  { 0.0f, 0.0f, 1.0f },
		  { 0.0f, -1.0f, 0.0f } },
		{ { 0.0f, 0.0f, 1.0f },
		  { 1.0f, 0.0f, 0.0f },
		  { 0.0f, 1.0f, 0.0f },
		  { 0.0f, 0.0f, 1.0f } },
		{ { 0.0f, 0.0f, -1.0f },
		  { -1.0f, 0.0f, 0.0f },
		  { 0.0f, 1.0f, 0.0f },
		  { 0.0f, 0.0f, -1.0f } }
	};
	uint32_t face_index;

	for (face_index = 0; face_index < 6; face_index++) {
		const struct face *f = &faces[face_index];
		rg_vec3 center = rg_v3(f->center.x * half_x, f->center.y * half_y,
				       f->center.z * half_z);
		rg_vec3 u = rg_v3(f->axis_u.x * half_x, f->axis_u.y * half_y, f->axis_u.z * half_z);
		rg_vec3 v = rg_v3(f->axis_v.x * half_x, f->axis_v.y * half_y, f->axis_v.z * half_z);
		uint32_t a;
		uint32_t b;
		uint32_t c;
		uint32_t d;

		a = builder_vertex(builder, rg_v3_sub(rg_v3_sub(center, u), v), f->normal,
				   rg_v2(0.0f, 1.0f));
		b = builder_vertex(builder, rg_v3_sub(rg_v3_add(center, u), v), f->normal,
				   rg_v2(1.0f, 1.0f));
		c = builder_vertex(builder, rg_v3_add(rg_v3_add(center, u), v), f->normal,
				   rg_v2(1.0f, 0.0f));
		d = builder_vertex(builder, rg_v3_add(rg_v3_sub(center, u), v), f->normal,
				   rg_v2(0.0f, 0.0f));
		builder_quad(builder, a, b, c, d);
	}
}

static rg_vec2 direction_uv(rg_vec3 direction)
{
	float u = atan2f(direction.z, direction.x) / RG_TAU + 0.5f;
	float v = acosf(rg_clamp_f(direction.y, -1.0f, 1.0f)) / RG_PI;
	return rg_v2(u, v);
}

/* Each base triangle is subdivided on its own: every derived vertex is a
 * re-normalised point on the sphere, so sharing them would save vertex buffer
 * but nothing visible, and independent fans keep the code free of an edge cache. */
static void icosphere_triangle(rg_mesh_builder *builder, rg_vec3 a, rg_vec3 b, rg_vec3 c,
			       uint32_t depth, float radius)
{
	rg_vec3 ab;
	rg_vec3 bc;
	rg_vec3 ca;

	if (depth == 0) {
		uint32_t ia = builder_vertex(builder, rg_v3_scale(a, radius),
					     rg_v3_normalize(a), direction_uv(a));
		uint32_t ib = builder_vertex(builder, rg_v3_scale(b, radius),
					     rg_v3_normalize(b), direction_uv(b));
		uint32_t ic = builder_vertex(builder, rg_v3_scale(c, radius),
					     rg_v3_normalize(c), direction_uv(c));
		builder_triangle(builder, ia, ib, ic);
		return;
	}

	ab = rg_v3_normalize(rg_v3_add(a, b));
	bc = rg_v3_normalize(rg_v3_add(b, c));
	ca = rg_v3_normalize(rg_v3_add(c, a));

	icosphere_triangle(builder, a, ab, ca, depth - 1, radius);
	icosphere_triangle(builder, b, bc, ab, depth - 1, radius);
	icosphere_triangle(builder, c, ca, bc, depth - 1, radius);
	icosphere_triangle(builder, ab, bc, ca, depth - 1, radius);
}

static void generate_icosphere(rg_mesh_builder *builder, float radius, uint32_t subdivisions)
{
	static const float t = 1.61803398874989484820f;
	const rg_vec3 corners[12] = {
		{ -1.0f, t, 0.0f },	 { 1.0f, t, 0.0f },   { -1.0f, -t, 0.0f }, { 1.0f, -t, 0.0f },
		{ 0.0f, -1.0f, t },	 { 0.0f, 1.0f, t },   { 0.0f, -1.0f, -t }, { 0.0f, 1.0f, -t },
		{ t, 0.0f, -1.0f },	 { t, 0.0f, 1.0f },   { -t, 0.0f, -1.0f }, { -t, 0.0f, 1.0f }
	};
	static const uint32_t faces[20][3] = {
		{ 0, 11, 5 },  { 0, 5, 1 },   { 0, 1, 7 },   { 0, 7, 10 },  { 0, 10, 11 },
		{ 1, 5, 9 },   { 5, 11, 4 },  { 11, 10, 2 }, { 10, 7, 6 },  { 7, 1, 8 },
		{ 3, 9, 4 },   { 3, 4, 2 },   { 3, 2, 6 },   { 3, 6, 8 },   { 3, 8, 9 },
		{ 4, 9, 5 },   { 2, 4, 11 },  { 6, 2, 10 },  { 8, 6, 7 },   { 9, 8, 1 }
	};
	rg_vec3 unit[12];
	uint32_t index;

	for (index = 0; index < 12; index++) {
		unit[index] = rg_v3_normalize(corners[index]);
	}

	for (index = 0; index < 20; index++) {
		icosphere_triangle(builder, unit[faces[index][0]], unit[faces[index][1]],
				   unit[faces[index][2]], subdivisions, radius);
	}
}

static void generate_uv_sphere(rg_mesh_builder *builder, float radius, uint32_t segments,
			       uint32_t rings)
{
	rg_lathe_row rows[RG_MESH_MAX_RINGS + 1];
	uint32_t row;

	for (row = 0; row <= rings; row++) {
		float theta = RG_PI * (float)row / (float)rings;
		rows[row].y = radius * cosf(theta);
		rows[row].radius = radius * sinf(theta);
		rows[row].normal_y = cosf(theta);
		rows[row].v = (float)row / (float)rings;
	}

	lathe(builder, rows, rings + 1, segments);
}

static void generate_capsule(rg_mesh_builder *builder, float radius, float height,
			     uint32_t segments, uint32_t rings)
{
	rg_lathe_row rows[RG_MESH_MAX_LATHE_ROWS];
	float total_height = rg_max_f(height, 2.0f * radius);
	float cylinder_half = total_height * 0.5f - radius;
	float cap_steps = (float)rg_max_f((float)rings * 0.5f, 2.0f);
	float arc_total = RG_PI * radius + 2.0f * cylinder_half;
	uint32_t count = 0;
	uint32_t step;

	for (step = 0; step <= (uint32_t)cap_steps; step++) {
		float angle = RG_HALF_PI * (float)step / cap_steps;
		float sn = sinf(angle);
		float cs = cosf(angle);
		float arc = radius * angle;

		rows[count].y = cylinder_half + radius * cs;
		rows[count].radius = radius * sn;
		rows[count].normal_y = cs;
		rows[count].v = arc / arc_total;
		count++;
	}

	if (cylinder_half > RG_MESH_MIN_RADIUS) {
		rows[count].y = -cylinder_half;
		rows[count].radius = radius;
		rows[count].normal_y = 0.0f;
		rows[count].v = (RG_HALF_PI * radius + 2.0f * cylinder_half) / arc_total;
		count++;
	}

	for (step = 1; step <= (uint32_t)cap_steps; step++) {
		float angle = RG_HALF_PI + RG_HALF_PI * (float)step / cap_steps;
		float sn = sinf(angle);
		float cs = cosf(angle);
		float arc = RG_PI * radius * 0.5f + 2.0f * cylinder_half + radius * (angle - RG_HALF_PI);

		rows[count].y = -cylinder_half + radius * cs;
		rows[count].radius = radius * sn;
		rows[count].normal_y = cs;
		rows[count].v = arc / arc_total;
		count++;
	}

	lathe(builder, rows, count, segments);
}

static void generate_cylinder(rg_mesh_builder *builder, float radius, float height,
			      uint32_t segments)
{
	rg_lathe_row rows[2];

	rows[0].y = height * 0.5f;
	rows[0].radius = radius;
	rows[0].normal_y = 0.0f;
	rows[0].v = 0.0f;

	rows[1].y = -height * 0.5f;
	rows[1].radius = radius;
	rows[1].normal_y = 0.0f;
	rows[1].v = 1.0f;

	lathe(builder, rows, 2, segments);
	add_disc(builder, height * 0.5f, radius, 1.0f, segments);
	add_disc(builder, -height * 0.5f, radius, -1.0f, segments);
}

static void generate_cone(rg_mesh_builder *builder, float radius, float height, uint32_t segments)
{
	float half = height * 0.5f;
	float length = sqrtf(height * height + radius * radius);
	rg_lathe_row rows[2];

	rows[0].y = half;
	rows[0].radius = 0.0f;
	rows[0].normal_y = radius / length;
	rows[0].v = 0.0f;

	rows[1].y = -half;
	rows[1].radius = radius;
	rows[1].normal_y = radius / length;
	rows[1].v = 1.0f;

	/* The apex row carries a pole normal; the lathe overrides it with the row's
	 * own axis, which is the safe choice at a cone tip. */
	lathe(builder, rows, 2, segments);
	add_disc(builder, -half, radius, -1.0f, segments);
}

static void generate_plane(rg_mesh_builder *builder, float half_size, uint32_t cells)
{
	uint32_t row;
	uint32_t column;

	for (row = 0; row <= cells; row++) {
		float t = (float)row / (float)cells;
		float z = -half_size + 2.0f * half_size * t;
		for (column = 0; column <= cells; column++) {
			float s = (float)column / (float)cells;
			float x = -half_size + 2.0f * half_size * s;
			builder_vertex(builder, rg_v3(x, 0.0f, z), rg_v3(0.0f, 1.0f, 0.0f),
				       rg_v2(s, t));
		}
	}

	for (row = 0; row < cells; row++) {
		for (column = 0; column < cells; column++) {
			uint32_t a = row * (cells + 1) + column;
			uint32_t b = a + 1;
			uint32_t c = a + (cells + 1) + 1;
			uint32_t d = a + (cells + 1);
			builder_quad(builder, a, d, c, b);
		}
	}
}

static void generate_torus(rg_mesh_builder *builder, float major, float minor, uint32_t segments,
			   uint32_t rings)
{
	uint32_t ring;
	uint32_t column;

	for (ring = 0; ring <= rings; ring++) {
		float v = (float)ring / (float)rings;
		float phi = v * RG_TAU;
		float cs_phi = cosf(phi);
		float sn_phi = sinf(phi);

		for (column = 0; column <= segments; column++) {
			float u = (float)column / (float)segments;
			float theta = u * RG_TAU;
			float cs_theta = cosf(theta);
			float sn_theta = sinf(theta);
			float ring_radius = major + minor * cs_phi;
			rg_vec3 position =
				rg_v3(ring_radius * cs_theta, minor * sn_phi, ring_radius * sn_theta);
			rg_vec3 normal = rg_v3(cs_phi * cs_theta, sn_phi, cs_phi * sn_theta);
			builder_vertex(builder, position, normal, rg_v2(u, v));
		}
	}

	for (ring = 0; ring < rings; ring++) {
		for (column = 0; column < segments; column++) {
			uint32_t a = ring * (segments + 1) + column;
			uint32_t b = a + 1;
			uint32_t c = a + (segments + 1) + 1;
			uint32_t d = a + (segments + 1);
			builder_quad(builder, a, d, c, b);
		}
	}
}

bool rg_mesh_generate_primitive(const rg_primitive_desc *desc, rg_mesh_data *out_data,
				rg_arena *arena)
{
	rg_mesh_builder builder;
	uint32_t segments;
	uint32_t rings;
	uint32_t subdiv;
	uint32_t vertex_capacity;
	uint32_t index_capacity;
	uint32_t cells;
	float radius;
	float height;

	if (!desc || !out_data || !arena) {
		return false;
	}

	segments = clamp_count(desc->segments ? desc->segments : RG_MESH_DEFAULT_SEGMENTS, 3,
			       RG_MESH_MAX_SEGMENTS);
	rings = clamp_count(desc->rings ? desc->rings : RG_MESH_DEFAULT_RINGS, 1,
			    RG_MESH_MAX_RINGS);
	radius = positive_or(desc->radius, 0.5f);
	height = positive_or(desc->height, 1.0f);
	cells = clamp_count(desc->segments ? desc->segments : 1, 1, RG_MESH_MAX_SEGMENTS);
	subdiv = clamp_count(desc->segments ? desc->segments : 2, 1, RG_MESH_MAX_SUBDIVISIONS);

	switch (desc->kind) {
	case RG_PRIMITIVE_CUBE: {
		vertex_capacity = 24;
		index_capacity = 36;
		break;
	}
	case RG_PRIMITIVE_BEVEL_BOX: {
		vertex_capacity = RG_BEVEL_VERTS;
		index_capacity = RG_BEVEL_INDICES;
		break;
	}
	case RG_PRIMITIVE_SPHERE: {
		uint32_t triangles = 20u;
		uint32_t level;
		for (level = 0; level < subdiv; level++) {
			triangles *= 4u;
		}
		vertex_capacity = triangles * 3u;
		index_capacity = triangles * 3u;
		break;
	}
	case RG_PRIMITIVE_UV_SPHERE: {
		if (rings < 2u) {
			rings = 2u;
		}
		vertex_capacity = (rings + 1u) * (segments + 1u) + 2u;
		index_capacity = (rings - 1u) * segments * 6u + segments * 6u;
		break;
	}
	case RG_PRIMITIVE_CAPSULE: {
		uint32_t rows = rings + 4u;
		vertex_capacity = rows * (segments + 1u) + 4u;
		index_capacity = (rows - 1u) * segments * 6u;
		break;
	}
	case RG_PRIMITIVE_CYLINDER:
	case RG_PRIMITIVE_CONE: {
		vertex_capacity = 2u * (segments + 1u) + 2u * (segments + 2u);
		index_capacity = segments * 6u + 2u * segments * 3u;
		break;
	}
	case RG_PRIMITIVE_PLANE: {
		vertex_capacity = (cells + 1u) * (cells + 1u);
		index_capacity = cells * cells * 6u;
		break;
	}
	case RG_PRIMITIVE_TORUS: {
		vertex_capacity = (rings + 1u) * (segments + 1u);
		index_capacity = rings * segments * 6u;
		break;
	}
	default:
		return false;
	}

	if (!builder_begin(&builder, out_data, arena, vertex_capacity, index_capacity)) {
		return false;
	}

	switch (desc->kind) {
	case RG_PRIMITIVE_CUBE:
		generate_cube(&builder, radius, positive_or(desc->height, radius * 2.0f) * 0.5f,
			      radius);
		break;
	case RG_PRIMITIVE_BEVEL_BOX: {
		float bevel = desc->rings ? (float)desc->rings * 0.001f : 0.0f;

		generate_bevel_box(&builder, radius,
				   positive_or(desc->height, radius * 2.0f) * 0.5f, radius,
				   bevel);
		break;
	}
	case RG_PRIMITIVE_SPHERE:
		generate_icosphere(&builder, radius, subdiv);
		break;
	case RG_PRIMITIVE_UV_SPHERE:
		generate_uv_sphere(&builder, radius, segments, rings);
		break;
	case RG_PRIMITIVE_CAPSULE:
		generate_capsule(&builder, radius, height, segments, rings);
		break;
	case RG_PRIMITIVE_CYLINDER:
		generate_cylinder(&builder, radius, height, segments);
		break;
	case RG_PRIMITIVE_CONE:
		generate_cone(&builder, radius, height, segments);
		break;
	case RG_PRIMITIVE_PLANE:
		generate_plane(&builder, radius, cells);
		break;
	case RG_PRIMITIVE_TORUS: {
		float minor = positive_or(desc->height, radius * 0.25f);

		/* A tube wider than half the ring would fold through the centre. */
		if (minor > radius * 0.5f) {
			minor = radius * 0.5f;
		}
		generate_torus(&builder, radius, minor, segments, rings);
		break;
	}
	default:
		return false;
	}

	builder_finish(&builder);
	return builder.vertex_cursor > 0 && builder.index_cursor > 0;
}

/* The grid the chunk is built on. Shared with rg_terrain_mesh_height so a
   sampler cannot disagree with the mesh about where the vertices are. */
static uint32_t chunk_resolution(const rg_terrain_chunk_desc *desc)
{
	uint32_t resolution = desc->resolution ? desc->resolution : 32u;

	if (desc->lod >= 16u) {
		resolution = 1u;
	} else {
		resolution >>= desc->lod;
	}
	return clamp_count(resolution, 1u, 1024u);
}

void rg_terrain_chunk_params(const rg_terrain_chunk_desc *desc,
			     const rg_terrain_params *params, rg_terrain_params *out)
{
	if (!desc || !params || !out) {
		return;
	}

	*out = *params;
	if (desc->seed != 0u) {
		out->seed = desc->seed;
	}
	if (desc->amplitude != 0.0f) {
		out->amplitude = desc->amplitude;
	}
	if (desc->frequency != 0.0f) {
		out->frequency = desc->frequency;
	}
	if (desc->octaves > 0) {
		out->octaves = desc->octaves;
	}
	out->ridged_mix = desc->ridged_mix;
	out->warp = desc->warp;
	out->base_height = desc->base_height;
}

float rg_terrain_mesh_height(const rg_terrain_chunk_desc *desc,
			     const rg_terrain_params *params, float x, float z)
{
	rg_terrain_params terrain;
	uint32_t resolution;
	int col;
	int row;
	float size;
	float half_size;
	float step;
	float local_x;
	float local_z;
	float fx;
	float fz;
	float h00;
	float h10;
	float h01;
	float h11;

	if (!desc || !params) {
		return 0.0f;
	}

	rg_terrain_chunk_params(desc, params, &terrain);
	resolution = chunk_resolution(desc);
	size = positive_or(desc->size, 64.0f);
	half_size = size * 0.5f;
	step = size / (float)resolution;

	/* World point to grid cell. A point exactly on the far edge belongs to the
	   last cell, so a sample never falls outside the grid the mesh covers. */
	local_x = x - desc->origin_x + half_size;
	local_z = z - desc->origin_z + half_size;
	col = (int)floorf(local_x / step);
	row = (int)floorf(local_z / step);
	if (col < 0) {
		col = 0;
	}
	if (row < 0) {
		row = 0;
	}
	if (col >= (int)resolution) {
		col = (int)resolution - 1;
	}
	if (row >= (int)resolution) {
		row = (int)resolution - 1;
	}

	fx = rg_clamp01((local_x - (float)col * step) / step);
	fz = rg_clamp01((local_z - (float)row * step) / step);

	h00 = rg_terrain_height(&terrain, desc->origin_x - half_size + (float)col * step,
				desc->origin_z - half_size + (float)row * step);
	h10 = rg_terrain_height(&terrain, desc->origin_x - half_size + (float)(col + 1) * step,
				desc->origin_z - half_size + (float)row * step);
	h01 = rg_terrain_height(&terrain, desc->origin_x - half_size + (float)col * step,
				desc->origin_z - half_size + (float)(row + 1) * step);
	h11 = rg_terrain_height(&terrain, desc->origin_x - half_size + (float)(col + 1) * step,
				desc->origin_z - half_size + (float)(row + 1) * step);

	/* Same split as the index pass: the quad is cut on the (0,0)-(1,1) diagonal. */
	if (fx + fz <= 1.0f) {
		return h00 + (h10 - h00) * fx + (h01 - h00) * fz;
	}
	return h11 + (h01 - h11) * (1.0f - fx) + (h10 - h11) * (1.0f - fz);
}

bool rg_mesh_generate_terrain_chunk(const rg_terrain_chunk_desc *desc,
				    const rg_terrain_params *params, rg_mesh_data *out_data,
				    rg_arena *arena)
{
	rg_mesh_builder builder;
	rg_terrain_params terrain;
	uint32_t resolution;
	uint32_t side;
	uint32_t row;
	uint32_t column;
	float size;
	float half_size;
	float step;

	if (!desc || !params || !out_data || !arena) {
		return false;
	}

	resolution = chunk_resolution(desc);
	size = positive_or(desc->size, 64.0f);
	half_size = size * 0.5f;
	step = size / (float)resolution;
	side = resolution + 1u;

	rg_terrain_chunk_params(desc, params, &terrain);

	if (!builder_begin(&builder, out_data, arena, side * side, resolution * resolution * 6u)) {
		return false;
	}

	for (row = 0; row < side; row++) {
		float local_z = -half_size + step * (float)row;
		float world_z = desc->origin_z + local_z;

		for (column = 0; column < side; column++) {
			float local_x = -half_size + step * (float)column;
			float world_x = desc->origin_x + local_x;
			float y = rg_terrain_height(&terrain, world_x, world_z);
			rg_vec3 normal = rg_terrain_normal(&terrain, world_x, world_z);

			builder_vertex(&builder, rg_v3(local_x, y, local_z), normal,
				       rg_v2(world_x / RG_TERRAIN_UV_METRES,
					     world_z / RG_TERRAIN_UV_METRES));
		}
	}

	for (row = 0; row < resolution; row++) {
		for (column = 0; column < resolution; column++) {
			uint32_t a = row * side + column;
			uint32_t b = a + 1;
			uint32_t c = a + side + 1;
			uint32_t d = a + side;
			/* Same order as the plane: +Z neighbour first, so the face normal
			 * comes out along +Y for a rising surface. */
			builder_quad(&builder, a, d, c, b);
		}
	}

	builder_finish(&builder);
	return builder.vertex_cursor > 0 && builder.index_cursor > 0;
}

void rg_mesh_generate_tangents(rg_mesh_data *data)
{
	uint32_t index_count;
	uint32_t triangle;
	uint32_t vertex_index;

	if (!data || !data->vertices || !data->indices || data->vertex_count == 0) {
		return;
	}
	index_count = data->index_count - (data->index_count % 3u);

	/* The tangent field doubles as the accumulator, so a 60k-vertex sphere needs
	 * no scratch block: xyz collects the gradient, w collects the UV handedness
	 * of the triangles that touched the vertex. */
	for (vertex_index = 0; vertex_index < data->vertex_count; vertex_index++) {
		data->vertices[vertex_index].tangent = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	}

	for (triangle = 0; triangle < index_count; triangle += 3) {
		uint32_t i0 = data->indices[triangle];
		uint32_t i1 = data->indices[triangle + 1];
		uint32_t i2 = data->indices[triangle + 2];
		rg_vec3 edge1;
		rg_vec3 edge2;
		float du1;
		float dv1;
		float du2;
		float dv2;
		float determinant;
		rg_vec3 tangent;
		float handedness;

		if (i0 >= data->vertex_count || i1 >= data->vertex_count ||
		    i2 >= data->vertex_count) {
			continue;
		}

		edge1 = rg_v3_sub(data->vertices[i1].position, data->vertices[i0].position);
		edge2 = rg_v3_sub(data->vertices[i2].position, data->vertices[i0].position);
		du1 = data->vertices[i1].uv.x - data->vertices[i0].uv.x;
		dv1 = data->vertices[i1].uv.y - data->vertices[i0].uv.y;
		du2 = data->vertices[i2].uv.x - data->vertices[i0].uv.x;
		dv2 = data->vertices[i2].uv.y - data->vertices[i0].uv.y;

		determinant = du1 * dv2 - du2 * dv1;
		if (fabsf(determinant) < 1e-12f) {
			continue;
		}

		tangent = rg_v3_scale(
			rg_v3_sub(rg_v3_scale(edge1, dv2), rg_v3_scale(edge2, dv1)),
			1.0f / determinant);
		handedness = determinant < 0.0f ? -1.0f : 1.0f;

		{
			const uint32_t corners[3] = { i0, i1, i2 };
			uint32_t corner;

			for (corner = 0; corner < 3u; corner++) {
				rg_vec4 *accumulated = &data->vertices[corners[corner]].tangent;

				accumulated->x += tangent.x;
				accumulated->y += tangent.y;
				accumulated->z += tangent.z;
				accumulated->w += handedness;
			}
		}
	}

	for (vertex_index = 0; vertex_index < data->vertex_count; vertex_index++) {
		rg_vertex *vertex = &data->vertices[vertex_index];
		rg_vec3 normal = rg_v3_normalize(vertex->normal);
		rg_vec3 tangent = rg_v4_xyz(vertex->tangent);
		float handedness = vertex->tangent.w < 0.0f ? -1.0f : 1.0f;
		float projection = rg_v3_dot(normal, tangent);
		float length;

		/* Gram-Schmidt: the normal wins, the tangent is what is left of the
		 * surface gradient. */
		tangent = rg_v3_sub(tangent, rg_v3_scale(normal, projection));
		length = rg_v3_length(tangent);
		if (length > 1e-8f) {
			tangent = rg_v3_scale(tangent, 1.0f / length);
		} else {
			tangent = rg_v3_orthogonal(normal);
		}

		vertex->normal = normal;
		vertex->tangent = rg_v4(tangent.x, tangent.y, tangent.z, handedness);
	}
}
