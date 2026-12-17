#ifndef RG_CORE_MATH_H
#define RG_CORE_MATH_H

/* Scalar math types shared by every subsystem.
 *
 * Conventions, fixed once so the five feature threads never argue about them:
 *  - right-handed world, +Y up, -Z forward for a camera with identity rotation
 *  - column-vector algebra: v' = M * v, so matrices are composed right-to-left
 *    (world = translate * rotate * scale) and stored row-major: m[row][col]
 *  - clip space is Direct3D's: x,y in [-1,1], depth in [0,1]
 *  - angles in radians everywhere; degrees only at the UI boundary
 *  - all functions are pure and allocation-free
 */

#include <stdbool.h>
#include <stddef.h>

#define RG_PI 3.14159265358979323846f
#define RG_TAU 6.28318530717958647692f
#define RG_HALF_PI 1.57079632679489661923f
#define RG_DEG_TO_RAD 0.01745329251994329577f
#define RG_RAD_TO_DEG 57.29577951308232087680f
#define RG_EPSILON 1e-6f

typedef struct {
	float x, y;
} rg_vec2;

typedef struct {
	float x, y, z;
} rg_vec3;

typedef struct {
	float x, y, z, w;
} rg_vec4;

/* Stored row-major: m[row][col], column-vector convention (v' = M * v). */
typedef struct {
	float m[4][4];
} rg_mat4;

typedef struct {
	float x, y, z, w;
} rg_quat;

/* Position, rotation, uniform-or-per-axis scale. The canonical object transform. */
typedef struct {
	rg_vec3 position;
	rg_quat rotation;
	rg_vec3 scale;
} rg_transform;

typedef struct {
	rg_vec3 origin;
	rg_vec3 direction;
} rg_ray;

typedef struct {
	rg_vec3 min;
	rg_vec3 max;
} rg_aabb;

typedef struct {
	rg_vec3 center;
	float radius;
} rg_sphere;

/* Segments a->b with radius. The character/drone collision shape. */
typedef struct {
	rg_vec3 a;
	rg_vec3 b;
	float radius;
} rg_capsule;

typedef struct {
	rg_vec3 normal;
	float d;
} rg_plane;

/* Planes ordered left, right, bottom, top, near, far; inside means d >= 0. */
typedef struct {
	rg_plane planes[6];
} rg_frustum;

/* Axis-aligned yaw/pitch orbit used by the map view and debug cameras. */
typedef struct {
	rg_vec3 target;
	float distance;
	float yaw;
	float pitch;
} rg_orbit;

float rg_min_f(float a, float b);
float rg_max_f(float a, float b);
float rg_clamp_f(float value, float lo, float hi);
float rg_clamp01(float value);
float rg_lerp_f(float a, float b, float t);
float rg_smoothstep_f(float edge0, float edge1, float x);
bool rg_isfinite_f(float value);
float rg_sign_f(float value);
float rg_move_toward(float current, float target, float max_delta);

/* --- vec2 --- */
rg_vec2 rg_v2(float x, float y);
rg_vec2 rg_v2_add(rg_vec2 a, rg_vec2 b);
rg_vec2 rg_v2_sub(rg_vec2 a, rg_vec2 b);
rg_vec2 rg_v2_scale(rg_vec2 v, float s);
float rg_v2_dot(rg_vec2 a, rg_vec2 b);
float rg_v2_length(rg_vec2 v);
rg_vec2 rg_v2_normalize(rg_vec2 v);
rg_vec2 rg_v2_lerp(rg_vec2 a, rg_vec2 b, float t);

/* --- vec3 --- */
rg_vec3 rg_v3(float x, float y, float z);
rg_vec3 rg_v3_splat(float v);
rg_vec3 rg_v3_add(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_sub(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_mul(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_scale(rg_vec3 v, float s);
rg_vec3 rg_v3_neg(rg_vec3 v);
float rg_v3_dot(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_cross(rg_vec3 a, rg_vec3 b);
float rg_v3_length(rg_vec3 v);
float rg_v3_length_sq(rg_vec3 v);
float rg_v3_distance(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_normalize(rg_vec3 v);
rg_vec3 rg_v3_lerp(rg_vec3 a, rg_vec3 b, float t);
rg_vec3 rg_v3_min(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_max(rg_vec3 a, rg_vec3 b);
rg_vec3 rg_v3_abs(rg_vec3 v);
rg_vec3 rg_v3_reflect(rg_vec3 v, rg_vec3 normal);
rg_vec3 rg_v3_project_on(rg_vec3 v, rg_vec3 onto);
/* Any unit vector perpendicular to v; deterministic, no branch on zero length. */
rg_vec3 rg_v3_orthogonal(rg_vec3 v);

/* --- vec4 --- */
rg_vec4 rg_v4(float x, float y, float z, float w);
rg_vec4 rg_v4_from_v3(rg_vec3 v, float w);
rg_vec3 rg_v4_xyz(rg_vec4 v);
rg_vec4 rg_v4_add(rg_vec4 a, rg_vec4 b);
rg_vec4 rg_v4_scale(rg_vec4 v, float s);
float rg_v4_dot(rg_vec4 a, rg_vec4 b);
rg_vec4 rg_v4_normalize(rg_vec4 v);
rg_vec4 rg_v4_lerp(rg_vec4 a, rg_vec4 b, float t);

/* --- mat4 --- */
rg_mat4 rg_mat4_identity(void);
rg_mat4 rg_mat4_zero(void);
rg_mat4 rg_mat4_mul(rg_mat4 a, rg_mat4 b);
rg_mat4 rg_mat4_transpose(rg_mat4 m);
/* General inverse; returns identity for a singular input and sets *invertible. */
rg_mat4 rg_mat4_inverse(rg_mat4 m, bool *invertible);
rg_mat4 rg_mat4_translate(rg_vec3 translation);
rg_mat4 rg_mat4_scale(rg_vec3 scale);
rg_mat4 rg_mat4_rotate_axis(rg_vec3 axis, float radians);
rg_mat4 rg_mat4_rotate_x(float radians);
rg_mat4 rg_mat4_rotate_y(float radians);
rg_mat4 rg_mat4_rotate_z(float radians);
/* Right-handed look-at; the view matrix of every camera in the game. */
rg_mat4 rg_mat4_look_at(rg_vec3 eye, rg_vec3 target, rg_vec3 up);
/* Direct3D-style perspective: y is the vertical field of view, depth maps to [0,1]. */
rg_mat4 rg_mat4_perspective(float fov_y_radians, float aspect, float z_near, float z_far);
/* Reversed-Z variant for the same clip range, used by the depth-prepass experiments. */
rg_mat4 rg_mat4_perspective_reversed(float fov_y_radians, float aspect, float z_near, float z_far);
rg_mat4 rg_mat4_orthographic(float width, float height, float z_near, float z_far);
/* Orthographic volume given in world units, centered on the camera's view. */
rg_mat4 rg_mat4_orthographic_offcenter(float left, float right, float bottom, float top,
				       float z_near, float z_far);
rg_vec3 rg_mat4_transform_point(rg_mat4 m, rg_vec3 p);
rg_vec4 rg_mat4_transform_vec4(rg_mat4 m, rg_vec4 v);
/* Direction transform: rotation and scale only, no translation. */
rg_vec3 rg_mat4_transform_direction(rg_mat4 m, rg_vec3 d);
/* Upper-left 3x3, used for normal matrices and basis extraction. */
void rg_mat4_basis(rg_mat4 m, rg_vec3 *right, rg_vec3 *up, rg_vec3 *forward);
rg_vec3 rg_mat4_translation(rg_mat4 m);
rg_mat4 rg_mat4_from_transform(rg_transform t);
/* Decomposes a TRS matrix. Scale comes from the column lengths, so it must be
   positive: a mirrored transform decomposes to its unmirrored equivalent. */
rg_transform rg_mat4_to_transform(rg_mat4 m);

/* --- quaternion --- */
rg_quat rg_quat_identity(void);
rg_quat rg_quat_axis_angle(rg_vec3 axis, float radians);
/* Yaw about +Y, then pitch about the rotated +X, then roll about the rotated +Z. */
rg_quat rg_quat_yaw_pitch_roll(float yaw, float pitch, float roll);
rg_quat rg_quat_mul(rg_quat a, rg_quat b);
rg_quat rg_quat_conjugate(rg_quat q);
rg_quat rg_quat_normalize(rg_quat q);
float rg_quat_dot(rg_quat a, rg_quat b);
rg_quat rg_quat_slerp(rg_quat a, rg_quat b, float t);
/* Shortest-arc rotation that takes unit vector from to unit vector to. */
rg_quat rg_quat_from_to(rg_vec3 from, rg_vec3 to);
rg_vec3 rg_quat_rotate_vec3(rg_quat q, rg_vec3 v);
rg_mat4 rg_quat_to_mat4(rg_quat q);
/* Rotation only: the 3x3 block lives in the upper-left of an rg_mat4. */
rg_mat4 rg_quat_to_mat3(rg_quat q);
rg_quat rg_quat_from_mat4(rg_mat4 m);
/* The three basis vectors a rotation produces, i.e. its local axes in world space. */
void rg_quat_basis(rg_quat q, rg_vec3 *right, rg_vec3 *up, rg_vec3 *forward);
/* Forward is -Z in local space. Convenience for cameras. */
rg_vec3 rg_quat_forward(rg_quat q);
rg_vec3 rg_quat_right(rg_quat q);
rg_vec3 rg_quat_up(rg_quat q);

/* --- transform --- */
rg_transform rg_transform_identity(void);
rg_transform rg_transform_at(rg_vec3 position);
rg_mat4 rg_transform_matrix(rg_transform t);
rg_vec3 rg_transform_point(rg_transform t, rg_vec3 p);
rg_vec3 rg_transform_direction(rg_transform t, rg_vec3 d);
/* Composes parent * child, the hierarchy rule for scene entities. */
rg_transform rg_transform_mul(rg_transform parent, rg_transform child);
rg_transform rg_transform_lerp(rg_transform a, rg_transform b, float t);

/* --- geometry helpers --- */
rg_aabb rg_aabb_from_center_half(rg_vec3 center, rg_vec3 half_extents);
rg_aabb rg_aabb_empty(void);
rg_aabb rg_aabb_expand_point(rg_aabb box, rg_vec3 p);
rg_aabb rg_aabb_union(rg_aabb a, rg_aabb b);
rg_aabb rg_aabb_grow(rg_aabb box, float amount);
bool rg_aabb_overlaps(rg_aabb a, rg_aabb b);
bool rg_aabb_contains_point(rg_aabb box, rg_vec3 p);
rg_vec3 rg_aabb_center(rg_aabb box);
rg_vec3 rg_aabb_extents(rg_aabb box);
float rg_aabb_radius(rg_aabb box);
rg_aabb rg_aabb_transform(rg_aabb box, rg_mat4 m);
bool rg_aabb_ray(rg_aabb box, rg_ray ray, float max_distance, float *out_t);
/* Slab test that reports the distance at which the ray leaves the box. */
bool rg_aabb_ray_inside(rg_aabb box, rg_ray ray, float max_distance, float *out_t);

rg_sphere rg_sphere_at(rg_vec3 center, float radius);
bool rg_sphere_overlaps_sphere(rg_sphere a, rg_sphere b);
bool rg_sphere_ray(rg_sphere sphere, rg_ray ray, float max_distance, float *out_t);

rg_capsule rg_capsule_make(rg_vec3 a, rg_vec3 b, float radius);
rg_vec3 rg_capsule_center(rg_capsule capsule);
rg_vec3 rg_capsule_closest_point(rg_capsule capsule, rg_vec3 p, float *out_distance);
bool rg_capsule_overlaps_sphere(rg_capsule capsule, rg_sphere sphere);
/* Push-out resolution of a sphere against a capsule; returns the direction and
   depth to move the sphere by, false when they do not overlap. */
bool rg_capsule_sphere_contact(rg_capsule capsule, rg_sphere sphere, rg_vec3 *out_normal,
			       float *out_depth);

rg_plane rg_plane_from_point_normal(rg_vec3 point, rg_vec3 normal);
rg_plane rg_plane_normalize(rg_plane plane);
float rg_plane_distance(rg_plane plane, rg_vec3 p);
bool rg_plane_ray(rg_plane plane, rg_ray ray, float max_distance, float *out_t);

/* Extracts the six clip planes from a view-projection matrix for culling. */
rg_frustum rg_frustum_from_matrix(rg_mat4 view_projection);
bool rg_frustum_contains_aabb(rg_frustum frustum, rg_aabb box);
bool rg_frustum_contains_sphere(rg_frustum frustum, rg_sphere sphere);

/* Möller-Trumbore. Reports the hit distance along the ray. */
bool rg_ray_triangle(rg_ray ray, rg_vec3 v0, rg_vec3 v1, rg_vec3 v2, float max_distance,
		     float *out_t, float *out_u, float *out_v);

/* Closest points between two segments; used by capsule-capsule collision. */
void rg_closest_segment_segment(rg_vec3 p1, rg_vec3 q1, rg_vec3 p2, rg_vec3 q2, float *out_s,
				float *out_t);

/* Index of the largest absolute component, the axis a box face points along. */
int rg_v3_dominant_axis(rg_vec3 v);

#endif
