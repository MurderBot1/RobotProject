#include "rg_math.h"

#include <float.h>
#include <math.h>

/* Everything here is pure: no globals, no allocation, no state. Degenerate
   inputs (zero lengths, singular matrices, zero-width edges) resolve to the
   identity/zero element rather than to NaN, because a NaN that reaches a
   transform is a bug that shows up three systems later. */

static float rg_abs_f(float v)
{
	return v < 0.0f ? -v : v;
}

float rg_min_f(float a, float b)
{
	return a < b ? a : b;
}

float rg_max_f(float a, float b)
{
	return a > b ? a : b;
}

float rg_clamp_f(float value, float lo, float hi)
{
	if (value < lo) {
		return lo;
	}
	if (value > hi) {
		return hi;
	}
	return value;
}

float rg_clamp01(float value)
{
	return rg_clamp_f(value, 0.0f, 1.0f);
}

float rg_lerp_f(float a, float b, float t)
{
	return a + (b - a) * t;
}

float rg_smoothstep_f(float edge0, float edge1, float x)
{
	float width = edge1 - edge0;
	float t;

	if (rg_abs_f(width) <= RG_EPSILON) {
		return x < edge0 ? 0.0f : 1.0f;
	}

	t = rg_clamp01((x - edge0) / width);
	return t * t * (3.0f - 2.0f * t);
}

bool rg_isfinite_f(float value)
{
	return value == value && rg_abs_f(value) <= FLT_MAX;
}

float rg_sign_f(float value)
{
	if (value > 0.0f) {
		return 1.0f;
	}
	if (value < 0.0f) {
		return -1.0f;
	}
	return 0.0f;
}

float rg_move_toward(float current, float target, float max_delta)
{
	float delta = target - current;

	if (rg_abs_f(delta) <= max_delta) {
		return target;
	}
	return current + rg_sign_f(delta) * max_delta;
}

/* --- vec2 --- */

rg_vec2 rg_v2(float x, float y)
{
	rg_vec2 v = { x, y };
	return v;
}

rg_vec2 rg_v2_add(rg_vec2 a, rg_vec2 b)
{
	rg_vec2 v = { a.x + b.x, a.y + b.y };
	return v;
}

rg_vec2 rg_v2_sub(rg_vec2 a, rg_vec2 b)
{
	rg_vec2 v = { a.x - b.x, a.y - b.y };
	return v;
}

rg_vec2 rg_v2_scale(rg_vec2 v, float s)
{
	rg_vec2 r = { v.x * s, v.y * s };
	return r;
}

float rg_v2_dot(rg_vec2 a, rg_vec2 b)
{
	return a.x * b.x + a.y * b.y;
}

float rg_v2_length(rg_vec2 v)
{
	return sqrtf(v.x * v.x + v.y * v.y);
}

rg_vec2 rg_v2_normalize(rg_vec2 v)
{
	float length = rg_v2_length(v);

	if (!(length > RG_EPSILON) || !rg_isfinite_f(length)) {
		return rg_v2(0.0f, 0.0f);
	}

	return rg_v2_scale(v, 1.0f / length);
}

rg_vec2 rg_v2_lerp(rg_vec2 a, rg_vec2 b, float t)
{
	return rg_v2(rg_lerp_f(a.x, b.x, t), rg_lerp_f(a.y, b.y, t));
}

/* --- vec3 --- */

rg_vec3 rg_v3(float x, float y, float z)
{
	rg_vec3 v = { x, y, z };
	return v;
}

rg_vec3 rg_v3_splat(float v)
{
	rg_vec3 r = { v, v, v };
	return r;
}

rg_vec3 rg_v3_add(rg_vec3 a, rg_vec3 b)
{
	rg_vec3 v = { a.x + b.x, a.y + b.y, a.z + b.z };
	return v;
}

rg_vec3 rg_v3_sub(rg_vec3 a, rg_vec3 b)
{
	rg_vec3 v = { a.x - b.x, a.y - b.y, a.z - b.z };
	return v;
}

rg_vec3 rg_v3_mul(rg_vec3 a, rg_vec3 b)
{
	rg_vec3 v = { a.x * b.x, a.y * b.y, a.z * b.z };
	return v;
}

rg_vec3 rg_v3_scale(rg_vec3 v, float s)
{
	rg_vec3 r = { v.x * s, v.y * s, v.z * s };
	return r;
}

rg_vec3 rg_v3_neg(rg_vec3 v)
{
	rg_vec3 r = { -v.x, -v.y, -v.z };
	return r;
}

float rg_v3_dot(rg_vec3 a, rg_vec3 b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

rg_vec3 rg_v3_cross(rg_vec3 a, rg_vec3 b)
{
	rg_vec3 v = { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
	return v;
}

float rg_v3_length(rg_vec3 v)
{
	return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

float rg_v3_length_sq(rg_vec3 v)
{
	return v.x * v.x + v.y * v.y + v.z * v.z;
}

float rg_v3_distance(rg_vec3 a, rg_vec3 b)
{
	return rg_v3_length(rg_v3_sub(a, b));
}

rg_vec3 rg_v3_normalize(rg_vec3 v)
{
	float length = rg_v3_length(v);

	if (!(length > RG_EPSILON) || !rg_isfinite_f(length)) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}

	return rg_v3_scale(v, 1.0f / length);
}

rg_vec3 rg_v3_lerp(rg_vec3 a, rg_vec3 b, float t)
{
	return rg_v3(rg_lerp_f(a.x, b.x, t), rg_lerp_f(a.y, b.y, t), rg_lerp_f(a.z, b.z, t));
}

rg_vec3 rg_v3_min(rg_vec3 a, rg_vec3 b)
{
	return rg_v3(rg_min_f(a.x, b.x), rg_min_f(a.y, b.y), rg_min_f(a.z, b.z));
}

rg_vec3 rg_v3_max(rg_vec3 a, rg_vec3 b)
{
	return rg_v3(rg_max_f(a.x, b.x), rg_max_f(a.y, b.y), rg_max_f(a.z, b.z));
}

rg_vec3 rg_v3_abs(rg_vec3 v)
{
	return rg_v3(rg_abs_f(v.x), rg_abs_f(v.y), rg_abs_f(v.z));
}

rg_vec3 rg_v3_reflect(rg_vec3 v, rg_vec3 normal)
{
	float d = 2.0f * rg_v3_dot(v, normal);
	return rg_v3(v.x - normal.x * d, v.y - normal.y * d, v.z - normal.z * d);
}

rg_vec3 rg_v3_project_on(rg_vec3 v, rg_vec3 onto)
{
	float denominator = rg_v3_length_sq(onto);

	if (!(denominator > RG_EPSILON)) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}

	return rg_v3_scale(onto, rg_v3_dot(v, onto) / denominator);
}

rg_vec3 rg_v3_orthogonal(rg_vec3 v)
{
	/* Cross with the axis the vector is least aligned to: the result is always
	   well conditioned, and the branch is cheap compared to a normalise. */
	float ax = rg_abs_f(v.x);
	float ay = rg_abs_f(v.y);
	float az = rg_abs_f(v.z);
	rg_vec3 axis;

	if (ax <= ay && ax <= az) {
		axis = rg_v3(1.0f, 0.0f, 0.0f);
	} else if (ay <= az) {
		axis = rg_v3(0.0f, 1.0f, 0.0f);
	} else {
		axis = rg_v3(0.0f, 0.0f, 1.0f);
	}

	return rg_v3_normalize(rg_v3_cross(v, axis));
}

/* --- vec4 --- */

rg_vec4 rg_v4(float x, float y, float z, float w)
{
	rg_vec4 v = { x, y, z, w };
	return v;
}

rg_vec4 rg_v4_from_v3(rg_vec3 v, float w)
{
	rg_vec4 r = { v.x, v.y, v.z, w };
	return r;
}

rg_vec3 rg_v4_xyz(rg_vec4 v)
{
	return rg_v3(v.x, v.y, v.z);
}

rg_vec4 rg_v4_add(rg_vec4 a, rg_vec4 b)
{
	rg_vec4 v = { a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w };
	return v;
}

rg_vec4 rg_v4_scale(rg_vec4 v, float s)
{
	rg_vec4 r = { v.x * s, v.y * s, v.z * s, v.w * s };
	return r;
}

float rg_v4_dot(rg_vec4 a, rg_vec4 b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

rg_vec4 rg_v4_normalize(rg_vec4 v)
{
	float length = sqrtf(rg_v4_dot(v, v));

	if (!(length > RG_EPSILON) || !rg_isfinite_f(length)) {
		return rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	}

	return rg_v4_scale(v, 1.0f / length);
}

rg_vec4 rg_v4_lerp(rg_vec4 a, rg_vec4 b, float t)
{
	return rg_v4(rg_lerp_f(a.x, b.x, t), rg_lerp_f(a.y, b.y, t), rg_lerp_f(a.z, b.z, t),
		     rg_lerp_f(a.w, b.w, t));
}

/* --- mat4 --- */

rg_mat4 rg_mat4_identity(void)
{
	rg_mat4 m = { { { 1.0f, 0.0f, 0.0f, 0.0f },
			{ 0.0f, 1.0f, 0.0f, 0.0f },
			{ 0.0f, 0.0f, 1.0f, 0.0f },
			{ 0.0f, 0.0f, 0.0f, 1.0f } } };
	return m;
}

rg_mat4 rg_mat4_zero(void)
{
	rg_mat4 m = { { { 0.0f, 0.0f, 0.0f, 0.0f },
			{ 0.0f, 0.0f, 0.0f, 0.0f },
			{ 0.0f, 0.0f, 0.0f, 0.0f },
			{ 0.0f, 0.0f, 0.0f, 0.0f } } };
	return m;
}

rg_mat4 rg_mat4_mul(rg_mat4 a, rg_mat4 b)
{
	rg_mat4 out;
	int row;
	int col;

	for (row = 0; row < 4; row++) {
		for (col = 0; col < 4; col++) {
			out.m[row][col] = a.m[row][0] * b.m[0][col] + a.m[row][1] * b.m[1][col] +
					  a.m[row][2] * b.m[2][col] + a.m[row][3] * b.m[3][col];
		}
	}

	return out;
}

rg_mat4 rg_mat4_transpose(rg_mat4 m)
{
	rg_mat4 out;
	int row;
	int col;

	for (row = 0; row < 4; row++) {
		for (col = 0; col < 4; col++) {
			out.m[row][col] = m.m[col][row];
		}
	}

	return out;
}

rg_mat4 rg_mat4_inverse(rg_mat4 m, bool *invertible)
{
	const float *a = &m.m[0][0];
	rg_mat4 out;
	float s0 = a[0] * a[5] - a[1] * a[4];
	float s1 = a[0] * a[6] - a[2] * a[4];
	float s2 = a[0] * a[7] - a[3] * a[4];
	float s3 = a[1] * a[6] - a[2] * a[5];
	float s4 = a[1] * a[7] - a[3] * a[5];
	float s5 = a[2] * a[7] - a[3] * a[6];
	float c5 = a[10] * a[15] - a[11] * a[14];
	float c4 = a[9] * a[15] - a[11] * a[13];
	float c3 = a[9] * a[14] - a[10] * a[13];
	float c2 = a[8] * a[15] - a[11] * a[12];
	float c1 = a[8] * a[14] - a[10] * a[12];
	float c0 = a[8] * a[13] - a[9] * a[12];
	float determinant = s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
	float inverse_determinant;

	if (!(rg_abs_f(determinant) > 1e-12f) || !rg_isfinite_f(determinant)) {
		if (invertible) {
			*invertible = false;
		}
		return rg_mat4_identity();
	}

	if (invertible) {
		*invertible = true;
	}

	inverse_determinant = 1.0f / determinant;

	out.m[0][0] = (a[5] * c5 - a[6] * c4 + a[7] * c3) * inverse_determinant;
	out.m[0][1] = (-a[1] * c5 + a[2] * c4 - a[3] * c3) * inverse_determinant;
	out.m[0][2] = (a[13] * s5 - a[14] * s4 + a[15] * s3) * inverse_determinant;
	out.m[0][3] = (-a[9] * s5 + a[10] * s4 - a[11] * s3) * inverse_determinant;

	out.m[1][0] = (-a[4] * c5 + a[6] * c2 - a[7] * c1) * inverse_determinant;
	out.m[1][1] = (a[0] * c5 - a[2] * c2 + a[3] * c1) * inverse_determinant;
	out.m[1][2] = (-a[12] * s5 + a[14] * s2 - a[15] * s1) * inverse_determinant;
	out.m[1][3] = (a[8] * s5 - a[10] * s2 + a[11] * s1) * inverse_determinant;

	out.m[2][0] = (a[4] * c4 - a[5] * c2 + a[7] * c0) * inverse_determinant;
	out.m[2][1] = (-a[0] * c4 + a[1] * c2 - a[3] * c0) * inverse_determinant;
	out.m[2][2] = (a[12] * s4 - a[13] * s2 + a[15] * s0) * inverse_determinant;
	out.m[2][3] = (-a[8] * s4 + a[9] * s2 - a[11] * s0) * inverse_determinant;

	out.m[3][0] = (-a[4] * c3 + a[5] * c1 - a[6] * c0) * inverse_determinant;
	out.m[3][1] = (a[0] * c3 - a[1] * c1 + a[2] * c0) * inverse_determinant;
	out.m[3][2] = (-a[12] * s3 + a[13] * s1 - a[14] * s0) * inverse_determinant;
	out.m[3][3] = (a[8] * s3 - a[9] * s1 + a[10] * s0) * inverse_determinant;

	return out;
}

rg_mat4 rg_mat4_translate(rg_vec3 translation)
{
	rg_mat4 m = rg_mat4_identity();

	m.m[0][3] = translation.x;
	m.m[1][3] = translation.y;
	m.m[2][3] = translation.z;
	return m;
}

rg_mat4 rg_mat4_scale(rg_vec3 scale)
{
	rg_mat4 m = rg_mat4_identity();

	m.m[0][0] = scale.x;
	m.m[1][1] = scale.y;
	m.m[2][2] = scale.z;
	return m;
}

rg_mat4 rg_mat4_rotate_axis(rg_vec3 axis, float radians)
{
	rg_vec3 n = rg_v3_normalize(axis);
	float cosine = cosf(radians);
	float sine = sinf(radians);
	float one_minus = 1.0f - cosine;
	rg_mat4 m = rg_mat4_identity();

	if (rg_v3_length_sq(n) == 0.0f) {
		return m;
	}

	m.m[0][0] = cosine + n.x * n.x * one_minus;
	m.m[0][1] = n.x * n.y * one_minus - n.z * sine;
	m.m[0][2] = n.x * n.z * one_minus + n.y * sine;

	m.m[1][0] = n.y * n.x * one_minus + n.z * sine;
	m.m[1][1] = cosine + n.y * n.y * one_minus;
	m.m[1][2] = n.y * n.z * one_minus - n.x * sine;

	m.m[2][0] = n.z * n.x * one_minus - n.y * sine;
	m.m[2][1] = n.z * n.y * one_minus + n.x * sine;
	m.m[2][2] = cosine + n.z * n.z * one_minus;

	return m;
}

rg_mat4 rg_mat4_rotate_x(float radians)
{
	return rg_mat4_rotate_axis(rg_v3(1.0f, 0.0f, 0.0f), radians);
}

rg_mat4 rg_mat4_rotate_y(float radians)
{
	return rg_mat4_rotate_axis(rg_v3(0.0f, 1.0f, 0.0f), radians);
}

rg_mat4 rg_mat4_rotate_z(float radians)
{
	return rg_mat4_rotate_axis(rg_v3(0.0f, 0.0f, 1.0f), radians);
}

rg_mat4 rg_mat4_look_at(rg_vec3 eye, rg_vec3 target, rg_vec3 up)
{
	rg_vec3 forward = rg_v3_normalize(rg_v3_sub(target, eye));
	rg_vec3 right;
	rg_vec3 corrected_up;
	rg_mat4 m = rg_mat4_identity();

	if (rg_v3_length_sq(forward) == 0.0f) {
		/* Eye and target coincide: there is no view direction to build from, so
		   the camera keeps the identity orientation and only moves. */
		return rg_mat4_translate(rg_v3_neg(eye));
	}

	right = rg_v3_cross(forward, up);
	if (rg_v3_length_sq(right) <= RG_EPSILON * RG_EPSILON) {
		/* Up is parallel to the view direction; any perpendicular will do and is
		   better than a degenerate basis. */
		right = rg_v3_orthogonal(forward);
	}
	right = rg_v3_normalize(right);
	corrected_up = rg_v3_cross(right, forward);

	m.m[0][0] = right.x;
	m.m[0][1] = right.y;
	m.m[0][2] = right.z;
	m.m[0][3] = -rg_v3_dot(right, eye);

	m.m[1][0] = corrected_up.x;
	m.m[1][1] = corrected_up.y;
	m.m[1][2] = corrected_up.z;
	m.m[1][3] = -rg_v3_dot(corrected_up, eye);

	m.m[2][0] = -forward.x;
	m.m[2][1] = -forward.y;
	m.m[2][2] = -forward.z;
	m.m[2][3] = rg_v3_dot(forward, eye);

	return m;
}

rg_mat4 rg_mat4_perspective(float fov_y_radians, float aspect, float z_near, float z_far)
{
	rg_mat4 m = rg_mat4_zero();
	float y_scale;
	float x_scale;

	if (!(aspect > RG_EPSILON)) {
		aspect = 1.0f;
	}
	if (rg_abs_f(z_far - z_near) <= RG_EPSILON || !(z_near > 0.0f)) {
		return rg_mat4_identity();
	}

	y_scale = 1.0f / tanf(fov_y_radians * 0.5f);
	x_scale = y_scale / aspect;

	m.m[0][0] = x_scale;
	m.m[1][1] = y_scale;
	m.m[2][2] = z_far / (z_near - z_far);
	m.m[2][3] = z_far * z_near / (z_near - z_far);
	m.m[3][2] = -1.0f;
	return m;
}

rg_mat4 rg_mat4_perspective_reversed(float fov_y_radians, float aspect, float z_near, float z_far)
{
	rg_mat4 m = rg_mat4_zero();
	float y_scale;
	float x_scale;

	if (!(aspect > RG_EPSILON)) {
		aspect = 1.0f;
	}
	if (rg_abs_f(z_far - z_near) <= RG_EPSILON || !(z_near > 0.0f)) {
		return rg_mat4_identity();
	}

	y_scale = 1.0f / tanf(fov_y_radians * 0.5f);
	x_scale = y_scale / aspect;

	/* Depth flips so that near maps to 1 and far to 0. */
	m.m[0][0] = x_scale;
	m.m[1][1] = y_scale;
	m.m[2][2] = z_near / (z_far - z_near);
	m.m[2][3] = z_far * z_near / (z_far - z_near);
	m.m[3][2] = -1.0f;
	return m;
}

rg_mat4 rg_mat4_orthographic_offcenter(float left, float right, float bottom, float top,
				       float z_near, float z_far)
{
	rg_mat4 m = rg_mat4_identity();
	float width = right - left;
	float height = top - bottom;
	float depth = z_near - z_far;

	if (rg_abs_f(width) <= RG_EPSILON || rg_abs_f(height) <= RG_EPSILON ||
	    rg_abs_f(depth) <= RG_EPSILON) {
		return rg_mat4_identity();
	}

	/* Column-vector convention: the offset that shifts the view volume onto the
	   origin is a translation, so it belongs in the last column like every other
	   translation in this file, not in the last row. */
	m.m[0][0] = 2.0f / width;
	m.m[1][1] = 2.0f / height;
	m.m[2][2] = 1.0f / depth;
	m.m[0][3] = -(right + left) / width;
	m.m[1][3] = -(top + bottom) / height;
	m.m[2][3] = z_near / depth;
	return m;
}

rg_mat4 rg_mat4_orthographic(float width, float height, float z_near, float z_far)
{
	float half_width = width * 0.5f;
	float half_height = height * 0.5f;

	return rg_mat4_orthographic_offcenter(-half_width, half_width, -half_height, half_height,
					      z_near, z_far);
}

rg_vec4 rg_mat4_transform_vec4(rg_mat4 m, rg_vec4 v)
{
	rg_vec4 out;

	out.x = m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z + m.m[0][3] * v.w;
	out.y = m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z + m.m[1][3] * v.w;
	out.z = m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z + m.m[2][3] * v.w;
	out.w = m.m[3][0] * v.x + m.m[3][1] * v.y + m.m[3][2] * v.z + m.m[3][3] * v.w;
	return out;
}

rg_vec3 rg_mat4_transform_point(rg_mat4 m, rg_vec3 p)
{
	rg_vec3 out;
	float w;

	out.x = m.m[0][0] * p.x + m.m[0][1] * p.y + m.m[0][2] * p.z + m.m[0][3];
	out.y = m.m[1][0] * p.x + m.m[1][1] * p.y + m.m[1][2] * p.z + m.m[1][3];
	out.z = m.m[2][0] * p.x + m.m[2][1] * p.y + m.m[2][2] * p.z + m.m[2][3];
	w = m.m[3][0] * p.x + m.m[3][1] * p.y + m.m[3][2] * p.z + m.m[3][3];

	if (rg_abs_f(w) > RG_EPSILON && rg_abs_f(w - 1.0f) > RG_EPSILON) {
		float inverse_w = 1.0f / w;
		out.x *= inverse_w;
		out.y *= inverse_w;
		out.z *= inverse_w;
	}

	return out;
}

rg_vec3 rg_mat4_transform_direction(rg_mat4 m, rg_vec3 d)
{
	rg_vec3 out;

	out.x = m.m[0][0] * d.x + m.m[0][1] * d.y + m.m[0][2] * d.z;
	out.y = m.m[1][0] * d.x + m.m[1][1] * d.y + m.m[1][2] * d.z;
	out.z = m.m[2][0] * d.x + m.m[2][1] * d.y + m.m[2][2] * d.z;
	return out;
}

void rg_mat4_basis(rg_mat4 m, rg_vec3 *right, rg_vec3 *up, rg_vec3 *forward)
{
	/* Local axes live in the columns under the column-vector convention. The
	   third one is negated so `forward` means -Z, the camera convention the
	   quaternion helpers use too. */
	if (right) {
		*right = rg_v3(m.m[0][0], m.m[1][0], m.m[2][0]);
	}
	if (up) {
		*up = rg_v3(m.m[0][1], m.m[1][1], m.m[2][1]);
	}
	if (forward) {
		*forward = rg_v3(-m.m[0][2], -m.m[1][2], -m.m[2][2]);
	}
}

rg_vec3 rg_mat4_translation(rg_mat4 m)
{
	return rg_v3(m.m[0][3], m.m[1][3], m.m[2][3]);
}

rg_mat4 rg_mat4_from_transform(rg_transform t)
{
	rg_mat4 rotation = rg_quat_to_mat4(t.rotation);
	rg_mat4 scale = rg_mat4_scale(t.scale);
	rg_mat4 m = rg_mat4_mul(rotation, scale);

	m.m[0][3] = t.position.x;
	m.m[1][3] = t.position.y;
	m.m[2][3] = t.position.z;
	return m;
}

rg_transform rg_mat4_to_transform(rg_mat4 m)
{
	rg_transform t;
	rg_vec3 right = rg_v3(m.m[0][0], m.m[1][0], m.m[2][0]);
	rg_vec3 up = rg_v3(m.m[0][1], m.m[1][1], m.m[2][1]);
	rg_vec3 back = rg_v3(m.m[0][2], m.m[1][2], m.m[2][2]);
	rg_mat4 normalised = rg_mat4_identity();

	t.position = rg_mat4_translation(m);
	t.scale = rg_v3(rg_v3_length(right), rg_v3_length(up), rg_v3_length(back));

	/* Sheared matrices have no transform equivalent; the rotation is taken from
	   the normalised basis, which is the closest rotation for the common case of
	   a translate/rotate/scale matrix. */
	if (t.scale.x > RG_EPSILON && t.scale.y > RG_EPSILON && t.scale.z > RG_EPSILON) {
		normalised.m[0][0] = right.x / t.scale.x;
		normalised.m[1][0] = right.y / t.scale.x;
		normalised.m[2][0] = right.z / t.scale.x;
		normalised.m[0][1] = up.x / t.scale.y;
		normalised.m[1][1] = up.y / t.scale.y;
		normalised.m[2][1] = up.z / t.scale.y;
		normalised.m[0][2] = back.x / t.scale.z;
		normalised.m[1][2] = back.y / t.scale.z;
		normalised.m[2][2] = back.z / t.scale.z;
		t.rotation = rg_quat_from_mat4(normalised);
	} else {
		t.rotation = rg_quat_identity();
	}

	return t;
}

/* --- quaternion --- */

rg_quat rg_quat_identity(void)
{
	rg_quat q = { 0.0f, 0.0f, 0.0f, 1.0f };
	return q;
}

rg_quat rg_quat_axis_angle(rg_vec3 axis, float radians)
{
	rg_vec3 n = rg_v3_normalize(axis);
	float half = radians * 0.5f;
	float sine = sinf(half);
	rg_quat q;

	if (rg_v3_length_sq(n) == 0.0f) {
		return rg_quat_identity();
	}

	q.x = n.x * sine;
	q.y = n.y * sine;
	q.z = n.z * sine;
	q.w = cosf(half);
	return q;
}

rg_quat rg_quat_yaw_pitch_roll(float yaw, float pitch, float roll)
{
	rg_quat qy = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), yaw);
	rg_quat qx = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), pitch);
	rg_quat qz = rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), roll);

	/* Applied yaw, then pitch about the yawed X, then roll about the twice-rotated
	   Z, which composes as R_yaw * R_pitch * R_roll. */
	return rg_quat_mul(rg_quat_mul(qy, qx), qz);
}

rg_quat rg_quat_mul(rg_quat a, rg_quat b)
{
	rg_quat q;

	q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
	q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
	q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
	q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
	return q;
}

rg_quat rg_quat_conjugate(rg_quat q)
{
	rg_quat r = { -q.x, -q.y, -q.z, q.w };
	return r;
}

rg_quat rg_quat_normalize(rg_quat q)
{
	float length = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	rg_quat r;

	if (!(length > RG_EPSILON) || !rg_isfinite_f(length)) {
		return rg_quat_identity();
	}

	r.x = q.x / length;
	r.y = q.y / length;
	r.z = q.z / length;
	r.w = q.w / length;
	return r;
}

float rg_quat_dot(rg_quat a, rg_quat b)
{
	return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

rg_quat rg_quat_slerp(rg_quat a, rg_quat b, float t)
{
	float cosine = rg_quat_dot(a, b);
	rg_quat end = b;
	float sine;
	float angle;
	float scale_a;
	float scale_b;
	rg_quat out;

	if (cosine < 0.0f) {
		/* Take the short way round. */
		cosine = -cosine;
		end = rg_quat_conjugate(b);
	}

	if (cosine > 0.9995f) {
		out.x = rg_lerp_f(a.x, end.x, t);
		out.y = rg_lerp_f(a.y, end.y, t);
		out.z = rg_lerp_f(a.z, end.z, t);
		out.w = rg_lerp_f(a.w, end.w, t);
		return rg_quat_normalize(out);
	}

	angle = acosf(rg_clamp_f(cosine, -1.0f, 1.0f));
	sine = sinf(angle);
	scale_a = sinf((1.0f - t) * angle) / sine;
	scale_b = sinf(t * angle) / sine;

	out.x = a.x * scale_a + end.x * scale_b;
	out.y = a.y * scale_a + end.y * scale_b;
	out.z = a.z * scale_a + end.z * scale_b;
	out.w = a.w * scale_a + end.w * scale_b;
	return rg_quat_normalize(out);
}

rg_quat rg_quat_from_to(rg_vec3 from, rg_vec3 to)
{
	rg_vec3 a = rg_v3_normalize(from);
	rg_vec3 b = rg_v3_normalize(to);
	float cosine = rg_v3_dot(a, b);
	rg_quat q;

	if (rg_v3_length_sq(a) == 0.0f || rg_v3_length_sq(b) == 0.0f) {
		return rg_quat_identity();
	}

	if (cosine < -0.999999f) {
		/* Opposite vectors: any perpendicular axis gives a valid half turn. */
		return rg_quat_axis_angle(rg_v3_orthogonal(a), RG_PI);
	}

	rg_vec3 axis = rg_v3_cross(a, b);
	q.x = axis.x;
	q.y = axis.y;
	q.z = axis.z;
	q.w = 1.0f + cosine;
	return rg_quat_normalize(q);
}

rg_vec3 rg_quat_rotate_vec3(rg_quat q, rg_vec3 v)
{
	/* v + 2w(u x v) + 2u x (u x v) with u = q.xyz, without building a matrix. */
	rg_vec3 u = rg_v3(q.x, q.y, q.z);
	rg_vec3 cross_uv = rg_v3_cross(u, v);
	rg_vec3 cross_uu_v = rg_v3_cross(u, cross_uv);
	rg_vec3 out;

	out.x = v.x + 2.0f * (q.w * cross_uv.x + cross_uu_v.x);
	out.y = v.y + 2.0f * (q.w * cross_uv.y + cross_uu_v.y);
	out.z = v.z + 2.0f * (q.w * cross_uv.z + cross_uu_v.z);
	return out;
}

rg_mat4 rg_quat_to_mat4(rg_quat q)
{
	rg_quat n = rg_quat_normalize(q);
	float xx = n.x * n.x;
	float yy = n.y * n.y;
	float zz = n.z * n.z;
	float xy = n.x * n.y;
	float xz = n.x * n.z;
	float yz = n.y * n.z;
	float wx = n.w * n.x;
	float wy = n.w * n.y;
	float wz = n.w * n.z;
	rg_mat4 m = rg_mat4_identity();

	m.m[0][0] = 1.0f - 2.0f * (yy + zz);
	m.m[0][1] = 2.0f * (xy - wz);
	m.m[0][2] = 2.0f * (xz + wy);

	m.m[1][0] = 2.0f * (xy + wz);
	m.m[1][1] = 1.0f - 2.0f * (xx + zz);
	m.m[1][2] = 2.0f * (yz - wx);

	m.m[2][0] = 2.0f * (xz - wy);
	m.m[2][1] = 2.0f * (yz + wx);
	m.m[2][2] = 1.0f - 2.0f * (xx + yy);

	return m;
}

rg_mat4 rg_quat_to_mat3(rg_quat q)
{
	return rg_quat_to_mat4(q);
}

rg_quat rg_quat_from_mat4(rg_mat4 m)
{
	float trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
	rg_quat q;

	if (trace > 0.0f) {
		float s = sqrtf(trace + 1.0f) * 2.0f;
		q.w = 0.25f * s;
		q.x = (m.m[2][1] - m.m[1][2]) / s;
		q.y = (m.m[0][2] - m.m[2][0]) / s;
		q.z = (m.m[1][0] - m.m[0][1]) / s;
	} else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
		float s = sqrtf(1.0f + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0f;
		q.w = (m.m[2][1] - m.m[1][2]) / s;
		q.x = 0.25f * s;
		q.y = (m.m[0][1] + m.m[1][0]) / s;
		q.z = (m.m[0][2] + m.m[2][0]) / s;
	} else if (m.m[1][1] > m.m[2][2]) {
		float s = sqrtf(1.0f + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0f;
		q.w = (m.m[0][2] - m.m[2][0]) / s;
		q.x = (m.m[0][1] + m.m[1][0]) / s;
		q.y = 0.25f * s;
		q.z = (m.m[1][2] + m.m[2][1]) / s;
	} else {
		float s = sqrtf(1.0f + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0f;
		q.w = (m.m[1][0] - m.m[0][1]) / s;
		q.x = (m.m[0][2] + m.m[2][0]) / s;
		q.y = (m.m[1][2] + m.m[2][1]) / s;
		q.z = 0.25f * s;
	}

	if (!rg_isfinite_f(q.x) || !rg_isfinite_f(q.y) || !rg_isfinite_f(q.z) ||
	    !rg_isfinite_f(q.w)) {
		return rg_quat_identity();
	}

	return rg_quat_normalize(q);
}

void rg_quat_basis(rg_quat q, rg_vec3 *right, rg_vec3 *up, rg_vec3 *forward)
{
	if (right) {
		*right = rg_quat_rotate_vec3(q, rg_v3(1.0f, 0.0f, 0.0f));
	}
	if (up) {
		*up = rg_quat_rotate_vec3(q, rg_v3(0.0f, 1.0f, 0.0f));
	}
	if (forward) {
		*forward = rg_quat_rotate_vec3(q, rg_v3(0.0f, 0.0f, -1.0f));
	}
}

rg_vec3 rg_quat_forward(rg_quat q)
{
	return rg_quat_rotate_vec3(q, rg_v3(0.0f, 0.0f, -1.0f));
}

rg_vec3 rg_quat_right(rg_quat q)
{
	return rg_quat_rotate_vec3(q, rg_v3(1.0f, 0.0f, 0.0f));
}

rg_vec3 rg_quat_up(rg_quat q)
{
	return rg_quat_rotate_vec3(q, rg_v3(0.0f, 1.0f, 0.0f));
}

/* --- transform --- */

rg_transform rg_transform_identity(void)
{
	rg_transform t;

	t.position = rg_v3(0.0f, 0.0f, 0.0f);
	t.rotation = rg_quat_identity();
	t.scale = rg_v3_splat(1.0f);
	return t;
}

rg_transform rg_transform_at(rg_vec3 position)
{
	rg_transform t = rg_transform_identity();

	t.position = position;
	return t;
}

rg_mat4 rg_transform_matrix(rg_transform t)
{
	return rg_mat4_from_transform(t);
}

rg_vec3 rg_transform_point(rg_transform t, rg_vec3 p)
{
	return rg_v3_add(t.position, rg_quat_rotate_vec3(t.rotation, rg_v3_mul(t.scale, p)));
}

rg_vec3 rg_transform_direction(rg_transform t, rg_vec3 d)
{
	return rg_quat_rotate_vec3(t.rotation, rg_v3_mul(t.scale, d));
}

rg_transform rg_transform_mul(rg_transform parent, rg_transform child)
{
	rg_transform out;

	out.position = rg_transform_point(parent, child.position);
	out.rotation = rg_quat_normalize(rg_quat_mul(parent.rotation, child.rotation));
	out.scale = rg_v3_mul(parent.scale, child.scale);
	return out;
}

rg_transform rg_transform_lerp(rg_transform a, rg_transform b, float t)
{
	rg_transform out;

	out.position = rg_v3_lerp(a.position, b.position, t);
	out.rotation = rg_quat_slerp(a.rotation, b.rotation, t);
	out.scale = rg_v3_lerp(a.scale, b.scale, t);
	return out;
}

/* --- geometry helpers --- */

rg_aabb rg_aabb_from_center_half(rg_vec3 center, rg_vec3 half_extents)
{
	rg_aabb box;

	box.min = rg_v3_sub(center, half_extents);
	box.max = rg_v3_add(center, half_extents);
	return box;
}

rg_aabb rg_aabb_empty(void)
{
	rg_aabb box;

	box.min = rg_v3_splat(FLT_MAX);
	box.max = rg_v3_splat(-FLT_MAX);
	return box;
}

rg_aabb rg_aabb_expand_point(rg_aabb box, rg_vec3 p)
{
	box.min = rg_v3_min(box.min, p);
	box.max = rg_v3_max(box.max, p);
	return box;
}

rg_aabb rg_aabb_union(rg_aabb a, rg_aabb b)
{
	rg_aabb box;

	box.min = rg_v3_min(a.min, b.min);
	box.max = rg_v3_max(a.max, b.max);
	return box;
}

rg_aabb rg_aabb_grow(rg_aabb box, float amount)
{
	rg_vec3 growth = rg_v3_splat(amount);

	box.min = rg_v3_sub(box.min, growth);
	box.max = rg_v3_add(box.max, growth);
	return box;
}

bool rg_aabb_overlaps(rg_aabb a, rg_aabb b)
{
	return a.min.x <= b.max.x && a.max.x >= b.min.x && a.min.y <= b.max.y &&
	       a.max.y >= b.min.y && a.min.z <= b.max.z && a.max.z >= b.min.z;
}

bool rg_aabb_contains_point(rg_aabb box, rg_vec3 p)
{
	return p.x >= box.min.x && p.x <= box.max.x && p.y >= box.min.y && p.y <= box.max.y &&
	       p.z >= box.min.z && p.z <= box.max.z;
}

rg_vec3 rg_aabb_center(rg_aabb box)
{
	return rg_v3_scale(rg_v3_add(box.min, box.max), 0.5f);
}

rg_vec3 rg_aabb_extents(rg_aabb box)
{
	return rg_v3_scale(rg_v3_sub(box.max, box.min), 0.5f);
}

float rg_aabb_radius(rg_aabb box)
{
	return rg_v3_length(rg_aabb_extents(box));
}

rg_aabb rg_aabb_transform(rg_aabb box, rg_mat4 m)
{
	rg_aabb out = rg_aabb_empty();
	int corner;

	for (corner = 0; corner < 8; corner++) {
		rg_vec3 p;

		p.x = (corner & 1) ? box.max.x : box.min.x;
		p.y = (corner & 2) ? box.max.y : box.min.y;
		p.z = (corner & 4) ? box.max.z : box.min.z;
		out = rg_aabb_expand_point(out, rg_mat4_transform_point(m, p));
	}

	return out;
}

/* Returns false when the ray misses or the hit is outside [0, max_distance]. */
static bool rg_aabb_slab(rg_aabb box, rg_ray ray, float max_distance, float *out_tmin,
			 float *out_tmax)
{
	float tmin = 0.0f;
	float tmax = max_distance;
	int axis;

	for (axis = 0; axis < 3; axis++) {
		float origin = axis == 0 ? ray.origin.x : (axis == 1 ? ray.origin.y : ray.origin.z);
		float direction = axis == 0 ? ray.direction.x
					    : (axis == 1 ? ray.direction.y : ray.direction.z);
		float lower = axis == 0 ? box.min.x : (axis == 1 ? box.min.y : box.min.z);
		float upper = axis == 0 ? box.max.x : (axis == 1 ? box.max.y : box.max.z);

		if (rg_abs_f(direction) <= RG_EPSILON) {
			if (origin < lower || origin > upper) {
				return false;
			}
			continue;
		}

		{
			float inverse = 1.0f / direction;
			float t1 = (lower - origin) * inverse;
			float t2 = (upper - origin) * inverse;

			if (t1 > t2) {
				float swap = t1;
				t1 = t2;
				t2 = swap;
			}
			if (t1 > tmin) {
				tmin = t1;
			}
			if (t2 < tmax) {
				tmax = t2;
			}
			if (tmin > tmax) {
				return false;
			}
		}
	}

	if (out_tmin) {
		*out_tmin = tmin;
	}
	if (out_tmax) {
		*out_tmax = tmax;
	}
	return true;
}

bool rg_aabb_ray(rg_aabb box, rg_ray ray, float max_distance, float *out_t)
{
	float tmin;

	if (!rg_aabb_slab(box, ray, max_distance, &tmin, NULL)) {
		return false;
	}

	if (out_t) {
		*out_t = tmin;
	}
	return true;
}

bool rg_aabb_ray_inside(rg_aabb box, rg_ray ray, float max_distance, float *out_t)
{
	/* Same slab test, but reports where the ray leaves the box: the shape of the
	   query feeding shadow-march and containment checks, which start inside. */
	float tmax;

	if (!rg_aabb_slab(box, ray, max_distance, NULL, &tmax)) {
		return false;
	}

	if (out_t) {
		*out_t = tmax;
	}
	return true;
}

rg_sphere rg_sphere_at(rg_vec3 center, float radius)
{
	rg_sphere s;

	s.center = center;
	s.radius = radius;
	return s;
}

bool rg_sphere_overlaps_sphere(rg_sphere a, rg_sphere b)
{
	float reach = a.radius + b.radius;

	return rg_v3_length_sq(rg_v3_sub(a.center, b.center)) <= reach * reach;
}

bool rg_sphere_ray(rg_sphere sphere, rg_ray ray, float max_distance, float *out_t)
{
	rg_vec3 to_center = rg_v3_sub(ray.origin, sphere.center);
	float a = rg_v3_length_sq(ray.direction);
	float b = 2.0f * rg_v3_dot(to_center, ray.direction);
	float c = rg_v3_length_sq(to_center) - sphere.radius * sphere.radius;
	float discriminant;
	float root;
	float t;

	if (!(a > RG_EPSILON)) {
		/* A ray with no direction only hits when its origin is inside. */
		if (c <= 0.0f) {
			if (out_t) {
				*out_t = 0.0f;
			}
			return true;
		}
		return false;
	}

	discriminant = b * b - 4.0f * a * c;
	if (discriminant < 0.0f) {
		return false;
	}

	root = sqrtf(discriminant);
	t = (-b - root) / (2.0f * a);
	if (t < 0.0f) {
		/* Origin inside the sphere: the near root is behind, so hit at once. */
		t = (-b + root) / (2.0f * a);
		if (t < 0.0f) {
			return false;
		}
		t = 0.0f;
	}

	if (t > max_distance) {
		return false;
	}

	if (out_t) {
		*out_t = t;
	}
	return true;
}

rg_capsule rg_capsule_make(rg_vec3 a, rg_vec3 b, float radius)
{
	rg_capsule capsule;

	capsule.a = a;
	capsule.b = b;
	capsule.radius = radius;
	return capsule;
}

rg_vec3 rg_capsule_center(rg_capsule capsule)
{
	return rg_v3_scale(rg_v3_add(capsule.a, capsule.b), 0.5f);
}

rg_vec3 rg_capsule_closest_point(rg_capsule capsule, rg_vec3 p, float *out_distance)
{
	rg_vec3 axis = rg_v3_sub(capsule.b, capsule.a);
	float length_sq = rg_v3_length_sq(axis);
	float t = 0.0f;
	rg_vec3 closest;

	if (length_sq > RG_EPSILON) {
		t = rg_clamp01(rg_v3_dot(rg_v3_sub(p, capsule.a), axis) / length_sq);
	}

	closest = rg_v3_add(capsule.a, rg_v3_scale(axis, t));
	if (out_distance) {
		*out_distance = rg_v3_distance(p, closest);
	}
	return closest;
}

bool rg_capsule_overlaps_sphere(rg_capsule capsule, rg_sphere sphere)
{
	float distance;

	rg_capsule_closest_point(capsule, sphere.center, &distance);
	return distance <= capsule.radius + sphere.radius;
}

bool rg_capsule_sphere_contact(rg_capsule capsule, rg_sphere sphere, rg_vec3 *out_normal,
			       float *out_depth)
{
	float distance;
	rg_vec3 closest = rg_capsule_closest_point(capsule, sphere.center, &distance);
	float reach = capsule.radius + sphere.radius;
	float penetration;

	if (distance > reach) {
		return false;
	}

	if (distance > RG_EPSILON) {
		/* Normal points from the capsule towards the sphere: the direction the
		   sphere must travel to separate. */
		if (out_normal) {
			*out_normal = rg_v3_scale(rg_v3_sub(sphere.center, closest), 1.0f / distance);
		}
		penetration = reach - distance;
	} else {
		/* Coincident centres: push along the capsule axis (or +Y when degenerate),
		   the only direction guaranteed not to be zero. */
		rg_vec3 axis = rg_v3_normalize(rg_v3_sub(capsule.b, capsule.a));

		if (rg_v3_length_sq(axis) == 0.0f) {
			axis = rg_v3(0.0f, 1.0f, 0.0f);
		}
		if (out_normal) {
			*out_normal = axis;
		}
		penetration = reach;
	}

	if (out_depth) {
		*out_depth = penetration;
	}
	return true;
}

rg_plane rg_plane_from_point_normal(rg_vec3 point, rg_vec3 normal)
{
	rg_plane plane;

	plane.normal = rg_v3_normalize(normal);
	plane.d = -rg_v3_dot(plane.normal, point);
	return plane;
}

rg_plane rg_plane_normalize(rg_plane plane)
{
	float length = rg_v3_length(plane.normal);
	rg_plane out;

	if (!(length > RG_EPSILON)) {
		out.normal = rg_v3(0.0f, 0.0f, 0.0f);
		out.d = 0.0f;
		return out;
	}

	out.normal = rg_v3_scale(plane.normal, 1.0f / length);
	out.d = plane.d / length;
	return out;
}

float rg_plane_distance(rg_plane plane, rg_vec3 p)
{
	return rg_v3_dot(plane.normal, p) + plane.d;
}

bool rg_plane_ray(rg_plane plane, rg_ray ray, float max_distance, float *out_t)
{
	float denominator = rg_v3_dot(plane.normal, ray.direction);
	float t;

	if (rg_abs_f(denominator) <= RG_EPSILON) {
		return false;
	}

	t = -rg_plane_distance(plane, ray.origin) / denominator;
	if (t < 0.0f || t > max_distance) {
		return false;
	}

	if (out_t) {
		*out_t = t;
	}
	return true;
}

/* One frustum plane from a signed sum of two matrix rows, normalised so the
   plane distance is a real world-space distance. */
static rg_plane rg_frustum_plane(const float *row_a, float scale_a, const float *row_b,
				 float scale_b)
{
	rg_plane plane;
	float length;

	plane.normal = rg_v3(row_a[0] * scale_a + row_b[0] * scale_b,
			     row_a[1] * scale_a + row_b[1] * scale_b,
			     row_a[2] * scale_a + row_b[2] * scale_b);
	plane.d = row_a[3] * scale_a + row_b[3] * scale_b;

	length = rg_v3_length(plane.normal);
	if (!(length > RG_EPSILON)) {
		plane.normal = rg_v3(0.0f, 0.0f, 0.0f);
		plane.d = 0.0f;
		return plane;
	}

	plane.normal = rg_v3_scale(plane.normal, 1.0f / length);
	plane.d /= length;
	return plane;
}

rg_frustum rg_frustum_from_matrix(rg_mat4 view_projection)
{
	/* A clip-space point is inside when -w <= x <= w, -w <= y <= w and
	   0 <= z <= w. Each inequality is a sum of matrix rows because the clip
	   coordinates are the rows dotted with the world position, and the w that
	   scales them is the fourth row. */
	const float *r0 = view_projection.m[0];
	const float *r1 = view_projection.m[1];
	const float *r2 = view_projection.m[2];
	const float *r3 = view_projection.m[3];
	rg_frustum frustum;

	frustum.planes[0] = rg_frustum_plane(r3, 1.0f, r0, 1.0f);  /* left */
	frustum.planes[1] = rg_frustum_plane(r3, 1.0f, r0, -1.0f); /* right */
	frustum.planes[2] = rg_frustum_plane(r3, 1.0f, r1, 1.0f);  /* bottom */
	frustum.planes[3] = rg_frustum_plane(r3, 1.0f, r1, -1.0f); /* top */
	frustum.planes[4] = rg_frustum_plane(r2, 1.0f, r2, 0.0f);  /* near */
	frustum.planes[5] = rg_frustum_plane(r3, 1.0f, r2, -1.0f); /* far */
	return frustum;
}

bool rg_frustum_contains_sphere(rg_frustum frustum, rg_sphere sphere)
{
	int plane;

	for (plane = 0; plane < 6; plane++) {
		if (rg_plane_distance(frustum.planes[plane], sphere.center) < -sphere.radius) {
			return false;
		}
	}
	return true;
}

bool rg_frustum_contains_aabb(rg_frustum frustum, rg_aabb box)
{
	int plane;

	for (plane = 0; plane < 6; plane++) {
		rg_plane p = frustum.planes[plane];
		/* The box's farthest point along the plane normal decides it: if even
		   that corner is outside, the whole box is. */
		rg_vec3 positive;
		float distance;

		positive.x = p.normal.x >= 0.0f ? box.max.x : box.min.x;
		positive.y = p.normal.y >= 0.0f ? box.max.y : box.min.y;
		positive.z = p.normal.z >= 0.0f ? box.max.z : box.min.z;
		distance = rg_plane_distance(p, positive);
		if (distance < 0.0f) {
			return false;
		}
	}
	return true;
}

bool rg_ray_triangle(rg_ray ray, rg_vec3 v0, rg_vec3 v1, rg_vec3 v2, float max_distance,
		     float *out_t, float *out_u, float *out_v)
{
	rg_vec3 edge1 = rg_v3_sub(v1, v0);
	rg_vec3 edge2 = rg_v3_sub(v2, v0);
	rg_vec3 h = rg_v3_cross(ray.direction, edge2);
	float a = rg_v3_dot(edge1, h);
	rg_vec3 s;
	float f;
	float u;
	rg_vec3 q;
	float t;
	float v;

	if (rg_abs_f(a) <= RG_EPSILON) {
		return false;
	}

	f = 1.0f / a;
	s = rg_v3_sub(ray.origin, v0);
	u = f * rg_v3_dot(s, h);
	if (u < 0.0f || u > 1.0f) {
		return false;
	}

	q = rg_v3_cross(s, edge1);
	v = f * rg_v3_dot(ray.direction, q);
	if (v < 0.0f || u + v > 1.0f) {
		return false;
	}

	t = f * rg_v3_dot(edge2, q);
	if (t < 0.0f || t > max_distance) {
		return false;
	}

	if (out_t) {
		*out_t = t;
	}
	if (out_u) {
		*out_u = u;
	}
	if (out_v) {
		*out_v = v;
	}
	return true;
}

void rg_closest_segment_segment(rg_vec3 p1, rg_vec3 q1, rg_vec3 p2, rg_vec3 q2, float *out_s,
				float *out_t)
{
	rg_vec3 d1 = rg_v3_sub(q1, p1);
	rg_vec3 d2 = rg_v3_sub(q2, p2);
	rg_vec3 r = rg_v3_sub(p1, p2);
	float a = rg_v3_dot(d1, d1);
	float e = rg_v3_dot(d2, d2);
	float f = rg_v3_dot(d2, r);
	float s;
	float t;

	if (a <= RG_EPSILON && e <= RG_EPSILON) {
		/* Both segments are points. */
		s = 0.0f;
		t = 0.0f;
	} else if (a <= RG_EPSILON) {
		s = 0.0f;
		t = rg_clamp01(f / e);
	} else {
		float c = rg_v3_dot(d1, r);

		if (e <= RG_EPSILON) {
			t = 0.0f;
			s = rg_clamp01(-c / a);
		} else {
			float b = rg_v3_dot(d1, d2);
			float denominator = a * e - b * b;

			s = denominator > RG_EPSILON ? rg_clamp01((b * f - c * e) / denominator) : 0.0f;
			t = (b * s + f) / e;

			if (t < 0.0f) {
				t = 0.0f;
				s = rg_clamp01(-c / a);
			} else if (t > 1.0f) {
				t = 1.0f;
				s = rg_clamp01((b - c) / a);
			}
		}
	}

	if (out_s) {
		*out_s = s;
	}
	if (out_t) {
		*out_t = t;
	}
}

int rg_v3_dominant_axis(rg_vec3 v)
{
	float ax = rg_abs_f(v.x);
	float ay = rg_abs_f(v.y);
	float az = rg_abs_f(v.z);

	if (ax >= ay && ax >= az) {
		return 0;
	}
	if (ay >= az) {
		return 1;
	}
	return 2;
}
