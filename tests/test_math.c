#include "harness.h"

#include <math.h>

#include "tests.h"

#include "rg_math.h"

#define RG_NEAR(a, b) RG_CHECK(fabsf((a) - (b)) < 1e-4f)
#define RG_NEAR_V3(v, want_x, want_y, want_z)                                                                     \
	do {                                                                                       \
		rg_vec3 near_v = (v);                                                              \
		RG_NEAR(near_v.x, want_x);                                                              \
		RG_NEAR(near_v.y, want_y);                                                              \
		RG_NEAR(near_v.z, want_z);                                                              \
	} while (0)

static int near_mat(rg_mat4 a, rg_mat4 b)
{
	int row;
	int col;

	for (row = 0; row < 4; row++) {
		for (col = 0; col < 4; col++) {
			if (fabsf(a.m[row][col] - b.m[row][col]) > 1e-4f) {
				return 0;
			}
		}
	}
	return 1;
}

RG_TEST(test_math_vec_ops)
{
	rg_vec3 a = rg_v3(1.0f, 2.0f, 3.0f);
	rg_vec3 b = rg_v3(4.0f, 5.0f, 6.0f);
	rg_vec3 z = rg_v3(0.0f, 0.0f, 0.0f);

	RG_NEAR_V3(rg_v3_add(a, b), 5.0f, 7.0f, 9.0f);
	RG_NEAR_V3(rg_v3_sub(b, a), 3.0f, 3.0f, 3.0f);
	RG_NEAR(rg_v3_dot(a, b), 32.0f);
	RG_NEAR_V3(rg_v3_cross(rg_v3(1.0f, 0.0f, 0.0f), rg_v3(0.0f, 1.0f, 0.0f)), 0.0f, 0.0f, 1.0f);
	RG_NEAR(rg_v3_length(rg_v3(3.0f, 4.0f, 0.0f)), 5.0f);
	RG_NEAR(rg_v3_length_sq(rg_v3(1.0f, 2.0f, 2.0f)), 9.0f);
	RG_NEAR(rg_v3_distance(a, b), sqrtf(27.0f));
	RG_NEAR_V3(rg_v3_normalize(rg_v3(0.0f, 0.0f, 5.0f)), 0.0f, 0.0f, 1.0f);
	/* Degenerate input must not produce NaN: a zero vector stays zero. */
	RG_NEAR_V3(rg_v3_normalize(z), 0.0f, 0.0f, 0.0f);
	RG_CHECK(rg_isfinite_f(rg_v3_normalize(z).x));
	RG_NEAR_V3(rg_v3_lerp(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(10.0f, 20.0f, 30.0f), 0.25f), 2.5f,
		   5.0f, 7.5f);
	RG_NEAR_V3(rg_v3_min(a, b), 1.0f, 2.0f, 3.0f);
	RG_NEAR_V3(rg_v3_max(a, b), 4.0f, 5.0f, 6.0f);
	RG_NEAR_V3(rg_v3_abs(rg_v3(-1.0f, -2.0f, 3.0f)), 1.0f, 2.0f, 3.0f);

	/* Reflect a downward vector off a floor plane. */
	RG_NEAR_V3(rg_v3_reflect(rg_v3(1.0f, -1.0f, 0.0f), rg_v3(0.0f, 1.0f, 0.0f)), 1.0f, 1.0f,
		   0.0f);

	/* Projection onto a zero vector is zero, not NaN. */
	RG_NEAR_V3(rg_v3_project_on(a, z), 0.0f, 0.0f, 0.0f);
	RG_NEAR_V3(rg_v3_project_on(rg_v3(2.0f, 3.0f, 0.0f), rg_v3(1.0f, 0.0f, 0.0f)), 2.0f, 0.0f,
		   0.0f);

	/* Orthogonal must be unit length and perpendicular for every axis case. */
	{
		rg_vec3 axes[4] = { rg_v3(1.0f, 0.0f, 0.0f), rg_v3(0.0f, 1.0f, 0.0f),
				    rg_v3(0.0f, 0.0f, 1.0f), rg_v3(0.3f, -0.7f, 0.2f) };
		int index;

		for (index = 0; index < 4; index++) {
			rg_vec3 axis = axes[index];
			rg_vec3 ortho = rg_v3_orthogonal(axis);

			RG_NEAR(rg_v3_length(ortho), 1.0f);
			RG_NEAR(rg_v3_dot(rg_v3_normalize(axis), ortho), 0.0f);
		}
	}

	RG_NEAR(rg_v3_dot(rg_v3(1.0f, 0.0f, 0.0f), rg_v3(-1.0f, 0.0f, 0.0f)), -1.0f);

	RG_NEAR(rg_v2_dot(rg_v2(1.0f, 2.0f), rg_v2(3.0f, 4.0f)), 11.0f);
	RG_NEAR(rg_v2_length(rg_v2(3.0f, 4.0f)), 5.0f);
	RG_NEAR(rg_v2_normalize(rg_v2(0.0f, 0.0f)).x, 0.0f);
	RG_NEAR(rg_v2_lerp(rg_v2(0.0f, 0.0f), rg_v2(4.0f, 8.0f), 0.5f).y, 4.0f);

	RG_NEAR(rg_clamp_f(5.0f, 0.0f, 1.0f), 1.0f);
	RG_NEAR(rg_clamp01(-2.0f), 0.0f);
	RG_NEAR(rg_lerp_f(10.0f, 20.0f, 0.5f), 15.0f);
	RG_NEAR(rg_smoothstep_f(0.0f, 1.0f, 0.5f), 0.5f);
	RG_NEAR(rg_smoothstep_f(0.0f, 1.0f, -1.0f), 0.0f);
	/* A zero-width edge must not divide by zero. */
	RG_NEAR(rg_smoothstep_f(1.0f, 1.0f, 0.0f), 0.0f);
	RG_NEAR(rg_move_toward(0.0f, 1.0f, 0.25f), 0.25f);
	RG_NEAR(rg_move_toward(0.0f, 1.0f, 2.0f), 1.0f);
	RG_NEAR(rg_sign_f(-3.0f), -1.0f);
	RG_CHECK(rg_isfinite_f(1.0f));
	RG_CHECK(!rg_isfinite_f(NAN));
	RG_CHECK_INT(rg_v3_dominant_axis(rg_v3(0.1f, -5.0f, 0.2f)), 1);
}

RG_TEST(test_math_mat4_basics)
{
	rg_mat4 identity = rg_mat4_identity();
	rg_mat4 translation = rg_mat4_translate(rg_v3(1.0f, 2.0f, 3.0f));
	rg_mat4 scale = rg_mat4_scale(rg_v3(2.0f, 2.0f, 2.0f));
	rg_mat4 combined = rg_mat4_mul(translation, scale);
	bool invertible = false;

	RG_CHECK(near_mat(rg_mat4_mul(identity, translation), translation));
	RG_CHECK(near_mat(rg_mat4_mul(translation, identity), translation));
	RG_NEAR_V3(rg_mat4_transform_point(combined, rg_v3(1.0f, 0.0f, 0.0f)), 3.0f, 2.0f, 3.0f);
	/* Directions ignore translation. */
	RG_NEAR_V3(rg_mat4_transform_direction(combined, rg_v3(1.0f, 0.0f, 0.0f)), 2.0f, 0.0f, 0.0f);
	RG_NEAR_V3(rg_mat4_translation(combined), 1.0f, 2.0f, 3.0f);

	{
		rg_mat4 rotation = rg_mat4_rotate_y(RG_HALF_PI);
		rg_mat4 transposed = rg_mat4_transpose(rotation);
		rg_vec4 point = rg_v4(1.0f, 0.0f, 0.0f, 1.0f);
		rg_vec4 transformed = rg_mat4_transform_vec4(rotation, point);

		/* Right-handed yaw about +Y turns +X towards -Z. */
		RG_NEAR(transformed.x, 0.0f);
		RG_NEAR(transformed.z, -1.0f);
		/* Rotation matrices are orthonormal, so the transpose is the inverse. */
		RG_CHECK(near_mat(rg_mat4_mul(rotation, transposed), identity));
	}

	{
		rg_mat4 complex = rg_mat4_mul(combined, rg_mat4_rotate_axis(rg_v3(1.0f, 2.0f, 3.0f), 0.7f));
		rg_mat4 inverse = rg_mat4_inverse(complex, &invertible);
		rg_vec3 point = rg_v3(4.0f, -2.0f, 0.5f);
		rg_vec3 round_trip = rg_mat4_transform_point(inverse,
							     rg_mat4_transform_point(complex, point));

		RG_CHECK(invertible);
		RG_NEAR_V3(round_trip, 4.0f, -2.0f, 0.5f);
	}

	{
		rg_mat4 singular = rg_mat4_zero();
		rg_mat4 inverse = rg_mat4_inverse(singular, &invertible);

		RG_CHECK(!invertible);
		RG_CHECK(near_mat(inverse, identity));
	}

	{
		rg_transform t = rg_transform_identity();
		rg_mat4 matrix;
		rg_transform back;

		t.position = rg_v3(3.0f, -1.0f, 2.0f);
		t.rotation = rg_quat_yaw_pitch_roll(0.6f, 0.2f, -0.1f);
		t.scale = rg_v3(2.0f, 3.0f, 0.5f);

		matrix = rg_mat4_from_transform(t);
		RG_CHECK(near_mat(matrix, rg_transform_matrix(t)));

		back = rg_mat4_to_transform(matrix);
		RG_NEAR(back.position.x, 3.0f);
		RG_NEAR(back.position.y, -1.0f);
		RG_NEAR(back.scale.x, 2.0f);
		RG_NEAR(back.scale.y, 3.0f);
		RG_NEAR(back.scale.z, 0.5f);

		{
			rg_vec3 probe = rg_v3(0.3f, -0.4f, 1.1f);
			rg_vec3 expected = rg_quat_rotate_vec3(t.rotation, probe);
			rg_vec3 actual = rg_quat_rotate_vec3(back.rotation, probe);

			RG_NEAR_V3(actual, expected.x, expected.y, expected.z);
		}

		RG_NEAR_V3(rg_transform_point(t, rg_v3(0.0f, 0.0f, 0.0f)), 3.0f, -1.0f, 2.0f);
	}

	{
		/* Parent transform applied to a child transform composes position through
		   the parent's rotation and scale. */
		rg_transform parent = rg_transform_at(rg_v3(10.0f, 0.0f, 0.0f));
		rg_transform child = rg_transform_at(rg_v3(0.0f, 1.0f, 0.0f));
		rg_transform composed;

		parent.rotation = rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), RG_HALF_PI);
		composed = rg_transform_mul(parent, child);
		/* The parent's +90 degree roll turns the child's +Y offset into -X. */
		RG_NEAR_V3(composed.position, 9.0f, 0.0f, 0.0f);
	}
}

RG_TEST(test_math_quat_roundtrip)
{
	rg_quat yaw = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), RG_HALF_PI);
	rg_quat pitch = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), RG_HALF_PI);
	rg_vec3 forward = rg_v3(0.0f, 0.0f, -1.0f);
	rg_vec3 up = rg_v3(0.0f, 1.0f, 0.0f);

	/* Right-handed rotation of -Z about +Y by 90 degrees lands on -X. */
	RG_NEAR_V3(rg_quat_rotate_vec3(yaw, forward), -1.0f, 0.0f, 0.0f);
	RG_NEAR_V3(rg_quat_forward(yaw), -1.0f, 0.0f, 0.0f);
	RG_NEAR_V3(rg_quat_right(yaw), 0.0f, 0.0f, -1.0f);
	RG_NEAR_V3(rg_quat_up(yaw), 0.0f, 1.0f, 0.0f);

	/* mul(a, b) means "apply b then a", matching matrix multiplication. */
	{
		rg_vec3 v = rg_v3(0.3f, 1.0f, -0.7f);
		rg_vec3 composed = rg_quat_rotate_vec3(rg_quat_mul(yaw, pitch), v);
		rg_vec3 stepwise = rg_quat_rotate_vec3(yaw, rg_quat_rotate_vec3(pitch, v));

		RG_NEAR_V3(composed, stepwise.x, stepwise.y, stepwise.z);
		RG_CHECK(near_mat(rg_quat_to_mat4(rg_quat_mul(yaw, pitch)),
				  rg_mat4_mul(rg_quat_to_mat4(yaw), rg_quat_to_mat4(pitch))));
	}

	/* Quaternion, matrix and vector rotation all agree. */
	{
		rg_quat q = rg_quat_yaw_pitch_roll(0.9f, -0.4f, 0.25f);
		rg_mat4 m = rg_quat_to_mat4(q);
		rg_vec3 v = rg_v3(0.5f, 2.0f, -1.5f);
		rg_vec3 by_quat = rg_quat_rotate_vec3(q, v);
		rg_vec3 by_matrix = rg_mat4_transform_direction(m, v);

		RG_NEAR_V3(by_matrix, by_quat.x, by_quat.y, by_quat.z);
	}

	/* Matrix -> quaternion -> matrix survives a round trip. */
	{
		rg_quat q = rg_quat_yaw_pitch_roll(-2.1f, 0.3f, 1.2f);
		rg_mat4 m = rg_quat_to_mat4(q);
		rg_quat back = rg_quat_from_mat4(m);

		RG_CHECK(near_mat(rg_quat_to_mat4(back), m));
		RG_NEAR(fabsf(rg_quat_dot(q, back)), 1.0f);
	}

	/* Basis helpers and mat4_basis describe the same axes. */
	{
		rg_quat q = rg_quat_axis_angle(rg_v3(0.3f, 1.0f, 0.2f), 0.8f);
		rg_vec3 right;
		rg_vec3 up_axis;
		rg_vec3 forward_axis;
		rg_vec3 mat_right;
		rg_vec3 mat_up;
		rg_vec3 mat_forward;

		rg_quat_basis(q, &right, &up_axis, &forward_axis);
		rg_mat4_basis(rg_quat_to_mat4(q), &mat_right, &mat_up, &mat_forward);

		RG_NEAR_V3(mat_right, right.x, right.y, right.z);
		RG_NEAR_V3(mat_up, up_axis.x, up_axis.y, up_axis.z);
		RG_NEAR_V3(mat_forward, forward_axis.x, forward_axis.y, forward_axis.z);
	}

	/* Slerp stays on the unit sphere and reaches both ends. */
	{
		rg_quat a = rg_quat_identity();
		rg_quat b = rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), RG_PI * 0.75f);
		rg_quat mid = rg_quat_slerp(a, b, 0.5f);
		rg_vec3 probe = rg_v3(0.0f, 0.0f, -1.0f);
		rg_vec3 expected =
			rg_quat_rotate_vec3(rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f),
							       RG_PI * 0.375f),
					    probe);
		rg_vec3 actual = rg_quat_rotate_vec3(mid, probe);

		RG_NEAR(sqrtf(rg_quat_dot(mid, mid)), 1.0f);
		RG_NEAR_V3(actual, expected.x, expected.y, expected.z);
		RG_CHECK(near_mat(rg_quat_to_mat4(rg_quat_slerp(a, b, 1.0f)), rg_quat_to_mat4(b)));
	}

	/* from_to maps one direction onto another, including the antiparallel case. */
	{
		rg_quat q = rg_quat_from_to(rg_v3(0.0f, 1.0f, 0.0f), rg_v3(1.0f, 0.0f, 0.0f));

		RG_NEAR_V3(rg_quat_rotate_vec3(q, rg_v3(0.0f, 1.0f, 0.0f)), 1.0f, 0.0f, 0.0f);

		q = rg_quat_from_to(rg_v3(0.0f, 0.0f, 1.0f), rg_v3(0.0f, 0.0f, -1.0f));
		RG_NEAR_V3(rg_quat_rotate_vec3(q, rg_v3(0.0f, 0.0f, 1.0f)), 0.0f, 0.0f, -1.0f);
		RG_CHECK(rg_isfinite_f(q.w));
	}

	/* Conjugate is the inverse rotation. */
	{
		rg_quat q = rg_quat_axis_angle(up, 1.1f);
		rg_vec3 v = rg_v3(0.4f, -0.2f, 1.3f);
		rg_vec3 back = rg_quat_rotate_vec3(rg_quat_conjugate(q), rg_quat_rotate_vec3(q, v));

		RG_NEAR_V3(back, 0.4f, -0.2f, 1.3f);
	}

	/* Degenerate quaternions normalise to identity rather than NaN. */
	{
		rg_quat zero = { 0.0f, 0.0f, 0.0f, 0.0f };
		rg_quat normalised = rg_quat_normalize(zero);

		RG_NEAR(normalised.w, 1.0f);
		RG_CHECK(rg_isfinite_f(rg_quat_normalize(rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 0.0f),
									    1.0f))
					       .w));
	}
}

RG_TEST(test_math_projection)
{
	rg_mat4 projection = rg_mat4_perspective(RG_HALF_PI, 1.0f, 0.1f, 100.0f);
	rg_vec4 near_point;
	rg_vec4 far_point;

	/* Half a right angle: at distance 1 the frustum is exactly one unit wide. */
	near_point = rg_mat4_transform_vec4(projection, rg_v4(0.0f, 1.0f, -1.0f, 1.0f));
	RG_NEAR(near_point.y / near_point.w, 1.0f);

	near_point = rg_mat4_transform_vec4(projection, rg_v4(0.0f, 0.0f, -0.1f, 1.0f));
	RG_NEAR(near_point.z / near_point.w, 0.0f);
	far_point = rg_mat4_transform_vec4(projection, rg_v4(0.0f, 0.0f, -100.0f, 1.0f));
	RG_NEAR(far_point.z / far_point.w, 1.0f);

	/* Reversed depth swaps the two ends. */
	{
		rg_mat4 reversed = rg_mat4_perspective_reversed(RG_HALF_PI, 1.0f, 0.1f, 100.0f);
		rg_vec4 near_reversed = rg_mat4_transform_vec4(reversed, rg_v4(0.0f, 0.0f, -0.1f, 1.0f));
		rg_vec4 far_reversed =
			rg_mat4_transform_vec4(reversed, rg_v4(0.0f, 0.0f, -100.0f, 1.0f));

		RG_NEAR(near_reversed.z / near_reversed.w, 1.0f);
		RG_NEAR(far_reversed.z / far_reversed.w, 0.0f);
	}

	/* Orthographic maps the box corners onto the cube. */
	{
		rg_mat4 ortho = rg_mat4_orthographic(2.0f, 2.0f, 0.1f, 100.0f);
		rg_vec4 corner = rg_mat4_transform_vec4(ortho, rg_v4(1.0f, -1.0f, -0.1f, 1.0f));

		RG_NEAR(corner.x, 1.0f);
		RG_NEAR(corner.y, -1.0f);
		RG_NEAR(corner.z, 0.0f);

		corner = rg_mat4_transform_vec4(ortho, rg_v4(1.0f, -1.0f, -100.0f, 1.0f));
		RG_NEAR(corner.z, 1.0f);
	}

	/* Full-window ortho: the near plane is depth 0, the far plane depth 1, and
	   the offset lives in the translation column so w stays 1. */
	{
		rg_mat4 wide = rg_mat4_orthographic(200.0f, 100.0f, 0.1f, 2000.0f);
		rg_vec4 near_corner =
			rg_mat4_transform_vec4(wide, rg_v4(100.0f, 50.0f, -0.1f, 1.0f));
		rg_vec4 far_corner =
			rg_mat4_transform_vec4(wide, rg_v4(0.0f, 0.0f, -2000.0f, 1.0f));

		RG_NEAR(near_corner.x / near_corner.w, 1.0f);
		RG_NEAR(near_corner.y / near_corner.w, 1.0f);
		RG_NEAR(near_corner.z / near_corner.w, 0.0f);
		RG_NEAR(near_corner.w, 1.0f);
		RG_NEAR(far_corner.z / far_corner.w, 1.0f);
		RG_NEAR(far_corner.w, 1.0f);
	}

	/* Off-centre ortho shifts the window without resizing it. */
	{
		rg_mat4 ortho = rg_mat4_orthographic_offcenter(0.0f, 4.0f, 0.0f, 2.0f, 1.0f, 11.0f);
		rg_vec4 center = rg_mat4_transform_vec4(ortho, rg_v4(2.0f, 1.0f, -1.0f, 1.0f));

		RG_NEAR(center.x, 0.0f);
		RG_NEAR(center.y, 0.0f);
		RG_NEAR(center.z, 0.0f);
	}

	/* Look-at puts the eye at the origin and the target down -Z. */
	{
		rg_mat4 view = rg_mat4_look_at(rg_v3(0.0f, 0.0f, 5.0f), rg_v3(0.0f, 0.0f, 0.0f),
					       rg_v3(0.0f, 1.0f, 0.0f));

		RG_NEAR_V3(rg_mat4_transform_point(view, rg_v3(0.0f, 0.0f, 5.0f)), 0.0f, 0.0f, 0.0f);
		RG_NEAR_V3(rg_mat4_transform_point(view, rg_v3(0.0f, 0.0f, 0.0f)), 0.0f, 0.0f, -5.0f);
		/* A point above the eye stays above (right-handed, +Y up). */
		RG_NEAR(rg_mat4_transform_point(view, rg_v3(0.0f, 1.0f, 5.0f)).y, 1.0f);
		/* And to the right in world space stays right on screen. */
		RG_NEAR(rg_mat4_transform_point(view, rg_v3(1.0f, 0.0f, 5.0f)).x, 1.0f);
	}

	/* Degenerate projection inputs fall back to identity instead of NaN. */
	{
		rg_mat4 bad = rg_mat4_perspective(RG_HALF_PI, 0.0f, 0.0f, 0.0f);

		RG_CHECK(near_mat(bad, rg_mat4_identity()));
	}
}

RG_TEST(test_math_geometry)
{
	rg_aabb box = rg_aabb_from_center_half(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f));
	rg_aabb other = rg_aabb_from_center_half(rg_v3(1.5f, 0.0f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f));
	rg_aabb far_box = rg_aabb_from_center_half(rg_v3(5.0f, 5.0f, 5.0f), rg_v3(0.5f, 0.5f, 0.5f));

	RG_CHECK(rg_aabb_overlaps(box, other));
	RG_CHECK(!rg_aabb_overlaps(box, far_box));
	RG_CHECK(rg_aabb_contains_point(box, rg_v3(0.5f, -0.5f, 0.0f)));
	RG_CHECK(!rg_aabb_contains_point(box, rg_v3(1.5f, 0.0f, 0.0f)));
	RG_NEAR_V3(rg_aabb_center(box), 0.0f, 0.0f, 0.0f);
	RG_NEAR_V3(rg_aabb_extents(box), 1.0f, 1.0f, 1.0f);
	RG_NEAR(rg_aabb_radius(box), sqrtf(3.0f));

	{
		rg_aabb empty = rg_aabb_empty();
		rg_aabb grown = rg_aabb_expand_point(empty, rg_v3(2.0f, 2.0f, 2.0f));
		rg_aabb grown_more = rg_aabb_expand_point(grown, rg_v3(-1.0f, 0.0f, 3.0f));

		RG_NEAR_V3(grown_more.min, -1.0f, 0.0f, 2.0f);
		RG_NEAR_V3(grown_more.max, 2.0f, 2.0f, 3.0f);
	}

	{
		rg_aabb grown = rg_aabb_grow(box, 0.5f);

		RG_NEAR_V3(grown.min, -1.5f, -1.5f, -1.5f);
		RG_CHECK(rg_aabb_overlaps(grown, other) || !rg_aabb_overlaps(box, other));
	}

	{
		rg_aabb united = rg_aabb_union(box, far_box);

		RG_NEAR_V3(united.min, -1.0f, -1.0f, -1.0f);
		RG_NEAR_V3(united.max, 5.5f, 5.5f, 5.5f);
	}

	/* Ray/AABB: a hit from outside, a miss above the box, and a ray starting
	   inside reported at distance zero. */
	{
		rg_ray ray;
		float t = -1.0f;

		ray.origin = rg_v3(0.0f, 0.0f, 5.0f);
		ray.direction = rg_v3(0.0f, 0.0f, -1.0f);
		RG_CHECK(rg_aabb_ray(box, ray, 100.0f, &t));
		RG_NEAR(t, 4.0f);

		ray.origin = rg_v3(5.0f, 5.0f, 5.0f);
		RG_CHECK(!rg_aabb_ray(box, ray, 100.0f, &t));

		/* Too far away for the given maximum distance. */
		ray.origin = rg_v3(0.0f, 0.0f, 5.0f);
		RG_CHECK(!rg_aabb_ray(box, ray, 3.0f, &t));

		ray.origin = rg_v3(0.0f, 0.0f, 0.0f);
		RG_CHECK(rg_aabb_ray(box, ray, 100.0f, &t));
		RG_NEAR(t, 0.0f);

		RG_CHECK(rg_aabb_ray_inside(box, ray, 100.0f, &t));
		RG_NEAR(t, 1.0f);
	}

	/* AABB transform grows to enclose the rotated box. */
	{
		rg_mat4 rotation = rg_mat4_rotate_y(RG_PI * 0.25f);
		rg_aabb rotated = rg_aabb_transform(
			rg_aabb_from_center_half(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f)),
			rotation);

		RG_CHECK(rotated.max.x > 1.3f);
		RG_NEAR(rotated.max.z, rotated.max.x);
		RG_NEAR(rotated.max.y, 1.0f);
	}

	/* Sphere tests. */
	{
		rg_sphere sphere = rg_sphere_at(rg_v3(0.0f, 0.0f, 0.0f), 1.0f);
		rg_sphere adjacent = rg_sphere_at(rg_v3(1.5f, 0.0f, 0.0f), 1.0f);
		rg_sphere apart = rg_sphere_at(rg_v3(3.0f, 0.0f, 0.0f), 1.0f);
		rg_ray ray;
		float t = -1.0f;

		RG_CHECK(rg_sphere_overlaps_sphere(sphere, adjacent));
		RG_CHECK(!rg_sphere_overlaps_sphere(sphere, apart));

		ray.origin = rg_v3(0.0f, 0.0f, 5.0f);
		ray.direction = rg_v3(0.0f, 0.0f, -1.0f);
		RG_CHECK(rg_sphere_ray(sphere, ray, 100.0f, &t));
		RG_NEAR(t, 4.0f);

		ray.origin = rg_v3(0.0f, 3.0f, 5.0f);
		RG_CHECK(!rg_sphere_ray(sphere, ray, 100.0f, &t));
	}

	/* Capsule: closest point clamps to the segment ends, contacts push out. */
	{
		rg_capsule capsule = rg_capsule_make(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.0f, 2.0f, 0.0f),
						     0.5f);
		float distance = -1.0f;
		rg_vec3 closest = rg_capsule_closest_point(capsule, rg_v3(1.0f, 3.0f, 0.0f),
							   &distance);
		rg_sphere sphere;
		rg_vec3 normal = rg_v3(0.0f, 0.0f, 0.0f);
		float depth = 0.0f;

		RG_NEAR_V3(closest, 0.0f, 2.0f, 0.0f);
		RG_NEAR(distance, sqrtf(2.0f));
		RG_NEAR_V3(rg_capsule_center(capsule), 0.0f, 1.0f, 0.0f);

		sphere = rg_sphere_at(rg_v3(0.7f, 1.0f, 0.0f), 0.4f);
		RG_CHECK(rg_capsule_overlaps_sphere(capsule, sphere));
		RG_CHECK(rg_capsule_sphere_contact(capsule, sphere, &normal, &depth));
		RG_NEAR(normal.x, 1.0f);
		RG_NEAR(depth, 0.2f);

		sphere = rg_sphere_at(rg_v3(5.0f, 1.0f, 0.0f), 0.4f);
		RG_CHECK(!rg_capsule_overlaps_sphere(capsule, sphere));
		RG_CHECK(!rg_capsule_sphere_contact(capsule, sphere, &normal, &depth));
	}

	/* Planes: construction, distance, ray hit. */
	{
		rg_plane plane = rg_plane_from_point_normal(rg_v3(0.0f, 0.0f, 0.0f),
							    rg_v3(0.0f, 2.0f, 0.0f));
		rg_ray ray;
		float t = -1.0f;

		RG_NEAR(rg_v3_length(plane.normal), 1.0f);
		RG_NEAR(rg_plane_distance(plane, rg_v3(0.0f, 3.0f, 0.0f)), 3.0f);
		RG_NEAR(rg_plane_distance(plane, rg_v3(0.0f, -3.0f, 0.0f)), -3.0f);

		ray.origin = rg_v3(0.0f, 5.0f, 0.0f);
		ray.direction = rg_v3(0.0f, -1.0f, 0.0f);
		RG_CHECK(rg_plane_ray(plane, ray, 100.0f, &t));
		RG_NEAR(t, 5.0f);

		ray.direction = rg_v3(1.0f, 0.0f, 0.0f);
		RG_CHECK(!rg_plane_ray(plane, ray, 100.0f, &t));

		{
			rg_plane scaled = rg_plane_normalize(
				(rg_plane){ rg_v3(0.0f, 4.0f, 0.0f), -8.0f });

			RG_NEAR(rg_v3_length(scaled.normal), 1.0f);
			RG_NEAR(scaled.d, -2.0f);
		}
	}

	/* Moller-Trumbore against a triangle in the XY plane. */
	{
		rg_vec3 v0 = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec3 v1 = rg_v3(1.0f, 0.0f, 0.0f);
		rg_vec3 v2 = rg_v3(0.0f, 1.0f, 0.0f);
		rg_ray ray;
		float t = -1.0f;
		float u = -1.0f;
		float v = -1.0f;

		ray.origin = rg_v3(0.25f, 0.25f, 1.0f);
		ray.direction = rg_v3(0.0f, 0.0f, -1.0f);
		RG_CHECK(rg_ray_triangle(ray, v0, v1, v2, 100.0f, &t, &u, &v));
		RG_NEAR(t, 1.0f);
		RG_NEAR(u, 0.25f);
		RG_NEAR(v, 0.25f);

		ray.origin = rg_v3(0.9f, 0.9f, 1.0f);
		RG_CHECK(!rg_ray_triangle(ray, v0, v1, v2, 100.0f, &t, &u, &v));
	}

	/* Closest points between segments: crossing segments meet at their middles. */
	{
		float s = -1.0f;
		float t = -1.0f;

		rg_closest_segment_segment(rg_v3(-1.0f, 0.0f, 0.0f), rg_v3(1.0f, 0.0f, 0.0f),
					   rg_v3(0.0f, -1.0f, 1.0f), rg_v3(0.0f, 1.0f, 1.0f), &s, &t);
		RG_NEAR(s, 0.5f);
		RG_NEAR(t, 0.5f);

		/* Parallel, offset segments clamp to zero on the second. */
		rg_closest_segment_segment(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(1.0f, 0.0f, 0.0f),
					   rg_v3(0.0f, 1.0f, 0.0f), rg_v3(1.0f, 1.0f, 0.0f), &s, &t);
		RG_NEAR(t, 0.0f);
	}
}

RG_TEST(test_math_frustum)
{
	rg_mat4 view = rg_mat4_look_at(rg_v3(0.0f, 0.0f, 5.0f), rg_v3(0.0f, 0.0f, 0.0f),
				       rg_v3(0.0f, 1.0f, 0.0f));
	rg_mat4 projection = rg_mat4_perspective(RG_PI / 3.0f, 16.0f / 9.0f, 0.1f, 100.0f);
	rg_frustum frustum = rg_frustum_from_matrix(rg_mat4_mul(projection, view));
	int plane;

	/* Every plane must be normalised and face inwards: the origin of the view is
	   inside, so it sits in front of all six. */
	for (plane = 0; plane < 6; plane++) {
		RG_NEAR(rg_v3_length(frustum.planes[plane].normal), 1.0f);
		RG_CHECK(rg_plane_distance(frustum.planes[plane], rg_v3(0.0f, 0.0f, 0.0f)) > 0.0f);
	}

	RG_CHECK(rg_frustum_contains_sphere(frustum, rg_sphere_at(rg_v3(0.0f, 0.0f, 0.0f), 1.0f)));
	RG_CHECK(rg_frustum_contains_sphere(frustum, rg_sphere_at(rg_v3(0.0f, 0.0f, 4.5f), 0.2f)));

	/* Behind the camera, far to the side, and beyond the far plane. */
	RG_CHECK(!rg_frustum_contains_sphere(frustum,
					     rg_sphere_at(rg_v3(0.0f, 0.0f, 10.0f), 1.0f)));
	RG_CHECK(!rg_frustum_contains_sphere(frustum,
					     rg_sphere_at(rg_v3(50.0f, 0.0f, 0.0f), 1.0f)));
	RG_CHECK(!rg_frustum_contains_sphere(frustum,
					     rg_sphere_at(rg_v3(0.0f, 0.0f, -200.0f), 1.0f)));

	RG_CHECK(rg_frustum_contains_aabb(
		frustum,
		rg_aabb_from_center_half(rg_v3(0.0f, 0.0f, 0.0f), rg_v3(0.5f, 0.5f, 0.5f))));
	RG_CHECK(!rg_frustum_contains_aabb(
		frustum,
		rg_aabb_from_center_half(rg_v3(100.0f, 0.0f, 0.0f), rg_v3(1.0f, 1.0f, 1.0f))));
	RG_CHECK(!rg_frustum_contains_aabb(
		frustum,
		rg_aabb_from_center_half(rg_v3(0.0f, 0.0f, 20.0f), rg_v3(1.0f, 1.0f, 1.0f))));
}
