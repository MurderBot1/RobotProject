#include "harness.h"

#include <math.h>
#include "view/rg_view.h"
#include "gfx/rg_gfx_math.h"

/* Claim: every point inside a cascade's slice projects inside that cascade's
   shadow map. A point outside lands on the early-outs in rg_cascade_shadow and
   reads as lit, which is indistinguishable from "there are no shadows" — the
   state the game is in now. The slice is defined by axial distance, so the
   samples are built by walking the near plane's rays out to each depth. */

static rg_vec3 unproject_point(rg_mat4 inverse_vp, float x, float y, float z)
{
	rg_vec4 p = rg_mat4_transform_vec4(inverse_vp, rg_v4(x, y, z, 1.0f));

	return rg_v3(p.x / p.w, p.y / p.w, p.z / p.w);
}

static bool projects_inside(rg_mat4 cascade, rg_vec3 world)
{
	rg_vec4 clip = rg_mat4_transform_vec4(cascade, rg_v4(world.x, world.y, world.z, 1.0f));
	float u = clip.x / clip.w * 0.5f + 0.5f;
	float v = clip.y / clip.w * -0.5f + 0.5f;
	float z = clip.z / clip.w;

	return u >= 0.0f && u <= 1.0f && v >= 0.0f && v <= 1.0f && z > 0.0f && z < 1.0f;
}

RG_TEST(shadow_cascade_covers_every_point_in_its_slice)
{
	rg_camera camera;
	rg_mat4 vp;
	rg_mat4 inverse_vp;
	rg_vec3 eye;
	rg_vec3 sun = rg_v3_normalize(rg_v3(0.3f, 0.8f, 0.2f));
	rg_vec3 center;
	rg_mat4 cascade;
	bool invertible = false;
	static const float across[3] = { -0.8f, 0.0f, 0.8f };
	static const float down[3] = { -0.8f, 0.0f, 0.8f };
	static const float depths[4] = { 0.5f, 12.0f, 26.0f, 39.0f };
	unsigned int d;
	unsigned int ix;
	unsigned int iy;

	memset(&camera, 0, sizeof camera);
	camera.position = rg_v3(0.0f, 2.0f, 0.0f);
	camera.rotation = rg_quat_yaw_pitch_roll(0.0f, 0.0f, 0.0f);
	camera.fov_y = 68.0f * RG_DEG_TO_RAD;
	camera.z_near = 0.08f;
	camera.z_far = 4000.0f;

	vp = rg_mat4_mul(rg_camera_projection_matrix(&camera, 16.0f / 9.0f),
			 rg_camera_view_matrix(&camera));
	inverse_vp = rg_mat4_inverse(vp, &invertible);
	RG_CHECK(invertible);
	if (!invertible) {
		return;
	}

	cascade = rg_gfx_cascade_matrix(vp, sun, 0.08f, 40.0f, 0.08f, 4000.0f, 2048.0f, &center);
	eye = camera.position;

	{
		rg_vec3 forward = sun;
		rg_vec3 up_hint = fabsf(forward.y) > 0.99f ? rg_v3(0.0f, 0.0f, 1.0f)
							 : rg_v3(0.0f, 1.0f, 0.0f);
		rg_vec3 ax = rg_v3_normalize(rg_v3_cross(up_hint, forward));
		unsigned int c;

		for (c = 0; c < 4u; c++) {
			rg_vec3 near_point = unproject_point(inverse_vp, across[c & 1u ? 2u : 0u],
							    down[c & 2u ? 2u : 0u], 0.0f);
			rg_vec3 ray = rg_v3_sub(near_point, eye);
			rg_vec3 pn = rg_v3_add(eye, rg_v3_scale(ray, 0.5f / camera.z_near));
			rg_vec3 pf = rg_v3_add(eye, rg_v3_scale(ray, 39.0f / camera.z_near));

			printf("corner probe %u near_x %f far_x %f", c,
			       (double)rg_v3_dot(rg_v3_sub(pn, eye), ax),
			       (double)rg_v3_dot(rg_v3_sub(pf, eye), ax));
			puts("");
		}
	}

	for (d = 0; d < sizeof depths / sizeof depths[0]; d++) {
		for (ix = 0; ix < 3; ix++) {
			for (iy = 0; iy < 3; iy++) {
				rg_vec3 near_point = unproject_point(inverse_vp, across[ix], down[iy], 0.0f);
				rg_vec3 ray = rg_v3_sub(near_point, eye);
				rg_vec3 world =
					rg_v3_add(eye, rg_v3_scale(ray, depths[d] / camera.z_near));

				if (!projects_inside(cascade, world)) {
					rg_vec4 clip = rg_mat4_transform_vec4(
						cascade, rg_v4(world.x, world.y, world.z, 1.0f));
					printf("outside: d %f ndc (%f %f) -> u %f v %f z %f",
					       (double)depths[d], (double)across[ix], (double)down[iy],
					       (double)(clip.x / clip.w * 0.5f + 0.5f),
					       (double)(clip.y / clip.w * -0.5f + 0.5f),
					       (double)(clip.z / clip.w));
					puts("");
				}
				RG_CHECK(projects_inside(cascade, world));
			}
		}
	}
}
