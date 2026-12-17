#include "rg_gfx_pass_state.h"

#include <math.h>
#include <string.h>

#include "diag.h"

/* Sky and procedural image-based lighting.
 *
 * One analytic sky function serves three consumers: the visible pass, the cube
 * the environment bake renders, and the fog tint. That is why a reflection can
 * never disagree with the horizon behind it, and why the sun disc is switched off
 * for the bake but on for the eye.
 *
 * The bake is three steps: render the sky into a single-mip cube, project that
 * cube into nine SH coefficients with a compute shader (copied straight into a
 * constant buffer, so no readback and no stall), then prefilter specular mips by
 * GGX importance sampling. */

static const uint32_t k_prefilter_samples[RG_GFX_ENV_MIPS] = { 0u, 32u, 48u, 64u, 96u, 128u };

/* Cube face view matrices in the Direct3D face convention. The basis is built by
   hand rather than through rg_mat4_look_at because D3D's cube faces are defined
   in a left-handed sense: right = up x forward, up = forward x right, and the
   view's third row is -forward so the face lands in front of a right-handed
   projection. Culling is disabled for these draws, since the mirror in the basis
   would reverse the winding. */
static rg_mat4 cube_face_view(uint32_t face)
{
	static const float forward[6][3] = { { 1.0f, 0.0f, 0.0f },	{ -1.0f, 0.0f, 0.0f },
					     { 0.0f, 1.0f, 0.0f },	{ 0.0f, -1.0f, 0.0f },
					     { 0.0f, 0.0f, 1.0f },	{ 0.0f, 0.0f, -1.0f } };
	static const float up[6][3] = { { 0.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f },
					{ 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, -1.0f },
					{ 0.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
	rg_vec3 f = rg_v3(forward[face][0], forward[face][1], forward[face][2]);
	rg_vec3 h = rg_v3(up[face][0], up[face][1], up[face][2]);
	rg_vec3 right = rg_v3_normalize(rg_v3_cross(h, f));
	rg_vec3 face_up = rg_v3_cross(f, right);
	rg_mat4 view;

	memset(&view, 0, sizeof view);
	view.m[0][0] = right.x;
	view.m[0][1] = right.y;
	view.m[0][2] = right.z;
	view.m[1][0] = face_up.x;
	view.m[1][1] = face_up.y;
	view.m[1][2] = face_up.z;
	view.m[2][0] = -f.x;
	view.m[2][1] = -f.y;
	view.m[2][2] = -f.z;
	view.m[3][3] = 1.0f;
	return view;
}

static rg_mat4 face_inverse_view_projection(const rg_mat4 *projection, uint32_t face)
{
	bool invertible = false;
	rg_mat4 view = cube_face_view(face);
	return rg_mat4_inverse(rg_mat4_mul(*projection, view), &invertible);
}

void rg_gfx_sky_render(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view)
{
	ID3D11DeviceContext *context = gfx->context;
	ID3D11RenderTargetView *target = state->hdr_msaa_rtv;

	rg_gfx_bind_viewport(state, view);
	context->lpVtbl->OMSetRenderTargets(context, 1, &target, state->depth_dsv);
	/* The sky covers whatever the opaque pass did not: z = 1 fails against any
	   depth the geometry wrote and passes against the cleared far plane. */
	state->pass_constants.matrix = rg_mat4_identity();
	state->pass_constants.p0 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	state->pass_constants.p1 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	rg_gfx_draw_fullscreen(gfx, state, state->pipeline.ps_sky,
			       state->pipeline.ds_depth_less_equal, state->pipeline.rs_nocull);
}

static void render_faces(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_mat4 *projection,
			 uint32_t mip, uint32_t size, float roughness, uint32_t samples,
			 ID3D11ShaderResourceView *source)
{
	ID3D11DeviceContext *context = gfx->context;
	rg_gfx_bind_rect(gfx, 0.0f, 0.0f, (float)size, (float)size, size, size);

	for (uint32_t face = 0; face < 6; face++) {
		ID3D11RenderTargetView *target = mip == 0 ? state->env_source_rtv[face]
							 : state->env_cube_rtv[mip][face];
		ID3D11ShaderResourceView *views[1] = { source };

		context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
		context->lpVtbl->PSSetShaderResources(context, 9, 1, views);
		state->pass_constants.matrix = face_inverse_view_projection(projection, face);
		state->pass_constants.p0 = rg_v4(roughness, (float)samples, 0.0f, 0.0f);
		state->pass_constants.p1 = rg_v4((float)size, (float)size, (float)(face * 6 + mip), 0.0f);
		rg_gfx_draw_fullscreen(gfx, state,
				       mip == 0 ? state->pipeline.ps_sky_cube
						: state->pipeline.ps_prefilter,
				       state->pipeline.ds_depth_none, state->pipeline.rs_nocull);
	}
}

bool rg_gfx_environment_bake(rg_gfx *gfx, rg_gfx_pass_state *state,
			     const rg_gfx_frame_params *params)
{
	ID3D11DeviceContext *context;
	rg_mat4 projection;
	ID3D11UnorderedAccessView *none[1] = { NULL };
	ID3D11ShaderResourceView *nulls[1] = { NULL };
	ID3D11ShaderResourceView *views[1];

	if (!gfx || !state || !state->env_source || !state->env_cube) {
		return false;
	}
	context = gfx->context;
	/* 90 degrees per face, square: together the six cover the sphere exactly. */
	projection = rg_mat4_perspective(RG_HALF_PI, 1.0f, 0.1f, 10.0f);

	rg_gfx_fill_frame_constants(state, params, &gfx->frame.views[0]);
	rg_gfx_upload_frame(gfx, state);
	rg_gfx_bind_samplers(gfx, state);

	render_faces(gfx, state, &projection, 0, RG_GFX_ENV_SIZE, 0.0f, 0u, NULL);

	/* SH9 projection. Nine groups, one per coefficient, each reducing its own
	   partial sums in shared memory. */
	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, NULL);
	state->pass_constants.matrix = rg_mat4_identity();
	state->pass_constants.p0 = rg_v4((float)RG_GFX_ENV_SIZE, 0.0f, 0.0f, 0.0f);
	state->pass_constants.p1 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	rg_gfx_upload_pass(gfx, state);
	views[0] = state->env_source_srv;
	context->lpVtbl->CSSetShaderResources(context, 9, 1, views);
	context->lpVtbl->CSSetUnorderedAccessViews(context, 0, 1, &state->sh_uav, NULL);
	context->lpVtbl->CSSetShader(context, state->pipeline.cs_sh_project, NULL, 0);
	context->lpVtbl->Dispatch(context, 9, 1, 1);
	context->lpVtbl->CSSetUnorderedAccessViews(context, 0, 1, none, NULL);
	context->lpVtbl->CSSetShaderResources(context, 9, 1, nulls);
	context->lpVtbl->CSSetShader(context, NULL, NULL, 0);

	/* The compute output *is* the constant buffer's contents: a resource copy
	   between two same-sized buffers, so the CPU never sees the numbers. */
	context->lpVtbl->CopyResource(context, (ID3D11Resource *)state->cb_env,
				      (ID3D11Resource *)state->sh_buffer);

	/* Mip 0 is the sky itself; the prefiltered chain starts one level up. */
	for (uint32_t face = 0; face < 6; face++) {
		context->lpVtbl->CopySubresourceRegion(
			context, (ID3D11Resource *)state->env_cube,
			face * RG_GFX_ENV_MIPS, 0, 0, 0,
			(ID3D11Resource *)state->env_source, face, NULL);
	}
	for (uint32_t mip = 1; mip < RG_GFX_ENV_MIPS; mip++) {
		uint32_t size = RG_GFX_ENV_SIZE >> mip ? RG_GFX_ENV_SIZE >> mip : 1;
		float roughness = (float)mip / (float)(RG_GFX_ENV_MIPS - 1);
		render_faces(gfx, state, &projection, mip, size, roughness, k_prefilter_samples[mip],
			     state->env_source_srv);
	}

	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, NULL);
	views[0] = state->env_cube_srv;
	context->lpVtbl->PSSetShaderResources(context, 9, 1, views);
	return true;
}
