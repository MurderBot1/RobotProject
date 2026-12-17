#include "rg_gfx_pass_state.h"

#include <string.h>

/* Screen-space ambient occlusion at half resolution.
 *
 * The depth buffer is read with Texture2DMS.Load at sample 0 rather than through
 * a resolve: the samples of a pixel inside one triangle are identical anyway, so
 * a resolve would buy nothing and cost a full-screen pass. The result is blurred
 * bilaterally so the AO follows surfaces instead of silhouettes. */

static void ssao_pass(rg_gfx *gfx, rg_gfx_pass_state *state, ID3D11PixelShader *shader,
		      ID3D11RenderTargetView *target, ID3D11ShaderResourceView *extra)
{
	ID3D11DeviceContext *context = gfx->context;
	ID3D11ShaderResourceView *views[1];

	context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
	views[0] = state->depth_srv;
	context->lpVtbl->PSSetShaderResources(context, 7, 1, views);
	if (extra) {
		views[0] = extra;
		context->lpVtbl->PSSetShaderResources(context, 5, 1, views);
	}
	rg_gfx_draw_fullscreen(gfx, state, shader, state->pipeline.ds_depth_none,
			       state->pipeline.rs_nocull);
}

void rg_gfx_ssao_render(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11DeviceContext *context = gfx->context;
	const rg_gfx_frame_params *params = &gfx->params;

	if (state->sample_count <= 1) {
		return;
	}
	/* The depth buffer is currently bound as a depth-stencil target; unbinding it
	   first is what makes reading it legal. */
	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, NULL);

	rg_gfx_bind_rect(gfx, 0.0f, 0.0f, (float)state->ssao_width, (float)state->ssao_height,
			  state->ssao_width, state->ssao_height);
	state->pass_constants.matrix = rg_mat4_identity();
	state->pass_constants.p0 =
		rg_v4(params->ssao_radius > 0.0f ? params->ssao_radius : 0.6f,
		      params->ssao_intensity > 0.0f ? params->ssao_intensity : 1.0f, 0.0f, 0.0f);
	state->pass_constants.p1 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	ssao_pass(gfx, state, state->pipeline.ps_ssao, state->ssao_rtv[0], NULL);

	/* One texel of the AO target, in the blur's own resolution. */
	state->pass_constants.p0 = rg_v4(1.0f / (float)state->ssao_width,
					 1.0f / (float)state->ssao_height, 0.0f, 0.0f);
	ssao_pass(gfx, state, state->pipeline.ps_ssao_blur, state->ssao_rtv[1], state->ssao_srv[0]);

	/* Sampling the AO target while it is still a pixel-shader input of nothing is
	   fine, but leaving it bound across the opaque pass would trip the debug
	   layer on the next write, so the slot goes back to the blurred result. */
	{
		ID3D11ShaderResourceView *views[1] = { state->ssao_srv[1] };
		context->lpVtbl->PSSetShaderResources(context, 5, 1, views);
	}
}
