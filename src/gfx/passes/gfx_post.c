#include "rg_gfx_pass_state.h"

#include <math.h>
#include <string.h>

/* Bloom, tonemap and the UI pass.
 *
 * Bloom is the five-mip pyramid: a 13-tap downsample chain with the HDR
 * threshold on the first level, then an upsample chain that adds each coarser
 * mip back at half weight. That weight is what keeps the sum energy-preserving;
 * the tonemapper then scales the whole pyramid by the artist's bloom intensity
 * once, at the point where it is combined with the HDR image. */

static void bloom_size(const rg_gfx_pass_state *state, uint32_t mip, uint32_t *width,
		       uint32_t *height)
{
	uint32_t shift = mip + 1;
	*width = state->width >> shift ? state->width >> shift : 1;
	*height = state->height >> shift ? state->height >> shift : 1;
}

void rg_gfx_bloom_render(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11DeviceContext *context = gfx->context;

	for (uint32_t mip = 0; mip < RG_GFX_BLOOM_MIPS; mip++) {
		uint32_t width = 0;
		uint32_t height = 0;
		uint32_t source_width = state->width;
		uint32_t source_height = state->height;
		ID3D11ShaderResourceView *source;
		ID3D11RenderTargetView *target = state->bloom_down_rtv[mip];
		ID3D11ShaderResourceView *views[1];

		bloom_size(state, mip, &width, &height);
		if (mip > 0) {
			bloom_size(state, mip - 1, &source_width, &source_height);
		}
		source = mip == 0 ? state->hdr_resolve_srv : state->bloom_down_srv[mip - 1];
		views[0] = source;
		context->lpVtbl->PSSetShaderResources(context, 4, 1, views);
		context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
		rg_gfx_bind_rect(gfx, 0.0f, 0.0f, (float)width, (float)height, width, height);

		state->pass_constants.matrix = rg_mat4_identity();
		/* Only the first level thresholds: later levels are already the blurred
		   remains of a thresholded image. */
		state->pass_constants.p0 =
			rg_v4(1.0f / (float)source_width, 1.0f / (float)source_height,
			      mip == 0 ? gfx->params.bloom_threshold : 0.0f, 0.0f);
		state->pass_constants.p1 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
		rg_gfx_draw_fullscreen(gfx, state, state->pipeline.ps_bloom_down,
				       state->pipeline.ds_depth_none, state->pipeline.rs_nocull);
	}

	/* The coarsest level seeds the upsample chain unchanged. */
	context->lpVtbl->CopyResource(context, (ID3D11Resource *)state->bloom_up[RG_GFX_BLOOM_MIPS - 1],
				      (ID3D11Resource *)state->bloom_down[RG_GFX_BLOOM_MIPS - 1]);

	for (int32_t mip = RG_GFX_BLOOM_MIPS - 2; mip >= 0; mip--) {
		uint32_t width = 0;
		uint32_t height = 0;
		uint32_t coarse_width = 0;
		uint32_t coarse_height = 0;
		ID3D11RenderTargetView *target = state->bloom_up_rtv[mip];
		ID3D11ShaderResourceView *views[2];

		bloom_size(state, (uint32_t)mip, &width, &height);
		bloom_size(state, (uint32_t)mip + 1, &coarse_width, &coarse_height);
		views[0] = state->bloom_down_srv[mip];
		views[1] = state->bloom_up_srv[mip + 1];
		context->lpVtbl->PSSetShaderResources(context, 5, 2, views);
		context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
		rg_gfx_bind_rect(gfx, 0.0f, 0.0f, (float)width, (float)height, width, height);

		state->pass_constants.matrix = rg_mat4_identity();
		state->pass_constants.p0 = rg_v4(1.0f / (float)coarse_width,
						 1.0f / (float)coarse_height, 0.0f, 0.0f);
		state->pass_constants.p1 = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
		rg_gfx_draw_fullscreen(gfx, state, state->pipeline.ps_bloom_up,
				       state->pipeline.ds_depth_none, state->pipeline.rs_nocull);
	}

	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, NULL);
}

void rg_gfx_tonemap_render(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11DeviceContext *context = gfx->context;
	ID3D11RenderTargetView *target = gfx->backbuffer_rtv;
	ID3D11ShaderResourceView *views[2];
	/* A frame with bloom disabled still has to read something for the bloom
	   term; the coarsest up level is a valid black-on-black stand-in. */
	ID3D11ShaderResourceView *bloom =
		state->bloom_up_srv[0] ? state->bloom_up_srv[0] : state->bloom_down_srv[0];

	rg_gfx_bind_fullscreen(state);
	context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
	views[0] = state->hdr_resolve_srv;
	views[1] = bloom;
	context->lpVtbl->PSSetShaderResources(context, 4, 2, views);

	state->pass_constants.matrix = rg_mat4_identity();
	state->pass_constants.p0 = rg_v4((float)state->frame_index, 0.0f, 0.0f, 0.0f);
	/* Zero when the bloom pass did not run: the pyramid still holds the previous
	   frame's glow and adding it would smear it across a clean frame. */
	state->pass_constants.p1 = rg_v4(state->bloom_valid ? gfx->params.bloom_intensity : 0.0f,
					 0.0f, 0.0f, 0.0f);
	rg_gfx_draw_fullscreen(gfx, state, state->pipeline.ps_tonemap,
			       state->pipeline.ds_depth_none, state->pipeline.rs_nocull);
}

static void write_quad(rg_ui_vertex *vertex, const rg_ui_quad *quad)
{
	const float corners[4][2] = { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } };
	const uint32_t order[6] = { 0, 1, 2, 0, 2, 3 };

	for (uint32_t i = 0; i < 6; i++) {
		const float *corner = corners[order[i]];
		rg_ui_vertex *out = &vertex[i];

		out->x = quad->x + quad->width * corner[0];
		out->y = quad->y + quad->height * corner[1];
		out->u = quad->u0 + (quad->u1 - quad->u0) * corner[0];
		out->v = quad->v0 + (quad->v1 - quad->v0) * corner[1];
		out->r = quad->color.x;
		out->g = quad->color.y;
		out->b = quad->color.z;
		out->a = quad->color.w;
	}
}

void rg_gfx_passes_draw_ui(rg_gfx *gfx)
{
	rg_gfx_pass_state *state;
	ID3D11DeviceContext *context;
	ID3D11RenderTargetView *target;
	ID3D11ShaderResourceView *views[1];
	D3D11_MAPPED_SUBRESOURCE mapped;
	rg_ui_vertex *vertices;
	UINT stride = (UINT)sizeof(rg_ui_vertex);
	UINT offset = 0;
	uint32_t quads;

	if (!gfx || !gfx->passes || gfx->ui_quad_count == 0 || !gfx->backbuffer_rtv) {
		return;
	}
	state = gfx->passes;
	if (state->ui_drawn == (int32_t)state->frame_index) {
		/* The frame graph already drew this frame's UI; a second call from the
		   device layer would blend everything twice. */
		return;
	}
	context = gfx->context;
	quads = gfx->ui_quad_count;
	if (quads > RG_GFX_MAX_UI_QUADS) {
		quads = RG_GFX_MAX_UI_QUADS;
	}

	if (FAILED(context->lpVtbl->Map(context, (ID3D11Resource *)state->ui_vertices, 0,
					D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
		return;
	}
	vertices = (rg_ui_vertex *)mapped.pData;
	for (uint32_t i = 0; i < quads; i++) {
		write_quad(vertices + i * 6, &gfx->ui_quads[i]);
	}
	context->lpVtbl->Unmap(context, (ID3D11Resource *)state->ui_vertices, 0);

	target = gfx->backbuffer_rtv;
	rg_gfx_bind_fullscreen(state);
	context->lpVtbl->OMSetRenderTargets(context, 1, &target, NULL);
	context->lpVtbl->IASetInputLayout(context, state->pipeline.layout_ui);
	context->lpVtbl->IASetPrimitiveTopology(context, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	context->lpVtbl->IASetVertexBuffers(context, 0, 1, &state->ui_vertices, &stride, &offset);
	context->lpVtbl->VSSetShader(context, state->pipeline.vs_ui, NULL, 0);
	context->lpVtbl->PSSetShader(context, state->pipeline.ps_ui, NULL, 0);
	context->lpVtbl->RSSetState(context, state->pipeline.rs_nocull);
	context->lpVtbl->OMSetDepthStencilState(context, state->pipeline.ds_depth_none, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_alpha, NULL, 0xffffffffu);

	views[0] = gfx->font_atlas_srv;
	context->lpVtbl->PSSetShaderResources(context, 10, 1, views);
	rg_gfx_upload_pass(gfx, state);
	context->lpVtbl->Draw(context, quads * 6, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);
	state->ui_drawn = (int32_t)state->frame_index;
}
