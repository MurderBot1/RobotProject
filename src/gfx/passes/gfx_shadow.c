#include "rg_gfx_pass_state.h"

#include <math.h>
#include <string.h>

/* Cascaded shadow maps.
 *
 * Four cascades live as slices of one D32_FLOAT array so a single SRV serves the
 * whole PCF lookup, and the per-cascade matrices are fitted on the CPU by
 * rg_gfx_cascade_matrix, which the console tests can check without a device.
 * Rendering is depth-only: no pixel shader is bound at all. */

/* World units covered by one shadow texel, read back out of the cascade matrix:
   row 0 of an orthographic projection scaled by the rotation has length
   2/width, so one texel is 2/(|row0| * size) world units. This keeps the normal
   offset correct for whatever box rg_gfx_cascade_matrix decided to fit. */
static float cascade_texel_world(const rg_mat4 *matrix, uint32_t size)
{
	float row = sqrtf(matrix->m[0][0] * matrix->m[0][0] + matrix->m[0][1] * matrix->m[0][1] +
			  matrix->m[0][2] * matrix->m[0][2]);
	if (!(row > 1e-6f)) {
		return 0.0f;
	}
	return 2.0f / (row * (float)size);
}

void rg_gfx_shadow_setup(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view)
{
	float splits[RG_GFX_SHADOW_CASCADES];
	rg_vec3 sun = rg_v3_normalize(gfx->params.direction);
	float near_plane = view->z_near > 0.0f ? view->z_near : 0.1f;
	float distance = gfx->params.shadow_distance;

	if (rg_v3_length_sq(sun) < 0.5f) {
		sun = rg_v3(0.0f, 1.0f, 0.0f);
	}
	rg_gfx_cascade_splits(near_plane, distance, gfx->params.cascade_split_lambda, splits,
			      RG_GFX_SHADOW_CASCADES);

	for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
		rg_vec3 center = rg_v3(0.0f, 0.0f, 0.0f);
		state->cascade_matrix[i] =
			rg_gfx_cascade_matrix(view->view_projection, sun, near_plane, splits[i],
					      view->z_near, view->z_far, (float)state->shadow_size, &center);
		state->cascade_split[i] = splits[i];
		state->cascade_texel[i] = cascade_texel_world(&state->cascade_matrix[i],
							      state->shadow_size);
		near_plane = splits[i];
	}
	state->shadow_valid = 1;
}

void rg_gfx_shadow_render(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11DeviceContext *context = gfx->context;
	rg_frustum frustum[RG_GFX_SHADOW_CASCADES];
	UINT stride = (UINT)sizeof(rg_vertex);
	UINT offset = 0;

	if (!state->shadow_valid) {
		return;
	}
	for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
		frustum[i] = rg_frustum_from_matrix(state->cascade_matrix[i]);
	}

	context->lpVtbl->IASetInputLayout(context, state->pipeline.layout_mesh);
	context->lpVtbl->IASetPrimitiveTopology(context, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	context->lpVtbl->VSSetShader(context, state->pipeline.vs_shadow, NULL, 0);
	context->lpVtbl->PSSetShader(context, NULL, NULL, 0);
	context->lpVtbl->RSSetState(context, state->pipeline.rs_shadow);
	context->lpVtbl->OMSetDepthStencilState(context, state->pipeline.ds_depth_write, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);
	rg_gfx_bind_rect(gfx, 0.0f, 0.0f, (float)state->shadow_size, (float)state->shadow_size,
			  state->shadow_size, state->shadow_size);

	for (uint32_t cascade = 0; cascade < RG_GFX_SHADOW_CASCADES; cascade++) {
		float bias_texels = gfx->params.shadow_normal_bias > 0.0f
					    ? gfx->params.shadow_normal_bias
					    : 1.5f;

		context->lpVtbl->OMSetRenderTargets(context, 0, NULL, state->shadow_dsv[cascade]);
		context->lpVtbl->ClearDepthStencilView(context, state->shadow_dsv[cascade],
						       D3D11_CLEAR_DEPTH, 1.0f, 0);

		state->pass_constants.matrix = state->cascade_matrix[cascade];
		state->pass_constants.p0 = rg_v4((float)state->shadow_size, 0.0f, 0.0f, 0.0f);
		state->pass_constants.p1 = rg_v4(state->cascade_texel[cascade] * bias_texels, 0.0f, 0.0f,
						 0.0f);
		rg_gfx_upload_pass(gfx, state);

		for (uint32_t d = 0; d < gfx->draw_count; d++) {
			const rg_draw_item *item = &gfx->draws[d];

			if (!item->needs_shadow || item->transparent || !item->vertex_buffer ||
			    item->index_count == 0) {
				continue;
			}
			if (!rg_frustum_contains_sphere(frustum[cascade],
							rg_sphere_at(item->bounds_center,
								     item->bounds_radius))) {
				continue;
			}
			rg_gfx_upload_draw(gfx, state, item);
			context->lpVtbl->IASetVertexBuffers(context, 0, 1, &item->vertex_buffer, &stride,
							    &offset);
			context->lpVtbl->IASetIndexBuffer(context, item->index_buffer, DXGI_FORMAT_R32_UINT,
							  0);
			context->lpVtbl->DrawIndexed(context, item->index_count, 0, item->base_vertex);
		}
	}

	context->lpVtbl->PSSetShader(context, NULL, NULL, 0);
	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, NULL);
}
