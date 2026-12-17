#include "rg_gfx_pass_state.h"

#include <math.h>
#include <string.h>

#include "diag.h"

/* Forward lighting: the point-light upload, the compute light cull, the depth
 * prepass and the opaque and transparent geometry passes.
 *
 * The cull writes a fixed-capacity list per cluster (RG_GFX_CLUSTER_CAPACITY
 * entries) instead of a prefix-summed global index list: it is two dispatches
 * with no scan pass, and the only failure mode of an absurd light count is that
 * the surplus is dropped from the clusters it does not fit, never an overrun. */

static void upload_lights(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11DeviceContext *context = gfx->context;
	D3D11_MAPPED_SUBRESOURCE mapped;
	HRESULT result;

	if (state->light_count == 0) {
		return;
	}
	result = context->lpVtbl->Map(context, (ID3D11Resource *)state->light_buffer, 0,
				      D3D11_MAP_WRITE_DISCARD, 0, &mapped);
	if (FAILED(result)) {
		rg_diag_log("Map(point lights) failed (0x%08lx)", (unsigned long)result);
		return;
	}
	/* rg_gfx_point_light is 32 bytes by construction, which is exactly the two
	   float4s the cluster cull and the pixel shader read. */
	memcpy(mapped.pData, gfx->frame.point_lights, (size_t)state->light_count * 32);
	context->lpVtbl->Unmap(context, (ID3D11Resource *)state->light_buffer, 0);
}

void rg_gfx_light_cull(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view)
{
	ID3D11DeviceContext *context = gfx->context;
	ID3D11UnorderedAccessView *none[2] = { NULL, NULL };

	(void)view;
	upload_lights(gfx, state);
	if (state->light_count == 0) {
		/* No lights means no work and no stale cluster data: clear the counts and
		   let the shading loop read zero for every cluster. */
		UINT zero[4] = { 0, 0, 0, 0 };
		context->lpVtbl->ClearUnorderedAccessViewUint(context, state->cluster_counts_uav, zero);
		return;
	}

	context->lpVtbl->CSSetShader(context, state->pipeline.cs_cluster_count, NULL, 0);
	context->lpVtbl->CSSetUnorderedAccessViews(context, 0, 1, &state->cluster_counts_uav, NULL);
	context->lpVtbl->Dispatch(context, RG_GFX_CLUSTER_X, RG_GFX_CLUSTER_Y, RG_GFX_CLUSTER_Z);

	context->lpVtbl->CSSetShader(context, state->pipeline.cs_cluster_fill, NULL, 0);
	context->lpVtbl->CSSetUnorderedAccessViews(context, 1, 1, &state->cluster_indices_uav, NULL);
	context->lpVtbl->Dispatch(context, RG_GFX_CLUSTER_X, RG_GFX_CLUSTER_Y, RG_GFX_CLUSTER_Z);

	context->lpVtbl->CSSetUnorderedAccessViews(context, 0, 2, none, NULL);
	context->lpVtbl->CSSetShader(context, NULL, NULL, 0);
}

static void bind_geometry(ID3D11DeviceContext *context, rg_gfx *gfx, rg_gfx_pass_state *state,
			  ID3D11PixelShader *pixel_shader)
{
	ID3D11ShaderResourceView *maps[4];

	context->lpVtbl->IASetInputLayout(context, state->pipeline.layout_mesh);
	context->lpVtbl->IASetPrimitiveTopology(context, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	context->lpVtbl->VSSetShader(context, state->pipeline.vs_mesh, NULL, 0);
	context->lpVtbl->PSSetShader(context, pixel_shader, NULL, 0);

	/* Lighting inputs that every surface pass reads, bound once per pass rather
	   than per draw: the shadow atlas, the environment cube and the blurred AO. */
	maps[0] = state->ssao_valid ? state->ssao_srv[1] : gfx->white_srv;
	maps[1] = state->shadow_srv;
	maps[2] = state->env_cube_srv;
	context->lpVtbl->PSSetShaderResources(context, 5, 1, maps);
	context->lpVtbl->PSSetShaderResources(context, 8, 2, maps + 1);
}

static void bind_draw_surfaces(ID3D11DeviceContext *context, rg_gfx *gfx, const rg_draw_item *item)
{
	ID3D11ShaderResourceView *maps[4];

	maps[0] = item->albedo ? item->albedo : gfx->white_srv;
	maps[1] = item->normal_map ? item->normal_map : gfx->flat_normal_srv;
	maps[2] = item->orm ? item->orm : gfx->white_srv;
	maps[3] = item->detail ? item->detail : gfx->white_srv;
	context->lpVtbl->PSSetShaderResources(context, 0, 4, maps);
}

static void bind_draw(ID3D11DeviceContext *context, const rg_draw_item *item)
{
	UINT stride = (UINT)sizeof(rg_vertex);
	UINT offset = 0;

	context->lpVtbl->IASetVertexBuffers(context, 0, 1, &item->vertex_buffer, &stride, &offset);
	context->lpVtbl->IASetIndexBuffer(context, item->index_buffer, DXGI_FORMAT_R32_UINT, 0);
}

static bool visible(const rg_draw_item *item, const rg_frustum *frustum, uint32_t view_index)
{
	if (!item->vertex_buffer || item->index_count == 0 || item->view_index != view_index) {
		return false;
	}
	/* gfx_frame already resolved the bounds into world space and pre-scaled the
	   radius by the transform, so both are used as they stand. */
	return rg_frustum_contains_sphere(*frustum, rg_sphere_at(item->bounds_center,
								item->bounds_radius));
}

void rg_gfx_depth_prepass(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index)
{
	ID3D11DeviceContext *context = gfx->context;
	rg_frustum frustum = rg_frustum_from_matrix(gfx->frame.views[view_index].view_projection);

	bind_geometry(context, gfx, state, NULL);
	context->lpVtbl->RSSetState(context, state->pipeline.rs_solid);
	context->lpVtbl->OMSetDepthStencilState(context, state->pipeline.ds_depth_write, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);
	context->lpVtbl->OMSetRenderTargets(context, 0, NULL, state->depth_dsv);

	for (uint32_t d = 0; d < gfx->draw_count; d++) {
		const rg_draw_item *item = &gfx->draws[d];

		if (item->transparent || !visible(item, &frustum, view_index)) {
			continue;
		}
		rg_gfx_upload_draw(gfx, state, item);
		bind_draw(context, item);
		context->lpVtbl->DrawIndexed(context, item->index_count, 0, item->base_vertex);
	}
}

void rg_gfx_opaque_render(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index,
			  bool depth_prepass)
{
	ID3D11DeviceContext *context = gfx->context;
	rg_frustum frustum = rg_frustum_from_matrix(gfx->frame.views[view_index].view_projection);
	ID3D11RasterizerState *rasterizer = state->wireframe ? state->pipeline.rs_wireframe
							     : state->pipeline.rs_solid;

	bind_geometry(context, gfx, state, state->pipeline.ps_opaque);
	context->lpVtbl->RSSetState(context, rasterizer);
	context->lpVtbl->OMSetDepthStencilState(
		context, depth_prepass ? state->pipeline.ds_depth_equal : state->pipeline.ds_depth_write,
		0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);

	for (uint32_t d = 0; d < gfx->draw_count; d++) {
		const rg_draw_item *item = &gfx->draws[d];

		if (item->transparent || !visible(item, &frustum, view_index)) {
			continue;
		}
		rg_gfx_upload_draw(gfx, state, item);
		bind_draw_surfaces(context, gfx, item);
		bind_draw(context, item);
		context->lpVtbl->DrawIndexed(context, item->index_count, 0, item->base_vertex);
	}
}

void rg_gfx_transparent_render(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index)
{
	ID3D11DeviceContext *context = gfx->context;
	rg_frustum frustum = rg_frustum_from_matrix(gfx->frame.views[view_index].view_projection);

	bind_geometry(context, gfx, state, state->pipeline.ps_transparent);
	/* Alpha-blended surfaces are seen from both sides often enough that culling
	   the back face would punch holes in glass and foliage. */
	context->lpVtbl->RSSetState(context, state->pipeline.rs_nocull);
	context->lpVtbl->OMSetDepthStencilState(context, state->pipeline.ds_depth_less_equal, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_alpha, NULL, 0xffffffffu);

	/* The device layer already sorted the transparent range back to front. */
	for (uint32_t d = 0; d < gfx->draw_count; d++) {
		const rg_draw_item *item = &gfx->draws[d];

		if (!item->transparent || !visible(item, &frustum, view_index)) {
			continue;
		}
		rg_gfx_upload_draw(gfx, state, item);
		bind_draw_surfaces(context, gfx, item);
		bind_draw(context, item);
		context->lpVtbl->DrawIndexed(context, item->index_count, 0, item->base_vertex);
	}

	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);
}
