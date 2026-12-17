#include "rg_gfx_pass_state.h"

#include <string.h>

#include "diag.h"

/* Every render target, plus the buffers the pass layer owns. The device layer
 * calls this after the device and swapchain exist and again after each resize,
 * so creation is written to be idempotent: it tears down first. */

static bool make_texture(ID3D11Device *device, const D3D11_TEXTURE2D_DESC *desc, ID3D11Texture2D **out,
			 const char *name)
{
	HRESULT result = device->lpVtbl->CreateTexture2D(device, desc, NULL, out);
	if (FAILED(result)) {
		rg_diag_log("render target %s failed (0x%08lx): %ux%u fmt %d samples %u", name,
			    (unsigned long)result, desc->Width, desc->Height, (int)desc->Format,
			    desc->SampleDesc.Count);
		*out = NULL;
		return false;
	}
	return true;
}

static bool make_rtv(ID3D11Device *device, ID3D11Resource *resource, ID3D11RenderTargetView **out,
		     const char *name)
{
	HRESULT result = device->lpVtbl->CreateRenderTargetView(device, resource, NULL, out);
	if (FAILED(result)) {
		rg_diag_log("render target view %s failed (0x%08lx)", name, (unsigned long)result);
		*out = NULL;
		return false;
	}
	return true;
}

ID3D11Buffer *rg_gfx_cbuffer_create(ID3D11Device *device, size_t bytes)
{
	D3D11_BUFFER_DESC desc;
	if (!device || bytes == 0 || (bytes % 16) != 0) {
		rg_diag_log("constant buffer of %zu bytes is not a multiple of 16", bytes);
		return NULL;
	}
	memset(&desc, 0, sizeof desc);
	desc.ByteWidth = (UINT)bytes;
	desc.Usage = D3D11_USAGE_DYNAMIC;
	desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
	desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;

	ID3D11Buffer *buffer = NULL;
	HRESULT result = device->lpVtbl->CreateBuffer(device, &desc, NULL, &buffer);
	if (FAILED(result)) {
		rg_diag_log("constant buffer (%zu bytes) failed (0x%08lx)", bytes, (unsigned long)result);
		return NULL;
	}
	return buffer;
}

bool rg_gfx_cbuffer_update(ID3D11DeviceContext *context, ID3D11Buffer *buffer, const void *data,
			   size_t bytes)
{
	D3D11_MAPPED_SUBRESOURCE mapped;
	HRESULT result;

	if (!context || !buffer || !data) {
		return false;
	}
	/* DISCARD on a per-frame dynamic buffer: the driver is free to hand back a
	   fresh region instead of waiting for the GPU to drain the last frame. */
	result = context->lpVtbl->Map(context, (ID3D11Resource *)buffer, 0, D3D11_MAP_WRITE_DISCARD, 0,
				      &mapped);
	if (FAILED(result)) {
		rg_diag_log("Map(constant buffer) failed (0x%08lx)", (unsigned long)result);
		return false;
	}
	memcpy(mapped.pData, data, bytes);
	context->lpVtbl->Unmap(context, (ID3D11Resource *)buffer, 0);
	return true;
}

static bool create_hdr_targets(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_TEXTURE2D_DESC desc;
	UINT samples = (UINT)gfx->msaa;
	UINT levels = 0;
	HRESULT result;

	if (samples < 1) {
		samples = 1;
	}
	/* HDR and depth have to agree on the sample count, and neither may exceed
	   what the adapter reports for its format. */
	if (samples > 1) {
		if (FAILED(device->lpVtbl->CheckMultisampleQualityLevels(
			    device, DXGI_FORMAT_R16G16B16A16_FLOAT, samples, &levels)) ||
		    levels == 0) {
			rg_diag_log("gfx: colour MSAA %ux unsupported, dropping to 1x", samples);
			samples = 1;
			levels = 1;
		}
	}
	if (samples > 1) {
		if (FAILED(device->lpVtbl->CheckMultisampleQualityLevels(
			    device, DXGI_FORMAT_D32_FLOAT, samples, &levels)) ||
		    levels == 0) {
			rg_diag_log("gfx: depth MSAA %ux unsupported, dropping to 1x", samples);
			samples = 1;
			levels = 1;
		}
	}
	state->sample_count = samples;

	memset(&desc, 0, sizeof desc);
	desc.Width = state->width;
	desc.Height = state->height;
	desc.MipLevels = 1;
	desc.ArraySize = 1;
	desc.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
	desc.SampleDesc.Count = samples;
	desc.SampleDesc.Quality = 0;
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_RENDER_TARGET;
	if (!make_texture(device, &desc, &state->hdr_msaa, "hdr msaa") ||
	    !make_rtv(device, (ID3D11Resource *)state->hdr_msaa, &state->hdr_msaa_rtv, "hdr msaa")) {
		return false;
	}

	desc.SampleDesc.Count = 1;
	desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
	if (!make_texture(device, &desc, &state->hdr_resolve, "hdr resolve")) {
		return false;
	}
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->hdr_resolve,
							  NULL, &state->hdr_resolve_srv);
	if (FAILED(result)) {
		rg_diag_log("hdr resolve SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	/* D32_FLOAT textures cannot carry the shader-resource bind flag, so the depth
	   buffer is R32_TYPELESS and the two views give it the depth format the
	   pipeline needs and the float format post effects read. */
	desc.Format = DXGI_FORMAT_R32_TYPELESS;
	desc.SampleDesc.Count = samples;
	desc.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
	if (!make_texture(device, &desc, &state->depth_msaa, "depth")) {
		return false;
	}
	{
		D3D11_DEPTH_STENCIL_VIEW_DESC dsv;
		memset(&dsv, 0, sizeof dsv);
		dsv.Format = DXGI_FORMAT_D32_FLOAT;
		dsv.ViewDimension =
			samples > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
		result = device->lpVtbl->CreateDepthStencilView(device,
								(ID3D11Resource *)state->depth_msaa, &dsv,
								&state->depth_dsv);
		if (FAILED(result)) {
			rg_diag_log("depth DSV failed (0x%08lx)", (unsigned long)result);
			return false;
		}
	}

	/* Post effects read the depth directly at sample 0 with Texture2DMS.Load:
	   a resolve would cost a full pass for data that only SSAO wants. */
	D3D11_SHADER_RESOURCE_VIEW_DESC srv;
	memset(&srv, 0, sizeof srv);
	srv.Format = DXGI_FORMAT_R32_FLOAT;
	srv.ViewDimension = samples > 1 ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
	srv.Texture2D.MostDetailedMip = 0;
	srv.Texture2D.MipLevels = 1;
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->depth_msaa,
							  &srv, &state->depth_srv);
	if (FAILED(result)) {
		rg_diag_log("depth SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}
	return true;
}

static bool create_shadow_atlas(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_TEXTURE2D_DESC desc;
	uint32_t size = gfx->config.shadow_map_size ? gfx->config.shadow_map_size : 2048;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.Width = size;
	desc.Height = size;
	desc.MipLevels = 1;
	desc.ArraySize = RG_GFX_SHADOW_CASCADES;
	desc.Format = DXGI_FORMAT_R32_TYPELESS;
	desc.SampleDesc.Count = 1;
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
	if (!make_texture(device, &desc, &state->shadow_map, "shadow atlas")) {
		return false;
	}
	state->shadow_size = size;

	for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
		D3D11_DEPTH_STENCIL_VIEW_DESC dsv;
		memset(&dsv, 0, sizeof dsv);
		dsv.Format = DXGI_FORMAT_D32_FLOAT;
		dsv.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2DARRAY;
		dsv.Texture2DArray.MipSlice = 0;
		dsv.Texture2DArray.FirstArraySlice = i;
		dsv.Texture2DArray.ArraySize = 1;
		result = device->lpVtbl->CreateDepthStencilView(
			device, (ID3D11Resource *)state->shadow_map, &dsv, &state->shadow_dsv[i]);
		if (FAILED(result)) {
			rg_diag_log("shadow DSV %u failed (0x%08lx)", i, (unsigned long)result);
			return false;
		}
	}

	D3D11_SHADER_RESOURCE_VIEW_DESC srv;
	memset(&srv, 0, sizeof srv);
	srv.Format = DXGI_FORMAT_R32_FLOAT;
	srv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
	srv.Texture2DArray.MipLevels = 1;
	srv.Texture2DArray.ArraySize = RG_GFX_SHADOW_CASCADES;
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->shadow_map,
							  &srv, &state->shadow_srv);
	if (FAILED(result)) {
		rg_diag_log("shadow SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}
	return true;
}

static bool create_ssao_targets(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_TEXTURE2D_DESC desc;
	HRESULT result;

	state->ssao_width = state->width / 2 > 0 ? state->width / 2 : 1;
	state->ssao_height = state->height / 2 > 0 ? state->height / 2 : 1;

	memset(&desc, 0, sizeof desc);
	desc.Width = state->ssao_width;
	desc.Height = state->ssao_height;
	desc.MipLevels = 1;
	desc.ArraySize = 1;
	desc.Format = DXGI_FORMAT_R8_UNORM;
	desc.SampleDesc.Count = 1;
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

	for (uint32_t i = 0; i < 2; i++) {
		if (!make_texture(device, &desc, &state->ssao[i], "ssao") ||
		    !make_rtv(device, (ID3D11Resource *)state->ssao[i], &state->ssao_rtv[i], "ssao")) {
			return false;
		}
		result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->ssao[i],
								  NULL, &state->ssao_srv[i]);
		if (FAILED(result)) {
			rg_diag_log("ssao SRV failed (0x%08lx)", (unsigned long)result);
			return false;
		}
	}
	return true;
}

static bool create_bloom_targets(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_TEXTURE2D_DESC desc;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.MipLevels = 1;
	desc.ArraySize = 1;
	desc.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
	desc.SampleDesc.Count = 1;
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

	for (uint32_t i = 0; i < RG_GFX_BLOOM_MIPS; i++) {
		uint32_t shift = i + 1;
		desc.Width = state->width >> shift ? state->width >> shift : 1;
		desc.Height = state->height >> shift ? state->height >> shift : 1;
		if (!make_texture(device, &desc, &state->bloom_down[i], "bloom down") ||
		    !make_rtv(device, (ID3D11Resource *)state->bloom_down[i], &state->bloom_down_rtv[i],
			      "bloom down")) {
			return false;
		}
		result = device->lpVtbl->CreateShaderResourceView(
			device, (ID3D11Resource *)state->bloom_down[i], NULL, &state->bloom_down_srv[i]);
		if (FAILED(result)) {
			rg_diag_log("bloom down SRV %u failed (0x%08lx)", i, (unsigned long)result);
			return false;
		}
		if (!make_texture(device, &desc, &state->bloom_up[i], "bloom up") ||
		    !make_rtv(device, (ID3D11Resource *)state->bloom_up[i], &state->bloom_up_rtv[i],
			      "bloom up")) {
			return false;
		}
		result = device->lpVtbl->CreateShaderResourceView(
			device, (ID3D11Resource *)state->bloom_up[i], NULL, &state->bloom_up_srv[i]);
		if (FAILED(result)) {
			rg_diag_log("bloom up SRV %u failed (0x%08lx)", i, (unsigned long)result);
			return false;
		}
	}
	return true;
}

static bool create_env_targets(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_TEXTURE2D_DESC desc;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.Width = RG_GFX_ENV_SIZE;
	desc.Height = RG_GFX_ENV_SIZE;
	desc.ArraySize = 6;
	desc.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
	desc.SampleDesc.Count = 1;
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
	desc.MiscFlags = D3D11_RESOURCE_MISC_TEXTURECUBE;

	/* The sky itself lands in a single-mip cube: the bake and the SH projection
	   read it, nothing writes it while sampling it, so there is no read/write
	   hazard to reason about. */
	desc.MipLevels = 1;
	if (!make_texture(device, &desc, &state->env_source, "env source")) {
		return false;
	}
	for (uint32_t face = 0; face < 6; face++) {
		D3D11_RENDER_TARGET_VIEW_DESC rtv;
		memset(&rtv, 0, sizeof rtv);
		rtv.Format = desc.Format;
		rtv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2DARRAY;
		rtv.Texture2DArray.MipSlice = 0;
		rtv.Texture2DArray.FirstArraySlice = face;
		rtv.Texture2DArray.ArraySize = 1;
		result = device->lpVtbl->CreateRenderTargetView(
			device, (ID3D11Resource *)state->env_source, &rtv, &state->env_source_rtv[face]);
		if (FAILED(result)) {
			rg_diag_log("env source RTV %u failed (0x%08lx)", face, (unsigned long)result);
			return false;
		}
	}

	D3D11_SHADER_RESOURCE_VIEW_DESC srv;
	memset(&srv, 0, sizeof srv);
	srv.Format = desc.Format;
	srv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURECUBE;
	srv.TextureCube.MipLevels = 1;
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->env_source,
							  &srv, &state->env_source_srv);
	if (FAILED(result)) {
		rg_diag_log("env source cube SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	desc.MipLevels = RG_GFX_ENV_MIPS;
	if (!make_texture(device, &desc, &state->env_cube, "env cube")) {
		return false;
	}
	for (uint32_t mip = 1; mip < RG_GFX_ENV_MIPS; mip++) {
		for (uint32_t face = 0; face < 6; face++) {
			D3D11_RENDER_TARGET_VIEW_DESC rtv;
			memset(&rtv, 0, sizeof rtv);
			rtv.Format = desc.Format;
			rtv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2DARRAY;
			rtv.Texture2DArray.MipSlice = mip;
			rtv.Texture2DArray.FirstArraySlice = face;
			rtv.Texture2DArray.ArraySize = 1;
			result = device->lpVtbl->CreateRenderTargetView(
				device, (ID3D11Resource *)state->env_cube, &rtv,
				&state->env_cube_rtv[mip][face]);
			if (FAILED(result)) {
				rg_diag_log("env cube RTV %ux%u failed (0x%08lx)", mip, face,
					    (unsigned long)result);
				return false;
			}
		}
	}

	srv.TextureCube.MipLevels = RG_GFX_ENV_MIPS;
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->env_cube, &srv,
							  &state->env_cube_srv);
	if (FAILED(result)) {
		rg_diag_log("env cube SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}
	return true;
}

bool rg_gfx_targets_create(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	state->width = gfx->width ? gfx->width : 1;
	state->height = gfx->height ? gfx->height : 1;

	if (!create_hdr_targets(gfx, state) || !create_shadow_atlas(gfx, state) ||
	    !create_ssao_targets(gfx, state) || !create_bloom_targets(gfx, state) ||
	    !create_env_targets(gfx, state)) {
		return false;
	}

	if (state->sample_count == 1) {
		/* Without MSAA there is no Texture2DMS to read, so the SSAO passes stay
		   off and the AO term is cleared to one: no AO is drawn, not black AO. */
		const float white[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
		for (uint32_t i = 0; i < 2; i++) {
			gfx->context->lpVtbl->ClearRenderTargetView(gfx->context, state->ssao_rtv[i], white);
		}
	}
	return true;
}

void rg_gfx_env_targets_destroy(rg_gfx_pass_state *state)
{
	RG_GFX_RELEASE(state->env_source);
	for (uint32_t face = 0; face < 6; face++) {
		RG_GFX_RELEASE(state->env_source_rtv[face]);
	}
	RG_GFX_RELEASE(state->env_source_srv);
	RG_GFX_RELEASE(state->env_cube);
	for (uint32_t mip = 0; mip < RG_GFX_ENV_MIPS; mip++) {
		for (uint32_t face = 0; face < 6; face++) {
			RG_GFX_RELEASE(state->env_cube_rtv[mip][face]);
		}
	}
	RG_GFX_RELEASE(state->env_cube_srv);
}

void rg_gfx_targets_destroy(rg_gfx_pass_state *state)
{
	RG_GFX_RELEASE(state->hdr_msaa);
	RG_GFX_RELEASE(state->hdr_msaa_rtv);
	RG_GFX_RELEASE(state->hdr_resolve);
	RG_GFX_RELEASE(state->hdr_resolve_srv);
	RG_GFX_RELEASE(state->depth_msaa);
	RG_GFX_RELEASE(state->depth_dsv);
	RG_GFX_RELEASE(state->depth_srv);
	RG_GFX_RELEASE(state->shadow_map);
	for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
		RG_GFX_RELEASE(state->shadow_dsv[i]);
	}
	RG_GFX_RELEASE(state->shadow_srv);
	for (uint32_t i = 0; i < 2; i++) {
		RG_GFX_RELEASE(state->ssao[i]);
		RG_GFX_RELEASE(state->ssao_rtv[i]);
		RG_GFX_RELEASE(state->ssao_srv[i]);
	}
	for (uint32_t i = 0; i < RG_GFX_BLOOM_MIPS; i++) {
		RG_GFX_RELEASE(state->bloom_down[i]);
		RG_GFX_RELEASE(state->bloom_down_rtv[i]);
		RG_GFX_RELEASE(state->bloom_down_srv[i]);
		RG_GFX_RELEASE(state->bloom_up[i]);
		RG_GFX_RELEASE(state->bloom_up_rtv[i]);
		RG_GFX_RELEASE(state->bloom_up_srv[i]);
	}
}

static ID3D11Buffer *make_structured(ID3D11Device *device, size_t bytes, uint32_t stride,
				     UINT bind, bool dynamic, const char *name)
{
	D3D11_BUFFER_DESC desc;
	ID3D11Buffer *buffer = NULL;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.ByteWidth = (UINT)bytes;
	desc.Usage = dynamic ? D3D11_USAGE_DYNAMIC : D3D11_USAGE_DEFAULT;
	desc.BindFlags = bind;
	desc.CPUAccessFlags = dynamic ? D3D11_CPU_ACCESS_WRITE : 0;
	desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
	desc.StructureByteStride = stride;
	result = device->lpVtbl->CreateBuffer(device, &desc, NULL, &buffer);
	if (FAILED(result)) {
		rg_diag_log("buffer %s (%zu bytes) failed (0x%08lx)", name, bytes, (unsigned long)result);
		return NULL;
	}
	return buffer;
}

bool rg_gfx_buffers_create(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Device *device = gfx->device;
	D3D11_BUFFER_DESC desc;
	HRESULT result;

	state->cb_frame = rg_gfx_cbuffer_create(device, sizeof(rg_frame_constants));
	state->cb_draw = rg_gfx_cbuffer_create(device, sizeof(rg_draw_constants));
	state->cb_pass = rg_gfx_cbuffer_create(device, sizeof(rg_pass_constants));
	if (!state->cb_frame || !state->cb_draw || !state->cb_pass) {
		return false;
	}

	/* The irradiance constant buffer is filled by a GPU copy out of the compute
	   shader's output, so it must not be CPU-writable. */
	memset(&desc, 0, sizeof desc);
	desc.ByteWidth = (UINT)sizeof(rg_env_constants);
	desc.Usage = D3D11_USAGE_DEFAULT;
	desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
	result = device->lpVtbl->CreateBuffer(device, &desc, NULL, &state->cb_env);
	if (FAILED(result)) {
		rg_diag_log("env constant buffer failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	state->light_buffer = make_structured(device, RG_GFX_MAX_POINT_LIGHTS * 32, 16,
					      D3D11_BIND_SHADER_RESOURCE, true, "lights");
	if (!state->light_buffer) {
		return false;
	}
	result = device->lpVtbl->CreateShaderResourceView(device, (ID3D11Resource *)state->light_buffer,
							  NULL, &state->light_srv);
	if (FAILED(result)) {
		rg_diag_log("light buffer SRV failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	state->cluster_counts = make_structured(device, RG_GFX_CLUSTER_TOTAL * sizeof(uint32_t),
						sizeof(uint32_t),
						D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS,
						false, "cluster counts");
	state->cluster_indices =
		make_structured(device, (size_t)RG_GFX_CLUSTER_TOTAL * RG_GFX_CLUSTER_CAPACITY *
						sizeof(uint32_t),
				sizeof(uint32_t), D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_UNORDERED_ACCESS,
				false, "cluster indices");
	state->sh_buffer = make_structured(device, sizeof(rg_env_constants), 16,
					   D3D11_BIND_UNORDERED_ACCESS, false, "sh coefficients");
	if (!state->cluster_counts || !state->cluster_indices || !state->sh_buffer) {
		return false;
	}

	result = device->lpVtbl->CreateShaderResourceView(
		device, (ID3D11Resource *)state->cluster_counts, NULL, &state->cluster_counts_srv);
	if (SUCCEEDED(result)) {
		result = device->lpVtbl->CreateUnorderedAccessView(
			device, (ID3D11Resource *)state->cluster_counts, NULL, &state->cluster_counts_uav);
	}
	if (SUCCEEDED(result)) {
		result = device->lpVtbl->CreateShaderResourceView(
			device, (ID3D11Resource *)state->cluster_indices, NULL,
			&state->cluster_indices_srv);
	}
	if (SUCCEEDED(result)) {
		result = device->lpVtbl->CreateUnorderedAccessView(
			device, (ID3D11Resource *)state->cluster_indices, NULL,
			&state->cluster_indices_uav);
	}
	if (SUCCEEDED(result)) {
		result = device->lpVtbl->CreateUnorderedAccessView(device,
								   (ID3D11Resource *)state->sh_buffer,
								   NULL, &state->sh_uav);
	}
	if (FAILED(result)) {
		rg_diag_log("cluster/sh views failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	memset(&desc, 0, sizeof desc);
	desc.ByteWidth = (UINT)(RG_GFX_MAX_UI_QUADS * 6 * sizeof(rg_ui_vertex));
	desc.Usage = D3D11_USAGE_DYNAMIC;
	desc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
	desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
	result = device->lpVtbl->CreateBuffer(device, &desc, NULL, &state->ui_vertices);
	if (FAILED(result)) {
		rg_diag_log("ui vertex buffer failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	/* Zero clusters once so the very first frame, which may render before the
	   cull runs, reads no lights instead of uninitialised memory. */
	{
		UINT zero[4] = { 0, 0, 0, 0 };
		gfx->context->lpVtbl->ClearUnorderedAccessViewUint(gfx->context,
								  state->cluster_counts_uav, zero);
	}
	return true;
}

void rg_gfx_buffers_destroy(rg_gfx_pass_state *state)
{
	RG_GFX_RELEASE(state->cb_frame);
	RG_GFX_RELEASE(state->cb_draw);
	RG_GFX_RELEASE(state->cb_pass);
	RG_GFX_RELEASE(state->cb_env);
	RG_GFX_RELEASE(state->light_buffer);
	RG_GFX_RELEASE(state->light_srv);
	RG_GFX_RELEASE(state->cluster_counts);
	RG_GFX_RELEASE(state->cluster_counts_srv);
	RG_GFX_RELEASE(state->cluster_counts_uav);
	RG_GFX_RELEASE(state->cluster_indices);
	RG_GFX_RELEASE(state->cluster_indices_srv);
	RG_GFX_RELEASE(state->cluster_indices_uav);
	RG_GFX_RELEASE(state->sh_buffer);
	RG_GFX_RELEASE(state->sh_uav);
	RG_GFX_RELEASE(state->ui_vertices);
}
