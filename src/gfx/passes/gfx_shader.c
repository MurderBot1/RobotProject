#include "gfx_shader.h"

#include <d3dcompiler.h>
#include <stddef.h>
#include <string.h>

#include "diag.h"
#include "shaders.h"

/* Release builds keep the optimiser at level 3; debug builds keep every
   expression intact so the HLSL debugger (and the error messages) point at the
   source line the author wrote. */
#ifdef NDEBUG
#define RG_SHADER_FLAGS (D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_OPTIMIZATION_LEVEL3)
#else
#define RG_SHADER_FLAGS                                                                          \
	(D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION)
#endif

/* One scratch buffer for prelude + body. The renderer is main-thread only and
   compiles a fixed set of shaders once, so this keeps start-up allocation-free
   without threading a buffer through every call. */
static char s_source[192 * 1024];

static const char *stage_entry(rg_shader_stage stage)
{
	switch (stage) {
	case RG_SHADER_VS:
		return "vs_main";
	case RG_SHADER_PS:
		return "ps_main";
	case RG_SHADER_CS:
		return "cs_main";
	}
	return "vs_main";
}

static const char *stage_target(rg_shader_stage stage)
{
	switch (stage) {
	case RG_SHADER_VS:
		return "vs_5_0";
	case RG_SHADER_PS:
		return "ps_5_0";
	case RG_SHADER_CS:
		return "cs_5_0";
	}
	return "vs_5_0";
}

bool rg_shader_compile(const char *name, const char *prelude, const char *extra, const char *body,
		       rg_shader_stage stage, ID3DBlob **out_blob)
{
	const char *chunks[3] = { prelude, extra, body };
	size_t length = 0;
	for (size_t i = 0; i < 3; ++i) {
		if (!chunks[i]) {
			continue;
		}
		size_t chunk_length = strlen(chunks[i]);
		if (length + chunk_length + 2 > sizeof s_source) {
			rg_diag_log("shader %s: source does not fit the compile buffer", name);
			return false;
		}
		memcpy(s_source + length, chunks[i], chunk_length);
		length += chunk_length;
		s_source[length++] = '\n';
	}
	s_source[length] = '\0';

	ID3DBlob *error_blob = NULL;
	HRESULT result = D3DCompile(s_source, length, name, NULL, NULL, stage_entry(stage),
				    stage_target(stage), RG_SHADER_FLAGS, 0, out_blob, &error_blob);
	if (FAILED(result)) {
		if (error_blob) {
			const char *text = (const char *)error_blob->lpVtbl->GetBufferPointer(error_blob);
			/* The compiler reports every error it found, one per line, with the
			   shader name it was handed; logging the whole blob keeps the line
			   numbers intact for whoever has to fix the HLSL. */
			rg_diag_log("shader %s failed (0x%08lx):\n%s", name, (unsigned long)result,
				    text ? text : "(no diagnostic)");
			error_blob->lpVtbl->Release(error_blob);
		} else {
			rg_diag_log("shader %s failed (0x%08lx) with no diagnostic", name,
				    (unsigned long)result);
		}
		*out_blob = NULL;
		return false;
	}

	if (error_blob) {
		error_blob->lpVtbl->Release(error_blob);
	}
	return true;
}

static bool compile_vs(ID3D11Device *device, const char *name, const char *body,
		       ID3D11VertexShader **out_shader, ID3DBlob **out_blob)
{
	ID3DBlob *blob = NULL;
	if (!rg_shader_compile(name, RG_SHADER_COMMON, NULL, body, RG_SHADER_VS, &blob)) {
		return false;
	}
	HRESULT result = device->lpVtbl->CreateVertexShader(device, blob->lpVtbl->GetBufferPointer(blob),
							    blob->lpVtbl->GetBufferSize(blob), NULL,
							    out_shader);
	if (FAILED(result)) {
		rg_diag_log("CreateVertexShader(%s) failed (0x%08lx)", name, (unsigned long)result);
		blob->lpVtbl->Release(blob);
		return false;
	}
	if (out_blob) {
		*out_blob = blob;
	} else {
		blob->lpVtbl->Release(blob);
	}
	return true;
}

static bool compile_ps(ID3D11Device *device, const char *name, const char *extra, const char *body,
		       ID3D11PixelShader **out_shader)
{
	ID3DBlob *blob = NULL;
	if (!rg_shader_compile(name, RG_SHADER_COMMON, extra, body, RG_SHADER_PS, &blob)) {
		return false;
	}
	HRESULT result = device->lpVtbl->CreatePixelShader(device, blob->lpVtbl->GetBufferPointer(blob),
							   blob->lpVtbl->GetBufferSize(blob), NULL,
							   out_shader);
	blob->lpVtbl->Release(blob);
	if (FAILED(result)) {
		rg_diag_log("CreatePixelShader(%s) failed (0x%08lx)", name, (unsigned long)result);
		return false;
	}
	return true;
}

static bool compile_cs(ID3D11Device *device, const char *name, const char *body,
		       ID3D11ComputeShader **out_shader)
{
	ID3DBlob *blob = NULL;
	if (!rg_shader_compile(name, RG_SHADER_COMMON, NULL, body, RG_SHADER_CS, &blob)) {
		return false;
	}
	HRESULT result = device->lpVtbl->CreateComputeShader(device, blob->lpVtbl->GetBufferPointer(blob),
							     blob->lpVtbl->GetBufferSize(blob), NULL,
							     out_shader);
	blob->lpVtbl->Release(blob);
	if (FAILED(result)) {
		rg_diag_log("CreateComputeShader(%s) failed (0x%08lx)", name, (unsigned long)result);
		return false;
	}
	return true;
}

static const D3D11_INPUT_ELEMENT_DESC k_mesh_layout[] = {
	{ "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	{ "NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	{ "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	{ "TANGENT", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 32, D3D11_INPUT_PER_VERTEX_DATA, 0 },
};

static const D3D11_INPUT_ELEMENT_DESC k_ui_layout[] = {
	{ "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	{ "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 8, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	{ "COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 16, D3D11_INPUT_PER_VERTEX_DATA, 0 },
};

static bool create_samplers(ID3D11Device *device, rg_pipeline_library *library)
{
	D3D11_SAMPLER_DESC desc;
	memset(&desc, 0, sizeof desc);
	desc.Filter = D3D11_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT;
	desc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
	desc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
	desc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
	desc.ComparisonFunc = D3D11_COMPARISON_LESS_EQUAL;
	desc.MaxAnisotropy = 1;
	desc.MaxLOD = D3D11_FLOAT32_MAX;
	if (FAILED(device->lpVtbl->CreateSamplerState(device, &desc, &library->sampler_shadow_compare))) {
		rg_diag_log("CreateSamplerState(shadow comparison) failed");
		return false;
	}

	desc.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
	desc.ComparisonFunc = D3D11_COMPARISON_NEVER;
	if (FAILED(device->lpVtbl->CreateSamplerState(device, &desc, &library->sampler_point))) {
		rg_diag_log("CreateSamplerState(point clamp) failed");
		return false;
	}
	return true;
}

static bool create_rasterizers(ID3D11Device *device, rg_pipeline_library *library)
{
	D3D11_RASTERIZER_DESC desc;
	memset(&desc, 0, sizeof desc);
	/* Every mesh in the project is wound counter-clockwise when seen from the
	   front (rg_mesh_gen's contract), so this has to agree with it. Getting it
	   backwards does not look obviously wrong on a heightfield, which is what
	   made it so hard to spot: culling the top drops the far side's underside
	   into view instead, at the same colour but with the wrong depth, which is
	   where the shadow acne and the washed-out terrain were coming from. */
	desc.FillMode = D3D11_FILL_SOLID;
	desc.CullMode = D3D11_CULL_BACK;
	desc.FrontCounterClockwise = TRUE;
	desc.DepthClipEnable = TRUE;
	if (FAILED(device->lpVtbl->CreateRasterizerState(device, &desc, &library->rs_solid))) {
		rg_diag_log("CreateRasterizerState(solid) failed");
		return false;
	}

	desc.CullMode = D3D11_CULL_NONE;
	if (FAILED(device->lpVtbl->CreateRasterizerState(device, &desc, &library->rs_nocull))) {
		rg_diag_log("CreateRasterizerState(no cull) failed");
		return false;
	}

	desc.FillMode = D3D11_FILL_WIREFRAME;
	if (FAILED(device->lpVtbl->CreateRasterizerState(device, &desc, &library->rs_wireframe))) {
		rg_diag_log("CreateRasterizerState(wireframe) failed");
		return false;
	}

	/* Shadow casters: both faces are drawn so single-sided geometry still casts.
	   Depth bias is left alone here: the razor is the shader's normal offset plus
	   its depth bias, both of which move the comparison the right way, and a
	   second bias with the opposite sign here would fight them. */
	desc.FillMode = D3D11_FILL_SOLID;
	desc.CullMode = D3D11_CULL_NONE;
	desc.SlopeScaledDepthBias = 0.0f;
	desc.DepthBias = 0;
	desc.DepthBiasClamp = 0.0f;
	if (FAILED(device->lpVtbl->CreateRasterizerState(device, &desc, &library->rs_shadow))) {
		rg_diag_log("CreateRasterizerState(shadow) failed");
		return false;
	}
	return true;
}

static bool create_depth_states(ID3D11Device *device, rg_pipeline_library *library)
{
	D3D11_DEPTH_STENCIL_DESC desc;
	memset(&desc, 0, sizeof desc);
	desc.DepthEnable = TRUE;
	desc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
	desc.DepthFunc = D3D11_COMPARISON_LESS;
	desc.StencilEnable = FALSE;
	if (FAILED(device->lpVtbl->CreateDepthStencilState(device, &desc, &library->ds_depth_write))) {
		rg_diag_log("CreateDepthStencilState(depth write) failed");
		return false;
	}

	/* The opaque pass after a depth prepass: the prepass already resolved the
	   surface it wants, so only the exact same depth may shade that pixel. */
	desc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
	desc.DepthFunc = D3D11_COMPARISON_EQUAL;
	if (FAILED(device->lpVtbl->CreateDepthStencilState(device, &desc, &library->ds_depth_equal))) {
		rg_diag_log("CreateDepthStencilState(depth equal) failed");
		return false;
	}

	desc.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
	if (FAILED(device->lpVtbl->CreateDepthStencilState(device, &desc, &library->ds_depth_less_equal))) {
		rg_diag_log("CreateDepthStencilState(depth less-equal) failed");
		return false;
	}

	desc.DepthEnable = FALSE;
	if (FAILED(device->lpVtbl->CreateDepthStencilState(device, &desc, &library->ds_depth_none))) {
		rg_diag_log("CreateDepthStencilState(depth off) failed");
		return false;
	}
	return true;
}

static bool create_blend_states(ID3D11Device *device, rg_pipeline_library *library)
{
	D3D11_BLEND_DESC desc;
	memset(&desc, 0, sizeof desc);
	desc.RenderTarget[0].BlendEnable = FALSE;
	desc.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE;
	desc.RenderTarget[0].DestBlend = D3D11_BLEND_ZERO;
	desc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
	desc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
	desc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
	desc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
	desc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
	if (FAILED(device->lpVtbl->CreateBlendState(device, &desc, &library->bs_none))) {
		rg_diag_log("CreateBlendState(opaque) failed");
		return false;
	}

	desc.RenderTarget[0].BlendEnable = TRUE;
	desc.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
	desc.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
	desc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
	desc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
	if (FAILED(device->lpVtbl->CreateBlendState(device, &desc, &library->bs_alpha))) {
		rg_diag_log("CreateBlendState(alpha) failed");
		return false;
	}
	return true;
}

bool rg_pipeline_create(ID3D11Device *device, rg_pipeline_library *library)
{
	memset(library, 0, sizeof *library);

	if (!compile_ps(device, "opaque", RG_SHADER_SURFACE_SHADE, RG_SHADER_OPAQUE_PS, &library->ps_opaque) ||
	    !compile_ps(device, "transparent", RG_SHADER_SURFACE_SHADE, RG_SHADER_TRANSPARENT_PS, &library->ps_transparent) ||
	    !compile_ps(device, "sky", NULL, RG_SHADER_SKY_PS, &library->ps_sky) ||
	    !compile_ps(device, "sky_cube", NULL, RG_SHADER_SKY_CUBE_PS, &library->ps_sky_cube) ||
	    !compile_ps(device, "env_prefilter", NULL, RG_SHADER_PREFILTER_PS, &library->ps_prefilter) ||
	    !compile_ps(device, "ssao", NULL, RG_SHADER_SSAO_PS, &library->ps_ssao) ||
	    !compile_ps(device, "ssao_blur", NULL, RG_SHADER_SSAO_BLUR_PS, &library->ps_ssao_blur) ||
	    !compile_ps(device, "bloom_down", NULL, RG_SHADER_BLOOM_DOWN_PS, &library->ps_bloom_down) ||
	    !compile_ps(device, "bloom_up", NULL, RG_SHADER_BLOOM_UP_PS, &library->ps_bloom_up) ||
	    !compile_ps(device, "tonemap", NULL, RG_SHADER_TONEMAP_PS, &library->ps_tonemap) ||
	    !compile_ps(device, "ui", NULL, RG_SHADER_UI_PS, &library->ps_ui)) {
		return false;
	}

	ID3DBlob *mesh_blob = NULL;
	ID3DBlob *ui_blob = NULL;
	if (!compile_vs(device, "mesh", RG_SHADER_MESH_VS, &library->vs_mesh, &mesh_blob) ||
	    !compile_vs(device, "shadow", RG_SHADER_SHADOW_VS, &library->vs_shadow, NULL) ||
	    !compile_vs(device, "fullscreen", RG_SHADER_FULLSCREEN_VS, &library->vs_fullscreen, NULL) ||
	    !compile_vs(device, "ui", RG_SHADER_UI_VS, &library->vs_ui, &ui_blob)) {
		if (mesh_blob) {
			mesh_blob->lpVtbl->Release(mesh_blob);
		}
		if (ui_blob) {
			ui_blob->lpVtbl->Release(ui_blob);
		}
		return false;
	}

	HRESULT result = device->lpVtbl->CreateInputLayout(
		device, k_mesh_layout, (UINT)(sizeof k_mesh_layout / sizeof k_mesh_layout[0]),
		mesh_blob->lpVtbl->GetBufferPointer(mesh_blob),
		mesh_blob->lpVtbl->GetBufferSize(mesh_blob), &library->layout_mesh);
	mesh_blob->lpVtbl->Release(mesh_blob);
	if (FAILED(result)) {
		rg_diag_log("CreateInputLayout(mesh) failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	result = device->lpVtbl->CreateInputLayout(
		device, k_ui_layout, (UINT)(sizeof k_ui_layout / sizeof k_ui_layout[0]),
		ui_blob->lpVtbl->GetBufferPointer(ui_blob), ui_blob->lpVtbl->GetBufferSize(ui_blob),
		&library->layout_ui);
	ui_blob->lpVtbl->Release(ui_blob);
	if (FAILED(result)) {
		rg_diag_log("CreateInputLayout(ui) failed (0x%08lx)", (unsigned long)result);
		return false;
	}

	if (!compile_cs(device, "cluster_count", RG_SHADER_CLUSTER_COUNT_CS,
			&library->cs_cluster_count) ||
	    !compile_cs(device, "cluster_fill", RG_SHADER_CLUSTER_FILL_CS, &library->cs_cluster_fill) ||
	    !compile_cs(device, "sh_project", RG_SHADER_SH_PROJECT_CS, &library->cs_sh_project)) {
		return false;
	}

	if (!create_samplers(device, library) || !create_rasterizers(device, library) ||
	    !create_depth_states(device, library) || !create_blend_states(device, library)) {
		return false;
	}

	rg_diag_log("gfx: %u shaders compiled from source", 18u);
	return true;
}

#define RG_RELEASE_OBJECT(p)                                                                     \
	do {                                                                                     \
		if (p) {                                                                         \
			((IUnknown *)(p))->lpVtbl->Release((IUnknown *)(p));                     \
			(p) = NULL;                                                              \
		}                                                                                \
	} while (0)

void rg_pipeline_destroy(rg_pipeline_library *library)
{
	RG_RELEASE_OBJECT(library->vs_mesh);
	RG_RELEASE_OBJECT(library->vs_shadow);
	RG_RELEASE_OBJECT(library->vs_fullscreen);
	RG_RELEASE_OBJECT(library->vs_ui);
	RG_RELEASE_OBJECT(library->ps_opaque);
	RG_RELEASE_OBJECT(library->ps_transparent);
	RG_RELEASE_OBJECT(library->ps_sky);
	RG_RELEASE_OBJECT(library->ps_sky_cube);
	RG_RELEASE_OBJECT(library->ps_prefilter);
	RG_RELEASE_OBJECT(library->ps_ssao);
	RG_RELEASE_OBJECT(library->ps_ssao_blur);
	RG_RELEASE_OBJECT(library->ps_bloom_down);
	RG_RELEASE_OBJECT(library->ps_bloom_up);
	RG_RELEASE_OBJECT(library->ps_tonemap);
	RG_RELEASE_OBJECT(library->ps_ui);
	RG_RELEASE_OBJECT(library->cs_cluster_count);
	RG_RELEASE_OBJECT(library->cs_cluster_fill);
	RG_RELEASE_OBJECT(library->cs_sh_project);
	RG_RELEASE_OBJECT(library->layout_mesh);
	RG_RELEASE_OBJECT(library->layout_ui);
	RG_RELEASE_OBJECT(library->sampler_shadow_compare);
	RG_RELEASE_OBJECT(library->sampler_point);
	RG_RELEASE_OBJECT(library->rs_solid);
	RG_RELEASE_OBJECT(library->rs_nocull);
	RG_RELEASE_OBJECT(library->rs_wireframe);
	RG_RELEASE_OBJECT(library->rs_shadow);
	RG_RELEASE_OBJECT(library->ds_depth_write);
	RG_RELEASE_OBJECT(library->ds_depth_equal);
	RG_RELEASE_OBJECT(library->ds_depth_less_equal);
	RG_RELEASE_OBJECT(library->ds_depth_none);
	RG_RELEASE_OBJECT(library->bs_alpha);
	RG_RELEASE_OBJECT(library->bs_none);
}
