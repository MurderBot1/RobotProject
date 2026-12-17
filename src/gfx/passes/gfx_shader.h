#ifndef RG_GFX_SHADER_H
#define RG_GFX_SHADER_H

/* Shader and pipeline-object ownership.
 *
 * Every shader in the renderer is compiled at start-up from the C string
 * literals in shaders.h, so a shipped build carries every program it will ever
 * run and there is no content directory to find, patch or lose. Compile
 * failures print the compiler's own message through rg_diag_log.
 *
 * The pipeline library holds the immutable D3D11 objects: shaders, input
 * layouts, samplers, rasterizer/depth-stencil/blend states. Created once per
 * device, never touched per frame.
 */

#include <d3d11.h>
#include <stdbool.h>

typedef enum {
	RG_SHADER_VS,
	RG_SHADER_PS,
	RG_SHADER_CS
} rg_shader_stage;

/* Compiles `prelude` + `extra` + `body` as one translation unit; `extra` may be
   NULL and carries the blocks only some passes need (the surface shade). The
   chunks are concatenated into a static buffer, which is why this is main-thread
   only like the rest of the renderer. On failure the compiler diagnostic is
   logged and *out_blob is NULL. */
bool rg_shader_compile(const char *name, const char *prelude, const char *extra, const char *body,
		       rg_shader_stage stage, ID3DBlob **out_blob);

typedef struct {
	/* Vertex shaders. */
	ID3D11VertexShader *vs_mesh;
	ID3D11VertexShader *vs_shadow;
	ID3D11VertexShader *vs_fullscreen;
	ID3D11VertexShader *vs_ui;
	/* Pixel shaders. */
	ID3D11PixelShader *ps_opaque;
	ID3D11PixelShader *ps_transparent;
	ID3D11PixelShader *ps_sky;
	ID3D11PixelShader *ps_sky_cube;
	ID3D11PixelShader *ps_prefilter;
	ID3D11PixelShader *ps_ssao;
	ID3D11PixelShader *ps_ssao_blur;
	ID3D11PixelShader *ps_bloom_down;
	ID3D11PixelShader *ps_bloom_up;
	ID3D11PixelShader *ps_tonemap;
	ID3D11PixelShader *ps_ui;
	/* Compute shaders. */
	ID3D11ComputeShader *cs_cluster_count;
	ID3D11ComputeShader *cs_cluster_fill;
	ID3D11ComputeShader *cs_sh_project;

	ID3D11InputLayout *layout_mesh;
	ID3D11InputLayout *layout_ui;

	/* Samplers the pass layer owns: the device layer's three do not cover a
	   comparison sampler or point filtering, and shadows and SSAO need both. */
	ID3D11SamplerState *sampler_shadow_compare;
	ID3D11SamplerState *sampler_point;

	ID3D11RasterizerState *rs_solid;
	ID3D11RasterizerState *rs_nocull;
	ID3D11RasterizerState *rs_wireframe;
	ID3D11RasterizerState *rs_shadow;
	ID3D11DepthStencilState *ds_depth_write;
	ID3D11DepthStencilState *ds_depth_equal;
	ID3D11DepthStencilState *ds_depth_less_equal;
	ID3D11DepthStencilState *ds_depth_none;
	ID3D11BlendState *bs_alpha;
	ID3D11BlendState *bs_none;
} rg_pipeline_library;

bool rg_pipeline_create(ID3D11Device *device, rg_pipeline_library *library);
void rg_pipeline_destroy(rg_pipeline_library *library);

#endif
