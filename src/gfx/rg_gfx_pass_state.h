#ifndef RG_GFX_PASS_STATE_H
#define RG_GFX_PASS_STATE_H

/* Private state of the pass layer. Included only by the pass sources in
 * src/gfx/passes;
 * the device layer knows it as an opaque pointer through rg_gfx_internal.h.
 *
 *
 * Everything here is built from gfx->device and torn down with it. The constant
 * buffer structs below are the C half of the HLSL ones in shaders.h: the packing
 * is asserted at compile time, so a field added on one side without the other
 * fails to build instead of silently shifting every uniform. */

#include <d3d11.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rg_gfx_internal.h"
#include "rg_gfx_math.h"

#include "gfx_shader.h"

#define RG_GFX_BLOOM_MIPS 5
#define RG_GFX_ENV_SIZE 128
#define RG_GFX_ENV_MIPS 6
#define RG_GFX_ENV_PREFILTER_HIGH 96
#define RG_GFX_CLUSTER_CAPACITY 64
#define RG_GFX_CLUSTER_TOTAL (RG_GFX_CLUSTER_X * RG_GFX_CLUSTER_Y * RG_GFX_CLUSTER_Z)

#define RG_GFX_RELEASE(p)                                                                        \
	do {                                                                                     \
		if (p) {                                                                         \
			((IUnknown *)(p))->lpVtbl->Release((IUnknown *)(p));                     \
			(p) = NULL;                                                              \
		}                                                                                \
	} while (0)

/* b0: per-frame and per-view. Mirrors RGFrame in shaders.h. */
typedef struct {
	rg_mat4 view;
	rg_mat4 projection;
	rg_mat4 view_projection;
	rg_mat4 inv_view_projection;
	rg_mat4 inv_projection;
	rg_mat4 cascade_vp[RG_GFX_SHADOW_CASCADES];
	rg_vec4 camera_position;
	rg_vec4 screen_size;
	rg_vec4 cascade_splits;
	rg_vec4 cascade_texel;
	rg_vec4 shadow_params;
	rg_vec4 sun_direction;
	rg_vec4 sun_color;
	rg_vec4 atmosphere_zenith;
	rg_vec4 atmosphere_horizon;
	rg_vec4 atmosphere_ground;
	rg_vec4 cloud;
	rg_vec4 fog;
	rg_vec4 clip;
	rg_vec4 grade;
	rg_vec4 post;
	rg_vec4 lighting;
} rg_frame_constants;

/* b1: per draw. Mirrors RGDraw in shaders.h. */
typedef struct {
	rg_mat4 world;
	rg_mat4 world_inverse_transpose;
	rg_vec4 albedo_tint;
	rg_vec4 material;
	rg_vec4 material2;
	rg_vec4 material3;
} rg_draw_constants;

/* b2: per pass. Mirrors RGPass in shaders.h. */
typedef struct {
	rg_mat4 matrix;
	rg_vec4 p0;
	rg_vec4 p1;
} rg_pass_constants;

/* b3: SH9 irradiance, baked from the sky cube. Mirrors RGEnv in shaders.h. */
typedef struct {
	rg_vec4 sh[9];
} rg_env_constants;

/* A UI vertex: pixel position, atlas uv, colour already in display space. */
typedef struct {
	float x, y;
	float u, v;
	float r, g, b, a;
} rg_ui_vertex;

struct rg_gfx_pass_state {
	rg_gfx *owner;
	uint32_t width;
	uint32_t height;
	uint32_t sample_count;
	uint32_t shadow_size;

	/* --- size-dependent targets --- */
	ID3D11Texture2D *hdr_msaa;
	ID3D11RenderTargetView *hdr_msaa_rtv;
	ID3D11Texture2D *hdr_resolve;
	ID3D11ShaderResourceView *hdr_resolve_srv;
	ID3D11Texture2D *depth_msaa;
	ID3D11DepthStencilView *depth_dsv;
	ID3D11ShaderResourceView *depth_srv; /* Texture2DMS: post reads sample 0 with Load */

	ID3D11Texture2D *shadow_map;
	ID3D11DepthStencilView *shadow_dsv[RG_GFX_SHADOW_CASCADES];
	ID3D11ShaderResourceView *shadow_srv;

	ID3D11Texture2D *ssao[2];
	ID3D11RenderTargetView *ssao_rtv[2];
	ID3D11ShaderResourceView *ssao_srv[2];
	uint32_t ssao_width;
	uint32_t ssao_height;

	ID3D11Texture2D *bloom_down[RG_GFX_BLOOM_MIPS];
	ID3D11RenderTargetView *bloom_down_rtv[RG_GFX_BLOOM_MIPS];
	ID3D11ShaderResourceView *bloom_down_srv[RG_GFX_BLOOM_MIPS];
	ID3D11Texture2D *bloom_up[RG_GFX_BLOOM_MIPS];
	ID3D11RenderTargetView *bloom_up_rtv[RG_GFX_BLOOM_MIPS];
	ID3D11ShaderResourceView *bloom_up_srv[RG_GFX_BLOOM_MIPS];

	/* --- environment, size-independent --- */
	ID3D11Texture2D *env_source; /* sky only, one mip: what the bake and SH read */
	ID3D11RenderTargetView *env_source_rtv[6];
	ID3D11ShaderResourceView *env_source_srv;
	ID3D11Texture2D *env_cube;
	ID3D11RenderTargetView *env_cube_rtv[RG_GFX_ENV_MIPS][6];
	ID3D11ShaderResourceView *env_cube_srv;

	/* --- buffers --- */
	ID3D11Buffer *cb_frame;
	ID3D11Buffer *cb_draw;
	ID3D11Buffer *cb_pass;
	ID3D11Buffer *cb_env;
	ID3D11Buffer *light_buffer;
	ID3D11ShaderResourceView *light_srv;
	ID3D11Buffer *cluster_counts;
	ID3D11ShaderResourceView *cluster_counts_srv;
	ID3D11UnorderedAccessView *cluster_counts_uav;
	ID3D11Buffer *cluster_indices;
	ID3D11ShaderResourceView *cluster_indices_srv;
	ID3D11UnorderedAccessView *cluster_indices_uav;
	ID3D11Buffer *sh_buffer;
	ID3D11UnorderedAccessView *sh_uav;
	ID3D11Buffer *ui_vertices;

	/* --- pipeline objects --- */
	rg_pipeline_library pipeline;

	/* --- frame state --- */
	rg_frame_constants frame_constants;
	rg_draw_constants draw_constants;
	rg_pass_constants pass_constants;
	rg_env_constants env_constants;
	rg_mat4 cascade_matrix[RG_GFX_SHADOW_CASCADES];
	float cascade_split[RG_GFX_SHADOW_CASCADES];
	float cascade_texel[RG_GFX_SHADOW_CASCADES];
	uint32_t shadow_texel_size;
	uint32_t shadow_valid;
	uint32_t bloom_valid;
	uint32_t ssao_valid;
	uint32_t light_count;
	uint32_t frame_index;
	uint32_t wireframe;
	uint64_t env_signature;
	uint32_t env_baked;
	uint32_t ui_drawn_frame;
	int32_t ui_drawn; /* -1 until something is drawn, then the frame index */

	/* --- GPU timing --- */
	ID3D11Query *timing_disjoint[2];
	ID3D11Query *timing_start[2];
	ID3D11Query *timing_end[2];
	int32_t timing_slot;
	uint32_t timing_supported;
	uint32_t timing_frame;
	float gpu_frame_ms;
};

/* --- gfx_targets.c --- */
bool rg_gfx_targets_create(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_env_targets_destroy(rg_gfx_pass_state *state);
void rg_gfx_targets_destroy(rg_gfx_pass_state *state);
bool rg_gfx_buffers_create(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_buffers_destroy(rg_gfx_pass_state *state);
ID3D11Buffer *rg_gfx_cbuffer_create(ID3D11Device *device, size_t bytes);
bool rg_gfx_cbuffer_update(ID3D11DeviceContext *context, ID3D11Buffer *buffer, const void *data,
			   size_t bytes);

/* --- gfx_passes.c helpers used by every pass --- */
void rg_gfx_bind_viewport(rg_gfx_pass_state *state, const rg_gfx_view *view);
void rg_gfx_bind_rect(rg_gfx *gfx, float x, float y, float width, float height,
		      uint32_t target_width, uint32_t target_height);
void rg_gfx_draw_fullscreen(rg_gfx *gfx, rg_gfx_pass_state *state, ID3D11PixelShader *shader,
			    ID3D11DepthStencilState *depth, ID3D11RasterizerState *rasterizer);
void rg_gfx_bind_fullscreen(rg_gfx_pass_state *state);
void rg_gfx_upload_frame(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_fill_frame_constants(rg_gfx_pass_state *state, const rg_gfx_frame_params *params,
				 const rg_gfx_view *view);
void rg_gfx_upload_pass(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_bind_samplers(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_upload_draw(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_draw_item *item);

/* --- gfx_shadow.c --- */
void rg_gfx_shadow_setup(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view);
void rg_gfx_shadow_render(rg_gfx *gfx, rg_gfx_pass_state *state);

/* --- gfx_lighting.c --- */
void rg_gfx_light_cull(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view);
void rg_gfx_depth_prepass(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index);
void rg_gfx_opaque_render(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index,
			  bool depth_prepass);
void rg_gfx_transparent_render(rg_gfx *gfx, rg_gfx_pass_state *state, uint32_t view_index);

/* --- gfx_ssao.c --- */
void rg_gfx_ssao_render(rg_gfx *gfx, rg_gfx_pass_state *state);

/* --- gfx_sky.c --- */
void rg_gfx_sky_render(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_gfx_view *view);
bool rg_gfx_environment_bake(rg_gfx *gfx, rg_gfx_pass_state *state,
			     const rg_gfx_frame_params *params);

/* --- gfx_post.c --- */
void rg_gfx_bloom_render(rg_gfx *gfx, rg_gfx_pass_state *state);
void rg_gfx_tonemap_render(rg_gfx *gfx, rg_gfx_pass_state *state);

#endif
