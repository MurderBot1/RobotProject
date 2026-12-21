#ifndef RG_GFX_INTERNAL_H
#define RG_GFX_INTERNAL_H

/* Renderer internals, shared between the device/resource layer (gfx_device.c,
 * gfx_resources.c, gfx_frame.c, gfx_text.c) and the pass layer (gfx_passes*.c,
 * shaders). Never included by game code.
 *
 * Ownership split, so two people can work on this without collision:
 *   device layer  -> device, swapchain, backbuffer RTV, resource pools, draw
 *                    list, UI quads, capture, stats, resize
 *   pass layer    -> every render target, shader, pipeline and constant buffer,
 *                    plus the frame graph that renders into the backbuffer
 */

#include <windows.h>
#include <d3d11.h>
#include <d3d11_1.h>
#include <dxgi1_6.h>

#include "rg_gfx.h"

#define RG_GFX_MAX_DRAW_ITEMS 16384
#define RG_GFX_MAX_UI_QUADS 4096
#define RG_GFX_FONT_FIRST 32
#define RG_GFX_FONT_LAST 126
#define RG_GFX_FONT_COLUMNS 16
#define RG_GFX_CELL_WIDTH 16
#define RG_GFX_CELL_HEIGHT 16

typedef struct rg_gfx_pass_state rg_gfx_pass_state;

/* One resolved draw: renderer handles are already looked up, so the pass layer
 * never touches a pool. */
typedef struct {
	ID3D11Buffer *vertex_buffer;
	ID3D11Buffer *index_buffer;
	uint32_t index_count;
	uint32_t base_vertex;
	rg_mat4 transform;
	rg_vec3 bounds_center;
	float bounds_radius;
	uint32_t view_index;
	uint32_t shader_kind;
	uint32_t needs_shadow;
	uint32_t receives_shadow;
	uint32_t transparent;
	float view_depth;
	/* Material state, flattened. */
	rg_vec4 albedo_tint;
	rg_vec2 uv_scale;
	float world_uv_scale;
	float projection_sharpness;
	float slope_blend;
	uint32_t projection;
	float roughness;
	float metallic;
	float normal_strength;
	float emissive;
	float opacity;
	ID3D11ShaderResourceView *albedo;
	ID3D11ShaderResourceView *normal_map;
	ID3D11ShaderResourceView *orm;
	ID3D11ShaderResourceView *detail;
} rg_draw_item;

typedef struct {
	float x, y, width, height;
	float u0, v0, u1, v1;
	rg_vec4 color;
} rg_ui_quad;

struct rg_gfx {
	/* --- device layer --- */
	HWND hwnd;
	uint32_t width;
	uint32_t height;
	bool vsync;
	rg_gfx_msaa msaa;
	rg_gfx_caps caps;
	rg_gfx_config config;

	ID3D11Device *device;
	ID3D11DeviceContext *context;
	/* The D3D11.1 context, when the runtime offers one: `ClearView` is the only way
	   to clear a rectangle of a render target, which is what a view backdrop needs.
	   NULL on a runtime without it, and the backdrop then simply does not draw. */
	ID3D11DeviceContext1 *context1;
	IDXGISwapChain3 *swapchain;
	ID3D11Texture2D *backbuffer;
	ID3D11RenderTargetView *backbuffer_rtv;
	bool tearing_supported;
	bool device_lost;

	/* Resource pools: free lists of slot indices with generational handles. */
	struct rg_gfx_mesh_slot *mesh_slots;
	uint32_t mesh_slot_count;
	uint32_t mesh_free_list;
	struct rg_gfx_texture_slot *texture_slots;
	uint32_t texture_slot_count;
	uint32_t texture_free_list;
	struct rg_gfx_material_slot *material_slots;
	uint32_t material_slot_count;
	uint32_t material_free_list;
	uint32_t mesh_live;
	uint32_t texture_live;
	uint32_t material_live;
	ID3D11SamplerState *sampler_repeat_aniso;
	ID3D11SamplerState *sampler_clamp_linear;
	ID3D11SamplerState *sampler_shadow;
	ID3D11ShaderResourceView *white_srv;
	ID3D11ShaderResourceView *flat_normal_srv;
	ID3D11ShaderResourceView *font_atlas_srv;

	/* Frame accumulation. */
	rg_gfx_frame frame;
	rg_gfx_frame_params params;
	rg_gfx_point_light point_lights[RG_GFX_MAX_POINT_LIGHTS];
	rg_draw_item draws[RG_GFX_MAX_DRAW_ITEMS];
	uint32_t draw_count;
	bool draw_overflow;
	rg_ui_quad ui_quads[RG_GFX_MAX_UI_QUADS];
	uint32_t ui_quad_count;
	rg_gfx_stats stats;
	double cpu_frame_start;
	uint64_t frame_index;
	bool wireframe;

	/* --- pass layer (opaque to the device layer) --- */
	rg_gfx_pass_state *passes;
};

/* --- device layer entry points used by the frame code --- */
bool rg_gfx_device_create(rg_gfx *gfx);
void rg_gfx_device_destroy(rg_gfx *gfx);
bool rg_gfx_swapchain_create(rg_gfx *gfx);
void rg_gfx_swapchain_release(rg_gfx *gfx);
/* Presents the frame rg_gfx_passes_render just filled, with the vsync and
   tearing flags the swapchain was created with. */
bool rg_gfx_present(rg_gfx *gfx);
bool rg_gfx_resources_create(rg_gfx *gfx);
void rg_gfx_resources_destroy(rg_gfx *gfx);
bool rg_gfx_text_create(rg_gfx *gfx);
void rg_gfx_text_destroy(rg_gfx *gfx);

/* Pool slots. Defined here rather than in gfx_resources.c because the draw
   resolver in gfx_frame.c reads them without going through an accessor; the
   pass layer has no reason to touch either. */
struct rg_gfx_mesh_slot {
	uint32_t generation;
	uint32_t next_free; /* index + 1, 0 ends the free list */
	ID3D11Buffer *vertex_buffer;
	ID3D11Buffer *index_buffer;
	uint32_t vertex_count;
	uint32_t vertex_capacity;
	uint32_t index_count;
	uint32_t index_capacity;
	bool dynamic;
	rg_mesh_bounds bounds;
};

struct rg_gfx_texture_slot {
	uint32_t generation;
	uint32_t next_free;
	ID3D11Texture2D *texture;
	ID3D11ShaderResourceView *srv;
	rg_texture_desc desc;
	uint32_t mip_count;
};

struct rg_gfx_material_slot {
	uint32_t generation;
	uint32_t next_free;
	rg_material_desc desc;
	/* Owned references, so destroying a texture a material still uses leaves the
	   material valid instead of dangling. */
	ID3D11ShaderResourceView *albedo;
	ID3D11ShaderResourceView *normal_map;
	ID3D11ShaderResourceView *orm;
	ID3D11ShaderResourceView *detail;
};

/* Resolves a handle to the live slot, or NULL. Implemented by gfx_resources.c. */
struct rg_gfx_mesh_slot *rg_gfx_mesh_slot(rg_gfx *gfx, rg_mesh mesh);
struct rg_gfx_texture_slot *rg_gfx_texture_slot(rg_gfx *gfx, rg_texture texture);
struct rg_gfx_material_slot *rg_gfx_material_slot(rg_gfx *gfx, rg_material material);

/* --- pass layer entry points used by the device layer --- */

/* Called after the device and swapchain exist, and again after every resize. */
bool rg_gfx_passes_create(rg_gfx *gfx);
void rg_gfx_passes_destroy(rg_gfx *gfx);
/* Size-dependent targets only: the swapchain itself is already recreated. */
bool rg_gfx_passes_resize(rg_gfx *gfx);
/* Runs the whole frame graph into gfx->backbuffer_rtv, reading gfx->frame,
 * gfx->params, gfx->draws, gfx->draw_count, gfx->ui_quads and gfx->ui_quad_count.
 * Returns false when the frame could not be rendered (device lost). */
bool rg_gfx_passes_render(rg_gfx *gfx);
/* Rebakes the procedural environment (sky cube, irradiance SH, prefiltered
 * specular) from the current rg_gfx_frame_params. */
bool rg_gfx_passes_bake_environment(rg_gfx *gfx, const rg_gfx_frame_params *params);
bool rg_gfx_passes_set_wireframe(rg_gfx *gfx, bool enabled);
/* Called with the context bound, after the frame graph, to draw UI quads. */
void rg_gfx_passes_draw_ui(rg_gfx *gfx);

/* GPU timings land in stats.gpu_frame_ms when the pass layer supports it. */
void rg_gfx_passes_read_timings(rg_gfx *gfx, rg_gfx_stats *stats);

#endif
