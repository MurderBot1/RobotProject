#ifndef RG_GFX_H
#define RG_GFX_H

/* D3D11 renderer.
 *
 * One device, one flip-model swapchain, one HDR pipeline. Everything the game
 * draws in a frame is submitted into a frame description and rendered by a fixed
 * pass graph inside rg_gfx_frame_end:
 *
 *   shadow cascades -> depth prepass -> clustered light cull -> SSAO -> opaque
 *   PBR -> sky -> transparent -> MSAA resolve -> bloom -> tonemap/grade -> UI
 *
 * The graph is a declaration, not a documentation artefact: RG_GFX_PASS_BIT flags
 * enable or disable passes per frame, and the logging build prints the resolved
 * order with its resource dependencies once at start-up.
 *
 * Threading: every function here is main-thread only, and no job may call one.
 * Geometry/texture uploads take CPU data produced by the asset layer's jobs and
 * are pumped on the main thread inside rg_gfx_frame_begin.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../core/math/rg_math.h"
#include "rg_gfx_types.h"

#define RG_GFX_MAX_VIEWS 4
#define RG_GFX_SHADOW_CASCADES 4
#define RG_GFX_MAX_POINT_LIGHTS 1024
#define RG_GFX_CLUSTER_X 16
#define RG_GFX_CLUSTER_Y 9
#define RG_GFX_CLUSTER_Z 24
#define RG_GFX_CLUSTER_COUNT (RG_GFX_CLUSTER_X * RG_GFX_CLUSTER_Y * RG_GFX_CLUSTER_Z)

typedef struct rg_gfx rg_gfx;

enum {
	RG_GFX_PASS_SHADOWS = 1u << 0,
	RG_GFX_PASS_DEPTH_PREPASS = 1u << 1,
	RG_GFX_PASS_LIGHT_CULL = 1u << 2,
	RG_GFX_PASS_SSAO = 1u << 3,
	RG_GFX_PASS_OPAQUE = 1u << 4,
	RG_GFX_PASS_SKY = 1u << 5,
	RG_GFX_PASS_TRANSPARENT = 1u << 6,
	RG_GFX_PASS_BLOOM = 1u << 7,
	RG_GFX_PASS_TONEMAP = 1u << 8,
	RG_GFX_PASS_UI = 1u << 9,
	RG_GFX_PASS_DEFAULT = RG_GFX_PASS_SHADOWS | RG_GFX_PASS_DEPTH_PREPASS |
			      RG_GFX_PASS_LIGHT_CULL | RG_GFX_PASS_SSAO | RG_GFX_PASS_OPAQUE |
			      RG_GFX_PASS_SKY | RG_GFX_PASS_TRANSPARENT | RG_GFX_PASS_BLOOM |
			      RG_GFX_PASS_TONEMAP | RG_GFX_PASS_UI
};

typedef enum {
	RG_GFX_MSAA_OFF = 1,
	RG_GFX_MSAA_2X = 2,
	RG_GFX_MSAA_4X = 4,
	RG_GFX_MSAA_8X = 8
} rg_gfx_msaa;

typedef struct {
	void *native_window; /* HWND */
	uint32_t width;
	uint32_t height;
	bool vsync;
	rg_gfx_msaa msaa;
	uint32_t shadow_map_size; /* per cascade, power of two; 2048 default */
	uint32_t aniso_level;	  /* 0 disables anisotropic filtering */
	bool debug_layer;
} rg_gfx_config;

typedef struct {
	uint32_t max_texture_size;
	uint32_t max_msaa;
	uint32_t adapter_vendor;
	uint32_t adapter_device;
	uint64_t dedicated_vram;
	char adapter_name[128];
	char feature_level[16];
} rg_gfx_caps;

/* --- view --- */
enum {
	/* Post-processing chain runs on this view's output; exactly one per frame. */
	RG_VIEW_PRIMARY = 1u << 0,
	/* Skip bloom/AA for this viewport (map inset, second monitor). */
	RG_VIEW_NO_POST = 1u << 1,
	/* Draw the procedural sky for this view. */
	RG_VIEW_SKY = 1u << 2,
	/* Don't clear the viewport; draw over whatever the primary view already put there. */
	RG_VIEW_OVERLAY = 1u << 3
};

typedef struct {
	rg_mat4 view;
	rg_mat4 projection;
	rg_mat4 view_projection;
	rg_vec3 position;
	rg_quat rotation;
	float fov_y;
	float z_near;
	float z_far;
	/* Viewport rectangle in pixels, top-left origin. x/y/size describe the target area. */
	float x, y, width, height;
	uint32_t flags;
	/* Optional backdrop: the view's rectangle is filled with this colour, clipped to
	 * that same rectangle, before any of the view's geometry is drawn. It is what
	 * turns an inset into a panel with an edge instead of a hole torn in the frame.
	 * Alpha 0 is the sentinel for "no backdrop" and leaves the view exactly as it
	 * was, so a view that never sets one renders as it always has. */
	rg_vec4 backdrop;
} rg_gfx_view;

/* --- frame --- */
typedef struct {
	rg_vec3 direction; /* unit vector pointing towards the sun */
	rg_vec3 color;
	float intensity;
	float cascade_split_lambda; /* 0.9 blends logarithmic and uniform splits */
	float shadow_distance;	    /* metres covered by the last cascade */
	float shadow_depth_bias;
	float shadow_normal_bias;
	float ssao_radius;
	float ssao_intensity;
	float exposure;
	float bloom_intensity;
	float bloom_threshold;
	float vignette;
	float saturation;
	float contrast;
	/* Procedural atmosphere. All of it is generated in shaders at run time. */
	float atmosphere_turbidity;
	float atmosphere_rayleigh;
	float atmosphere_mie;
	rg_vec3 atmosphere_zenith;
	rg_vec3 atmosphere_horizon;
	rg_vec3 atmosphere_ground;
	float cloud_coverage;
	float cloud_sharpness;
	/* Exponential height fog tinted by the atmosphere colour; the horizon needs it
	   to read as distance rather than as a wall. */
	float fog_density;
	float fog_height_falloff;
	float fog_max;
	float time_seconds;
	float wetness;
} rg_gfx_frame_params;

typedef struct {
	rg_gfx_view views[RG_GFX_MAX_VIEWS];
	uint32_t view_count;

	rg_gfx_point_light *point_lights;
	uint32_t point_light_count;

	rg_gfx_frame_params params;

	uint32_t pass_mask; /* RG_GFX_PASS_* bitmask */
	rg_vec4 clear_color;
} rg_gfx_frame;

typedef struct {
	uint32_t draw_calls;
	uint32_t triangles;
	uint32_t passes;
	uint32_t shadow_casters;
	uint32_t visible_instances;
	float cpu_frame_ms;
	float gpu_frame_ms;
	uint32_t textures;
	uint32_t meshes;
	uint32_t materials;
} rg_gfx_stats;

/* --- lifecycle --- */
bool rg_gfx_create(rg_gfx **out_gfx, const rg_gfx_config *config);
void rg_gfx_destroy(rg_gfx *gfx);
/* Recreates the swapchain and every render target at the new size. */
bool rg_gfx_resize(rg_gfx *gfx, uint32_t width, uint32_t height);
bool rg_gfx_set_msaa(rg_gfx *gfx, rg_gfx_msaa msaa);
rg_gfx_caps rg_gfx_caps_get(const rg_gfx *gfx);
uint32_t rg_gfx_width(const rg_gfx *gfx);
uint32_t rg_gfx_height(const rg_gfx *gfx);
/* Blocks until the GPU is idle; used by resize, shutdown and capture. */
void rg_gfx_wait_idle(rg_gfx *gfx);
/* Periodic D3D11 device-removed check; returns false when the device is gone. */
bool rg_gfx_device_ok(rg_gfx *gfx);

/* --- resources (main thread) --- */
/* Static geometry: vertex and index data are copied into immutable buffers. */
rg_mesh rg_gfx_mesh_create(rg_gfx *gfx, const rg_vertex *vertices, uint32_t vertex_count,
			   const uint32_t *indices, uint32_t index_count, const rg_mesh_bounds *bounds);
/* Geometry whose vertex data is rewritten every frame (debug lines, particles). */
rg_mesh rg_gfx_mesh_create_dynamic(rg_gfx *gfx, uint32_t vertex_capacity, uint32_t index_capacity);
bool rg_gfx_mesh_update(rg_gfx *gfx, rg_mesh mesh, const rg_vertex *vertices,
			uint32_t vertex_count, const uint32_t *indices, uint32_t index_count);
void rg_gfx_mesh_destroy(rg_gfx *gfx, rg_mesh mesh);

/* 2D texture with a full mip chain. Pixels are tightly packed 8-bit channels;
   sRGB describes the storage format, not the values the shader sees. */
rg_texture rg_gfx_texture_create(rg_gfx *gfx, const rg_texture_desc *desc, const void *pixels,
				 uint32_t mip_count);
void rg_gfx_texture_destroy(rg_gfx *gfx, rg_texture texture);
rg_texture rg_gfx_texture_white(rg_gfx *gfx);
rg_texture rg_gfx_texture_flat_normal(rg_gfx *gfx);

rg_material rg_gfx_material_create(rg_gfx *gfx, const rg_material_desc *desc);
void rg_gfx_material_destroy(rg_gfx *gfx, rg_material material);
void rg_gfx_material_update(rg_gfx *gfx, rg_material material, const rg_material_desc *desc);

/* --- frame submission --- */
void rg_gfx_frame_begin(rg_gfx *gfx, const rg_gfx_frame *frame);
/* view_index selects which viewport the draw belongs to. Transparent materials are
   sorted back-to-front inside the graph, opaque ones front-to-back. */
void rg_gfx_draw(rg_gfx *gfx, uint32_t view_index, rg_mesh mesh, rg_material material,
		 rg_mat4 transform);
/* Screen-space overlay in pixels of the primary view; used by the FPS readout. */
void rg_gfx_text(rg_gfx *gfx, float x, float y, float scale, rg_vec4 color, const char *text);
void rg_gfx_rect(rg_gfx *gfx, float x, float y, float width, float height, rg_vec4 color);
void rg_gfx_frame_end(rg_gfx *gfx);
rg_gfx_stats rg_gfx_frame_stats(const rg_gfx *gfx);

/* Writes the frame that was last presented to a PNG. Only valid after
   rg_gfx_frame_end. Returns false with a logged reason on failure. */
bool rg_gfx_capture(rg_gfx *gfx, const char *path);

/* Toggle the wireframe debug view; the demo binds it to F3. */
void rg_gfx_set_wireframe(rg_gfx *gfx, bool enabled);

#endif
