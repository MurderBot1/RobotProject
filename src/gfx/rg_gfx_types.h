#ifndef RG_GFX_TYPES_H
#define RG_GFX_TYPES_H

/* Value types shared between the asset layer, the game and the renderer. Kept
 * apart from rg_gfx.h so mesh/texture *generation* can be compiled and tested
 * without a D3D11 device anywhere in the translation unit. */

#include <stdbool.h>
#include <stdint.h>

#include "../core/math/rg_math.h"

/* Resource handles. 0 is never valid; the high 32 bits are a generation so a
   destroyed handle can never be mistaken for a new one. */
typedef uint64_t rg_mesh;
typedef uint64_t rg_texture;
typedef uint64_t rg_material;

#define RG_MESH_NONE ((rg_mesh)0)
#define RG_TEXTURE_NONE ((rg_texture)0)
#define RG_MATERIAL_NONE ((rg_material)0)

/* The single vertex format. 48 bytes, tangents included, so normal mapping costs
   no extra pass and the procedural generators never need a second layout. */
typedef struct {
	rg_vec3 position;
	rg_vec3 normal;
	rg_vec2 uv;
	rg_vec4 tangent; /* xyz = tangent, w = bitangent handedness (+1/-1) */
} rg_vertex;

typedef struct {
	rg_vec3 min;
	rg_vec3 max;
	float radius;
	rg_vec3 center;
} rg_mesh_bounds;

/* One clustered point light as the renderer consumes it. Exactly 32 bytes with
   no padding, so the CPU array uploads straight into the structured buffer the
   cluster cull reads. */
typedef struct {
	rg_vec3 position;
	float range;
	rg_vec3 color;
	float intensity;
} rg_gfx_point_light;

typedef enum {
	RG_TEXTURE_RGBA8 = 0,	   /* linear data: normals, masks, ORM */
	RG_TEXTURE_RGBA8_SRGB = 1, /* colour: albedo, emissive */
	RG_TEXTURE_R8 = 2,	   /* single channel, one byte per pixel */
	RG_TEXTURE_RG8 = 3,	   /* two channels, two bytes per pixel */
	RG_TEXTURE_RGBA16F = 4	   /* half floats, four channels */
} rg_texture_format;

typedef struct {
	uint32_t width;
	uint32_t height;
	rg_texture_format format;
	bool generate_mips;
	bool repeat;
	const char *debug_name;
} rg_texture_desc;

typedef enum {
	RG_SHADER_STANDARD = 0, /* metallic-roughness PBR, albedo/normal/ORM maps */
	RG_SHADER_TERRAIN = 1,	/* four-way height/slope blend between two texture pairs */
	RG_SHADER_UNLIT = 2,	/* albedo only, still tonemapped */
	RG_SHADER_TRANSPARENT = 3
} rg_shader_kind;

typedef enum {
	RG_MATERIAL_PROJECTION_UV = 0,	     /* vertex uv x uv_scale (default) */
	RG_MATERIAL_PROJECTION_TRIPLANAR = 1 /* world-space triplanar, per fragment */
} rg_material_projection;

typedef struct {
	rg_shader_kind shader;
	rg_texture albedo;
	rg_texture normal;
	rg_texture orm;		    /* R = ambient occlusion, G = roughness, B = metallic */
	rg_texture detail;	    /* terrain: second albedo/roughness pair, or emissive for unlit */
	rg_vec4 albedo_tint;
	rg_vec2 uv_scale;
	/* How the maps are projected onto the surface. UV samples the vertex uv times
	   uv_scale, which is what every material did before projection existed, so the
	   default keeps every existing call site's meaning. TRIPLANAR ignores the vertex
	   uv entirely: the shader samples world position on three axis-aligned planes and
	   blends them per fragment by the surface normal, so a steep face keeps its
	   texture density instead of smearing along its fall line. */
	uint32_t projection;
	float world_uv_scale;	    /* repeats per metre, TRIPLANAR only */
	float projection_sharpness; /* axis blend exponent, 0 = 8; higher is crisper */
	float slope_blend;	    /* 0..1, extra bias off the top projection on slopes */
	float roughness;
	float metallic;
	float normal_strength;
	float emissive;
	float opacity;
	uint32_t casts_shadow;
	uint32_t receives_shadow;
	const char *debug_name;
} rg_material_desc;

typedef enum {
	RG_PRIMITIVE_CUBE = 0,
	RG_PRIMITIVE_SPHERE,
	RG_PRIMITIVE_UV_SPHERE,
	RG_PRIMITIVE_CAPSULE,
	RG_PRIMITIVE_CYLINDER,
	RG_PRIMITIVE_CONE,
	RG_PRIMITIVE_PLANE,
	RG_PRIMITIVE_TORUS,
	/* A box with its twelve edges and eight corners cut back, so every silhouette
	   edge carries a highlight. `radius` is the half-extent in x/z, `height` the
	   full extent in y, and the bevel is a fixed small fraction of the smallest
	   half-extent unless `rings` is set, which overrides it in thousandths. */
	RG_PRIMITIVE_BEVEL_BOX
} rg_primitive_kind;

typedef struct {
	rg_primitive_kind kind;
	uint32_t segments; /* around the long axis, or cells per side for planes */
	uint32_t rings;	   /* along the long axis */
	float radius;
	float height;
} rg_primitive_desc;

#endif
