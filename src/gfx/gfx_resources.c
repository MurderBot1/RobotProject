#include "rg_gfx_internal.h"

#include <string.h>

#include "../core/mem/rg_mem.h"
#include "diag.h"

/* Pool sizes are start-up constants, not limits the game is expected to reach:
 * slots are dense, so a lookup is an index and a generation compare. */
#define RG_GFX_MESH_CAPACITY 4096
#define RG_GFX_TEXTURE_CAPACITY 1024
#define RG_GFX_MATERIAL_CAPACITY 1024

/* Deepest chain a 16384-wide texture can have; the array keeps mip uploads off
 * the heap. */
#define RG_GFX_MAX_MIPS 16

static DXGI_FORMAT dxgi_format(rg_texture_format format)
{
	switch (format) {
	case RG_TEXTURE_RGBA8_SRGB:
		return DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
	case RG_TEXTURE_R8:
		return DXGI_FORMAT_R8_UNORM;
	case RG_TEXTURE_RG8:
		return DXGI_FORMAT_R8G8_UNORM;
	case RG_TEXTURE_RGBA16F:
		return DXGI_FORMAT_R16G16B16A16_FLOAT;
	case RG_TEXTURE_RGBA8:
	default:
		return DXGI_FORMAT_R8G8B8A8_UNORM;
	}
}

/* Tightly packed source data means the upload stride is the whole mip. */
static uint32_t format_bytes_per_pixel(rg_texture_format format)
{
	switch (format) {
	case RG_TEXTURE_R8:
		return 1;
	case RG_TEXTURE_RG8:
		return 2;
	case RG_TEXTURE_RGBA16F:
		return 8;
	case RG_TEXTURE_RGBA8:
	case RG_TEXTURE_RGBA8_SRGB:
	default:
		return 4;
	}
}

static uint32_t mip_chain_length(uint32_t width, uint32_t height)
{
	uint32_t longest = width > height ? width : height;
	uint32_t levels = 1;

	while (longest > 1) {
		longest >>= 1;
		levels++;
	}
	return levels;
}

static rg_texture packed_handle(const struct rg_gfx_texture_slot *slot, uint32_t index)
{
	return ((uint64_t)slot->generation << 32) | (uint64_t)(index + 1);
}

static rg_mesh mesh_handle(const struct rg_gfx_mesh_slot *slot, uint32_t index)
{
	return ((uint64_t)slot->generation << 32) | (uint64_t)(index + 1);
}

static rg_material material_handle(const struct rg_gfx_material_slot *slot, uint32_t index)
{
	return ((uint64_t)slot->generation << 32) | (uint64_t)(index + 1);
}

/* Slot allocation: pop the free list first, otherwise take the next virgin slot.
 * The counters on rg_gfx double as the high-water mark, so a full pool is a
 * comparison rather than another counter. */
static struct rg_gfx_mesh_slot *mesh_acquire(rg_gfx *gfx, rg_mesh *out_handle, uint32_t *out_index)
{
	struct rg_gfx_mesh_slot *slot;
	uint32_t index;

	if (gfx->mesh_free_list != 0) {
		index = gfx->mesh_free_list - 1;
		slot = &gfx->mesh_slots[index];
		gfx->mesh_free_list = slot->next_free;
	} else if (gfx->mesh_slot_count < (uint32_t)RG_GFX_MESH_CAPACITY) {
		index = gfx->mesh_slot_count++;
		slot = &gfx->mesh_slots[index];
		slot->generation = 1;
	} else {
		return NULL;
	}

	slot->next_free = 0;
	gfx->mesh_live++;
	*out_handle = mesh_handle(slot, index);
	if (out_index) {
		*out_index = index;
	}
	return slot;
}

static void mesh_release(rg_gfx *gfx, uint32_t index)
{
	struct rg_gfx_mesh_slot *slot = &gfx->mesh_slots[index];

	if (slot->vertex_buffer) {
		slot->vertex_buffer->lpVtbl->Release(slot->vertex_buffer);
		slot->vertex_buffer = NULL;
	}
	if (slot->index_buffer) {
		slot->index_buffer->lpVtbl->Release(slot->index_buffer);
		slot->index_buffer = NULL;
	}
	memset(&slot->bounds, 0, sizeof slot->bounds);
	slot->vertex_count = 0;
	slot->index_count = 0;
	slot->vertex_capacity = 0;
	slot->index_capacity = 0;
	slot->dynamic = false;

	/* Bumping the generation is what makes a stale handle resolve to NULL. */
	slot->generation++;
	slot->next_free = gfx->mesh_free_list;
	gfx->mesh_free_list = index + 1;
	gfx->mesh_live--;
}

static struct rg_gfx_texture_slot *texture_acquire(rg_gfx *gfx, rg_texture *out_handle,
						   uint32_t *out_index)
{
	struct rg_gfx_texture_slot *slot;
	uint32_t index;

	if (gfx->texture_free_list != 0) {
		index = gfx->texture_free_list - 1;
		slot = &gfx->texture_slots[index];
		gfx->texture_free_list = slot->next_free;
	} else if (gfx->texture_slot_count < (uint32_t)RG_GFX_TEXTURE_CAPACITY) {
		index = gfx->texture_slot_count++;
		slot = &gfx->texture_slots[index];
		slot->generation = 1;
	} else {
		return NULL;
	}

	slot->next_free = 0;
	gfx->texture_live++;
	*out_handle = packed_handle(slot, index);
	if (out_index) {
		*out_index = index;
	}
	return slot;
}

static void texture_release(rg_gfx *gfx, uint32_t index)
{
	struct rg_gfx_texture_slot *slot = &gfx->texture_slots[index];

	if (slot->srv) {
		slot->srv->lpVtbl->Release(slot->srv);
		slot->srv = NULL;
	}
	if (slot->texture) {
		slot->texture->lpVtbl->Release(slot->texture);
		slot->texture = NULL;
	}
	memset(&slot->desc, 0, sizeof slot->desc);
	slot->mip_count = 0;

	slot->generation++;
	slot->next_free = gfx->texture_free_list;
	gfx->texture_free_list = index + 1;
	gfx->texture_live--;
}

static ID3D11ShaderResourceView *texture_srv(rg_gfx *gfx, rg_texture handle)
{
	struct rg_gfx_texture_slot *slot = rg_gfx_texture_slot(gfx, handle);

	return slot ? slot->srv : NULL;
}

struct rg_gfx_mesh_slot *rg_gfx_mesh_slot(rg_gfx *gfx, rg_mesh mesh)
{
	struct rg_gfx_mesh_slot *slot;
	uint32_t index;

	if (!gfx || !gfx->mesh_slots || mesh == RG_MESH_NONE) {
		return NULL;
	}
	index = (uint32_t)(mesh & 0xFFFFFFFFu);
	if (index == 0 || index > gfx->mesh_slot_count) {
		return NULL;
	}
	slot = &gfx->mesh_slots[index - 1];
	if (slot->generation != (uint32_t)(mesh >> 32) || !slot->vertex_buffer) {
		return NULL;
	}
	return slot;
}

struct rg_gfx_texture_slot *rg_gfx_texture_slot(rg_gfx *gfx, rg_texture texture)
{
	struct rg_gfx_texture_slot *slot;
	uint32_t index;

	if (!gfx || !gfx->texture_slots || texture == RG_TEXTURE_NONE) {
		return NULL;
	}
	index = (uint32_t)(texture & 0xFFFFFFFFu);
	if (index == 0 || index > gfx->texture_slot_count) {
		return NULL;
	}
	slot = &gfx->texture_slots[index - 1];
	if (slot->generation != (uint32_t)(texture >> 32) || !slot->texture) {
		return NULL;
	}
	return slot;
}

struct rg_gfx_material_slot *rg_gfx_material_slot(rg_gfx *gfx, rg_material material)
{
	struct rg_gfx_material_slot *slot;
	uint32_t index;

	if (!gfx || !gfx->material_slots || material == RG_MATERIAL_NONE) {
		return NULL;
	}
	index = (uint32_t)(material & 0xFFFFFFFFu);
	if (index == 0 || index > gfx->material_slot_count) {
		return NULL;
	}
	slot = &gfx->material_slots[index - 1];
	if (slot->generation != (uint32_t)(material >> 32)) {
		return NULL;
	}
	return slot;
}

/* --- meshes --- */

static bool create_buffer(rg_gfx *gfx, ID3D11Buffer **out_buffer, const void *data,
			  uint32_t byte_width, D3D11_BIND_FLAG bind, D3D11_USAGE usage,
			  UINT cpu_access)
{
	D3D11_BUFFER_DESC desc;
	D3D11_SUBRESOURCE_DATA initial;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.ByteWidth = byte_width;
	desc.Usage = usage;
	desc.BindFlags = (UINT)bind;
	desc.CPUAccessFlags = cpu_access;

	memset(&initial, 0, sizeof initial);
	initial.pSysMem = data;

	result = gfx->device->lpVtbl->CreateBuffer(gfx->device, &desc, data ? &initial : NULL,
						   out_buffer);
	if (FAILED(result)) {
		rg_diag_log("CreateBuffer(%u bytes) failed: 0x%08lx", (unsigned)byte_width,
			    (unsigned long)result);
		return false;
	}
	return true;
}

rg_mesh rg_gfx_mesh_create(rg_gfx *gfx, const rg_vertex *vertices, uint32_t vertex_count,
			   const uint32_t *indices, uint32_t index_count,
			   const rg_mesh_bounds *bounds)
{
	struct rg_gfx_mesh_slot *slot;
	rg_mesh handle = RG_MESH_NONE;

	if (!gfx || !gfx->device || !vertices || vertex_count == 0 || !indices || index_count == 0) {
		rg_diag_log("rg_gfx_mesh_create rejected an empty mesh");
		return RG_MESH_NONE;
	}

	slot = mesh_acquire(gfx, &handle, NULL);
	if (!slot) {
		rg_diag_log("mesh pool is exhausted (%u live)", (unsigned)gfx->mesh_live);
		return RG_MESH_NONE;
	}

	if (!create_buffer(gfx, &slot->vertex_buffer, vertices,
			   vertex_count * (uint32_t)sizeof(rg_vertex), D3D11_BIND_VERTEX_BUFFER,
			   D3D11_USAGE_IMMUTABLE, 0) ||
	    !create_buffer(gfx, &slot->index_buffer, indices, index_count * (uint32_t)sizeof(uint32_t),
			   D3D11_BIND_INDEX_BUFFER, D3D11_USAGE_IMMUTABLE, 0)) {
		mesh_release(gfx, (uint32_t)(handle & 0xFFFFFFFFu) - 1);
		return RG_MESH_NONE;
	}

	slot->vertex_count = vertex_count;
	slot->vertex_capacity = vertex_count;
	slot->index_count = index_count;
	slot->index_capacity = index_count;
	slot->dynamic = false;
	if (bounds) {
		slot->bounds = *bounds;
	}
	return handle;
}

rg_mesh rg_gfx_mesh_create_dynamic(rg_gfx *gfx, uint32_t vertex_capacity, uint32_t index_capacity)
{
	struct rg_gfx_mesh_slot *slot;
	rg_mesh handle = RG_MESH_NONE;

	if (!gfx || !gfx->device || vertex_capacity == 0 || index_capacity == 0) {
		return RG_MESH_NONE;
	}

	slot = mesh_acquire(gfx, &handle, NULL);
	if (!slot) {
		rg_diag_log("mesh pool is exhausted (%u live)", (unsigned)gfx->mesh_live);
		return RG_MESH_NONE;
	}

	if (!create_buffer(gfx, &slot->vertex_buffer, NULL,
			   vertex_capacity * (uint32_t)sizeof(rg_vertex), D3D11_BIND_VERTEX_BUFFER,
			   D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE) ||
	    !create_buffer(gfx, &slot->index_buffer, NULL,
			   index_capacity * (uint32_t)sizeof(uint32_t), D3D11_BIND_INDEX_BUFFER,
			   D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE)) {
		mesh_release(gfx, (uint32_t)(handle & 0xFFFFFFFFu) - 1);
		return RG_MESH_NONE;
	}

	slot->vertex_capacity = vertex_capacity;
	slot->index_capacity = index_capacity;
	slot->dynamic = true;
	return handle;
}

static bool upload_buffer(rg_gfx *gfx, ID3D11Buffer *buffer, const void *data, uint32_t byte_count)
{
	D3D11_MAPPED_SUBRESOURCE mapped;
	HRESULT result;

	if (byte_count == 0) {
		return true;
	}
	result = gfx->context->lpVtbl->Map(gfx->context, (ID3D11Resource *)buffer, 0,
					   D3D11_MAP_WRITE_DISCARD, 0, &mapped);
	if (FAILED(result)) {
		rg_diag_log("Map failed: 0x%08lx", (unsigned long)result);
		return false;
	}
	memcpy(mapped.pData, data, byte_count);
	gfx->context->lpVtbl->Unmap(gfx->context, (ID3D11Resource *)buffer, 0);
	return true;
}

bool rg_gfx_mesh_update(rg_gfx *gfx, rg_mesh mesh, const rg_vertex *vertices, uint32_t vertex_count,
			const uint32_t *indices, uint32_t index_count)
{
	struct rg_gfx_mesh_slot *slot = rg_gfx_mesh_slot(gfx, mesh);

	if (!slot || !slot->dynamic) {
		return false;
	}
	if (vertex_count > slot->vertex_capacity || index_count > slot->index_capacity) {
		rg_diag_log("rg_gfx_mesh_update overflows a dynamic mesh (%u/%u vertices, %u/%u indices)",
			    (unsigned)vertex_count, (unsigned)slot->vertex_capacity,
			    (unsigned)index_count, (unsigned)slot->index_capacity);
		return false;
	}

	if (!upload_buffer(gfx, slot->vertex_buffer, vertices,
			   vertex_count * (uint32_t)sizeof(rg_vertex)) ||
	    !upload_buffer(gfx, slot->index_buffer, indices,
			   index_count * (uint32_t)sizeof(uint32_t))) {
		return false;
	}

	slot->vertex_count = vertex_count;
	slot->index_count = index_count;
	return true;
}

void rg_gfx_mesh_destroy(rg_gfx *gfx, rg_mesh mesh)
{
	struct rg_gfx_mesh_slot *slot = rg_gfx_mesh_slot(gfx, mesh);

	if (!slot) {
		return;
	}
	mesh_release(gfx, (uint32_t)(mesh & 0xFFFFFFFFu) - 1);
}

/* --- textures --- */

rg_texture rg_gfx_texture_create(rg_gfx *gfx, const rg_texture_desc *desc, const void *pixels,
				 uint32_t mip_count)
{
	D3D11_TEXTURE2D_DESC texture_desc;
	D3D11_SHADER_RESOURCE_VIEW_DESC view_desc;
	D3D11_SUBRESOURCE_DATA mips[RG_GFX_MAX_MIPS];
	const unsigned char *source = pixels;
	struct rg_gfx_texture_slot *slot;
	rg_texture handle = RG_TEXTURE_NONE;
	uint32_t bytes_per_pixel;
	uint32_t width;
	uint32_t height;
	uint32_t level_w;
	uint32_t level_h;
	HRESULT result;

	if (!gfx || !gfx->device || !desc || !pixels) {
		return RG_TEXTURE_NONE;
	}
	if (desc->width == 0 || desc->height == 0 ||
	    desc->width > gfx->caps.max_texture_size || desc->height > gfx->caps.max_texture_size) {
		rg_diag_log("rg_gfx_texture_create rejected %ux%u", (unsigned)desc->width,
			    (unsigned)desc->height);
		return RG_TEXTURE_NONE;
	}

	width = desc->width;
	height = desc->height;
	bytes_per_pixel = format_bytes_per_pixel(desc->format);
	if (mip_count == 0) {
		mip_count = 1;
	}
	if (mip_count > mip_chain_length(width, height)) {
		mip_count = mip_chain_length(width, height);
	}
	if (mip_count > RG_GFX_MAX_MIPS) {
		mip_count = RG_GFX_MAX_MIPS;
	}

	memset(mips, 0, sizeof mips);
	level_w = width;
	level_h = height;
	for (uint32_t i = 0; i < mip_count; i++) {
		uint32_t level_bytes = level_w * level_h * bytes_per_pixel;

		mips[i].pSysMem = source;
		mips[i].SysMemPitch = level_w * bytes_per_pixel;
		mips[i].SysMemSlicePitch = level_bytes;
		source += level_bytes;
		level_w = level_w > 1 ? level_w >> 1 : 1;
		level_h = level_h > 1 ? level_h >> 1 : 1;
	}

	memset(&texture_desc, 0, sizeof texture_desc);
	texture_desc.Width = width;
	texture_desc.Height = height;
	texture_desc.MipLevels = mip_count;
	texture_desc.ArraySize = 1;
	texture_desc.Format = dxgi_format(desc->format);
	texture_desc.SampleDesc.Count = 1;
	texture_desc.Usage = D3D11_USAGE_IMMUTABLE;
	texture_desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
	texture_desc.CPUAccessFlags = 0;
	texture_desc.MiscFlags = 0;

	slot = texture_acquire(gfx, &handle, NULL);
	if (!slot) {
		rg_diag_log("texture pool is exhausted (%u live)", (unsigned)gfx->texture_live);
		return RG_TEXTURE_NONE;
	}

	result = gfx->device->lpVtbl->CreateTexture2D(gfx->device, &texture_desc, mips,
						      &slot->texture);
	if (FAILED(result)) {
		rg_diag_log("CreateTexture2D %ux%u failed: 0x%08lx", (unsigned)width, (unsigned)height,
			    (unsigned long)result);
		texture_release(gfx, (uint32_t)(handle & 0xFFFFFFFFu) - 1);
		return RG_TEXTURE_NONE;
	}

	memset(&view_desc, 0, sizeof view_desc);
	view_desc.Format = texture_desc.Format;
	view_desc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
	view_desc.Texture2D.MostDetailedMip = 0;
	view_desc.Texture2D.MipLevels = mip_count;

	result = gfx->device->lpVtbl->CreateShaderResourceView(
		gfx->device, (ID3D11Resource *)slot->texture, &view_desc, &slot->srv);
	if (FAILED(result)) {
		rg_diag_log("CreateShaderResourceView failed: 0x%08lx", (unsigned long)result);
		texture_release(gfx, (uint32_t)(handle & 0xFFFFFFFFu) - 1);
		return RG_TEXTURE_NONE;
	}

	slot->desc = *desc;
	slot->mip_count = mip_count;
	return handle;
}

void rg_gfx_texture_destroy(rg_gfx *gfx, rg_texture texture)
{
	struct rg_gfx_texture_slot *slot = rg_gfx_texture_slot(gfx, texture);

	if (!slot) {
		return;
	}
	texture_release(gfx, (uint32_t)(texture & 0xFFFFFFFFu) - 1);
}

rg_texture rg_gfx_texture_white(rg_gfx *gfx)
{
	/* The defaults are the first two slots the resource layer ever takes. */
	if (!gfx || !gfx->texture_slots || gfx->texture_slot_count < 1) {
		return RG_TEXTURE_NONE;
	}
	if (!gfx->texture_slots[0].texture) {
		return RG_TEXTURE_NONE;
	}
	return packed_handle(&gfx->texture_slots[0], 0);
}

rg_texture rg_gfx_texture_flat_normal(rg_gfx *gfx)
{
	if (!gfx || !gfx->texture_slots || gfx->texture_slot_count < 2) {
		return RG_TEXTURE_NONE;
	}
	if (!gfx->texture_slots[1].texture) {
		return RG_TEXTURE_NONE;
	}
	return packed_handle(&gfx->texture_slots[1], 1);
}

/* --- materials --- */

static void material_release_srvs(struct rg_gfx_material_slot *slot)
{
	if (slot->albedo) {
		slot->albedo->lpVtbl->Release(slot->albedo);
		slot->albedo = NULL;
	}
	if (slot->normal_map) {
		slot->normal_map->lpVtbl->Release(slot->normal_map);
		slot->normal_map = NULL;
	}
	if (slot->orm) {
		slot->orm->lpVtbl->Release(slot->orm);
		slot->orm = NULL;
	}
	if (slot->detail) {
		slot->detail->lpVtbl->Release(slot->detail);
		slot->detail = NULL;
	}
}

static void material_assign(rg_gfx *gfx, struct rg_gfx_material_slot *slot,
			    const rg_material_desc *desc)
{
	slot->desc = *desc;
	if (slot->desc.shader > RG_SHADER_TRANSPARENT) {
		slot->desc.shader = RG_SHADER_STANDARD;
	}
	/* A zero-initialised descriptor means "fully opaque", not "invisible": an
	   opacity of 0 in an opaque shader would put every such material in the
	   blended bucket with zero coverage and draw nothing at all. */
	if (!(slot->desc.opacity > 0.0f)) {
		slot->desc.opacity = 1.0f;
	}

	slot->albedo = texture_srv(gfx, desc->albedo);
	slot->normal_map = texture_srv(gfx, desc->normal);
	slot->orm = texture_srv(gfx, desc->orm);
	slot->detail = texture_srv(gfx, desc->detail);

	/* AddRef through the pool so the references outlive their textures. */
	if (slot->albedo) {
		slot->albedo->lpVtbl->AddRef(slot->albedo);
	}
	if (slot->normal_map) {
		slot->normal_map->lpVtbl->AddRef(slot->normal_map);
	}
	if (slot->orm) {
		slot->orm->lpVtbl->AddRef(slot->orm);
	}
	if (slot->detail) {
		slot->detail->lpVtbl->AddRef(slot->detail);
	}
}

rg_material rg_gfx_material_create(rg_gfx *gfx, const rg_material_desc *desc)
{
	struct rg_gfx_material_slot *slot;
	rg_material handle = RG_MATERIAL_NONE;
	uint32_t index;

	if (!gfx || !gfx->material_slots || !desc) {
		return RG_MATERIAL_NONE;
	}

	if (gfx->material_free_list != 0) {
		index = gfx->material_free_list - 1;
		slot = &gfx->material_slots[index];
		gfx->material_free_list = slot->next_free;
	} else if (gfx->material_slot_count < (uint32_t)RG_GFX_MATERIAL_CAPACITY) {
		index = gfx->material_slot_count++;
		slot = &gfx->material_slots[index];
		slot->generation = 1;
	} else {
		rg_diag_log("material pool is exhausted (%u live)", (unsigned)gfx->material_live);
		return RG_MATERIAL_NONE;
	}

	slot->next_free = 0;
	gfx->material_live++;
	handle = material_handle(slot, index);
	material_assign(gfx, slot, desc);
	return handle;
}

void rg_gfx_material_update(rg_gfx *gfx, rg_material material, const rg_material_desc *desc)
{
	struct rg_gfx_material_slot *slot = rg_gfx_material_slot(gfx, material);

	if (!slot || !desc) {
		return;
	}
	material_release_srvs(slot);
	material_assign(gfx, slot, desc);
}

void rg_gfx_material_destroy(rg_gfx *gfx, rg_material material)
{
	struct rg_gfx_material_slot *slot = rg_gfx_material_slot(gfx, material);
	uint32_t index;

	if (!slot) {
		return;
	}
	index = (uint32_t)(material & 0xFFFFFFFFu) - 1;

	material_release_srvs(slot);
	memset(&slot->desc, 0, sizeof slot->desc);
	slot->generation++;
	slot->next_free = gfx->material_free_list;
	gfx->material_free_list = index + 1;
	gfx->material_live--;
}

/* --- lifetime --- */

static bool create_samplers(rg_gfx *gfx)
{
	D3D11_SAMPLER_DESC desc;
	uint32_t anisotropy = gfx->config.aniso_level;
	HRESULT result;

	if (anisotropy > 16) {
		anisotropy = 16;
	}

	memset(&desc, 0, sizeof desc);
	desc.Filter = anisotropy > 1 ? D3D11_FILTER_ANISOTROPIC : D3D11_FILTER_MIN_MAG_MIP_LINEAR;
	desc.MaxAnisotropy = anisotropy > 1 ? anisotropy : 1;
	desc.AddressU = D3D11_TEXTURE_ADDRESS_WRAP;
	desc.AddressV = D3D11_TEXTURE_ADDRESS_WRAP;
	desc.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
	desc.MaxLOD = D3D11_FLOAT32_MAX;
	desc.ComparisonFunc = D3D11_COMPARISON_ALWAYS;
	result = gfx->device->lpVtbl->CreateSamplerState(gfx->device, &desc,
							 &gfx->sampler_repeat_aniso);
	if (FAILED(result)) {
		rg_diag_log("CreateSamplerState(repeat) failed: 0x%08lx", (unsigned long)result);
		return false;
	}

	desc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
	desc.MaxAnisotropy = 1;
	desc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
	desc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
	desc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
	result = gfx->device->lpVtbl->CreateSamplerState(gfx->device, &desc,
							 &gfx->sampler_clamp_linear);
	if (FAILED(result)) {
		rg_diag_log("CreateSamplerState(clamp) failed: 0x%08lx", (unsigned long)result);
		return false;
	}

	/* White border outside the shadow map's footprint reads as fully lit, and the
	   comparison sampler does the 2x2 PCF the shadow shader relies on. */
	desc.Filter = D3D11_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT;
	desc.AddressU = D3D11_TEXTURE_ADDRESS_BORDER;
	desc.AddressV = D3D11_TEXTURE_ADDRESS_BORDER;
	desc.AddressW = D3D11_TEXTURE_ADDRESS_BORDER;
	desc.BorderColor[0] = 1.0f;
	desc.BorderColor[1] = 1.0f;
	desc.BorderColor[2] = 1.0f;
	desc.BorderColor[3] = 1.0f;
	desc.ComparisonFunc = D3D11_COMPARISON_LESS_EQUAL;
	result = gfx->device->lpVtbl->CreateSamplerState(gfx->device, &desc, &gfx->sampler_shadow);
	if (FAILED(result)) {
		rg_diag_log("CreateSamplerState(shadow) failed: 0x%08lx", (unsigned long)result);
		return false;
	}
	return true;
}

static bool create_default_textures(rg_gfx *gfx)
{
	static const uint8_t white_pixel[4] = { 255, 255, 255, 255 };
	static const uint8_t normal_pixel[4] = { 128, 128, 255, 255 };
	rg_texture_desc desc;
	rg_texture handle;

	memset(&desc, 0, sizeof desc);
	desc.width = 1;
	desc.height = 1;
	desc.format = RG_TEXTURE_RGBA8_SRGB;
	desc.repeat = true;
	desc.debug_name = "white";
	handle = rg_gfx_texture_create(gfx, &desc, white_pixel, 1);
	if (handle == RG_TEXTURE_NONE) {
		return false;
	}
	gfx->white_srv = gfx->texture_slots[0].srv;
	gfx->white_srv->lpVtbl->AddRef(gfx->white_srv);

	desc.format = RG_TEXTURE_RGBA8;
	desc.debug_name = "flat normal";
	handle = rg_gfx_texture_create(gfx, &desc, normal_pixel, 1);
	if (handle == RG_TEXTURE_NONE) {
		return false;
	}
	gfx->flat_normal_srv = gfx->texture_slots[1].srv;
	gfx->flat_normal_srv->lpVtbl->AddRef(gfx->flat_normal_srv);
	return true;
}

bool rg_gfx_resources_create(rg_gfx *gfx)
{
	if (!gfx || !gfx->device) {
		return false;
	}

	gfx->mesh_slots = rg_calloc(RG_GFX_MESH_CAPACITY, sizeof *gfx->mesh_slots);
	gfx->texture_slots = rg_calloc(RG_GFX_TEXTURE_CAPACITY, sizeof *gfx->texture_slots);
	gfx->material_slots = rg_calloc(RG_GFX_MATERIAL_CAPACITY, sizeof *gfx->material_slots);
	if (!gfx->mesh_slots || !gfx->texture_slots || !gfx->material_slots) {
		rg_diag_log("out of memory allocating the renderer pools");
		return false;
	}

	gfx->mesh_slot_count = 0;
	gfx->texture_slot_count = 0;
	gfx->material_slot_count = 0;
	gfx->mesh_free_list = 0;
	gfx->texture_free_list = 0;
	gfx->material_free_list = 0;
	gfx->mesh_live = 0;
	gfx->texture_live = 0;
	gfx->material_live = 0;

	if (!create_samplers(gfx)) {
		return false;
	}
	return create_default_textures(gfx);
}

void rg_gfx_resources_destroy(rg_gfx *gfx)
{
	if (!gfx) {
		return;
	}

	for (uint32_t i = 0; i < gfx->mesh_slot_count; i++) {
		struct rg_gfx_mesh_slot *slot = &gfx->mesh_slots[i];

		if (slot->vertex_buffer) {
			slot->vertex_buffer->lpVtbl->Release(slot->vertex_buffer);
		}
		if (slot->index_buffer) {
			slot->index_buffer->lpVtbl->Release(slot->index_buffer);
		}
	}
	for (uint32_t i = 0; i < gfx->texture_slot_count; i++) {
		struct rg_gfx_texture_slot *slot = &gfx->texture_slots[i];

		if (slot->srv) {
			slot->srv->lpVtbl->Release(slot->srv);
		}
		if (slot->texture) {
			slot->texture->lpVtbl->Release(slot->texture);
		}
	}
	for (uint32_t i = 0; i < gfx->material_slot_count; i++) {
		material_release_srvs(&gfx->material_slots[i]);
	}

	if (gfx->white_srv) {
		gfx->white_srv->lpVtbl->Release(gfx->white_srv);
		gfx->white_srv = NULL;
	}
	if (gfx->flat_normal_srv) {
		gfx->flat_normal_srv->lpVtbl->Release(gfx->flat_normal_srv);
		gfx->flat_normal_srv = NULL;
	}
	if (gfx->sampler_repeat_aniso) {
		gfx->sampler_repeat_aniso->lpVtbl->Release(gfx->sampler_repeat_aniso);
		gfx->sampler_repeat_aniso = NULL;
	}
	if (gfx->sampler_clamp_linear) {
		gfx->sampler_clamp_linear->lpVtbl->Release(gfx->sampler_clamp_linear);
		gfx->sampler_clamp_linear = NULL;
	}
	if (gfx->sampler_shadow) {
		gfx->sampler_shadow->lpVtbl->Release(gfx->sampler_shadow);
		gfx->sampler_shadow = NULL;
	}

	rg_free(gfx->mesh_slots);
	rg_free(gfx->texture_slots);
	rg_free(gfx->material_slots);
	gfx->mesh_slots = NULL;
	gfx->texture_slots = NULL;
	gfx->material_slots = NULL;
	gfx->mesh_slot_count = 0;
	gfx->texture_slot_count = 0;
	gfx->material_slot_count = 0;
	gfx->mesh_live = 0;
	gfx->texture_live = 0;
	gfx->material_live = 0;
}
