#include "rg_gfx_internal.h"

#include <math.h>
#include <string.h>

#include "../core/mem/rg_mem.h"
#include "../core/png/rg_png.h"
#include "diag.h"

/* Frame timing uses the same counter the game's clock does; the frequency never
 * changes for the life of a process, so it is fetched once. */
static double now_seconds(void)
{
	static LARGE_INTEGER frequency;
	LARGE_INTEGER counter;

	if (frequency.QuadPart == 0) {
		QueryPerformanceFrequency(&frequency);
		if (frequency.QuadPart == 0) {
			frequency.QuadPart = 1;
		}
	}
	QueryPerformanceCounter(&counter);
	return (double)counter.QuadPart / (double)frequency.QuadPart;
}

static uint32_t popcount32(uint32_t bits)
{
	uint32_t count = 0;

	while (bits) {
		count += bits & 1u;
		bits >>= 1;
	}
	return count;
}

void rg_gfx_frame_begin(rg_gfx *gfx, const rg_gfx_frame *frame)
{
	uint32_t lights = 0;

	if (!gfx) {
		return;
	}

	memset(&gfx->frame, 0, sizeof gfx->frame);
	if (frame) {
		uint32_t views = frame->view_count;

		if (views > RG_GFX_MAX_VIEWS) {
			views = RG_GFX_MAX_VIEWS;
		}
		gfx->frame.view_count = views;
		for (uint32_t i = 0; i < views; i++) {
			gfx->frame.views[i] = frame->views[i];
		}
		gfx->frame.params = frame->params;
		gfx->params = frame->params;
		gfx->frame.pass_mask = frame->pass_mask ? frame->pass_mask : RG_GFX_PASS_DEFAULT;
		gfx->frame.clear_color = frame->clear_color;

		if (frame->point_lights && frame->point_light_count) {
			lights = frame->point_light_count;
			if (lights > RG_GFX_MAX_POINT_LIGHTS) {
				lights = RG_GFX_MAX_POINT_LIGHTS;
			}
			memcpy(gfx->point_lights, frame->point_lights,
			       (size_t)lights * sizeof gfx->point_lights[0]);
		}
	}
	/* The pass layer reads the copy, never the caller's array. */
	gfx->frame.point_lights = gfx->point_lights;
	gfx->frame.point_light_count = lights;

	gfx->draw_count = 0;
	gfx->draw_overflow = false;
	gfx->ui_quad_count = 0;

	memset(&gfx->stats, 0, sizeof gfx->stats);
	gfx->stats.passes = popcount32(gfx->frame.pass_mask);
	gfx->stats.meshes = gfx->mesh_live;
	gfx->stats.textures = gfx->texture_live;
	gfx->stats.materials = gfx->material_live;

	gfx->cpu_frame_start = now_seconds();
}

/* World-space bounds: centre through the transform, radius through its largest
 * axis scale. Conservative by a hair for non-uniform scales, which only ever
 * makes the cull keep an object it could have dropped. */
static float transform_max_scale(rg_mat4 transform)
{
	float sx = sqrtf(transform.m[0][0] * transform.m[0][0] +
			 transform.m[1][0] * transform.m[1][0] +
			 transform.m[2][0] * transform.m[2][0]);
	float sy = sqrtf(transform.m[0][1] * transform.m[0][1] +
			 transform.m[1][1] * transform.m[1][1] +
			 transform.m[2][1] * transform.m[2][1]);
	float sz = sqrtf(transform.m[0][2] * transform.m[0][2] +
			 transform.m[1][2] * transform.m[1][2] +
			 transform.m[2][2] * transform.m[2][2]);

	return rg_max_f(sx, rg_max_f(sy, sz));
}

void rg_gfx_draw(rg_gfx *gfx, uint32_t view_index, rg_mesh mesh, rg_material material,
		 rg_mat4 transform)
{
	struct rg_gfx_mesh_slot *mesh_slot;
	struct rg_gfx_material_slot *material_slot;
	rg_draw_item *item;
	rg_vec3 view_position;
	float radius;

	if (!gfx) {
		return;
	}
	if (gfx->draw_count >= RG_GFX_MAX_DRAW_ITEMS) {
		if (!gfx->draw_overflow) {
			gfx->draw_overflow = true;
			rg_diag_log("draw list overflow: more than %u submissions this frame",
				    (unsigned)RG_GFX_MAX_DRAW_ITEMS);
		}
		return;
	}
	if (view_index >= gfx->frame.view_count) {
		return;
	}

	mesh_slot = rg_gfx_mesh_slot(gfx, mesh);
	material_slot = rg_gfx_material_slot(gfx, material);
	if (!mesh_slot || !material_slot || mesh_slot->index_count == 0) {
		return;
	}

	item = &gfx->draws[gfx->draw_count++];
	memset(item, 0, sizeof *item);

	item->vertex_buffer = mesh_slot->vertex_buffer;
	item->index_buffer = mesh_slot->index_buffer;
	item->index_count = mesh_slot->index_count;
	item->base_vertex = 0;
	item->transform = transform;
	item->view_index = view_index;
	item->shader_kind = (uint32_t)material_slot->desc.shader;
	item->needs_shadow = material_slot->desc.casts_shadow != 0;
	item->receives_shadow = material_slot->desc.receives_shadow != 0;
	/* Anything the shader blends has to be ordered per pixel, so it goes in the
	   transparent bucket whatever its shader kind claims. */
	item->transparent = material_slot->desc.shader == RG_SHADER_TRANSPARENT ||
				    material_slot->desc.opacity < 1.0f;

	radius = mesh_slot->bounds.radius;
	item->bounds_center = rg_mat4_transform_point(transform, mesh_slot->bounds.center);
	item->bounds_radius = radius > 0.0f ? radius * transform_max_scale(transform) : 0.0f;

	/* Sorting depth is measured along the view's forward axis, so two objects at
	   the same distance from the camera compare equal whichever way it turns. */
	view_position = rg_mat4_transform_point(gfx->frame.views[view_index].view,
						item->bounds_center);
	item->view_depth = -view_position.z;

	item->albedo_tint = material_slot->desc.albedo_tint;
	item->uv_scale = material_slot->desc.uv_scale;
	item->projection = material_slot->desc.projection;
	item->world_uv_scale = material_slot->desc.world_uv_scale;
	item->projection_sharpness = material_slot->desc.projection_sharpness;
	item->slope_blend = material_slot->desc.slope_blend;
	item->roughness = material_slot->desc.roughness;
	item->metallic = material_slot->desc.metallic;
	item->normal_strength = material_slot->desc.normal_strength;
	item->emissive = material_slot->desc.emissive;
	item->opacity = material_slot->desc.opacity;

	/* Missing maps fall back to the neutral defaults, so a material only has to
	   specify the maps it actually has. */
	item->albedo = material_slot->albedo ? material_slot->albedo : gfx->white_srv;
	item->normal_map =
		material_slot->normal_map ? material_slot->normal_map : gfx->flat_normal_srv;
	item->orm = material_slot->orm ? material_slot->orm : gfx->white_srv;
	item->detail = material_slot->detail ? material_slot->detail : gfx->white_srv;

	gfx->stats.draw_calls++;
	gfx->stats.triangles += mesh_slot->index_count / 3;
}

/* true when a belongs later in the sorted order than b. */
static bool depth_after(const rg_draw_item *a, const rg_draw_item *b, bool far_first)
{
	return far_first ? a->view_depth < b->view_depth : a->view_depth > b->view_depth;
}

static void sift_down(rg_draw_item *items, uint32_t root, uint32_t count, bool far_first)
{
	for (;;) {
		uint32_t child = root * 2 + 1;
		rg_draw_item swap;

		if (child >= count) {
			return;
		}
		if (child + 1 < count && depth_after(&items[child + 1], &items[child], far_first)) {
			child++;
		}
		if (!depth_after(&items[child], &items[root], far_first)) {
			return;
		}
		swap = items[root];
		items[root] = items[child];
		items[child] = swap;
		root = child;
	}
}

/* Heapsort: in place, no allocation, and its worst case is the average case,
 * which matters on the frame where a test scene submits sixteen thousand draws. */
static void sort_by_depth(rg_draw_item *items, uint32_t count, bool far_first)
{
	if (count < 2) {
		return;
	}
	for (uint32_t root = count / 2; root-- > 0;) {
		sift_down(items, root, count, far_first);
	}
	for (uint32_t end = count; end-- > 1;) {
		rg_draw_item swap = items[0];

		items[0] = items[end];
		items[end] = swap;
		sift_down(items, 0, end, far_first);
	}
}

static void cull_and_sort(rg_gfx *gfx)
{
	rg_frustum frusta[RG_GFX_MAX_VIEWS];
	uint32_t views = gfx->frame.view_count;
	uint32_t kept = 0;
	uint32_t head;
	uint32_t tail;
	uint32_t casters = 0;
	uint64_t triangles = 0;

	for (uint32_t i = 0; i < views; i++) {
		frusta[i] = rg_frustum_from_matrix(gfx->frame.views[i].view_projection);
	}

	for (uint32_t i = 0; i < gfx->draw_count; i++) {
		rg_draw_item *item = &gfx->draws[i];
		bool visible = true;

		if (item->view_index < views) {
			rg_sphere sphere = rg_sphere_at(item->bounds_center, item->bounds_radius);

			visible = rg_frustum_contains_sphere(frusta[item->view_index], sphere);
		}
		/* An off-screen caster can still shadow what is on screen. */
		if (!visible && !item->needs_shadow) {
			continue;
		}
		if (kept != i) {
			gfx->draws[kept] = *item;
		}
		kept++;
	}

	/* One partition pass, then each half sorted the way its blend mode needs:
	   opaque front to back so early-Z rejects the most pixels, transparent back
	   to front so blending composites correctly. */
	head = 0;
	tail = kept;
	while (head < tail) {
		if (!gfx->draws[head].transparent) {
			head++;
			continue;
		}
		tail--;
		if (tail != head) {
			rg_draw_item swap = gfx->draws[head];

			gfx->draws[head] = gfx->draws[tail];
			gfx->draws[tail] = swap;
		}
	}

	sort_by_depth(gfx->draws, head, false);
	sort_by_depth(gfx->draws + head, kept - head, true);

	for (uint32_t i = 0; i < kept; i++) {
		triangles += gfx->draws[i].index_count / 3;
		if (gfx->draws[i].needs_shadow) {
			casters++;
		}
	}

	gfx->draw_count = kept;
	gfx->stats.draw_calls = kept;
	gfx->stats.triangles = (uint32_t)triangles;
	gfx->stats.visible_instances = kept;
	gfx->stats.shadow_casters = casters;
}

void rg_gfx_frame_end(rg_gfx *gfx)
{
	if (!gfx) {
		return;
	}

	cull_and_sort(gfx);

	if (gfx->passes && !gfx->device_lost) {
		if (rg_gfx_passes_render(gfx)) {
			rg_gfx_passes_read_timings(gfx, &gfx->stats);
		} else {
			rg_diag_log("frame %llu: pass graph failed", (unsigned long long)gfx->frame_index);
		}
	}

	gfx->stats.cpu_frame_ms = (float)((now_seconds() - gfx->cpu_frame_start) * 1000.0);

	if (!gfx->device_lost) {
		rg_gfx_present(gfx);
	}
	gfx->frame_index++;
}

rg_gfx_stats rg_gfx_frame_stats(const rg_gfx *gfx)
{
	rg_gfx_stats empty;

	if (!gfx) {
		memset(&empty, 0, sizeof empty);
		return empty;
	}
	return gfx->stats;
}

bool rg_gfx_capture(rg_gfx *gfx, const char *path)
{
	D3D11_TEXTURE2D_DESC desc;
	D3D11_TEXTURE2D_DESC staging_desc;
	D3D11_MAPPED_SUBRESOURCE mapped;
	ID3D11Texture2D *back = NULL;
	ID3D11Texture2D *staging = NULL;
	rg_image image;
	uint8_t *pixels;
	bool ok = false;
	bool bgra;
	HRESULT result;

	if (!gfx || !path || !gfx->swapchain) {
		return false;
	}
	if (!rg_gfx_device_ok(gfx)) {
		rg_diag_log("capture refused: device lost");
		return false;
	}

	rg_gfx_wait_idle(gfx);

	/* Present hands the drawn buffer to the desktop and exposes a different one as
	   the back buffer, so what was rendered is no longer readable. Drawing the
	   accumulated frame once more and copying it before presenting is the only
	   reliable route; a screenshot is a debug action, so the extra frame is fine. */
	if (!gfx->passes || !rg_gfx_passes_render(gfx)) {
		rg_diag_log("capture: frame could not be re-rendered");
		return false;
	}
	back = gfx->backbuffer;
	back->lpVtbl->AddRef(back);
	back->lpVtbl->GetDesc(back, &desc);

	staging_desc = desc;
	staging_desc.Usage = D3D11_USAGE_STAGING;
	staging_desc.BindFlags = 0;
	staging_desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
	staging_desc.MiscFlags = 0;

	result = gfx->device->lpVtbl->CreateTexture2D(gfx->device, &staging_desc, NULL, &staging);
	if (FAILED(result)) {
		rg_diag_log("capture: staging texture failed: 0x%08lx", (unsigned long)result);
		back->lpVtbl->Release(back);
		return false;
	}

	gfx->context->lpVtbl->CopyResource(gfx->context, (ID3D11Resource *)staging,
					   (ID3D11Resource *)back);
	result = gfx->context->lpVtbl->Map(gfx->context, (ID3D11Resource *)staging, 0,
					   D3D11_MAP_READ, 0, &mapped);
	if (FAILED(result)) {
		rg_diag_log("capture: Map failed: 0x%08lx", (unsigned long)result);
		staging->lpVtbl->Release(staging);
		back->lpVtbl->Release(back);
		return false;
	}

	pixels = rg_malloc((size_t)desc.Width * desc.Height * 4);
	if (!pixels) {
		rg_diag_log("capture: out of memory for %ux%u", (unsigned)desc.Width,
			    (unsigned)desc.Height);
	} else {
		/* The backbuffer is R8G8B8A8, which PNG already wants; only a BGRA
		   chain needs the channels swapped. */
		bgra = desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM ||
		       desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB;
		for (uint32_t y = 0; y < desc.Height; y++) {
			const uint8_t *source = (const uint8_t *)mapped.pData + (size_t)y * mapped.RowPitch;
			uint8_t *target = pixels + (size_t)y * desc.Width * 4;

			if (bgra) {
				for (uint32_t x = 0; x < desc.Width; x++) {
					target[x * 4 + 0] = source[x * 4 + 2];
					target[x * 4 + 1] = source[x * 4 + 1];
					target[x * 4 + 2] = source[x * 4 + 0];
					target[x * 4 + 3] = source[x * 4 + 3];
				}
			} else {
				memcpy(target, source, (size_t)desc.Width * 4);
			}
		}

		image.width = desc.Width;
		image.height = desc.Height;
		image.channels = 4;
		image.pixels = pixels;
		ok = rg_png_write_file(path, &image);
		if (!ok) {
			rg_diag_log("capture: writing %s failed", path);
		}
		rg_free(pixels);
	}

	gfx->context->lpVtbl->Unmap(gfx->context, (ID3D11Resource *)staging, 0);
	staging->lpVtbl->Release(staging);
	back->lpVtbl->Release(back);
	rg_gfx_present(gfx);
	return ok;
}
