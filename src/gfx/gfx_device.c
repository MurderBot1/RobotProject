#include "rg_gfx_internal.h"

#include <string.h>

#include "../core/mem/rg_mem.h"
#include "diag.h"

/* The backbuffer is UNORM, not _SRGB. The tonemap pass writes display-ready,
 * gamma-encoded values, so an sRGB render target view would encode them a second
 * time and the picture would come out washed out. */
#define RG_GFX_BACKBUFFER_FORMAT DXGI_FORMAT_R8G8B8A8_UNORM
/* MSAA only ever applies to the HDR intermediates; the swapchain stays 1x. */
#define RG_GFX_HDR_FORMAT DXGI_FORMAT_R16G16B16A16_FLOAT
#define RG_GFX_BUFFER_COUNT 2

static void log_hresult(const char *what, HRESULT result)
{
	rg_diag_log("%s failed: 0x%08lx", what, (unsigned long)result);
}

static IDXGIAdapter1 *pick_adapter(IDXGIFactory6 *factory)
{
	IDXGIAdapter1 *adapter = NULL;

	if (SUCCEEDED(factory->lpVtbl->EnumAdapterByGpuPreference(
			    factory, 0, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, &IID_IDXGIAdapter1,
			    (void **)&adapter))) {
		return adapter;
	}
	if (SUCCEEDED(factory->lpVtbl->EnumAdapters1(factory, 0, &adapter))) {
		return adapter;
	}
	return NULL;
}

static HRESULT create_device_with(IDXGIAdapter1 *adapter, UINT flags, ID3D11Device **out_device,
				  ID3D11DeviceContext **out_context, D3D_FEATURE_LEVEL *out_level)
{
	static const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_1,
						    D3D_FEATURE_LEVEL_11_0 };
	D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
	HRESULT result;

	result = D3D11CreateDevice(adapter ? (IDXGIAdapter *)adapter : NULL,
				   adapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, NULL,
				   flags, levels, 2, D3D11_SDK_VERSION, out_device, &level,
				   out_context);
	if (result == E_INVALIDARG) {
		/* Runtimes older than the 11.1 SDK reject 11.1 in the list outright. */
		result = D3D11CreateDevice(adapter ? (IDXGIAdapter *)adapter : NULL,
					   adapter ? D3D_DRIVER_TYPE_UNKNOWN
						   : D3D_DRIVER_TYPE_HARDWARE,
					   NULL, flags, &levels[1], 1, D3D11_SDK_VERSION,
					   out_device, &level, out_context);
	}
	*out_level = level;
	return result;
}

static const char *feature_level_name(D3D_FEATURE_LEVEL level)
{
	switch (level) {
	case D3D_FEATURE_LEVEL_11_1:
		return "11.1";
	case D3D_FEATURE_LEVEL_11_0:
		return "11.0";
	case D3D_FEATURE_LEVEL_10_1:
		return "10.1";
	case D3D_FEATURE_LEVEL_10_0:
		return "10.0";
	default:
		return "9.x";
	}
}

/* Largest sample count the device will render the HDR intermediates at. */
static uint32_t supported_msaa(ID3D11Device *device)
{
	static const uint32_t samples[] = { 8, 4, 2 };

	for (size_t i = 0; i < sizeof samples / sizeof samples[0]; i++) {
		UINT levels = 0;

		if (SUCCEEDED(device->lpVtbl->CheckMultisampleQualityLevels(
			    device, RG_GFX_HDR_FORMAT, samples[i], &levels)) &&
		    levels > 0) {
			return samples[i];
		}
	}
	return 1;
}

static void fill_caps(rg_gfx *gfx, IDXGIAdapter1 *adapter, D3D_FEATURE_LEVEL level)
{
	DXGI_ADAPTER_DESC1 desc;
	UINT name_length;

	memset(&gfx->caps, 0, sizeof gfx->caps);
	gfx->caps.max_texture_size = D3D11_REQ_TEXTURE2D_U_OR_V_DIMENSION;
	gfx->caps.max_msaa = supported_msaa(gfx->device);
	strcpy(gfx->caps.feature_level, feature_level_name(level));

	if (!adapter || FAILED(adapter->lpVtbl->GetDesc1(adapter, &desc))) {
		strcpy(gfx->caps.adapter_name, "unknown");
		return;
	}

	gfx->caps.adapter_vendor = desc.VendorId;
	gfx->caps.adapter_device = desc.DeviceId;
	gfx->caps.dedicated_vram = desc.DedicatedVideoMemory;

	name_length = WideCharToMultiByte(CP_UTF8, 0, desc.Description, -1, gfx->caps.adapter_name,
					  (int)sizeof gfx->caps.adapter_name - 1, NULL, NULL);
	if (name_length > 0) {
		gfx->caps.adapter_name[name_length - 1] = '\0';
	} else {
		strcpy(gfx->caps.adapter_name, "unknown");
	}
}

static void detect_tearing(rg_gfx *gfx, IDXGIFactory6 *factory)
{
	IDXGIFactory5 *factory5 = NULL;
	BOOL allow = FALSE;

	gfx->tearing_supported = false;
	if (SUCCEEDED(factory->lpVtbl->QueryInterface(factory, &IID_IDXGIFactory5,
						      (void **)&factory5))) {
		if (SUCCEEDED(factory5->lpVtbl->CheckFeatureSupport(
			    factory5, DXGI_FEATURE_PRESENT_ALLOW_TEARING, &allow, sizeof allow))) {
			gfx->tearing_supported = allow != FALSE;
		}
		factory5->lpVtbl->Release(factory5);
	}
}

bool rg_gfx_device_create(rg_gfx *gfx)
{
	IDXGIFactory6 *factory = NULL;
	IDXGIAdapter1 *adapter = NULL;
	ID3D11DeviceContext *context = NULL;
	D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
	UINT flags = D3D11_CREATE_DEVICE_BGRA_SUPPORT;
	HRESULT result;

	if (!gfx) {
		return false;
	}

	if (FAILED(CreateDXGIFactory1(&IID_IDXGIFactory6, (void **)&factory))) {
		rg_diag_log("DXGI 1.6 factory unavailable");
		return false;
	}

	adapter = pick_adapter(factory);
	if (!adapter) {
		rg_diag_log("no DXGI adapter found");
		factory->lpVtbl->Release(factory);
		return false;
	}

	if (gfx->config.debug_layer) {
		flags |= D3D11_CREATE_DEVICE_DEBUG;
	}

	result = create_device_with(adapter, flags, &gfx->device, &context, &level);
	if (FAILED(result) && (flags & D3D11_CREATE_DEVICE_DEBUG)) {
		/* The debug layer is an optional Windows feature; a machine without it
		   must still run the game, just without validation messages. */
		rg_diag_log("D3D11 debug layer unavailable, continuing without it");
		flags &= ~(UINT)D3D11_CREATE_DEVICE_DEBUG;
		result = create_device_with(adapter, flags, &gfx->device, &context, &level);
	}
	if (FAILED(result)) {
		log_hresult("D3D11CreateDevice", result);
		adapter->lpVtbl->Release(adapter);
		factory->lpVtbl->Release(factory);
		return false;
	}

	gfx->context = context;
	{
		ID3D11DeviceContext1 *context1 = NULL;

		if (SUCCEEDED(gfx->context->lpVtbl->QueryInterface(
			    gfx->context, &IID_ID3D11DeviceContext1, (void **)&context1))) {
			gfx->context1 = context1;
		}
	}
	detect_tearing(gfx, factory);
	fill_caps(gfx, adapter, level);

	adapter->lpVtbl->Release(adapter);
	factory->lpVtbl->Release(factory);

	/* The requested sample count is a wish; the HDR format has the final say. */
	if ((uint32_t)gfx->msaa > gfx->caps.max_msaa) {
		gfx->msaa = (rg_gfx_msaa)gfx->caps.max_msaa;
	}

	rg_diag_log("D3D11 device: %s, feature level %s, %u MB VRAM, MSAA %ux", gfx->caps.adapter_name,
		    gfx->caps.feature_level, (unsigned)(gfx->caps.dedicated_vram / RG_MIB),
		    (unsigned)gfx->msaa);
	return true;
}

void rg_gfx_device_destroy(rg_gfx *gfx)
{
	if (!gfx) {
		return;
	}
	if (gfx->context1) {
		gfx->context1->lpVtbl->Release(gfx->context1);
		gfx->context1 = NULL;
	}
	if (gfx->context) {
		gfx->context->lpVtbl->ClearState(gfx->context);
		gfx->context->lpVtbl->Flush(gfx->context);
		gfx->context->lpVtbl->Release(gfx->context);
		gfx->context = NULL;
	}
	if (gfx->device) {
		gfx->device->lpVtbl->Release(gfx->device);
		gfx->device = NULL;
	}
}

static void release_backbuffer(rg_gfx *gfx)
{
	if (gfx->backbuffer_rtv) {
		gfx->backbuffer_rtv->lpVtbl->Release(gfx->backbuffer_rtv);
		gfx->backbuffer_rtv = NULL;
	}
	if (gfx->backbuffer) {
		gfx->backbuffer->lpVtbl->Release(gfx->backbuffer);
		gfx->backbuffer = NULL;
	}
}

/* A chain created for an HWND exposes the current back buffer as index 0 and
 * rotates the rest internally, so one view covers every frame. */
static bool create_backbuffer(rg_gfx *gfx)
{
	HRESULT result;

	result = gfx->swapchain->lpVtbl->GetBuffer(gfx->swapchain, 0, &IID_ID3D11Texture2D,
						   (void **)&gfx->backbuffer);
	if (FAILED(result)) {
		log_hresult("swapchain GetBuffer", result);
		return false;
	}
	result = gfx->device->lpVtbl->CreateRenderTargetView(gfx->device,
							    (ID3D11Resource *)gfx->backbuffer,
							    NULL, &gfx->backbuffer_rtv);
	if (FAILED(result)) {
		log_hresult("CreateRenderTargetView", result);
		release_backbuffer(gfx);
		return false;
	}
	return true;
}

bool rg_gfx_swapchain_create(rg_gfx *gfx)
{
	DXGI_SWAP_CHAIN_DESC1 desc;
	IDXGIFactory6 *factory = NULL;
	IDXGISwapChain1 *chain1 = NULL;
	HRESULT result;

	if (!gfx || !gfx->device || !gfx->hwnd) {
		return false;
	}

	if (FAILED(CreateDXGIFactory1(&IID_IDXGIFactory6, (void **)&factory))) {
		rg_diag_log("cannot create a DXGI factory for the swapchain");
		return false;
	}

	memset(&desc, 0, sizeof desc);
	desc.Width = gfx->width;
	desc.Height = gfx->height;
	desc.Format = RG_GFX_BACKBUFFER_FORMAT;
	desc.SampleDesc.Count = 1;
	desc.SampleDesc.Quality = 0;
	desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
	desc.BufferCount = RG_GFX_BUFFER_COUNT;
	desc.Scaling = DXGI_SCALING_STRETCH;
	desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
	desc.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
	/* Tearing is only legal when the chain is created with the flag and presents
	   with vsync off, so both sides are decided here once. */
	if (gfx->tearing_supported && !gfx->vsync) {
		desc.Flags |= DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING;
	}

	result = factory->lpVtbl->CreateSwapChainForHwnd(factory, (IUnknown *)gfx->device, gfx->hwnd,
						       &desc, NULL, NULL, &chain1);
	if (FAILED(result)) {
		log_hresult("CreateSwapChainForHwnd", result);
		factory->lpVtbl->Release(factory);
		return false;
	}

	/* Alt+Enter is handled by the game's own window code, not by DXGI. */
	factory->lpVtbl->MakeWindowAssociation(factory, gfx->hwnd, DXGI_MWA_NO_ALT_ENTER);
	factory->lpVtbl->Release(factory);

	result = chain1->lpVtbl->QueryInterface(chain1, &IID_IDXGISwapChain3, (void **)&gfx->swapchain);
	chain1->lpVtbl->Release(chain1);
	if (FAILED(result)) {
		log_hresult("IDXGISwapChain3 unavailable", result);
		return false;
	}

	return create_backbuffer(gfx);
}

void rg_gfx_swapchain_release(rg_gfx *gfx)
{
	if (!gfx) {
		return;
	}
	release_backbuffer(gfx);
	if (gfx->swapchain) {
		gfx->swapchain->lpVtbl->SetFullscreenState(gfx->swapchain, FALSE, NULL);
		gfx->swapchain->lpVtbl->Release(gfx->swapchain);
		gfx->swapchain = NULL;
	}
}

void rg_gfx_wait_idle(rg_gfx *gfx)
{
	D3D11_QUERY_DESC query_desc;
	ID3D11Query *query = NULL;
	HRESULT result;

	if (!gfx || !gfx->context || !gfx->device) {
		return;
	}
	if (gfx->device_lost) {
		return;
	}

	memset(&query_desc, 0, sizeof query_desc);
	query_desc.Query = D3D11_QUERY_EVENT;
	result = gfx->device->lpVtbl->CreateQuery(gfx->device, &query_desc, &query);
	if (FAILED(result)) {
		gfx->context->lpVtbl->Flush(gfx->context);
		return;
	}

	gfx->context->lpVtbl->End(gfx->context, (ID3D11Asynchronous *)query);
	gfx->context->lpVtbl->Flush(gfx->context);
	while (gfx->context->lpVtbl->GetData(gfx->context, (ID3D11Asynchronous *)query, NULL, 0,
					    0) == S_FALSE) {
		Sleep(0);
	}
	query->lpVtbl->Release(query);
}

bool rg_gfx_device_ok(rg_gfx *gfx)
{
	HRESULT reason;

	if (!gfx || !gfx->device || gfx->device_lost) {
		return false;
	}

	reason = gfx->device->lpVtbl->GetDeviceRemovedReason(gfx->device);
	if (reason != S_OK) {
		log_hresult("device removed", reason);
		gfx->device_lost = true;
		return false;
	}
	return true;
}

bool rg_gfx_resize(rg_gfx *gfx, uint32_t width, uint32_t height)
{
	UINT flags = 0;
	HRESULT result;

	if (!gfx || !gfx->swapchain) {
		return false;
	}
	/* A minimised window reports 0x0; there is nothing to resize until it returns. */
	if (width == 0 || height == 0) {
		return true;
	}
	if (width == gfx->width && height == gfx->height) {
		return true;
	}
	if (!rg_gfx_device_ok(gfx)) {
		return false;
	}

	if (gfx->tearing_supported && !gfx->vsync) {
		flags |= DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING;
	}

	rg_gfx_wait_idle(gfx);
	release_backbuffer(gfx);

	result = gfx->swapchain->lpVtbl->ResizeBuffers(gfx->swapchain, 0, width, height,
						       RG_GFX_BACKBUFFER_FORMAT, flags);
	if (FAILED(result)) {
		log_hresult("ResizeBuffers", result);
		return false;
	}

	gfx->width = width;
	gfx->height = height;

	if (!create_backbuffer(gfx)) {
		return false;
	}
	if (gfx->passes) {
		return rg_gfx_passes_resize(gfx);
	}
	return true;
}

bool rg_gfx_set_msaa(rg_gfx *gfx, rg_gfx_msaa msaa)
{
	uint32_t requested;

	if (!gfx) {
		return false;
	}
	if ((uint32_t)msaa > gfx->caps.max_msaa) {
		rg_diag_log("MSAA %ux unsupported, using %ux", (unsigned)msaa,
			    (unsigned)gfx->caps.max_msaa);
	}
	requested = (uint32_t)msaa;
	if (requested > gfx->caps.max_msaa) {
		requested = gfx->caps.max_msaa;
	}
	if (requested == 0) {
		requested = RG_GFX_MSAA_OFF;
	}
	gfx->msaa = (rg_gfx_msaa)requested;

	/* The pass layer owns every multi-sampled target, so it has to rebuild them. */
	if (gfx->passes) {
		return rg_gfx_passes_resize(gfx);
	}
	return true;
}

rg_gfx_caps rg_gfx_caps_get(const rg_gfx *gfx)
{
	rg_gfx_caps empty;

	if (!gfx) {
		memset(&empty, 0, sizeof empty);
		return empty;
	}
	return gfx->caps;
}

uint32_t rg_gfx_width(const rg_gfx *gfx)
{
	return gfx ? gfx->width : 0;
}

uint32_t rg_gfx_height(const rg_gfx *gfx)
{
	return gfx ? gfx->height : 0;
}

bool rg_gfx_present(rg_gfx *gfx)
{
	UINT present_flags = 0;
	UINT sync_interval = 1;
	HRESULT result;

	if (!gfx || !gfx->swapchain) {
		return false;
	}
	if (!gfx->vsync) {
		sync_interval = 0;
		if (gfx->tearing_supported) {
			present_flags |= DXGI_PRESENT_ALLOW_TEARING;
		}
	}

	result = gfx->swapchain->lpVtbl->Present(gfx->swapchain, sync_interval, present_flags);
	if (result == DXGI_ERROR_DEVICE_REMOVED || result == DXGI_ERROR_DEVICE_RESET) {
		gfx->device_lost = true;
		log_hresult("Present", result);
		return false;
	}
	if (FAILED(result)) {
		log_hresult("Present", result);
		return false;
	}
	return true;
}

void rg_gfx_set_wireframe(rg_gfx *gfx, bool enabled)
{
	if (!gfx) {
		return;
	}
	gfx->wireframe = enabled;
	if (gfx->passes) {
		rg_gfx_passes_set_wireframe(gfx, enabled);
	}
}

bool rg_gfx_create(rg_gfx **out_gfx, const rg_gfx_config *config)
{
	rg_gfx *gfx;

	if (!out_gfx) {
		return false;
	}
	*out_gfx = NULL;
	if (!config || !config->native_window) {
		rg_diag_log("rg_gfx_create needs a window and a config");
		return false;
	}

	gfx = rg_calloc(1, sizeof *gfx);
	if (!gfx) {
		rg_diag_log("out of memory allocating the renderer");
		return false;
	}

	gfx->config = *config;
	gfx->hwnd = (HWND)config->native_window;
	gfx->width = config->width ? config->width : 1;
	gfx->height = config->height ? config->height : 1;
	gfx->vsync = config->vsync;
	gfx->msaa = config->msaa >= RG_GFX_MSAA_OFF ? config->msaa : RG_GFX_MSAA_OFF;

	if (!rg_gfx_device_create(gfx)) {
		rg_gfx_destroy(gfx);
		return false;
	}
	if (!rg_gfx_swapchain_create(gfx)) {
		rg_gfx_destroy(gfx);
		return false;
	}
	if (!rg_gfx_resources_create(gfx)) {
		rg_gfx_destroy(gfx);
		return false;
	}
	if (!rg_gfx_text_create(gfx)) {
		rg_gfx_destroy(gfx);
		return false;
	}
	if (!rg_gfx_passes_create(gfx)) {
		rg_diag_log("renderer pass graph failed to initialise");
		rg_gfx_destroy(gfx);
		return false;
	}

	*out_gfx = gfx;
	return true;
}

void rg_gfx_destroy(rg_gfx *gfx)
{
	if (!gfx) {
		return;
	}

	if (gfx->passes) {
		rg_gfx_passes_destroy(gfx);
		gfx->passes = NULL;
	}
	rg_gfx_text_destroy(gfx);
	rg_gfx_resources_destroy(gfx);
	if (gfx->device) {
		rg_gfx_wait_idle(gfx);
	}
	rg_gfx_swapchain_release(gfx);
	rg_gfx_device_destroy(gfx);
	rg_free(gfx);
}
