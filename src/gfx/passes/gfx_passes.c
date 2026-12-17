#include "rg_gfx_pass_state.h"

#include <math.h>
#include <string.h>

#include "diag.h"
#include "rg_mem.h"

/* The frame graph.
 *
 *   shadow cascades -> depth prepass -> light cull -> SSAO -> opaque -> sky
 *   -> transparent -> resolve -> bloom -> tonemap -> UI
 *
 * Passes are enabled per frame by rg_gfx_frame.pass_mask, so the graph is the
 * same declaration the public header documents rather than a parallel truth.
 * Nothing here allocates after creation. */

static const float RG_GFX_DEFAULT_SATURATION = 1.0f;
static const float RG_GFX_DEFAULT_CONTRAST = 1.0f;

void rg_gfx_fill_frame_constants(rg_gfx_pass_state *state, const rg_gfx_frame_params *params,
				const rg_gfx_view *view)
{
	rg_frame_constants *c = &state->frame_constants;
	bool invertible = false;
	float tan_half = tanf(view->fov_y * 0.5f);
	float aspect = 1.0f;
	float near_ratio;

	if (!(tan_half > 0.0f)) {
		tan_half = 0.57735f;
	}
	if (view->height > 0.0f && view->width > 0.0f) {
		aspect = view->width / view->height;
	}

	c->view = view->view;
	c->projection = view->projection;
	c->view_projection = view->view_projection;
	c->inv_view_projection = rg_mat4_inverse(view->view_projection, &invertible);
	c->inv_projection = rg_mat4_inverse(view->projection, &invertible);
	for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
		c->cascade_vp[i] = state->cascade_matrix[i];
	}

	c->camera_position = rg_v4(view->position.x, view->position.y, view->position.z, 0.0f);
	c->screen_size = rg_v4((float)state->width, (float)state->height, 1.0f / (float)state->width,
			       1.0f / (float)state->height);
	c->cascade_splits = rg_v4(state->cascade_split[0], state->cascade_split[1],
				  state->cascade_split[2], state->cascade_split[3]);
	c->cascade_texel = rg_v4(state->cascade_texel[0], state->cascade_texel[1],
				 state->cascade_texel[2], state->cascade_texel[3]);
	/* y is the normal offset in shadow texels: the shader multiplies it by one
	   texel of world size and by the grazing angle. z is a depth bias in
	   light-space depth units, on top of the slope-scaled rasterizer bias. */
	c->shadow_params = rg_v4(1.0f / (float)state->shadow_size,
				 params->shadow_normal_bias > 0.0f ? params->shadow_normal_bias : 1.5f,
				 params->shadow_depth_bias, params->shadow_distance);

	rg_vec3 sun = rg_v3_normalize(params->direction);
	c->sun_direction = rg_v4(sun.x, sun.y, sun.z, params->intensity);
	c->sun_color = rg_v4(params->color.x, params->color.y, params->color.z, 0.0f);
	c->atmosphere_zenith = rg_v4(params->atmosphere_zenith.x, params->atmosphere_zenith.y,
				     params->atmosphere_zenith.z, params->atmosphere_rayleigh);
	c->atmosphere_horizon = rg_v4(params->atmosphere_horizon.x, params->atmosphere_horizon.y,
				      params->atmosphere_horizon.z, params->atmosphere_mie);
	c->atmosphere_ground = rg_v4(params->atmosphere_ground.x, params->atmosphere_ground.y,
				     params->atmosphere_ground.z, params->atmosphere_turbidity);
	c->cloud = rg_v4(params->cloud_coverage, params->cloud_sharpness, params->time_seconds,
			 params->wetness);
	c->fog = rg_v4(params->fog_density, params->fog_height_falloff, params->fog_max, 0.0f);
	c->clip = rg_v4(view->z_near, view->z_far, tan_half, aspect);
	c->grade = rg_v4(params->exposure,
			 params->saturation > 0.0f ? params->saturation : RG_GFX_DEFAULT_SATURATION,
			 params->contrast > 0.0f ? params->contrast : RG_GFX_DEFAULT_CONTRAST,
			 params->vignette);
	c->post = rg_v4(params->bloom_intensity, params->bloom_threshold, 0.0f, 0.0f);

	near_ratio = view->z_near > 0.0f && view->z_far > view->z_near ? logf(view->z_far / view->z_near)
								     : 1.0f;
	c->lighting = rg_v4((float)state->light_count, (float)RG_GFX_CLUSTER_CAPACITY,
			    near_ratio > 0.0f ? 1.0f / near_ratio : 0.0f, 0.0f);
}

void rg_gfx_upload_frame(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	ID3D11Buffer *buffers[4];
	ID3D11DeviceContext *context = gfx->context;
	ID3D11ShaderResourceView *views[3];

	if (!rg_gfx_cbuffer_update(context, state->cb_frame, &state->frame_constants,
				   sizeof state->frame_constants)) {
		return;
	}
	buffers[0] = state->cb_frame;
	buffers[1] = state->cb_draw;
	buffers[2] = state->cb_pass;
	buffers[3] = state->cb_env;
	context->lpVtbl->VSSetConstantBuffers(context, 0, 4, buffers);
	context->lpVtbl->PSSetConstantBuffers(context, 0, 4, buffers);
	context->lpVtbl->CSSetConstantBuffers(context, 0, 4, buffers);

	views[0] = state->light_srv;
	views[1] = state->cluster_counts_srv;
	views[2] = state->cluster_indices_srv;
	context->lpVtbl->PSSetShaderResources(context, 11, 3, views);
	/* The light list is also the compute pass's input. */
	context->lpVtbl->CSSetShaderResources(context, 11, 1, views);
}

void rg_gfx_upload_pass(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	rg_gfx_cbuffer_update(gfx->context, state->cb_pass, &state->pass_constants,
			      sizeof state->pass_constants);
}

void rg_gfx_bind_samplers(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	/* s0 surface, s1 post, s2 shadow comparison, s3 point. A pass leaves the
	   slots it does not sample untouched only if they already hold something the
	   shader ignores, so bind the whole set once per frame instead. */
	ID3D11SamplerState *samplers[4];
	samplers[0] = gfx->sampler_repeat_aniso;
	samplers[1] = gfx->sampler_clamp_linear;
	samplers[2] = state->pipeline.sampler_shadow_compare;
	samplers[3] = state->pipeline.sampler_point;
	gfx->context->lpVtbl->PSSetSamplers(gfx->context, 0, 4, samplers);
	gfx->context->lpVtbl->CSSetSamplers(gfx->context, 1, 2, samplers + 1);
}

void rg_gfx_bind_rect(rg_gfx *gfx, float x, float y, float width, float height,
		      uint32_t target_width, uint32_t target_height)
{
	D3D11_VIEWPORT viewport;
	D3D11_RECT scissor;
	LONG left = (LONG)x;
	LONG top = (LONG)y;
	LONG right = (LONG)(x + width);
	LONG bottom = (LONG)(y + height);

	if (left < 0) {
		left = 0;
	}
	if (top < 0) {
		top = 0;
	}
	/* The scissor and viewport belong to the target being rendered, which is the
	   swapchain for a view but the shadow atlas or a post effect's own size
	   otherwise; clamping to the window size would crop the shadow cascades. */
	if (right > (LONG)target_width) {
		right = (LONG)target_width;
	}
	if (bottom > (LONG)target_height) {
		bottom = (LONG)target_height;
	}
	if (right <= left || bottom <= top) {
		left = 0;
		top = 0;
		right = (LONG)target_width;
		bottom = (LONG)target_height;
	}

	memset(&viewport, 0, sizeof viewport);
	viewport.TopLeftX = (float)left;
	viewport.TopLeftY = (float)top;
	viewport.Width = (float)(right - left);
	viewport.Height = (float)(bottom - top);
	viewport.MinDepth = 0.0f;
	viewport.MaxDepth = 1.0f;
	gfx->context->lpVtbl->RSSetViewports(gfx->context, 1, &viewport);

	scissor.left = left;
	scissor.top = top;
	scissor.right = right;
	scissor.bottom = bottom;
	gfx->context->lpVtbl->RSSetScissorRects(gfx->context, 1, &scissor);
}

void rg_gfx_bind_viewport(rg_gfx_pass_state *state, const rg_gfx_view *view)
{
	rg_gfx *gfx = state->owner;
	float width = view->width > 0.0f ? view->width : (float)state->width;
	float height = view->height > 0.0f ? view->height : (float)state->height;
	rg_gfx_bind_rect(gfx, view->x, view->y, width, height, state->width, state->height);
}

void rg_gfx_bind_fullscreen(rg_gfx_pass_state *state)
{
	rg_gfx_bind_rect(state->owner, 0.0f, 0.0f, (float)state->width, (float)state->height,
			  state->width, state->height);
}

static uint64_t env_signature(const rg_gfx_frame_params *params)
{
	/* Everything the sky is made of except the clock: clouds drift with time, but
	   rebaking the cube every frame for a slow drift would cost more than the
	   reflections are worth. */
	uint64_t hash = 1469598103934665603ull;
	const float values[] = {
		params->direction.x,	     params->direction.y,
		params->direction.z,	     params->color.x,
		params->color.y,	     params->color.z,
		params->intensity,	     params->atmosphere_turbidity,
		params->atmosphere_rayleigh, params->atmosphere_mie,
		params->atmosphere_zenith.x, params->atmosphere_zenith.y,
		params->atmosphere_zenith.z, params->atmosphere_horizon.x,
		params->atmosphere_horizon.y, params->atmosphere_horizon.z,
		params->atmosphere_ground.x, params->atmosphere_ground.y,
		params->atmosphere_ground.z, params->cloud_coverage,
		params->cloud_sharpness,	     params->wetness,
	};

	for (size_t i = 0; i < sizeof values / sizeof values[0]; i++) {
		uint32_t bits;
		memcpy(&bits, &values[i], sizeof bits);
		hash = (hash ^ bits) * 1099511628211ull;
	}
	return hash;
}

static bool create_timing(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	D3D11_QUERY_DESC desc;
	HRESULT result;

	memset(&desc, 0, sizeof desc);
	desc.Query = D3D11_QUERY_TIMESTAMP_DISJOINT;
	for (uint32_t i = 0; i < 2; i++) {
		result = gfx->device->lpVtbl->CreateQuery(gfx->device, &desc, &state->timing_disjoint[i]);
		if (FAILED(result)) {
			return false;
		}
		desc.Query = D3D11_QUERY_TIMESTAMP;
		result = gfx->device->lpVtbl->CreateQuery(gfx->device, &desc, &state->timing_start[i]);
		if (FAILED(result)) {
			return false;
		}
		result = gfx->device->lpVtbl->CreateQuery(gfx->device, &desc, &state->timing_end[i]);
		if (FAILED(result)) {
			return false;
		}
	}
	return true;
}

bool rg_gfx_passes_create(rg_gfx *gfx)
{
	rg_gfx_pass_state *state;

	if (!gfx || !gfx->device || !gfx->context) {
		return false;
	}
	if (gfx->passes) {
		rg_gfx_passes_destroy(gfx);
	}

	state = rg_calloc(1, sizeof *state);
	if (!state) {
		rg_diag_log("out of memory allocating the pass layer");
		return false;
	}
	state->owner = gfx;
	gfx->passes = state;

	if (!rg_pipeline_create(gfx->device, &state->pipeline)) {
		rg_diag_log("pass layer: shader compilation failed");
		rg_gfx_passes_destroy(gfx);
		return false;
	}
	if (!rg_gfx_targets_create(gfx, state) || !rg_gfx_buffers_create(gfx, state)) {
		rg_diag_log("pass layer: render targets failed");
		rg_gfx_passes_destroy(gfx);
		return false;
	}

	state->timing_supported = create_timing(gfx, state) ? 1u : 0u;
	if (!state->timing_supported) {
		rg_diag_log("pass layer: GPU timing queries unavailable, gpu_frame_ms stays 0");
	}
	state->env_signature = 0;
	state->env_baked = 0;
	state->ui_drawn = -1;
	return true;
}

bool rg_gfx_passes_resize(rg_gfx *gfx)
{
	rg_gfx_pass_state *state;

	if (!gfx || !gfx->passes) {
		return false;
	}
	state = gfx->passes;
	rg_gfx_targets_destroy(state);
	/* The environment cube does not depend on the swapchain size, so it keeps its
	   baked contents across a resize. */
	state->env_signature = 0;
	return rg_gfx_targets_create(gfx, state);
}

void rg_gfx_passes_destroy(rg_gfx *gfx)
{
	rg_gfx_pass_state *state;

	if (!gfx || !gfx->passes) {
		return;
	}
	state = gfx->passes;
	for (uint32_t i = 0; i < 2; i++) {
		RG_GFX_RELEASE(state->timing_disjoint[i]);
		RG_GFX_RELEASE(state->timing_start[i]);
		RG_GFX_RELEASE(state->timing_end[i]);
	}
	rg_gfx_buffers_destroy(state);
	rg_gfx_targets_destroy(state);
	rg_gfx_env_targets_destroy(state);
	rg_pipeline_destroy(&state->pipeline);
	gfx->passes = NULL;
	rg_free(state);
}

static void clear_frame_targets(rg_gfx *gfx, rg_gfx_pass_state *state, rg_vec4 clear)
{
	const float color[4] = { clear.x, clear.y, clear.z, clear.w };
	ID3D11RenderTargetView *rtvs[1] = { state->hdr_msaa_rtv };

	gfx->context->lpVtbl->ClearRenderTargetView(gfx->context, state->hdr_msaa_rtv, color);
	gfx->context->lpVtbl->ClearDepthStencilView(gfx->context, state->depth_dsv,
						    D3D11_CLEAR_DEPTH, 1.0f, 0);
	gfx->context->lpVtbl->OMSetRenderTargets(gfx->context, 1, rtvs, state->depth_dsv);
}

static void begin_timing(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	if (!state->timing_supported) {
		return;
	}
	state->timing_slot ^= 1;
	gfx->context->lpVtbl->Begin(gfx->context,
				    (ID3D11Asynchronous *)state->timing_disjoint[state->timing_slot]);
	/* A timestamp query answers End, not Begin: the write happens at End. */
	gfx->context->lpVtbl->End(gfx->context,
				  (ID3D11Asynchronous *)state->timing_start[state->timing_slot]);
}

static void end_timing(rg_gfx *gfx, rg_gfx_pass_state *state)
{
	if (!state->timing_supported) {
		return;
	}
	gfx->context->lpVtbl->End(gfx->context,
				  (ID3D11Asynchronous *)state->timing_end[state->timing_slot]);
	gfx->context->lpVtbl->End(gfx->context,
				  (ID3D11Asynchronous *)state->timing_disjoint[state->timing_slot]);
	state->timing_frame = gfx->frame_index;
}

void rg_gfx_passes_read_timings(rg_gfx *gfx, rg_gfx_stats *stats)
{
	rg_gfx_pass_state *state;
	D3D11_QUERY_DATA_TIMESTAMP_DISJOINT disjoint;
	UINT64 start = 0;
	UINT64 end = 0;
	int32_t slot;

	if (!stats) {
		return;
	}
	if (!gfx || !gfx->passes || !gfx->passes->timing_supported) {
		stats->gpu_frame_ms = 0.0f;
		return;
	}
	state = gfx->passes;
	stats->gpu_frame_ms = state->gpu_frame_ms;
	if (state->timing_frame < 2) {
		return;
	}

	slot = 1 - state->timing_slot;
	/* Do not flush: a frame that is still in flight answers S_FALSE and the
	   previous measurement stands, so the CPU never waits on the GPU here. */
	if (gfx->context->lpVtbl->GetData(gfx->context, (ID3D11Asynchronous *)state->timing_disjoint[slot],
					  &disjoint, sizeof disjoint,
					  D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK) {
		return;
	}
	if (disjoint.Disjoint || disjoint.Frequency == 0) {
		state->gpu_frame_ms = 0.0f;
		stats->gpu_frame_ms = 0.0f;
		return;
	}
	if (gfx->context->lpVtbl->GetData(gfx->context, (ID3D11Asynchronous *)state->timing_start[slot],
					  &start, sizeof start, D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK ||
	    gfx->context->lpVtbl->GetData(gfx->context, (ID3D11Asynchronous *)state->timing_end[slot], &end,
					  sizeof end, D3D11_ASYNC_GETDATA_DONOTFLUSH) != S_OK) {
		return;
	}
	if (end > start) {
		state->gpu_frame_ms = (float)((double)(end - start) * 1000.0 / (double)disjoint.Frequency);
	}
	stats->gpu_frame_ms = state->gpu_frame_ms;
}

bool rg_gfx_passes_bake_environment(rg_gfx *gfx, const rg_gfx_frame_params *params)
{
	if (!gfx || !gfx->passes || !params) {
		return false;
	}
	return rg_gfx_environment_bake(gfx, gfx->passes, params);
}

bool rg_gfx_passes_set_wireframe(rg_gfx *gfx, bool enabled)
{
	if (!gfx || !gfx->passes) {
		return false;
	}
	gfx->passes->wireframe = enabled ? 1u : 0u;
	return true;
}

bool rg_gfx_passes_render(rg_gfx *gfx)
{
	rg_gfx_pass_state *state;
	const rg_gfx_frame *frame;
	const rg_gfx_view *primary = NULL;
	uint32_t pass_mask;
	uint32_t passes = 0;
	bool prepass;
	uint64_t signature;

	if (!gfx || !gfx->passes || !gfx->device) {
		return false;
	}
	state = gfx->passes;
	frame = &gfx->frame;
	pass_mask = frame->pass_mask ? frame->pass_mask : RG_GFX_PASS_DEFAULT;
	state->frame_index = (uint32_t)gfx->frame_index;

	for (uint32_t i = 0; i < frame->view_count && i < RG_GFX_MAX_VIEWS; i++) {
		if (frame->views[i].flags & RG_VIEW_PRIMARY) {
			primary = &frame->views[i];
		}
	}
	if (!primary && frame->view_count > 0) {
		primary = &frame->views[0];
	}

	signature = env_signature(&gfx->params);
	if (!state->env_baked || signature != state->env_signature) {
		/* A fresh signature means a new sun angle or a new sky: rebake before the
		   frame that would sample the old one. */
		state->env_signature = signature;
		state->env_baked = rg_gfx_environment_bake(gfx, state, &gfx->params) ? 1u : 0u;
	}

	begin_timing(gfx, state);

	state->shadow_valid = 0;
	state->light_count = gfx->frame.point_light_count;
	if (state->light_count > RG_GFX_MAX_POINT_LIGHTS) {
		state->light_count = RG_GFX_MAX_POINT_LIGHTS;
	}

	clear_frame_targets(gfx, state, frame->clear_color);
	passes++;

	if (primary) {
		if ((pass_mask & RG_GFX_PASS_SHADOWS) && gfx->params.shadow_distance > 0.0f) {
			rg_gfx_shadow_setup(gfx, state, primary);
			rg_gfx_shadow_render(gfx, state);
			passes++;
		} else {
			for (uint32_t i = 0; i < RG_GFX_SHADOW_CASCADES; i++) {
				state->cascade_matrix[i] = rg_mat4_identity();
				state->cascade_split[i] = 0.0f;
				state->cascade_texel[i] = 0.0f;
			}
		}
	}

	rg_gfx_bind_samplers(gfx, state);
	if (primary) {
		rg_gfx_fill_frame_constants(state, &gfx->params, primary);
		rg_gfx_upload_frame(gfx, state);
	}

	prepass = (pass_mask & RG_GFX_PASS_DEPTH_PREPASS) != 0 && primary != NULL;
	for (uint32_t i = 0; i < frame->view_count && i < RG_GFX_MAX_VIEWS; i++) {
		rg_gfx_fill_frame_constants(state, &gfx->params, &frame->views[i]);
		rg_gfx_upload_frame(gfx, state);
		rg_gfx_bind_viewport(state, &frame->views[i]);
		if (prepass) {
			rg_gfx_depth_prepass(gfx, state, i);
		}
	}
	if (prepass) {
		passes++;
	}

	if (primary && (pass_mask & RG_GFX_PASS_LIGHT_CULL)) {
		rg_gfx_light_cull(gfx, state, primary);
		passes++;
	}
	/* Without MSAA the AO targets hold the cleared ones written at creation, so
	   ambient occlusion is "none" rather than "the previous view's". */
	state->ssao_valid = state->sample_count > 1 ? 0u : 1u;
	if (primary && (pass_mask & RG_GFX_PASS_SSAO) && state->sample_count > 1) {
		rg_gfx_fill_frame_constants(state, &gfx->params, primary);
		rg_gfx_upload_frame(gfx, state);
		rg_gfx_ssao_render(gfx, state);
		state->ssao_valid = 1;
		passes++;
	}

	for (uint32_t i = 0; i < frame->view_count && i < RG_GFX_MAX_VIEWS; i++) {
		const rg_gfx_view *view = &frame->views[i];
		ID3D11RenderTargetView *rtvs[1] = { state->hdr_msaa_rtv };

		rg_gfx_fill_frame_constants(state, &gfx->params, view);
		rg_gfx_upload_frame(gfx, state);
		rg_gfx_bind_viewport(state, view);
		gfx->context->lpVtbl->OMSetRenderTargets(gfx->context, 1, rtvs, state->depth_dsv);
		/* A view may carry a backdrop: its own rectangle is filled before anything of
		   the view draws, clipped to that rectangle so the colour cannot spill across
		   the frame. Alpha 0 is the sentinel for "no backdrop", which is every view
		   that does not ask for one, so those render exactly as they did before. */
		if (view->backdrop.w > 0.0f && gfx->context1) {
			D3D11_RECT rect;
			const float colour[4] = { view->backdrop.x, view->backdrop.y, view->backdrop.z,
						  view->backdrop.w };

			rect.left = (LONG)(view->x + 0.5f);
			rect.top = (LONG)(view->y + 0.5f);
			rect.right = (LONG)(view->x + view->width + 0.5f);
			rect.bottom = (LONG)(view->y + view->height + 0.5f);
			gfx->context1->lpVtbl->ClearView(gfx->context1, (ID3D11View *)state->hdr_msaa_rtv,
							 colour, &rect, 1);
		}

		if (pass_mask & RG_GFX_PASS_OPAQUE) {
			rg_gfx_opaque_render(gfx, state, i, prepass);
			passes++;
		}
		if ((pass_mask & RG_GFX_PASS_SKY) && (view->flags & RG_VIEW_SKY)) {
			rg_gfx_sky_render(gfx, state, view);
			passes++;
		}
		if (pass_mask & RG_GFX_PASS_TRANSPARENT) {
			rg_gfx_transparent_render(gfx, state, i);
			passes++;
		}
	}

	gfx->context->lpVtbl->OMSetRenderTargets(gfx->context, 0, NULL, NULL);
	gfx->context->lpVtbl->ResolveSubresource(gfx->context, (ID3D11Resource *)state->hdr_resolve, 0,
						 (ID3D11Resource *)state->hdr_msaa, 0,
						 DXGI_FORMAT_R16G16B16A16_FLOAT);
	passes++;

	state->bloom_valid = 0;
	if (pass_mask & RG_GFX_PASS_BLOOM) {
		rg_gfx_bloom_render(gfx, state);
		state->bloom_valid = 1;
		passes++;
	}
	if (pass_mask & RG_GFX_PASS_TONEMAP) {
		rg_gfx_tonemap_render(gfx, state);
		passes++;
	}

	if ((pass_mask & RG_GFX_PASS_UI) && gfx->ui_quad_count > 0) {
		rg_gfx_passes_draw_ui(gfx);
		passes++;
	}

	end_timing(gfx, state);
	gfx->stats.passes = passes;
	return !gfx->device_lost;
}

void rg_gfx_upload_draw(rg_gfx *gfx, rg_gfx_pass_state *state, const rg_draw_item *item)
{
	rg_draw_constants *draw = &state->draw_constants;
	bool invertible = false;

	draw->world = item->transform;
	/* Non-uniform scale needs the inverse transpose for normals; the general
	   inverse is the only way to stay correct for a matrix this side never built. */
	draw->world_inverse_transpose = rg_mat4_transpose(rg_mat4_inverse(item->transform, &invertible));
	draw->albedo_tint = item->albedo_tint;
	draw->material = rg_v4(item->roughness, item->metallic, item->normal_strength, item->emissive);
	draw->material2 = rg_v4(item->opacity, (float)item->shader_kind, item->uv_scale.x,
				item->uv_scale.y);
	draw->material3 = rg_v4((float)item->projection, item->world_uv_scale,
				item->projection_sharpness, item->slope_blend);
	rg_gfx_cbuffer_update(gfx->context, state->cb_draw, draw, sizeof *draw);
}

void rg_gfx_draw_fullscreen(rg_gfx *gfx, rg_gfx_pass_state *state, ID3D11PixelShader *shader,
			    ID3D11DepthStencilState *depth, ID3D11RasterizerState *rasterizer)
{
	ID3D11DeviceContext *context = gfx->context;

	context->lpVtbl->IASetInputLayout(context, NULL);
	context->lpVtbl->IASetPrimitiveTopology(context, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	context->lpVtbl->VSSetShader(context, state->pipeline.vs_fullscreen, NULL, 0);
	context->lpVtbl->PSSetShader(context, shader, NULL, 0);
	context->lpVtbl->RSSetState(context, rasterizer);
	context->lpVtbl->OMSetDepthStencilState(context, depth, 0);
	context->lpVtbl->OMSetBlendState(context, state->pipeline.bs_none, NULL, 0xffffffffu);
	rg_gfx_upload_pass(gfx, state);
	context->lpVtbl->Draw(context, 3, 0);
}
