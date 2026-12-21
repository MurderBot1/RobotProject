#include "rg_gfx_math.h"

#include <math.h>

/* Display-referred midpoint: 18% linear is the reference grey the tone curve is
 * tuned around, so contrast pivots there rather than at 0.5. */
#define RG_GFX_MID_GREY 0.18f
#define RG_GFX_INV_GAMMA (1.0f / 2.2f)
#define RG_GFX_LUMA_R 0.2126f
#define RG_GFX_LUMA_G 0.7152f
#define RG_GFX_LUMA_B 0.0722f

#define RG_CLUSTER_TILES (RG_GFX_CLUSTER_X * RG_GFX_CLUSTER_Y * RG_GFX_CLUSTER_Z)

/* Slice bounds are exponential, so a slice's log-space width is constant. Working
 * in one over that width keeps the per-point cost to a single log. */
static float slice_scale(float z_near, float z_far)
{
	return (float)RG_GFX_CLUSTER_Z / logf(z_far / z_near);
}

void rg_gfx_cascade_splits(float z_near, float z_far, float lambda, float *out_splits,
			   uint32_t count)
{
	float ratio;
	float previous;

	if (!out_splits || count == 0) {
		return;
	}

	/* A degenerate depth range would divide by zero; the shadow pass needs a
	   usable range more than it needs the caller's exact numbers. */
	if (!(z_near > 0.0f)) {
		z_near = 0.05f;
	}
	if (!(z_far > z_near)) {
		z_far = z_near * 100.0f;
	}

	lambda = rg_clamp01(lambda);
	ratio = z_far / z_near;
	previous = z_near;

	for (uint32_t i = 0; i < count; i++) {
		float p = (float)(i + 1) / (float)count;
		float log_split = z_near * powf(ratio, p);
		float uniform_split = z_near + (z_far - z_near) * p;
		float split = lambda * log_split + (1.0f - lambda) * uniform_split;

		/* Both schemes are monotonic, so this only fires on denormal input; the
		   shadow matrices depend on strictly ordered slices. */
		if (split <= previous) {
			split = previous + RG_EPSILON;
		}
		if (split > z_far) {
			split = z_far;
		}
		out_splits[i] = split;
		previous = split;
	}

	out_splits[count - 1] = z_far;
}

/* Undoes a view-projection for one clip-space point. Kept local: the only
 * unprojection the renderer needs is the frustum slice fit. */
static rg_vec3 unproject(rg_mat4 inverse_vp, float ndc_x, float ndc_y, float ndc_z)
{
	rg_vec4 clip = rg_mat4_transform_vec4(inverse_vp, rg_v4(ndc_x, ndc_y, ndc_z, 1.0f));

	if (fabsf(clip.w) < RG_EPSILON) {
		return rg_v3(0.0f, 0.0f, 0.0f);
	}
	return rg_v3(clip.x / clip.w, clip.y / clip.w, clip.z / clip.w);
}

rg_mat4 rg_gfx_cascade_matrix(rg_mat4 camera_view_projection, rg_vec3 light_direction,
			      float split_near, float split_far, float z_near, float z_far,
			      float shadow_map_size, rg_vec3 *out_center)
{
	rg_vec3 corners[8];
	rg_vec3 center = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 axis_x;
	rg_vec3 axis_y;
	rg_vec3 forward;
	rg_vec3 up_hint;
	rg_vec3 eye;
	rg_mat4 inverse_vp;
	rg_mat4 light_view;
	rg_mat4 ortho;
	float corner_x[8];
	float corner_y[8];
	float corner_z[8];
	float min_x;
	float max_x;
	float min_y;
	float max_y;
	float min_z;
	float max_z;
	float radius;
	float texel_x;
	float texel_y;
	float snap_x;
	float snap_y;
	rg_vec3 box_center;
	bool invertible = false;
	static const float ndc_corners[4][2] = {
		{ -1.0f, -1.0f },
		{ 1.0f, -1.0f },
		{ 1.0f, 1.0f },
		{ -1.0f, 1.0f },
	};

	if (out_center) {
		*out_center = center;
	}
	if (!(z_far > z_near)) {
		z_far = z_near + 1.0f;
	}
	if (!(split_far > split_near)) {
		split_far = split_near + 1.0f;
	}

	inverse_vp = rg_mat4_inverse(camera_view_projection, &invertible);
	if (!invertible) {
		return rg_mat4_identity();
	}

	/* Corners are walked out along the near plane's rays rather than interpolated
	   between the near and far planes: at a 10000:1 depth ratio unprojecting the
	   far plane loses centimetres, which is more than a shadow texel. The eye and
	   the near corners are both well conditioned. */
	{
		rg_vec3 eye_point;
		float near_scale;
		float far_scale;

		if (!(split_far > split_near)) {
			split_far = split_near;
		}
		if (split_far > z_far) {
			split_far = z_far;
		}
		if (split_near < z_near) {
			split_near = z_near;
		}
		if (split_far < split_near) {
			split_far = split_near;
		}
		near_scale = split_near / z_near;
		far_scale = split_far / z_near;

		/* Unprojecting an NDC z returns a point on the centre ray between the near
		   and far planes, never the eye itself: using it as the eye turns the corner
		   rays into near-plane chords and pulls every corner back along the view
		   axis by (split - z_near), which leaves the slice outside the light-space
		   box while ndc.z stays inside it, so the comparison reads lit everywhere.
		   Step back one near-plane distance from the centre of the near plane
		   instead, and pick the side along the centre ray whose corners land on
		   the slice, because which way that is depends on the depth convention. */
		{
			rg_vec3 centre_near = unproject(inverse_vp, 0.0f, 0.0f, 0.0f);
			rg_vec3 centre_far = unproject(inverse_vp, 0.0f, 0.0f, 1.0f);
			rg_vec3 axis = rg_v3_normalize(rg_v3_sub(centre_far, centre_near));
			rg_vec3 candidate_a = rg_v3_sub(centre_near, rg_v3_scale(axis, z_near));
			rg_vec3 candidate_b = rg_v3_add(centre_near, rg_v3_scale(axis, z_near));
			float error_a = 0.0f;
			float error_b = 0.0f;
			uint32_t i;

			for (i = 0; i < 4; i++) {
				rg_vec3 probe = unproject(inverse_vp, ndc_corners[i][0],
							  ndc_corners[i][1], 0.0f);

				error_a += fabsf(rg_v3_dot(rg_v3_sub(probe, candidate_a), axis) -
						 split_near);
				error_b += fabsf(rg_v3_dot(rg_v3_sub(probe, candidate_b), axis) -
						 split_near);
			}
			eye_point = error_a <= error_b ? candidate_a : candidate_b;
		}

		for (uint32_t i = 0; i < 4; i++) {
			rg_vec3 near_point = unproject(inverse_vp, ndc_corners[i][0], ndc_corners[i][1], 0.0f);
			rg_vec3 ray = rg_v3_sub(near_point, eye_point);

			corners[i] = rg_v3_add(eye_point, rg_v3_scale(ray, near_scale));
			corners[4 + i] = rg_v3_add(eye_point, rg_v3_scale(ray, far_scale));
		}
	}

	for (uint32_t i = 0; i < 8; i++) {
		center = rg_v3_add(center, corners[i]);
	}
	center = rg_v3_scale(center, 1.0f / 8.0f);

	radius = 0.0f;
	for (uint32_t i = 0; i < 8; i++) {
		float distance = rg_v3_distance(center, corners[i]);

		if (distance > radius) {
			radius = distance;
		}
	}
	if (radius < 1e-3f) {
		radius = 1e-3f;
	}

	forward = rg_v3_length_sq(light_direction) > 1e-8f ? rg_v3_normalize(light_direction)
							  : rg_v3(0.0f, -1.0f, 0.0f);
	/* A light straight down would make look-at degenerate with +Y as the hint. */
	up_hint = fabsf(forward.y) > 0.99f ? rg_v3(0.0f, 0.0f, 1.0f) : rg_v3(0.0f, 1.0f, 0.0f);

	eye = rg_v3_sub(center, rg_v3_scale(forward, radius * 2.0f));
	light_view = rg_mat4_look_at(eye, center, up_hint);

	for (uint32_t i = 0; i < 8; i++) {
		rg_vec3 light_space = rg_mat4_transform_point(light_view, corners[i]);

		corner_x[i] = light_space.x;
		corner_y[i] = light_space.y;
		corner_z[i] = light_space.z;
	}

	min_x = max_x = corner_x[0];
	min_y = max_y = corner_y[0];
	min_z = max_z = corner_z[0];
	for (uint32_t i = 1; i < 8; i++) {
		min_x = rg_min_f(min_x, corner_x[i]);
		max_x = rg_max_f(max_x, corner_x[i]);
		min_y = rg_min_f(min_y, corner_y[i]);
		max_y = rg_max_f(max_y, corner_y[i]);
		min_z = rg_min_f(min_z, corner_z[i]);
		max_z = rg_max_f(max_z, corner_z[i]);
	}

	/* The view matrix rows are the light camera's world-space axes; snapping is
	   done along those axes in world space, because a light-space offset would
	   itself drift as the camera moves. */
	axis_x = rg_v3(light_view.m[0][0], light_view.m[0][1], light_view.m[0][2]);
	axis_y = rg_v3(light_view.m[1][0], light_view.m[1][1], light_view.m[1][2]);

	box_center = rg_v3_add(center, rg_v3_add(rg_v3_scale(axis_x, (min_x + max_x) * 0.5f),
						 rg_v3_scale(axis_y, (min_y + max_y) * 0.5f)));

	/* Whole-texel snapping: without it a moving camera resamples the depth map
	   every frame and every shadow edge crawls. Quantising the box centre's
	   projection onto the light axes keeps the box still while the camera moves
	   by less than a texel, and moves it by whole texels when it does move. */
	texel_x = (max_x - min_x) / (shadow_map_size > 0.0f ? shadow_map_size : 1.0f);
	texel_y = (max_y - min_y) / (shadow_map_size > 0.0f ? shadow_map_size : 1.0f);
	{
		float projected_x = rg_v3_dot(axis_x, box_center);
		float projected_y = rg_v3_dot(axis_y, box_center);

		snap_x = texel_x > 0.0f ? roundf(projected_x / texel_x) * texel_x - projected_x : 0.0f;
		snap_y = texel_y > 0.0f ? roundf(projected_y / texel_y) * texel_y - projected_y : 0.0f;
	}
	box_center = rg_v3_add(box_center, rg_v3_add(rg_v3_scale(axis_x, snap_x),
						     rg_v3_scale(axis_y, snap_y)));
	if (out_center) {
		*out_center = box_center;
	}

	/* Rebuilding the view at the snapped centre moves it by (snap_x, snap_y) in
	   its own x/y plane, which leaves the extents measured above and the depth
	   range untouched. */
	eye = rg_v3_sub(box_center, rg_v3_scale(forward, radius * 2.0f));
	light_view = rg_mat4_look_at(eye, box_center, up_hint);

	/* The view now sits on the snapped box centre, so the extents are relative to
	   that centre and carry the snap back out. Right-handed view space looks down
	   -Z, so the box's front is -max_z. Column-vector algebra applies the
	   right-hand factor first, so the light view is the second operand. */
	ortho = rg_mat4_orthographic_offcenter(-(max_x - min_x) * 0.5f - snap_x,
					       (max_x - min_x) * 0.5f - snap_x,
					       -(max_y - min_y) * 0.5f - snap_y,
					       (max_y - min_y) * 0.5f - snap_y, -max_z, -min_z);
	return rg_mat4_mul(ortho, light_view);
}

uint32_t rg_gfx_cluster_count(void)
{
	return (uint32_t)RG_CLUSTER_TILES;
}

float rg_gfx_cluster_slice_depth(uint32_t slice, float z_near, float z_far)
{
	if (!(z_near > 0.0f)) {
		z_near = 0.01f;
	}
	if (!(z_far > z_near)) {
		z_far = z_near * 2.0f;
	}
	if (slice >= RG_GFX_CLUSTER_Z) {
		return z_far;
	}

	return z_near * powf(z_far / z_near, (float)(slice + 1) / (float)RG_GFX_CLUSTER_Z);
}

uint32_t rg_gfx_cluster_index(const rg_mat4 *projection, uint32_t width, uint32_t height,
			      float view_x, float view_y, float view_z, float z_near, float z_far)
{
	const uint32_t count = rg_gfx_cluster_count();
	rg_vec4 clip;
	float ndc_x;
	float ndc_y;
	float pixel_x;
	float pixel_y;
	float depth;
	float slice;
	uint32_t tile_x;
	uint32_t tile_y;
	uint32_t tile_z;

	if (!projection || width == 0 || height == 0) {
		return count;
	}
	if (!(z_near > 0.0f) || !(z_far > z_near)) {
		return count;
	}
	/* View space is right-handed and looks down -Z, so a point in front of the
	   camera has negative z and its depth is -z. */
	depth = -view_z;
	if (!(depth >= z_near) || depth > z_far) {
		return count;
	}

	clip = rg_mat4_transform_vec4(*projection, rg_v4(view_x, view_y, view_z, 1.0f));
	if (!(clip.w > 0.0f)) {
		return count;
	}
	ndc_x = clip.x / clip.w;
	ndc_y = clip.y / clip.w;
	if (ndc_x < -1.0f || ndc_x > 1.0f || ndc_y < -1.0f || ndc_y > 1.0f) {
		return count;
	}

	/* Tiles are addressed from the viewport's top-left, the same origin the
	   compute shader's thread group ids use. */
	pixel_x = (ndc_x * 0.5f + 0.5f) * (float)width;
	pixel_y = (0.5f - ndc_y * 0.5f) * (float)height;
	tile_x = (uint32_t)(pixel_x * (float)RG_GFX_CLUSTER_X / (float)width);
	tile_y = (uint32_t)(pixel_y * (float)RG_GFX_CLUSTER_Y / (float)height);
	if (tile_x >= RG_GFX_CLUSTER_X) {
		tile_x = RG_GFX_CLUSTER_X - 1;
	}
	if (tile_y >= RG_GFX_CLUSTER_Y) {
		tile_y = RG_GFX_CLUSTER_Y - 1;
	}

	slice = logf(depth / z_near) * slice_scale(z_near, z_far);
	if (!(slice >= 0.0f)) {
		slice = 0.0f;
	}
	tile_z = (uint32_t)slice;
	if (tile_z >= RG_GFX_CLUSTER_Z) {
		tile_z = RG_GFX_CLUSTER_Z - 1;
	}

	return (tile_z * RG_GFX_CLUSTER_Y + tile_y) * RG_GFX_CLUSTER_X + tile_x;
}

static float aces_curve(float value)
{
	/* Narkowicz's fit to the ACES RRT+ODT. Cheap enough for a pixel shader and
	   within a percent of the reference curve over 0..16. */
	value = rg_max_f(value, 0.0f);
	return (value * (2.51f * value + 0.03f)) / (value * (2.43f * value + 0.59f) + 0.14f);
}

rg_vec3 rg_gfx_tonemap_aces(rg_vec3 color, float exposure)
{
	rg_vec3 mapped;

	color = rg_v3_scale(color, exposure);
	mapped.x = aces_curve(color.x);
	mapped.y = aces_curve(color.y);
	mapped.z = aces_curve(color.z);

	/* The swapchain is UNORM, so the shader hands it display-referred values;
	   that is also what keeps 1.0 from clipping to flat white. */
	mapped.x = powf(mapped.x, RG_GFX_INV_GAMMA);
	mapped.y = powf(mapped.y, RG_GFX_INV_GAMMA);
	mapped.z = powf(mapped.z, RG_GFX_INV_GAMMA);
	return mapped;
}

float rg_gfx_luminance(rg_vec3 color)
{
	return color.x * RG_GFX_LUMA_R + color.y * RG_GFX_LUMA_G + color.z * RG_GFX_LUMA_B;
}

rg_vec3 rg_gfx_tonemap_grade(rg_vec3 color, float exposure, float saturation, float contrast,
			    float vignette, float vignette_amount)
{
	float luminance;
	float attenuation;

	/* Exposure belongs here for callers that grade without the curve, and stays
	   in the ACES path for everyone else; pass 1.0 when it already applied. */
	color = rg_v3_scale(color, exposure);

	/* Contrast as a slope through mid-grey, so the exposure the player set stays
	   the exposure they see. */
	color = rg_v3_sub(color, rg_v3_splat(RG_GFX_MID_GREY));
	color = rg_v3_scale(color, contrast);
	color = rg_v3_add(color, rg_v3_splat(RG_GFX_MID_GREY));

	luminance = rg_gfx_luminance(color);
	color = rg_v3_lerp(rg_v3_splat(luminance), color, saturation);

	/* vignette is the falloff itself (0 at the centre, 1 in the corners) and
	   vignette_amount the strength, so the caller can keep the shape in one place. */
	attenuation = 1.0f - rg_clamp01(vignette) * rg_clamp01(vignette_amount);
	color = rg_v3_scale(color, attenuation);

	return rg_v3(rg_clamp01(color.x), rg_clamp01(color.y), rg_clamp01(color.z));
}

float rg_gfx_dither(float x, float y, uint32_t frame)
{
	uint32_t hash;

	/* Pixel coords are integral by the time they get here; truncating keeps the
	   pattern stable under subpixel drift. */
	hash = (uint32_t)(int32_t)x * 0x9E3779B1u ^ (uint32_t)(int32_t)y * 0x85EBCA77u ^
	       frame * 0xC2B2AE3Du;
	hash ^= hash >> 15;
	hash *= 0x2545F491u;
	hash ^= hash >> 13;

	return (float)(hash >> 8) * (1.0f / 16777216.0f);
}

uint32_t rg_gfx_depth_key(float view_depth, float z_near, float z_far)
{
	float t;
	uint32_t quantized;

	if (!(z_far > z_near)) {
		return 0xFFFFFFFFu;
	}

	t = rg_clamp01((view_depth - z_near) / (z_far - z_near));
	quantized = (uint32_t)(t * 16777215.0f);

	/* Ascending comparison therefore walks the frame back to front. */
	return 0xFFFFFFFFu - quantized;
}
