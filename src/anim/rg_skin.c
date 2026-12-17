#include "rg_skin.h"

#include <math.h>
#include <string.h>

bool rg_skin_bind(rg_skin_mesh *mesh, const rg_skeleton *skeleton, float max_distance)
{
	rg_pose rest;
	rg_transform world[RG_SKELETON_MAX_BONES];
	uint32_t i;
	bool bindable = false;

	if (!mesh || !mesh->vertices || !mesh->weights || !skeleton || skeleton->count == 0) {
		return false;
	}

	for (i = 0; i < skeleton->count; i++) {
		if (skeleton->bones[i].bind) {
			bindable = true;
			break;
		}
	}
	if (!bindable) {
		return false;
	}

	rg_skeleton_pose_rest(skeleton, &rest);
	rg_skeleton_evaluate(skeleton, &rest, world);

	(void)max_distance;
	for (i = 0; i < mesh->vertex_count; i++) {
		uint16_t bones[RG_SKIN_MAX_INFLUENCES];
		float weights[RG_SKIN_MAX_INFLUENCES];
		uint32_t written;
		uint32_t slot;

		written = rg_skeleton_weights_for_point(skeleton, world, mesh->vertices[i].position,
							RG_SKIN_MAX_INFLUENCES, bones, weights);
		for (slot = 0; slot < RG_SKIN_MAX_INFLUENCES; slot++) {
			mesh->weights[i].bone[slot] = slot < written ? bones[slot] : 0;
			mesh->weights[i].weight[slot] = slot < written ? weights[slot] : 0.0f;
		}
	}
	return true;
}

void rg_skin_bind_rigid(rg_skin_mesh *mesh, uint32_t begin, uint32_t end, uint16_t bone)
{
	uint32_t i;

	if (!mesh || !mesh->weights) {
		return;
	}
	if (end > mesh->vertex_count) {
		end = mesh->vertex_count;
	}
	for (i = begin; i < end; i++) {
		mesh->weights[i].bone[0] = bone;
		mesh->weights[i].weight[0] = 1.0f;
		mesh->weights[i].bone[1] = 0;
		mesh->weights[i].weight[1] = 0.0f;
		mesh->weights[i].bone[2] = 0;
		mesh->weights[i].weight[2] = 0.0f;
		mesh->weights[i].bone[3] = 0;
		mesh->weights[i].weight[3] = 0.0f;
	}
}

void rg_skin_deform(const rg_skin_mesh *mesh, const rg_mat4 skin_matrices[],
		    rg_vertex *out_vertices)
{
	uint32_t i;

	if (!mesh || !mesh->vertices || !mesh->weights || !skin_matrices || !out_vertices) {
		return;
	}

	for (i = 0; i < mesh->vertex_count; i++) {
		const rg_skin_weights *weights = &mesh->weights[i];
		const rg_vertex *source = &mesh->vertices[i];
		rg_vertex *target = &out_vertices[i];
		float m[12] = { 0.0f };
		float nx = 0.0f;
		float ny = 0.0f;
		float nz = 0.0f;
		float tx = 0.0f;
		float ty = 0.0f;
		float tz = 0.0f;
		float normal_length;
		float tangent_length;
		uint32_t slot;

		for (slot = 0; slot < RG_SKIN_MAX_INFLUENCES; slot++) {
			const rg_mat4 *matrix;
			float weight = weights->weight[slot];

			if (weight <= 0.0f) {
				continue;
			}
			matrix = &skin_matrices[weights->bone[slot]];
			m[0] += matrix->m[0][0] * weight;
			m[1] += matrix->m[0][1] * weight;
			m[2] += matrix->m[0][2] * weight;
			m[3] += matrix->m[0][3] * weight;
			m[4] += matrix->m[1][0] * weight;
			m[5] += matrix->m[1][1] * weight;
			m[6] += matrix->m[1][2] * weight;
			m[7] += matrix->m[1][3] * weight;
			m[8] += matrix->m[2][0] * weight;
			m[9] += matrix->m[2][1] * weight;
			m[10] += matrix->m[2][2] * weight;
			m[11] += matrix->m[2][3] * weight;
		}

		target->position.x = m[0] * source->position.x + m[1] * source->position.y +
				     m[2] * source->position.z + m[3];
		target->position.y = m[4] * source->position.x + m[5] * source->position.y +
				     m[6] * source->position.z + m[7];
		target->position.z = m[8] * source->position.x + m[9] * source->position.y +
				     m[10] * source->position.z + m[11];

		/* The skinning matrix is a rigid transform (rotation only, no scale), so its
		   upper 3x3 is a valid normal matrix and needs no inverse transpose. */
		nx = m[0] * source->normal.x + m[1] * source->normal.y + m[2] * source->normal.z;
		ny = m[4] * source->normal.x + m[5] * source->normal.y + m[6] * source->normal.z;
		nz = m[8] * source->normal.x + m[9] * source->normal.y + m[10] * source->normal.z;
		normal_length = sqrtf(nx * nx + ny * ny + nz * nz);
		if (normal_length > 1e-6f) {
			target->normal.x = nx / normal_length;
			target->normal.y = ny / normal_length;
			target->normal.z = nz / normal_length;
		} else {
			target->normal = rg_v3(0.0f, 1.0f, 0.0f);
		}

		tx = m[0] * source->tangent.x + m[1] * source->tangent.y + m[2] * source->tangent.z;
		ty = m[4] * source->tangent.x + m[5] * source->tangent.y + m[6] * source->tangent.z;
		tz = m[8] * source->tangent.x + m[9] * source->tangent.y + m[10] * source->tangent.z;
		tangent_length = sqrtf(tx * tx + ty * ty + tz * tz);
		if (tangent_length > 1e-6f) {
			target->tangent.x = tx / tangent_length;
			target->tangent.y = ty / tangent_length;
			target->tangent.z = tz / tangent_length;
		} else {
			target->tangent.x = 1.0f;
			target->tangent.y = 0.0f;
			target->tangent.z = 0.0f;
		}
		target->tangent.w = source->tangent.w;
		target->uv = source->uv;
	}
}

rg_mesh_bounds rg_skin_deformed_bounds(const rg_skin_mesh *mesh, const rg_vertex *deformed)
{
	rg_mesh_bounds bounds;
	rg_vec3 min;
	rg_vec3 max;
	uint32_t i;

	memset(&bounds, 0, sizeof(bounds));
	if (!mesh || !deformed || mesh->vertex_count == 0) {
		return bounds;
	}

	min = deformed[0].position;
	max = deformed[0].position;
	for (i = 1; i < mesh->vertex_count; i++) {
		min = rg_v3_min(min, deformed[i].position);
		max = rg_v3_max(max, deformed[i].position);
	}
	bounds.min = min;
	bounds.max = max;
	bounds.center = rg_v3_scale(rg_v3_add(min, max), 0.5f);
	bounds.radius = rg_v3_length(rg_v3_scale(rg_v3_sub(max, min), 0.5f));
	return bounds;
}
