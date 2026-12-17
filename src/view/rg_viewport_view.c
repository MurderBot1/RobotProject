#include "rg_viewport_view.h"

#include <string.h>

void rg_viewport_views_init(rg_viewport_views *views)
{
	if (!views) {
		return;
	}
	memset(views, 0, sizeof(*views));
	views->robot = RG_VIEW_ID_NONE;
	views->map = RG_VIEW_ID_NONE;
	for (uint32_t i = 0; i < RG_SQUAD_CAPACITY; ++i) {
		views->unit[i] = RG_VIEW_ID_NONE;
	}
}

bool rg_viewport_views_register(rg_viewport_views *views, uint32_t squad_slot, rg_view_id view)
{
	if (!views || squad_slot >= RG_SQUAD_CAPACITY || view == RG_VIEW_ID_NONE) {
		return false;
	}
	views->unit[squad_slot] = view;
	if (squad_slot + 1 > views->unit_count) {
		views->unit_count = squad_slot + 1;
	}
	return true;
}

rg_camera rg_viewport_to_camera(const rg_viewport_camera *camera)
{
	rg_camera out;

	memset(&out, 0, sizeof(out));
	if (!camera) {
		out.fov_y = -1.0f;
		out.kind = RG_VIEW_FIRST_PERSON;
		return out;
	}
	out.position = camera->position;
	out.rotation = camera->rotation;
	out.z_near = camera->near_z;
	out.z_far = camera->far_z;
	if (camera->ortho_mix >= 0.999f) {
		/* A settled map view: orthographic, and the camera stores the world height
		   it covers in fov_y, which is what the view system expects of a map. */
		out.kind = RG_VIEW_MAP;
		out.fov_y = rg_max_f(camera->ortho_size, 1.0f);
	} else {
		out.kind = RG_VIEW_FIRST_PERSON;
		out.fov_y = camera->fov_y;
	}
	return out;
}

rg_mat4 rg_viewport_render_matrix(const rg_viewport *viewport, const rg_viewport_camera *camera)
{
	rg_vec2 pixels;

	if (!viewport || !camera) {
		return rg_mat4_identity();
	}
	pixels = viewport->pixels;
	if (pixels.x <= 0.0f || pixels.y <= 0.0f) {
		pixels = rg_v2(2560.0f, 1440.0f);
	}
	return rg_viewport_view_projection(camera, pixels);
}

rg_view_id rg_viewport_apply(rg_views *views, const rg_viewport *viewport,
			     const rg_viewport_camera *camera, const rg_viewport_views *binding,
			     const rg_squad *squad)
{
	rg_viewport_mode mode;
	rg_view_id target = RG_VIEW_ID_NONE;
	rg_camera converted;
	rg_control_mode control;

	if (!views || !viewport || !camera || !binding) {
		return RG_VIEW_ID_NONE;
	}

	mode = rg_viewport_current_mode(viewport);
	switch (mode) {
	case RG_VIEWPORT_MAP:
		target = binding->map;
		break;
	case RG_VIEWPORT_UNIT: {
		uint32_t selected = rg_viewport_selected(viewport);

		if (selected < RG_SQUAD_CAPACITY) {
			target = binding->unit[selected];
		}
		if (target == RG_VIEW_ID_NONE && squad) {
			/* A unit that registered its camera with the squad but not with this
			   binding: use its own view handle. */
			const rg_squad_unit *unit = rg_squad_get(squad, selected);

			if (unit && rg_handle_valid(unit->view)) {
				target = unit->view.index;
			}
		}
		break;
	}
	case RG_VIEWPORT_FIRST_PERSON:
	default:
		target = binding->robot;
		break;
	}

	if (target == RG_VIEW_ID_NONE) {
		return RG_VIEW_ID_NONE;
	}

	converted = rg_viewport_to_camera(camera);
	(void)rg_views_set_camera(views, target, &converted);

	/* Exactly one view is drawn while the port owns the screen. The map and the
	   robot's own view use the whole target; a unit's camera does too. */
	(void)rg_views_set_enabled(views, target, true);
	if (binding->robot != RG_VIEW_ID_NONE && binding->robot != target) {
		(void)rg_views_set_enabled(views, binding->robot, false);
	}
	if (binding->map != RG_VIEW_ID_NONE && binding->map != target) {
		(void)rg_views_set_enabled(views, binding->map, false);
	}

	control = mode == RG_VIEWPORT_FIRST_PERSON ? RG_CONTROL_PLAYER
						  : (mode == RG_VIEWPORT_MAP ? RG_CONTROL_MAP
									     : RG_CONTROL_REMOTE);
	(void)rg_views_set_control(views, target, control);
	(void)rg_views_set_active(views, target);
	return target;
}
