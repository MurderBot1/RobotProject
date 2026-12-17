#include "game/game.h"

/* The scene hook is the only thing that may move a capture camera, and the
   ordering matters: it runs after the default view is in place and before
   rg_gfx_frame_begin sees the frame, so whatever it writes to frame->views[0]
   is what the frame is rendered with. Keeping the call here, in headless code,
   is what lets a test assert that without a device. */
bool rg_demo_apply_scene_frame(rg_gfx_frame *frame, const rg_demo_scene *scene,
			       bool capture_mode)
{
	if (!frame || !scene || !scene->frame || !capture_mode) {
		return false;
	}

	scene->frame(frame);
	return true;
}
