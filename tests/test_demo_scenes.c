#include "harness.h"
#include "game/game.h"

/* Claim: the frame a scene's .frame hook writes is the frame rg_gfx_frame_begin
   receives, and that holds for a scene declared anywhere in its file rather
   than only the first. A shared dispatcher is what makes the ordering
   checkable without a device. */

static void camera_first(rg_gfx_frame *frame)
{
	frame->views[0].position.x = 11.0f;
	frame->views[0].fov_y = 0.5f;
}

static void camera_second(rg_gfx_frame *frame)
{
	frame->views[0].position.x = -22.0f;
	frame->views[0].fov_y = 0.9f;
}

static const rg_demo_scene first_scene = { .name = "first", .frame = camera_first };
static const rg_demo_scene second_scene = { .name = "second", .frame = camera_second };
static const rg_demo_scene hookless_scene = { .name = "hookless" };

static void frame_with_default_view(rg_gfx_frame *frame)
{
	memset(frame, 0, sizeof *frame);
	frame->view_count = 1u;
	frame->views[0].position.x = 1.0f;
	frame->views[0].fov_y = 0.25f;
}

RG_TEST(demo_scene_hook_overrides_the_default_camera)
{
	rg_gfx_frame frame;

	frame_with_default_view(&frame);

	RG_CHECK(rg_demo_apply_scene_frame(&frame, &first_scene, true));
	RG_CHECK(frame.views[0].position.x == 11.0f);
	RG_CHECK(frame.views[0].fov_y == 0.5f);
}

RG_TEST(demo_scene_second_scene_in_a_file_keeps_its_own_camera)
{
	rg_gfx_frame frame;

	frame_with_default_view(&frame);

	RG_CHECK(rg_demo_apply_scene_frame(&frame, &second_scene, true));
	RG_CHECK(frame.views[0].position.x == -22.0f);
	RG_CHECK(frame.views[0].fov_y == 0.9f);
}

RG_TEST(demo_scene_hook_is_not_run_outside_a_capture)
{
	rg_gfx_frame frame;

	frame_with_default_view(&frame);

	RG_CHECK(!rg_demo_apply_scene_frame(&frame, &first_scene, false));
	RG_CHECK(frame.views[0].position.x == 1.0f);
	RG_CHECK(frame.views[0].fov_y == 0.25f);
}

RG_TEST(demo_scene_without_a_frame_hook_leaves_the_view_alone)
{
	rg_gfx_frame frame;

	frame_with_default_view(&frame);

	RG_CHECK(!rg_demo_apply_scene_frame(&frame, &hookless_scene, true));
	RG_CHECK(frame.views[0].position.x == 1.0f);
	RG_CHECK(!rg_demo_apply_scene_frame(&frame, NULL, true));
	RG_CHECK(!rg_demo_apply_scene_frame(NULL, &first_scene, true));
}
