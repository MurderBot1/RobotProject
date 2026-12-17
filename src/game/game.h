#ifndef RG_GAME_H
#define RG_GAME_H

/* The demo game shell.
 *
 * This is scaffolding, not the game: it exists to prove the renderer, the audio
 * mixer and the asset pipeline at 1440p by generating a planet surface, lighting
 * it with a sun and a procedural sky, and drawing a readout. The alien planet
 * thread replaces the terrain and sky content; the robot thread replaces the
 * view handling. Nothing here is a contract the feature threads must keep, but
 * everything here shows how to use the ones that are.
 */

#include <stdbool.h>
#include <stdint.h>

#include "../core/asset/rg_asset.h"
#include "../input/rg_input.h"

typedef struct rg_game rg_game;

typedef struct {
	uint32_t width;
	uint32_t height;
	bool audio;
	bool vsync;
	/* When set, the game renders a fixed sequence of showcase frames, saves each
	   one as <capture_dir>/scene-NN-name.png and returns true from
	   rg_game_capture_wanted once done. */
	const char *capture_dir;
	/* Offscreen single-frame capture: write one showcase frame to exactly this
	   path. `capture_scene` selects the scene by name (NULL takes the first),
	   and `capture_frames` how many frames to let it settle before shooting. */
	const char *capture_file;
	const char *capture_scene;
	uint32_t capture_frames;
} rg_game_config;

rg_game *rg_game_create(void *native_window, const rg_game_config *config);
void rg_game_destroy(rg_game *game);

/* One frame: fixed-step simulation, then presentation. Returns false when the
   game wants to exit (device lost, capture finished). */
bool rg_game_frame(rg_game *game, rg_input *input, double frame_seconds);

/* True when a capture run has written every frame. */
bool rg_game_capture_done(const rg_game *game);
/* Average and 1% low frame rate over the last two seconds. */
void rg_game_frame_rate(const rg_game *game, double *out_average, double *out_low);
void rg_game_log_summary(const rg_game *game);

void rg_game_set_wireframe(rg_game *game, bool enabled);
/* Which RG_GFX_PASS_* bits to run; RG_GFX_PASS_DEFAULT when nobody overrides it. */
void rg_game_set_pass_mask(rg_game *game, uint32_t mask);

/* Implemented by demo.c. */
rg_game *rg_demo_create(void *native_window, const rg_game_config *config);
void rg_demo_destroy(rg_game *game);

#endif
