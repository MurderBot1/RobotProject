#ifndef RG_ALIEN_RENDER_H
#define RG_ALIEN_RENDER_H

/* Draws aliens through the D3D11 renderer.
 *
 * The creature generator is device-free (rgcore): rg_alien_mesh builds CPU
 * geometry and rg_alien_skin_cpu deforms it. This is the device half — it
 * uploads one static mesh per species variant, keeps a dynamic mesh per visible
 * creature, skins each one on the CPU for its pose and submits the draws.
 *
 * Skinning on the CPU is deliberate for now: rgtests and the generator stay
 * device-free and the same pose maths serves a GPU skinning pass later. A
 * showcase of a dozen creatures costs a fraction of a millisecond; a planet's
 * worth of them wants the GPU path.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_mem.h"
#include "../gfx/rg_gfx.h"
#include "rg_alien.h"

typedef struct rg_alien_render rg_alien_render;

/* Builds the meshes and materials for every species. `arena` holds the CPU
 * copies for as long as the renderer lives. */
rg_alien_render *rg_alien_render_create(rg_gfx *gfx, rg_arena *arena, uint32_t capacity);
void rg_alien_render_destroy(rg_gfx *gfx, rg_alien_render *render);

/* Places creature `index`, taking ownership of a copy of the genome. Returns
 * false once every slot is used. */
bool rg_alien_render_place(rg_alien_render *render, const rg_alien_genome *genome,
			   rg_vec3 position, float yaw);
uint32_t rg_alien_render_count(const rg_alien_render *render);

/* Advances every creature's gait and pose. Safe to call before the draws. */
void rg_alien_render_tick(rg_alien_render *render, float dt, const rg_alien_ground *ground);

/* Skins and submits every creature into `view_index`. */
void rg_alien_render_draw(rg_alien_render *render, rg_gfx *gfx, uint32_t view_index);

/* Bounding sphere of everything placed, so a camera can frame the group. */
void rg_alien_render_bounds(const rg_alien_render *render, rg_vec3 *centre, float *radius);

#endif /* RG_ALIEN_RENDER_H */
