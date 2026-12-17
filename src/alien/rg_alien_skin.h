#ifndef RG_ALIEN_SKIN_H
#define RG_ALIEN_SKIN_H

/* The scale field over an alien's hide, as a pure function of the surface
 * descriptor and a texture coordinate.
 *
 * It lives apart from the map builder so the cell statistics can be measured in
 * a headless test: a quilt of wildly uneven plates reads as crumpled foil long
 * before anyone can see the shading, and that is only arguable with numbers.
 */

#include <stdint.h>

#include "rg_alien.h"

typedef struct {
	float height;  /* 0 in a crease .. 1 on the crown of a plate */
	float seam;    /* 0 across a plate .. 1 down the crease between plates */
	int32_t plate; /* which plate cell this sample fell in, for analysis */
	int32_t plates; /* cells per side, so the id wraps */
} rg_alien_skin_sample;

void rg_alien_skin_eval(const rg_alien_surface *surface, float u, float v,
			rg_alien_skin_sample *out);

#endif /* RG_ALIEN_SKIN_H */
