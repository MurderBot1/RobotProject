#include "game/game.h"

/* Scenery is seated, never floated. A prop's base sits at or below the terrain
   height beneath it, by a fraction of the prop's own scale so the sink grows
   with the prop. Every kind of scenery goes through here, because three
   hand-tuned offsets beside each other is how a boulder ends up standing in
   clear air: the rock loop sank its props and the boulder loop lifted them. */
float rg_prop_seat_height(float ground_y, float scale, float sink)
{
	if (scale < 0.0f) {
		scale = 0.0f;
	}
	if (sink < 0.0f) {
		sink = 0.0f;
	}

	return ground_y - scale * sink;
}
