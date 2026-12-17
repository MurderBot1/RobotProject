#include "harness.h"
#include "game/game.h"

/* Claim: no scenery prop is seated above the terrain beneath it. The rule is a
   sink fraction of the prop's own scale, so the check has to hold for every
   kind and for scales either side of a metre. A prop floating in mid-air reads
   as a rendering fault however good the rest of the frame is. */

RG_TEST(prop_seating_never_floats)
{
	static const float sinks[] = { RG_PROP_SINK_ROCK, RG_PROP_SINK_BOULDER, RG_PROP_SINK_ANCHOR };
	static const float grounds[] = { -40.0f, -1.0f, 0.0f, 0.5f, 17.0f, 260.0f };
	static const float scales[] = { 0.6f, 1.2f, 3.4f, 9.0f };
	unsigned int i;
	unsigned int j;
	unsigned int k;

	for (i = 0; i < sizeof sinks / sizeof sinks[0]; i++) {
		for (j = 0; j < sizeof grounds / sizeof grounds[0]; j++) {
			for (k = 0; k < sizeof scales / sizeof scales[0]; k++) {
				float y = rg_prop_seat_height(grounds[j], scales[k], sinks[i]);

				RG_CHECK(y <= grounds[j] + 1e-4f);
				RG_CHECK(y >= grounds[j] - scales[k] * 1.01f);
			}
		}
	}
}

RG_TEST(prop_seating_is_a_fraction_of_scale)
{
	RG_CHECK(rg_prop_seat_height(10.0f, 0.0f, RG_PROP_SINK_ROCK) == 10.0f);
	RG_CHECK(rg_prop_seat_height(10.0f, 2.0f, RG_PROP_SINK_ROCK) ==
		 10.0f - 2.0f * RG_PROP_SINK_ROCK);
	RG_CHECK(rg_prop_seat_height(10.0f, 2.0f, -1.0f) == 10.0f);
}
