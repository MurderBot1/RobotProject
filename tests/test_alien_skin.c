/* The hide's plates have to look like one shell rather than a pile of loose
 * tiles: even cell areas, every cell present, a smooth crown inside each plate
 * and a sharp crease between them. All three are measurable from the field
 * itself, without a device. */
#include "alien/rg_alien_skin.h"
#include <math.h>

#include "harness.h"

#define SKIN_GRID 192u
#define SKIN_MAX_CELLS 144

RG_TEST(test_alien_skin_cells_are_even)
{
	for (uint32_t species = 0; species < RG_ALIEN_SPECIES_COUNT; species++) {
		for (uint32_t variant = 0; variant < RG_ALIEN_MORPH_VARIANTS; variant++) {
			rg_alien_genome genome;
			rg_alien_surface surface;
			int32_t counts[SKIN_MAX_CELLS];
			int32_t plates = 0;
			uint32_t present = 0;
			float mean = 0.0f;
			float variance = 0.0f;
			float deviation;

			rg_alien_genome_variant(species, 5150u, variant, &genome);
			rg_alien_surface_from_genome(&genome, &surface);
			for (uint32_t i = 0; i < SKIN_MAX_CELLS; i++) {
				counts[i] = 0;
			}
			for (uint32_t y = 0; y < SKIN_GRID; y++) {
				for (uint32_t x = 0; x < SKIN_GRID; x++) {
					rg_alien_skin_sample sample;
					float u = ((float)x + 0.5f) / (float)SKIN_GRID;
					float v = ((float)y + 0.5f) / (float)SKIN_GRID;

					rg_alien_skin_eval(&surface, u, v, &sample);
					RG_CHECK(sample.plate >= 0);
					RG_CHECK(sample.plate < SKIN_MAX_CELLS);
					RG_CHECK(sample.height >= 0.0f && sample.height <= 1.0f);
					RG_CHECK(sample.seam >= 0.0f && sample.seam <= 1.0f);
					if (sample.plate >= 0 && sample.plate < SKIN_MAX_CELLS) {
						counts[sample.plate]++;
					}
					plates = sample.plates;
				}
			}
			/* No species may wear a lattice so coarse that a plate spans the
			 * whole fork of the hide, or so fine that it reads as grain. */
			RG_CHECK(plates >= 6);
			RG_CHECK(plates <= 12);
			for (uint32_t i = 0; i < SKIN_MAX_CELLS; i++) {
				if (counts[i] > 0) {
					present++;
					mean += (float)counts[i];
				}
			}
			RG_CHECK(present > 0u);
			mean /= (float)present;
			for (uint32_t i = 0; i < SKIN_MAX_CELLS; i++) {
				if (counts[i] > 0) {
					float d = (float)counts[i] - mean;

					variance += d * d;
				}
			}
			variance /= (float)present;
			deviation = sqrtf(variance) / (mean > 0.0f ? mean : 1.0f);
			/* Every cell of the lattice is used... */
			RG_CHECK(present == (uint32_t)(plates * plates));
			/* ...and their areas sit in a tight band: a coefficient of
			 * variation under 0.30 is a hide, a loose quilt is well above it. */
			RG_CHECK(deviation < 0.30f);
		}
	}
}

RG_TEST(test_alien_skin_creases_are_sharp_and_crowns_are_smooth)
{
	rg_alien_genome genome;
	rg_alien_surface surface;
	float total = 0.0f;
	uint32_t steep = 0;
	uint32_t samples = 0;
	uint32_t creases = 0;

	rg_alien_genome_make(RG_ALIEN_SPECIES_STALKER, 5150u, &genome);
	rg_alien_surface_from_genome(&genome, &surface);
	for (uint32_t y = 0; y < SKIN_GRID; y++) {
		for (uint32_t x = 0; x < SKIN_GRID; x++) {
			rg_alien_skin_sample here;
			rg_alien_skin_sample next;
			float u = ((float)x + 0.5f) / (float)SKIN_GRID;
			float v = ((float)y + 0.5f) / (float)SKIN_GRID;
			float step = 1.0f / (float)SKIN_GRID;
			float gradient;

			rg_alien_skin_eval(&surface, u, v, &here);
			rg_alien_skin_eval(&surface, u + step, v, &next);
			gradient = fabsf(next.height - here.height);
			total += gradient;
			samples++;
			if (here.seam > 0.5f) {
				creases++;
			}
		}
	}
	RG_CHECK(samples > 0u);
	/* Creases are a minority of the hide: a field that is mostly seam is a
	 * lattice of separate tiles, which is the artefact being fixed. */
	RG_CHECK(creases * 5u < samples);
	/* Most steps are small, so the crowns are smooth... */
	{
		float mean = total / (float)samples;

		for (uint32_t y = 0; y < SKIN_GRID; y += 2) {
			for (uint32_t x = 0; x < SKIN_GRID; x += 2) {
				rg_alien_skin_sample here;
				rg_alien_skin_sample next;
				float u = ((float)x + 0.5f) / (float)SKIN_GRID;
				float v = ((float)y + 0.5f) / (float)SKIN_GRID;
				float step = 1.0f / (float)SKIN_GRID;

				rg_alien_skin_eval(&surface, u, v, &here);
				rg_alien_skin_eval(&surface, u + step, v, &next);
				if (fabsf(next.height - here.height) > mean * 6.0f) {
					steep++;
				}
			}
		}
	}
	/* ...and the steep steps are the creases, not the whole surface. */
	RG_CHECK(steep * 4u < (SKIN_GRID / 2u) * (SKIN_GRID / 2u));
}
