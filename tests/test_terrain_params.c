#include "harness.h"
#include "core/asset/rg_asset.h"

/* Claim: the params a chunk mesh is generated from carry every field of the
   chunk's descriptor. base_height was the one this copy omitted, so every chunk
   mesh was built against a field based at zero while props, physics and the
   demo all sampled the real base. */

RG_TEST(terrain_params_carry_every_descriptor_field)
{
	rg_terrain_chunk_desc desc;
	rg_terrain_params params;

	memset(&desc, 0, sizeof desc);
	desc.size = 160.0f;
	desc.resolution = 32u;
	desc.origin_x = -320.0f;
	desc.origin_z = 160.0f;
	desc.seed = 7u;
	desc.amplitude = 12.5f;
	desc.frequency = 0.0125f;
	desc.octaves = 4;
	desc.ridged_mix = 0.3f;
	desc.warp = 0.2f;
	desc.base_height = 40.0f;

	rg_terrain_params_from_chunk(&desc, &params);

	RG_CHECK_INT(params.seed, desc.seed);
	RG_CHECK(params.amplitude == desc.amplitude);
	RG_CHECK(params.frequency == desc.frequency);
	RG_CHECK_INT(params.octaves, desc.octaves);
	RG_CHECK(params.ridged_mix == desc.ridged_mix);
	RG_CHECK(params.warp == desc.warp);
	RG_CHECK(params.base_height == desc.base_height);
}

RG_TEST(terrain_params_put_the_ground_where_the_descriptor_says)
{
	rg_terrain_chunk_desc desc;
	rg_terrain_params from_chunk;
	rg_terrain_params from_desc;
	float x;
	float z;

	memset(&desc, 0, sizeof desc);
	desc.size = 160.0f;
	desc.resolution = 32u;
	desc.origin_x = 160.0f;
	desc.origin_z = 160.0f;
	desc.seed = 11u;
	desc.amplitude = 9.0f;
	desc.frequency = 0.02f;
	desc.octaves = 3;
	desc.ridged_mix = 0.25f;
	desc.warp = 0.1f;
	desc.base_height = 40.0f;

	rg_terrain_params_from_chunk(&desc, &from_chunk);
	rg_terrain_chunk_params(&desc, &from_chunk, &from_desc);

	for (x = 40.0f; x <= 280.0f; x += 60.0f) {
		for (z = 40.0f; z <= 280.0f; z += 60.0f) {
			RG_CHECK(rg_terrain_height(&from_chunk, x, z) ==
				 rg_terrain_height(&from_desc, x, z));
		}
	}
}
