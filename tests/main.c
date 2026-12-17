#include "harness.h"

#include <stdbool.h>
#include <stdio.h>

rg_test_state rg_tests = { 0, 0, "", 0 };

/* Registration is generated: premake5.lua scans tests/test_*.c for the cases
   they define and writes tests/generated/registry.c. A new test file needs no
   edit here, and this file is not a list to append to. */

/* Refuse to report a green suite that covers fewer cases than the tree holds:
   every globbed test file must account for its cases in the table. */
static bool registry_adds_up(void)
{
	unsigned int registered = 0;
	for (unsigned int i = 0; i < rg_test_source_count; ++i) {
		if (rg_test_sources[i].cases == 0) {
			printf("FAIL registry: %s contributed no case\n", rg_test_sources[i].file);
			return false;
		}
		registered += rg_test_sources[i].cases;
	}
	if (registered != rg_test_registry_count) {
		printf("FAIL registry: %u test files account for %u cases but %u are registered\n",
		       rg_test_source_count, registered, rg_test_registry_count);
		return false;
	}
	return true;
}

int main(void)
{
	if (!registry_adds_up()) {
		printf("tests: 0 checks, 1 failure\n");
		return 1;
	}

	for (unsigned int i = 0; i < rg_test_registry_count; ++i) {
		rg_tests.case_name = rg_test_registry[i].name;
		rg_tests.case_failures = 0;
		rg_test_registry[i].fn();
		if (rg_tests.case_failures == 0) {
			printf("ok   %s\n", rg_test_registry[i].name);
		}
	}

	RG_RUN(test_planet_mesh_capacity_is_exact);
	RG_RUN(test_planet_mesh_vertices_sit_on_the_surface);
	RG_RUN(test_planet_mesh_draws_the_mesh_height);
	RG_RUN(test_planet_mesh_skirts_seal_a_level_step);
	RG_RUN(test_planet_mesh_skirts_face_outward);
	RG_RUN(test_planet_mesh_sky_ao_is_continuous);
	RG_RUN(test_planet_mesh_water_sheet);
	RG_RUN(test_planet_mesh_vegetation);
	RG_RUN(test_planet_mesh_triangles_are_sound);
	RG_RUN(test_planet_mesh_build_cost);
	printf("tests: %d checks, %d failures\n", rg_tests.checks, rg_tests.failures);
	return rg_tests.failures == 0 ? 0 : 1;
}
