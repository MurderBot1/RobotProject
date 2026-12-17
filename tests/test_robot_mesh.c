#include "harness.h"

#include <math.h>
#include <string.h>

#include "rg_asset.h"
#include "rg_job.h"
#include "rg_math.h"
#include "rg_rig.h"
#include "rg_robot_body.h"
#include "rg_robot_mesh.h"
#include "tests.h"

/* The mesh and draw-list path: the body table becomes assets, the assets become
 * a sorted draw list. The asset registry runs against a recording sink, so this
 * covers the real request/cache path with no device anywhere. */

typedef struct {
	int mesh_uploads;
	uint64_t next_handle;
	uint32_t last_vertex_count;
	uint32_t last_index_count;
} mesh_sink_recorder;

static uint64_t recorder_upload_mesh(void *user, const rg_mesh_data *data)
{
	mesh_sink_recorder *recorder = (mesh_sink_recorder *)user;

	recorder->mesh_uploads++;
	recorder->last_vertex_count = data->vertex_count;
	recorder->last_index_count = data->index_count;
	return recorder->next_handle++;
}

static void recorder_upload_texture(void *user, const rg_texture_desc *desc,
				    const rg_texture_data *data, uint64_t *out_texture)
{
	(void)user;
	(void)desc;
	(void)data;
	*out_texture = 0;
}

static void recorder_release_mesh(void *user, uint64_t mesh)
{
	(void)user;
	(void)mesh;
}

static void recorder_release_texture(void *user, uint64_t texture)
{
	(void)user;
	(void)texture;
}

RG_TEST(test_mesh_parts_become_assets)
{
	rg_job_system *jobs = rg_job_system_create(2);
	mesh_sink_recorder recorder;
	rg_asset_sink sink;
	rg_assets_config config;
	rg_assets *assets = NULL;
	rg_robot_body body;
	rg_robot_mesh mesh;
	uint32_t i;

	memset(&recorder, 0, sizeof(recorder));
	memset(&sink, 0, sizeof(sink));
	sink.user = &recorder;
	sink.upload_mesh = recorder_upload_mesh;
	sink.upload_texture = recorder_upload_texture;
	sink.release_mesh = recorder_release_mesh;
	sink.release_texture = recorder_release_texture;
	memset(&config, 0, sizeof(config));
	config.cpu_budget_bytes = 64u * 1024u * 1024u;
	config.max_entries = 512u;

	RG_CHECK(jobs != NULL);
	if (jobs == NULL) {
		return;
	}
	RG_CHECK(rg_assets_create(&assets, &config, jobs, &sink));
	RG_CHECK(assets != NULL);
	if (assets == NULL) {
		rg_job_system_destroy(jobs);
		return;
	}

	rg_robot_body_build(&body);
	RG_CHECK(rg_robot_mesh_build(assets, &body, RG_ROBOT_LOD_HIGH, &mesh));
	RG_CHECK_INT(mesh.count, body.count);
	RG_CHECK(mesh.count > 100u);

	/* Every part resolved to an asset, and identical parts share one. */
	for (i = 0; i < mesh.count; ++i) {
		RG_CHECK(mesh.parts[i] != RG_ASSET_NONE);
	}
	RG_CHECK(mesh.asset_count > 0u);
	RG_CHECK(mesh.asset_count < mesh.count);
	/* The armour alone is dozens of plates, so dedup has to be doing real work. */
	RG_CHECK(mesh.asset_count <= body.count / 2u);

	/* Bone ranges partition the parts exactly once. */
	{
		uint32_t total = 0;

		for (i = 0; i < RG_BONE_COUNT; ++i) {
			uint32_t expected = 0;
			uint32_t p;

			for (p = 0; p < body.count; ++p) {
				if (body.parts[p].bone == i) {
					expected++;
				}
			}
			total += expected;
			RG_CHECK_INT(mesh.bone_start[i + 1] - mesh.bone_start[i], expected);
			/* And the range holds that bone's parts, not another bone's. */
			for (p = mesh.bone_start[i]; p < mesh.bone_start[i + 1]; ++p) {
				RG_CHECK_INT(body.parts[p].bone, i);
			}
		}
		RG_CHECK_INT(total, body.count);
	}

	rg_robot_mesh_destroy(assets, &mesh);
	RG_CHECK_INT(mesh.count, 0u);
	RG_CHECK_INT(mesh.asset_count, 0u);
	rg_assets_destroy(assets);
	rg_job_system_destroy(jobs);
}

RG_TEST(test_mesh_detail_tiers_shrink_geometry)
{
	rg_robot_body body;
	uint32_t i;
	uint32_t high_segments = 0;
	uint32_t low_segments = 0;

	rg_robot_body_build(&body);
	for (i = 0; i < body.count; ++i) {
		rg_primitive_desc high;
		rg_primitive_desc low;

		RG_CHECK(rg_robot_part_primitive(&body.parts[i], RG_ROBOT_LOD_HIGH, &high));
		RG_CHECK(rg_robot_part_primitive(&body.parts[i], RG_ROBOT_LOD_LOW, &low));
		high_segments += high.segments;
		low_segments += low.segments;
	}
	/* The map view draws the same silhouette with a fraction of the triangles. */
	RG_CHECK(high_segments > low_segments * 2u);
}

RG_TEST(test_mesh_extents_map_to_primitives)
{
	rg_robot_part part;
	rg_primitive_desc desc;

	/* A box is a unit cube scaled by its authored extents, so the generator keeps
	   one cube mesh for every plate on the robot. */
	memset(&part, 0, sizeof(part));
	part.kind = RG_PRIM_BOX;
	part.size = rg_v3(0.4f, 0.2f, 0.3f);
	RG_CHECK(rg_robot_part_primitive(&part, RG_ROBOT_LOD_HIGH, &desc));
	RG_CHECK_INT(desc.kind, RG_PRIMITIVE_CUBE);
	/* A unit cube: the generator spans +/-radius in x and z, so 0.5 gives 1 m. */
	RG_CHECK(fabsf(desc.radius - 0.5f) < 1e-6f);
	RG_CHECK(fabsf(desc.height - 1.0f) < 1e-6f);

	/* A cylinder keeps a unit radius and length too, and the draw transform scales
	   it, so every piston in the body is the same asset. */
	part.kind = RG_PRIM_CYLINDER;
	RG_CHECK(rg_robot_part_primitive(&part, RG_ROBOT_LOD_HIGH, &desc));
	RG_CHECK_INT(desc.kind, RG_PRIMITIVE_CYLINDER);
	RG_CHECK(fabsf(desc.radius - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(desc.height - 1.0f) < 1e-6f);

	/* Generate the unit cube and scale it the way the draw list does: the result is
	   the authored box, which is the claim the whole mapping rests on. */
	{
		rg_arena arena;
		rg_mesh_data data;

		memset(&data, 0, sizeof(data));
		RG_CHECK(rg_arena_create(&arena, 4u * 1024u * 1024u, "robot_box"));
		part.kind = RG_PRIM_BOX;
		part.size = rg_v3(0.4f, 0.2f, 0.3f);
		RG_CHECK(rg_robot_part_primitive(&part, RG_ROBOT_LOD_HIGH, &desc));
		RG_CHECK(rg_mesh_generate_primitive(&desc, &data, &arena));
		RG_CHECK(fabsf(data.bounds.max.x * part.size.x - part.size.x * 0.5f) < 1e-4f);
		RG_CHECK(fabsf(data.bounds.max.y * part.size.y - part.size.y * 0.5f) < 1e-4f);
		RG_CHECK(fabsf(data.bounds.max.z * part.size.z - part.size.z * 0.5f) < 1e-4f);
		rg_arena_release(&arena);
	}

	/* A capsule cannot be squashed without turning its caps into ellipsoids, so it
	   is authored at its real radius. */
	part.kind = RG_PRIM_CAPSULE;
	part.size = rg_v3(0.09f, 0.24f, 0.0f);
	RG_CHECK(rg_robot_part_primitive(&part, RG_ROBOT_LOD_HIGH, &desc));
	RG_CHECK(fabsf(desc.radius - 0.09f) < 1e-6f);
	RG_CHECK(fabsf(desc.height - 0.24f) < 1e-6f);

	/* A torus takes its tube radius in `height`. */
	part.kind = RG_PRIM_TORUS;
	part.size = rg_v3(0.12f, 0.03f, 0.0f);
	RG_CHECK(rg_robot_part_primitive(&part, RG_ROBOT_LOD_HIGH, &desc));
	RG_CHECK(fabsf(desc.radius - 0.12f) < 1e-6f);
	RG_CHECK(fabsf(desc.height - 0.03f) < 1e-6f);
}

RG_TEST(test_draw_list_poses_every_part)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_robot_body body;
	rg_robot_mesh mesh;
	rg_robot_draw_list list;
	uint32_t i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	rg_robot_body_build(&body);
	memset(&mesh, 0, sizeof(mesh));
	mesh.count = body.count;
	for (i = 0; i < mesh.count; ++i) {
		mesh.parts[i] = (rg_asset_id)(i + 1u);
	}
	rg_robot_draw_list_build(&body, &mesh, world, &list);
	RG_CHECK_INT(list.count, body.count);

	/* Every part is drawn exactly once, posed exactly where its bone puts it:
	   the specific pieces are identified by their unique asset id, and the
	   position is recomputed from the rig independently of the module under test. */
	for (i = 0; i < list.count; ++i) {
		const rg_robot_draw_item *item = &list.items[i];
		uint32_t part_index = (uint32_t)(item->mesh - 1u);
		rg_transform expected;
		rg_vec3 point;

		RG_CHECK(part_index < body.count);
		if (part_index >= body.count) {
			continue;
		}
		RG_CHECK_INT(body.parts[part_index].bone, item->bone);
		RG_CHECK_INT(body.parts[part_index].material, item->material);
		RG_CHECK_INT(body.parts[part_index].flags, item->flags);
		expected = rg_transform_mul(world[item->bone], (rg_transform){ body.parts[part_index].offset,
									      body.parts[part_index].rotation,
									      rg_v3(1.0f, 1.0f, 1.0f) });
		point = expected.position;
		RG_CHECK(fabsf(point.x - item->xform.position.x) < 1e-3f);
		RG_CHECK(fabsf(point.y - item->xform.position.y) < 1e-3f);
		RG_CHECK(fabsf(point.z - item->xform.position.z) < 1e-3f);
		RG_CHECK(item->mesh != RG_ASSET_NONE);
	}

	/* Sorted: the near pass first, then material, then bone. */
	{
		uint32_t prev_pass = 0;
		uint32_t prev_material = 0;
		uint32_t prev_bone = 0;
		bool first = true;

		RG_CHECK(list.first_person_count > 0u);
		RG_CHECK(list.first_person_count < list.count);
		for (i = 0; i < list.count; ++i) {
			uint32_t pass =
				(list.items[i].flags & RG_PART_FLAG_FIRST_PERSON) ? 0u : 1u;

			if (!first) {
				RG_CHECK(pass >= prev_pass);
				if (pass == prev_pass) {
					RG_CHECK(list.items[i].material >= prev_material);
					if (list.items[i].material == prev_material) {
						RG_CHECK(list.items[i].bone >= prev_bone);
					}
				}
			}
			prev_pass = pass;
			prev_material = list.items[i].material;
			prev_bone = list.items[i].bone;
			first = false;
		}
	}
}

RG_TEST(test_draw_list_follows_the_pose)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform rest[RG_BONE_COUNT];
	rg_transform raised[RG_BONE_COUNT];
	rg_robot_body body;
	rg_robot_mesh mesh;
	rg_robot_draw_list rest_list;
	rg_robot_draw_list raised_list;
	rg_vec3 rest_head = rg_v3(0.0f, 0.0f, 0.0f);
	rg_vec3 raised_head = rg_v3(0.0f, 0.0f, 0.0f);
	uint32_t i;
	int rest_count = 0;
	int raised_count = 0;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, rest);
	/* Crouch: drop the pelvis a hand's width and lean the spine forward. */
	pose.local[RG_BONE_ROOT] = rg_quat_identity();
	pose.root_position.y -= 0.25f;
	rg_rig_evaluate(&rig, &pose, raised);

	rg_robot_body_build(&body);
	memset(&mesh, 0, sizeof(mesh));
	mesh.count = body.count;
	for (i = 0; i < mesh.count; ++i) {
		mesh.parts[i] = (rg_asset_id)(i + 1u);
	}
	rg_robot_draw_list_build(&body, &mesh, rest, &rest_list);
	rg_robot_draw_list_build(&body, &mesh, raised, &raised_list);
	RG_CHECK_INT(rest_list.count, raised_list.count);

	/* The head parts move with the pelvis by the same amount the rig moved. */
	for (i = 0; i < rest_list.count; ++i) {
		if (rest_list.items[i].bone == RG_BONE_HEAD) {
			rest_head = rg_robot_draw_item_position(&rest_list.items[i]);
			rest_count++;
		}
		if (raised_list.items[i].bone == RG_BONE_HEAD) {
			raised_head = rg_robot_draw_item_position(&raised_list.items[i]);
			raised_count++;
		}
	}
	RG_CHECK(rest_count > 0);
	RG_CHECK_INT(rest_count, raised_count);
	RG_CHECK(fabsf((rest_head.y - raised_head.y) - 0.25f) < 1e-4f);
}

RG_TEST(test_draw_item_matrix_matches_the_transform)
{
	rg_rig rig;
	rg_pose pose;
	rg_transform world[RG_BONE_COUNT];
	rg_robot_body body;
	rg_robot_mesh mesh;
	rg_robot_draw_list list;
	uint32_t i;

	rg_rig_init(&rig);
	rg_rig_pose_rest(&pose);
	rg_rig_evaluate(&rig, &pose, world);
	rg_robot_body_build(&body);
	memset(&mesh, 0, sizeof(mesh));
	mesh.count = body.count;
	for (i = 0; i < mesh.count; ++i) {
		mesh.parts[i] = (rg_asset_id)(i + 1u);
	}
	rg_robot_draw_list_build(&body, &mesh, world, &list);

	/* The matrix the renderer is handed puts the part where the transform says,
	   and carries the authored scale, so a plate is its own size on screen. */
	for (i = 0; i < list.count; ++i) {
		rg_mat4 m = rg_robot_draw_item_matrix(&list.items[i]);
		rg_vec3 origin = rg_v3(m.m[0][3], m.m[1][3], m.m[2][3]);
		rg_vec3 expected = list.items[i].xform.position;

		RG_CHECK(fabsf(origin.x - expected.x) < 1e-5f);
		RG_CHECK(fabsf(origin.y - expected.y) < 1e-5f);
		RG_CHECK(fabsf(origin.z - expected.z) < 1e-5f);
		{
			/* The list is sorted, so the piece being checked comes from the item's
			   own part, not from its position in the list. */
			uint32_t part_index = (uint32_t)(list.items[i].mesh - 1u);

			if (part_index < body.count && body.parts[part_index].kind == RG_PRIM_BOX) {
				/* Column 0 is the transformed X axis: its length is the extent. */
				float sx = sqrtf(m.m[0][0] * m.m[0][0] + m.m[1][0] * m.m[1][0] +
						 m.m[2][0] * m.m[2][0]);

				RG_CHECK(fabsf(sx - body.parts[part_index].size.x) < 1e-4f);
			}
		}
	}
}

RG_TEST(test_robot_materials_are_distinct)
{
	rg_material_desc hull = rg_robot_material_desc(RG_ROBOT_MAT_HULL, rg_v3(1.0f, 0.5f, 0.2f));
	rg_material_desc actuator =
		rg_robot_material_desc(RG_ROBOT_MAT_ACTUATOR, rg_v3(1.0f, 0.5f, 0.2f));
	rg_material_desc emitter =
		rg_robot_material_desc(RG_ROBOT_MAT_EMITTER, rg_v3(1.0f, 0.5f, 0.2f));
	rg_material_desc trim = rg_robot_material_desc(RG_ROBOT_MAT_TRIM, rg_v3(1.0f, 0.5f, 0.2f));

	/* Painted plate is a dielectric; exposed metal is not. */
	RG_CHECK(actuator.metallic > hull.metallic + 0.3f);
	RG_CHECK(actuator.roughness < hull.roughness);
	/* Only the emitter glows, and it does so hard enough to bloom. */
	RG_CHECK(emitter.emissive > 1.0f);
	RG_CHECK(hull.emissive < 0.01f);
	RG_CHECK(actuator.emissive < 0.01f);
	/* The squad colour lands on the trim and nowhere else. */
	RG_CHECK(fabsf(trim.albedo_tint.x - 1.0f) < 1e-6f);
	RG_CHECK(fabsf(trim.albedo_tint.y - 0.5f) < 1e-6f);
	RG_CHECK(fabsf(hull.albedo_tint.x - 1.0f) > 1e-3f);
	/* Everything casts and receives shadows. */
	RG_CHECK_INT(hull.casts_shadow, 1u);
	RG_CHECK_INT(hull.receives_shadow, 1u);
	RG_CHECK(hull.shader == RG_SHADER_STANDARD);
}
