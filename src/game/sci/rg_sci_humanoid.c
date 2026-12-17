#include "rg_sci_humanoid.h"

#include <math.h>
#include <string.h>

#include "rg_sci_build.h"
#include "rg_sci_parts.h"

/* Assembly: one person, from genome to a set of skinned parts bound to their own
 * skeleton. Everything lives in the arena handed in, and geometry comes out
 * identical for identical genomes. */

typedef struct {
	uint32_t part;
	uint32_t vertices;
	uint32_t indices;
} part_budget;

/* Vertex budgets, sized from the generators: the head is the dense one, the gear
   pieces are small boxes. Over-budget fails the build rather than silently
   truncating geometry. */
static const part_budget budgets[RG_SCI_MAX_PARTS] = {
	{ RG_SCI_MAT_SKIN, 22528, 66000 },
	{ RG_SCI_MAT_EYE_WHITE, 4096, 9000 },
	{ RG_SCI_MAT_IRIS, 1024, 3000 },
	{ RG_SCI_MAT_HAIR, 9216, 30000 },
	{ RG_SCI_MAT_SUIT, 14336, 42000 },
	{ RG_SCI_MAT_ACCENT, 4096, 12000 },
	{ RG_SCI_MAT_METAL, 4096, 12000 },
	{ RG_SCI_MAT_CLOTH, 9216, 26000 },
	{ RG_SCI_MAT_BOOT, 4096, 12000 },
	{ RG_SCI_MAT_GLASS, 2048, 6000 },
};

size_t rg_sci_humanoid_arena_bytes(void)
{
	/* Every builder's full budget, plus the weight array it needs: a spawn never
	   has to grow, and the reservation is a constant. */
	size_t total = 0;
	uint32_t i;

	for (i = 0; i < 10u; i++) {
		total += (size_t)budgets[i].vertices * sizeof(rg_vertex);
		total += (size_t)budgets[i].indices * sizeof(uint32_t);
		total += (size_t)budgets[i].vertices * sizeof(rg_skin_weights);
	}
	return total + (size_t)RG_SCI_MAX_PARTS * 256u;
}

static rg_vec3 palette_suit(uint32_t palette)
{
	static const float palettes[4][3] = {
		{ 0.105f, 0.118f, 0.085f }, /* field olive */
		{ 0.175f, 0.150f, 0.115f }, /* desert sand */
		{ 0.070f, 0.085f, 0.110f }, /* slate blue */
		{ 0.095f, 0.095f, 0.098f }, /* charcoal */
	};

	if (palette > 3) {
		palette = 3;
	}
	return rg_v3(palettes[palette][0], palettes[palette][1], palettes[palette][2]);
}

static rg_vec3 palette_accent(uint32_t accent)
{
	static const float accents[6][3] = {
		{ 0.62f, 0.24f, 0.045f }, /* rescue orange */
		{ 0.055f, 0.36f, 0.42f }, /* cyan */
		{ 0.30f, 0.44f, 0.09f },  /* lime */
		{ 0.58f, 0.38f, 0.05f },  /* amber */
		{ 0.40f, 0.08f, 0.30f },  /* magenta */
		{ 0.62f, 0.62f, 0.60f },  /* bone white */
	};

	if (accent > 5) {
		accent = 5;
	}
	return rg_v3(accents[accent][0], accents[accent][1], accents[accent][2]);
}

rg_vec4 rg_sci_humanoid_tint(const rg_sci_humanoid *humanoid, rg_sci_material_kind kind)
{
	rg_vec3 color = rg_v3(0.5f, 0.5f, 0.5f);

	if (!humanoid) {
		return rg_v4(color.x, color.y, color.z, 1.0f);
	}

	switch (kind) {
	case RG_SCI_MAT_SKIN:
		color = humanoid->look.skin;
		break;
	case RG_SCI_MAT_EYE_WHITE:
		color = humanoid->look.sclera;
		break;
	case RG_SCI_MAT_IRIS:
		color = humanoid->look.iris;
		break;
	case RG_SCI_MAT_HAIR:
		color = humanoid->look.hair;
		break;
	case RG_SCI_MAT_SUIT:
		color = palette_suit(humanoid->look.suit_palette);
		break;
	case RG_SCI_MAT_ACCENT:
		color = palette_accent(humanoid->look.suit_accent);
		break;
	case RG_SCI_MAT_METAL:
		color = rg_v3(0.34f, 0.34f, 0.36f);
		break;
	case RG_SCI_MAT_CLOTH:
		color = rg_v3(0.085f, 0.082f, 0.075f);
		break;
	case RG_SCI_MAT_BOOT:
		color = rg_v3(0.045f, 0.043f, 0.041f);
		break;
	case RG_SCI_MAT_GLASS:
		color = rg_v3(0.06f, 0.10f, 0.11f);
		break;
	default:
		break;
	}
	return rg_v4(color.x, color.y, color.z, 1.0f);
}

void rg_sci_humanoid_material(const rg_sci_humanoid *humanoid, rg_sci_material_kind kind,
			      float *out_roughness, float *out_metallic)
{
	float roughness = 0.6f;
	float metallic = 0.0f;

	(void)humanoid;
	switch (kind) {
	case RG_SCI_MAT_SKIN:
		/* Skin is a dielectric with an oily specular; too rough reads as clay. */
		roughness = 0.52f;
		break;
	case RG_SCI_MAT_EYE_WHITE:
		roughness = 0.30f;
		break;
	case RG_SCI_MAT_IRIS:
		roughness = 0.18f;
		break;
	case RG_SCI_MAT_HAIR:
		roughness = 0.44f;
		break;
	case RG_SCI_MAT_SUIT:
		roughness = 0.78f;
		break;
	case RG_SCI_MAT_ACCENT:
		roughness = 0.62f;
		break;
	case RG_SCI_MAT_METAL:
		roughness = 0.42f;
		metallic = 1.0f;
		break;
	case RG_SCI_MAT_CLOTH:
		roughness = 0.88f;
		break;
	case RG_SCI_MAT_BOOT:
		roughness = 0.72f;
		break;
	case RG_SCI_MAT_GLASS:
		roughness = 0.06f;
		metallic = 0.10f;
		break;
	default:
		break;
	}

	if (out_roughness) {
		*out_roughness = roughness;
	}
	if (out_metallic) {
		*out_metallic = metallic;
	}
}

uint64_t rg_sci_humanoid_geometry_hash(const rg_sci_humanoid *humanoid)
{
	uint64_t hash = 1469598103934665603ull;
	uint32_t part;
	uint32_t i;

	if (!humanoid) {
		return 0;
	}
	for (part = 0; part < humanoid->part_count; part++) {
		const rg_skin_mesh *mesh = &humanoid->parts[part];
		const unsigned char *bytes = (const unsigned char *)mesh->vertices;
		size_t size = (size_t)mesh->vertex_count * sizeof(rg_vertex);

		for (i = 0; i < size; i++) {
			hash ^= bytes[i];
			hash *= 1099511628211ull;
		}
		bytes = (const unsigned char *)mesh->indices;
		size = (size_t)mesh->index_count * sizeof(uint32_t);
		for (i = 0; i < size; i++) {
			hash ^= bytes[i];
			hash *= 1099511628211ull;
		}
	}
	return hash;
}

/* Builds one part into its own builder, binds it and stores it. */
static bool finish_part(rg_sci_humanoid *humanoid, rg_mb *mb, rg_arena *arena,
			rg_sci_material_kind material, float merge_epsilon)
{
	rg_skin_mesh *mesh;

	if (mb->failed || mb->vertex_count == 0 || mb->index_count == 0) {
		return !mb->failed;
	}
	rg_mb_smooth_normals(mb, merge_epsilon);
	rg_mb_tangents(mb);

	mesh = &humanoid->parts[humanoid->part_count];
	rg_mb_finish(mb, (uint32_t)material, mesh);
	mesh->weights = (rg_skin_weights *)rg_arena_alloc_zero(
		arena, (size_t)mesh->vertex_count * sizeof(rg_skin_weights), RG_ARENA_ALIGN);
	if (!mesh->weights) {
		return false;
	}
	humanoid->part_count++;
	return true;
}

bool rg_sci_humanoid_generate(rg_sci_humanoid *out, const rg_sci_genome *genome, rg_arena *arena)
{
	rg_sci_appearance look;
	rg_pose rest;
	rg_sci_frame frame;
	rg_mb builder;
	uint32_t i;

	if (!out || !genome || !arena) {
		return false;
	}
	if (genome->version != RG_SCI_ROSTER_VERSION) {
		return false;
	}

	memset(out, 0, sizeof(*out));
	out->genome = *genome;
	rg_sci_appearance_build(&look, genome);
	out->look = look;
	rg_sci_skeleton_build(&out->skeleton, &look);
	rg_skeleton_pose_rest(&out->skeleton, &rest);
	rg_skeleton_inverse_bind(&out->skeleton, out->inverse_bind);
	rg_sci_frame_init(&frame, &out->look, &out->skeleton);

	for (i = 0; i < 10u; i++) {
		uint32_t slot = i;
		static const rg_sci_material_kind materials[10] = {
			RG_SCI_MAT_SKIN,    RG_SCI_MAT_EYE_WHITE, RG_SCI_MAT_IRIS,
			RG_SCI_MAT_HAIR,    RG_SCI_MAT_SUIT,      RG_SCI_MAT_ACCENT,
			RG_SCI_MAT_CLOTH,   RG_SCI_MAT_CLOTH,     RG_SCI_MAT_BOOT,
			RG_SCI_MAT_SUIT,
		};
		float epsilon = slot <= 3 ? 1e-5f : (slot == 4 ? 0.0015f : 0.0f);

		if (!rg_mb_begin(&builder, arena, budgets[slot].vertices, budgets[slot].indices)) {
			return false;
		}
		switch (slot) {
		case 0:
			rg_sci_build_head(&frame, &builder, NULL, NULL, NULL, NULL);
			rg_sci_build_body_skin(&frame, &builder);
			break;
		case 1:
			rg_sci_build_head(&frame, NULL, &builder, NULL, NULL, NULL);
			break;
		case 2:
			rg_sci_build_head(&frame, NULL, NULL, &builder, NULL, NULL);
			break;
		case 3:
			rg_sci_build_head(&frame, NULL, NULL, NULL, &builder, &builder);
			break;
		case 4:
			rg_sci_build_suit(&frame, &builder);
			break;
		case 5:
			rg_sci_build_accents(&frame, &builder);
			break;
		case 6:
			rg_sci_build_gear(&frame, &builder);
			break;
		case 7:
			rg_sci_build_gloves(&frame, &builder);
			break;
		case 8:
			rg_sci_build_boots(&frame, &builder);
			break;
		default:
			rg_sci_build_helmet(&frame, &builder);
			break;
		}

		if (!finish_part(out, &builder, arena, materials[slot], epsilon)) {
			return false;
		}
	}

	/* Bind every part to the skeleton. The head's own hardware (eyes, hair) is
	   bound rigidly so no weight bleeds onto the jaw, which is what makes a fringe
	   peel off during a death animation. */
	for (i = 0; i < out->part_count; i++) {
		rg_skin_mesh *mesh = &out->parts[i];

		if (!rg_skin_bind(mesh, &out->skeleton, 1.0f)) {
			return false;
		}
		if (mesh->material == (uint32_t)RG_SCI_MAT_EYE_WHITE ||
		    mesh->material == (uint32_t)RG_SCI_MAT_IRIS ||
		    mesh->material == (uint32_t)RG_SCI_MAT_HAIR) {
			rg_skin_bind_rigid(mesh, 0, mesh->vertex_count, RG_SCI_BONE_HEAD);
		}
		out->vertex_total += mesh->vertex_count;
		out->triangle_total += mesh->index_count / 3;
	}

	/* Whole-character bounds in the bind pose. */
	{
		rg_mesh_bounds bounds;

		memset(&bounds, 0, sizeof(bounds));
		bounds.min = rg_v3(1e30f, 1e30f, 1e30f);
		bounds.max = rg_v3(-1e30f, -1e30f, -1e30f);
		for (i = 0; i < out->part_count; i++) {
			const rg_mesh_bounds *part = &out->parts[i].bounds;

			bounds.min = rg_v3_min(bounds.min, part->min);
			bounds.max = rg_v3_max(bounds.max, part->max);
		}
		bounds.center = rg_v3_scale(rg_v3_add(bounds.min, bounds.max), 0.5f);
		bounds.radius = rg_v3_length(rg_v3_scale(rg_v3_sub(bounds.max, bounds.min), 0.5f));
		out->bounds = bounds;
	}
	return true;
}
