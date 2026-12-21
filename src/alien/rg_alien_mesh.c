/* Skeleton and geometry: the creature's rest pose and the mesh that skins to it.
 *
 * The skeleton is what makes every individual different; the mesh is shared per
 * (species, morph variant, LOD), so the asset cache holds at most 56 LOD0 meshes
 * for the whole planet. Both are pure functions of the genome, so generation runs
 * on an asset job and allocates nothing outside the arena it is handed.
 *
 * Model space matches the engine: +Y up, -Z forward. A creature's head is at -Z,
 * its tail at +Z, and joints are ordered parent-before-child so a single forward
 * pass resolves the hierarchy.
 *
 * Generation is a counting pass followed by a filling pass, so the mesh arrays
 * are allocated at their exact size and no intermediate buffer is needed.
 */

#include <math.h>
#include <string.h>

#include "rg_alien.h"

static void rest_positions(const rg_alien_skeleton *skeleton, rg_vec3 *out);

/* ---------------------------------------------------------------- skeleton -- */

void rg_alien_skeleton_build(const rg_alien_genome *genome, rg_alien_skeleton *out)
{
	float scale = genome->scale > 0.01f ? genome->scale : 1.0f;
	float body_len = genome->body_length * scale;
	float body_r = genome->body_radius * scale;
	float limb_len = genome->limb_length * scale;
	float hip;
	uint32_t spine = genome->segments < 1 ? 1u : genome->segments;

	/* Standing height comes from the legs, not from a separate number: a body that
	 * is taller than its legs cannot put its feet on the ground, and the IK would
	 * leave it hovering. A crawl rides low on splayed limbs, a slither rests on
	 * its belly. */
	if (limb_len > 0.01f) {
		if (genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL) {
			hip = limb_len * 0.58f + body_r * 0.35f;
		} else {
			hip = limb_len * 0.90f;
		}
	} else {
		hip = genome->hip_height * scale;
	}
	if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
		hip = body_r * 0.85f;
	}
	uint32_t pairs;
	uint32_t limb_index = 0;
	uint32_t joint = 0;
	/* Trunk rest positions while the limbs are placed: the full rest pose is
	 * only resolved once every joint exists. */
	rg_vec3 trunk_rest[RG_ALIEN_MAX_JOINTS];

	memset(out, 0, sizeof(*out));
	if (spine > 4) {
		spine = 4;
	}

	out->spine_count = (uint8_t)spine;
	out->tail_count = genome->tail > 3 ? 3 : genome->tail;
	out->body_radius = body_r;
	out->hip_height = hip;
	out->head_joint = 0;
	out->jaw_joint = 0;
	out->root_joint = 0;
	out->tail_first = RG_ALIEN_NO_JOINT;
	out->wing_limb[0] = RG_ALIEN_NO_JOINT;
	out->wing_limb[1] = RG_ALIEN_NO_JOINT;

	/* Root: at hip height, toward the back of the body. */
	{
		rg_alien_joint *root = &out->joints[joint];
		root->offset = rg_v3(0.0f, hip, body_len * 0.25f);
		root->radius = body_r * 0.9f;
		root->parent = 0;
		root->kind = RG_ALIEN_JOINT_ROOT;
		root->limb = RG_ALIEN_NO_JOINT;
		joint++;
	}

	/* Spine: forward along -Z and up by the species' posture, so a biped stands
	 * over its hips with its head high instead of cantilevered forward. */
	{
	float posture = rg_alien_species_info(genome->species)->posture;
	float step_up = sinf(posture);
	float step_forward = cosf(posture);

	if (step_forward < 0.15f) {
		step_forward = 0.15f;
	}
	for (uint32_t i = 0; i < spine; i++) {
		rg_alien_joint *node = &out->joints[joint];
		float segment = body_len / (float)spine;
		node->offset = rg_v3(0.0f, segment * step_up, -segment * step_forward);
		node->radius = body_r * (0.82f + 0.18f * ((float)(i + 1) / (float)spine));
		node->parent = (uint8_t)(joint - 1);
		node->kind = RG_ALIEN_JOINT_SPINE;
		node->limb = RG_ALIEN_NO_JOINT;
		joint++;
	}
	}

	/* Neck, head, jaw. */
	{
		rg_alien_joint *neck = &out->joints[joint];
		neck->offset = rg_v3(0.0f, body_r * 0.25f, -body_r * 0.55f);
		neck->radius = body_r * 0.66f;
		neck->parent = (uint8_t)(joint - 1);
		neck->kind = RG_ALIEN_JOINT_NECK;
		neck->limb = RG_ALIEN_NO_JOINT;
		joint++;

		rg_alien_joint *head = &out->joints[joint];
		head->offset = rg_v3(0.0f, body_r * 0.18f, -body_r * 0.95f);
		head->radius = body_r * 0.95f;
		head->parent = (uint8_t)(joint - 1);
		head->kind = RG_ALIEN_JOINT_HEAD;
		head->limb = RG_ALIEN_NO_JOINT;
		out->head_joint = (uint8_t)joint;
		joint++;

		rg_alien_joint *jaw = &out->joints[joint];
		jaw->offset = rg_v3(0.0f, -body_r * 0.34f, -body_r * 0.30f);
		jaw->radius = body_r * 0.42f;
		jaw->parent = (uint8_t)(joint - 1);
		jaw->kind = RG_ALIEN_JOINT_JAW;
		jaw->limb = RG_ALIEN_NO_JOINT;
		out->jaw_joint = (uint8_t)joint;
		joint++;
	}

	/* Limbs. Pairs run front to back, each anchored on the spine so a bending back
	 * carries its legs with it. */
	/* Trunk rest positions, so a limb can hang from the trunk at hip height even
	 * when the trunk is standing up. Limbs, tail and wings are added later, so the
	 * full rest pose is resolved once the whole skeleton exists. */
	trunk_rest[0] = out->joints[0].offset;
	for (uint32_t i = 1; i < joint; i++) {
		trunk_rest[i] = rg_v3_add(trunk_rest[out->joints[i].parent],
					  out->joints[i].offset);
	}

	pairs = genome->limbs / 2u;
	if (pairs > RG_ALIEN_MAX_LIMBS / 2u) {
		pairs = RG_ALIEN_MAX_LIMBS / 2u;
	}
	for (uint32_t pair = 0; pair < pairs; pair++) {
		uint32_t anchor_step = 0;
		uint8_t anchor;
		float upper_len = limb_len * 0.52f;
		float lower_len = limb_len * 0.48f;

		if (pairs > 1) {
			anchor_step = (uint32_t)((float)(pairs - 1u - pair) *
						 ((float)spine / (float)pairs));
		} else if (spine >= 1) {
			/* A biped's legs sit under the centre of mass, one spine joint ahead
			 * of the hips, or the animal reads as a diving board on two sticks. */
			anchor_step = 1u;
		}
		anchor = (uint8_t)(out->root_joint + anchor_step);
		if (anchor > out->root_joint + out->spine_count) {
			anchor = (uint8_t)(out->root_joint + out->spine_count);
		}

		for (uint32_t side = 0; side < 2; side++) {
			float sign = side == 0 ? -1.0f : 1.0f;
			rg_alien_limb *limb = &out->limbs[limb_index];
			rg_alien_joint *upper;
			rg_alien_joint *lower;
			rg_alien_joint *tip;
			float splay;
			float ratio = (float)pair / (float)(pairs > 1 ? pairs - 1 : 1);
			/* The shoulder sits on the hull beside the joint the limb hangs from,
			 * and the leg stands a little longer than that shoulder is high: the
			 * knee keeps a bend, so the foot reaches the ground under it and still
			 * has range to stride. A leg at exactly its own height is rigid, and a
			 * shoulder hung on the hip line instead is a limb in mid-air. */
			float shoulder_height = trunk_rest[anchor].y;
			float leg = shoulder_height / RG_ALIEN_LIMB_STAND;

			if (leg < limb_len) {
				leg = limb_len;
			}
			if (leg < body_r * 0.9f) {
				leg = body_r * 0.9f;
			}
			upper_len = leg * 0.52f;
			lower_len = leg * 0.48f;

			memset(limb, 0, sizeof(*limb));
			limb->anchor = anchor;
			limb->side = (uint8_t)side;
			limb->upper_length = upper_len;
			limb->lower_length = lower_len;
			limb->radius = body_r * 0.42f;
			/* A crawl splays wide; a walk keeps its feet near the body line. */
			splay = genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL
					? rg_lerp_f(0.35f, 0.95f, ratio)
					: rg_lerp_f(0.10f, 0.30f, ratio);
			limb->splay = sign * splay;
			limb->anchor_offset = rg_quat_rotate_vec3(
				rg_quat_axis_angle(rg_v3(0.0f, 1.0f, 0.0f), limb->splay),
				rg_v3(sign * body_r * 0.78f, 0.0f, 0.0f));

			/* Tripod alternation for six legs, trot for four, alternate for two. */
			if (pairs == 3) {
				limb->phase = ((pair + side) % 2u) == 0 ? 0.0f : 0.5f;
			} else if (pairs == 2) {
				limb->phase = ((pair == 0) == (side == 0)) ? 0.0f : 0.5f;
			} else {
				limb->phase = side == 0 ? 0.0f : 0.5f;
			}
			limb->phase += rg_lerp_f(-0.02f, 0.02f, (float)((pair * 7u + side) % 5u) / 4.0f);

			upper = &out->joints[joint];
			upper->offset = limb->anchor_offset;
			upper->radius = limb->radius;
			upper->parent = anchor;
			upper->kind = RG_ALIEN_JOINT_LIMB_UPPER;
			upper->limb = (uint8_t)limb_index;
			limb->upper = (uint8_t)joint;
			joint++;

			lower = &out->joints[joint];
			lower->offset = rg_v3(0.0f, -upper_len, 0.0f);
			lower->radius = limb->radius * 0.78f;
			lower->parent = (uint8_t)(joint - 1);
			lower->kind = RG_ALIEN_JOINT_LIMB_LOWER;
			lower->limb = (uint8_t)limb_index;
			limb->lower = (uint8_t)joint;
			joint++;

			tip = &out->joints[joint];
			tip->offset = rg_v3(0.0f, -lower_len, 0.0f);
			tip->radius = limb->radius * 0.52f;
			tip->parent = (uint8_t)(joint - 1);
			tip->kind = RG_ALIEN_JOINT_FOOT;
			tip->limb = (uint8_t)limb_index;
			limb->tip = (uint8_t)joint;
			joint++;

			limb_index++;
		}
	}
	out->limb_count = (uint8_t)(limb_index > RG_ALIEN_MAX_LIMBS ? RG_ALIEN_MAX_LIMBS
								   : limb_index);

	/* Tail: back from the root, its own chain. */
	if (out->tail_count > 0) {
		out->tail_first = (uint8_t)joint;
		for (uint32_t i = 0; i < out->tail_count; i++) {
			rg_alien_joint *node = &out->joints[joint];
			float t = (float)(i + 1) / (float)out->tail_count;
			node->offset = rg_v3(0.0f, -body_r * 0.12f * (1.0f - t), body_len * 0.22f);
			node->radius = body_r * (0.62f - 0.55f * t);
			node->parent = i == 0 ? out->root_joint : (uint8_t)(joint - 1);
			node->kind = RG_ALIEN_JOINT_TAIL;
			node->limb = RG_ALIEN_NO_JOINT;
			joint++;
		}
	}

	/* Wings: two chains off the shoulders, spanning outward and slightly back. */
	if (genome->locomotion == RG_ALIEN_LOCOMOTION_FLY &&
	    limb_index + 2u <= RG_ALIEN_MAX_LIMBS) {
		float span = limb_len * 2.4f + body_len * 0.8f;
		uint8_t anchor = (uint8_t)(out->root_joint + out->spine_count);

		for (uint32_t side = 0; side < 2; side++) {
			float sign = side == 0 ? -1.0f : 1.0f;
			rg_alien_limb *wing = &out->limbs[limb_index];
			rg_alien_joint *upper;
			rg_alien_joint *lower;
			rg_alien_joint *tip;

			memset(wing, 0, sizeof(*wing));
			wing->anchor = anchor;
			wing->side = (uint8_t)side;
			wing->upper_length = span * 0.5f;
			wing->lower_length = span * 0.5f;
			wing->radius = body_r * 0.20f;
			wing->splay = sign * RG_HALF_PI;
			wing->phase = side == 0 ? 0.0f : 0.5f;
			wing->anchor_offset = rg_v3(sign * body_r * 0.9f, body_r * 0.55f, 0.0f);

			upper = &out->joints[joint];
			upper->offset = wing->anchor_offset;
			upper->radius = wing->radius;
			upper->parent = anchor;
			upper->kind = RG_ALIEN_JOINT_WING_UPPER;
			upper->limb = (uint8_t)limb_index;
			wing->upper = (uint8_t)joint;
			joint++;

			lower = &out->joints[joint];
			lower->offset = rg_v3(sign * span * 0.5f, body_r * 0.35f, body_len * 0.10f);
			lower->radius = wing->radius * 0.6f;
			lower->parent = (uint8_t)(joint - 1);
			lower->kind = RG_ALIEN_JOINT_WING_LOWER;
			lower->limb = (uint8_t)limb_index;
			wing->lower = (uint8_t)joint;
			joint++;

			tip = &out->joints[joint];
			tip->offset = rg_v3(sign * span * 0.5f, -body_r * 0.30f, body_len * 0.28f);
			tip->radius = wing->radius * 0.3f;
			tip->parent = (uint8_t)(joint - 1);
			tip->kind = RG_ALIEN_JOINT_WING_TIP;
			tip->limb = (uint8_t)limb_index;
			wing->tip = (uint8_t)joint;
			joint++;

			out->wing_limb[side] = (uint8_t)limb_index;
			limb_index++;
		}
		out->wing_count = 2;
		out->limb_count = (uint8_t)(limb_index > RG_ALIEN_MAX_LIMBS ? RG_ALIEN_MAX_LIMBS
								   : limb_index);
	}

	out->joint_count = (uint8_t)joint;
	out->stride_length = limb_len * 1.8f;

	/* Every joint's rest position, limbs and all: the bounds below and the mesh
	 * both read this, and a limb joint left out of it lands at the model origin
	 * and hangs beside the creature instead of on it. */
	rest_positions(out, out->joint_rest);

	{
		/* Bounds of the drawn creature, taken from the joint rest pose plus the
		 * parts that stick out past it: the snout, claws, spines and tail. */
		float half_width = body_r;
		float half_length = body_r;
		float low = hip;
		float high = hip;
		float snout = out->joints[out->head_joint].radius * 2.6f * 0.62f;

		for (uint32_t i = 0; i < out->joint_count; i++) {
			const rg_vec3 point = out->joint_rest[i];
			float reach = out->joints[i].radius;

			if (fabsf(point.x) + reach > half_width) {
				half_width = fabsf(point.x) + reach;
			}
			if (fabsf(point.z) + reach > half_length) {
				half_length = fabsf(point.z) + reach;
			}
			if (point.y - reach < low) {
				low = point.y - reach;
			}
			if (point.y + reach > high) {
				high = point.y + reach;
			}
		}
		if (out->head_joint < out->joint_count) {
			half_length += snout;
		}
		/* Spines reach above the spine, claws reach past the feet. */
		half_length += body_r * 0.6f;
		high += body_r * 1.6f;
		low -= body_r * 0.4f;
		out->half_width = half_width;
		out->half_length = half_length;
		out->height = high > low ? high : fabsf(low);
	}
}

/* Joint rest positions in model space: one forward pass over the skeleton. */
static void rest_positions(const rg_alien_skeleton *skeleton, rg_vec3 *out)
{
	for (uint32_t i = 0; i < skeleton->joint_count; i++) {
		const rg_alien_joint *joint = &skeleton->joints[i];
		out[i] = i == 0 ? joint->offset : rg_v3_add(out[joint->parent], joint->offset);
	}
}

/* ------------------------------------------------------------------- mesh -- */

typedef struct {
	rg_alien_vertex *vertices; /* NULL while counting */
	rg_alien_skin *skins;
	uint32_t *indices;
	uint32_t vertex_count;
	uint32_t index_count;
	uint32_t ring;
	bool eyes_only; /* counting pass for the eye submesh rather than the body */
	bool skip_eyes; /* the body without the eyes, which are drawn with a lens */
} mesh_builder;

typedef struct {
	rg_vec3 centre;
	rg_vec3 side;
	rg_vec3 up;
	float rx;
	float ry;
	float plate; /* radial plate relief, 0 for smooth skin */
	float lobes; /* plate count around the ring */
	float lobe_phase;
	rg_alien_skin skin;
	float u_base; /* texture column offset, to keep parts in their own region */
	float u_scale; /* UV covered by one full ring; 0 keeps the part default */
	float v;
} mesh_section;

static rg_alien_skin skin_one(uint16_t joint)
{
	rg_alien_skin skin;
	memset(&skin, 0, sizeof(skin));
	skin.joint[0] = joint;
	skin.weight[0] = 1.0f;
	return skin;
}

/* Two joints with a smooth blend, which is what stops a bending knee from
 * pinching the mesh between two rigid halves. */
static rg_alien_skin skin_blend(uint16_t a, uint16_t b, float t)
{
	rg_alien_skin skin;
	float w = rg_clamp01(t);

	memset(&skin, 0, sizeof(skin));
	if (w <= 0.001f || a == b) {
		return skin_one(a);
	}
	if (w >= 0.999f) {
		return skin_one(b);
	}
	skin.joint[0] = a;
	skin.joint[1] = b;
	skin.weight[0] = 1.0f - w;
	skin.weight[1] = w;
	return skin;
}

static uint32_t builder_vertex(mesh_builder *builder, rg_vec3 position, rg_vec2 uv,
			       rg_alien_skin skin)
{
	uint32_t index = builder->vertex_count++;

	if (!builder->vertices) {
		return index;
	}
	builder->vertices[index].position = position;
	builder->vertices[index].normal = rg_v3(0.0f, 0.0f, 0.0f);
	builder->vertices[index].uv = uv;
	builder->vertices[index].tangent = rg_v4(0.0f, 0.0f, 0.0f, 0.0f);
	builder->skins[index] = skin;
	return index;
}

static void builder_triangle(mesh_builder *builder, uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t base = builder->index_count;

	builder->index_count += 3u;
	if (!builder->indices) {
		return;
	}
	builder->indices[base] = a;
	builder->indices[base + 1u] = b;
	builder->indices[base + 2u] = c;
}

/* Ring point: angle 0 sits on +side, a quarter turn on +up, with optional plate
 * relief for the armoured species. */
static rg_vec3 section_point(const mesh_section *section, float angle)
{
	float relief = 1.0f;

	if (section->plate > 0.0f && section->lobes >= 2.0f) {
		float lobe = cosf(angle * section->lobes + section->lobe_phase);
		if (lobe > 0.0f) {
			relief += section->plate * powf(lobe, 6.0f);
		}
	}
	return rg_v3_add(section->centre,
			 rg_v3_add(rg_v3_scale(section->side, cosf(angle) * section->rx * relief),
				   rg_v3_scale(section->up, sinf(angle) * section->ry * relief)));
}

/* Lofts a tube through the sections. Caps close with a fan so a limb or a snout
 * never shows a hole. */
static void emit_tube(mesh_builder *builder, const mesh_section *sections, uint32_t count,
		      bool cap_start, bool cap_end)
{
	uint32_t previous_first = 0;
	uint32_t ring = builder->ring;
	bool flip;

	if (count < 2 || ring < 3) {
		return;
	}
	{
		/* A loft is only outward-facing when (side, up) is right-handed against
		 * the direction the sections travel. The body runs along -Z with a +X/+Y
		 * basis, so without this the whole torso came out inside-out. */
		rg_vec3 travel = rg_v3_sub(sections[count - 1].centre, sections[0].centre);
		rg_vec3 handed = rg_v3_cross(sections[0].side, sections[0].up);

		flip = rg_v3_dot(handed, travel) < 0.0f;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = builder->vertex_count;
		float u_step = sections[i].u_scale > 0.0f ? sections[i].u_scale : 0.25f;

		for (uint32_t k = 0; k < ring; k++) {
			float angle = (float)k / (float)ring * RG_TAU;
			builder_vertex(builder, section_point(&sections[i], angle),
				       rg_v2(sections[i].u_base +
						     (float)k / (float)ring * u_step,
					     sections[i].v),
				       sections[i].skin);
		}
		if (i == 0) {
			if (cap_start) {
				uint32_t centre =
					builder_vertex(builder, sections[i].centre,
						       rg_v2(sections[i].u_base + 0.5f * u_step, sections[i].v),
						       sections[i].skin);
				for (uint32_t k = 0; k < ring; k++) {
					uint32_t a = base + k;
					uint32_t b = base + (k + 1u) % ring;

					if (flip) {
						builder_triangle(builder, centre, a, b);
					} else {
						builder_triangle(builder, centre, b, a);
					}
				}
			}
		} else {
			for (uint32_t k = 0; k < ring; k++) {
				uint32_t a = previous_first + k;
				uint32_t b = previous_first + (k + 1u) % ring;
				uint32_t c = base + (k + 1u) % ring;
				uint32_t d = base + k;

				if (flip) {
					builder_triangle(builder, a, c, b);
					builder_triangle(builder, a, d, c);
				} else {
					builder_triangle(builder, a, b, c);
					builder_triangle(builder, a, c, d);
				}
			}
		}
		previous_first = base;
	}
	if (cap_end) {
		const mesh_section *last = &sections[count - 1];
		uint32_t centre = builder_vertex(builder, last->centre,
						 rg_v2(last->u_base + 0.5f * (last->u_scale > 0.0f ? last->u_scale : 0.25f), last->v), last->skin);
		for (uint32_t k = 0; k < ring; k++) {
			uint32_t a = previous_first + k;
			uint32_t b = previous_first + (k + 1u) % ring;

			/* The end cap faces the other way, so its fan runs against the start. */
			if (flip) {
				builder_triangle(builder, centre, b, a);
			} else {
				builder_triangle(builder, centre, a, b);
			}
		}
	}
}

/* A cone: spikes, claws. */
static void emit_cone(mesh_builder *builder, rg_vec3 base, rg_vec3 direction, float radius,
		      float length, rg_alien_skin skin, float u_base)
{
	mesh_section sections[3];
	rg_vec3 axis = rg_v3_normalize(direction);
	rg_vec3 reference =
		fabsf(axis.y) > 0.9f ? rg_v3(0.0f, 0.0f, -1.0f) : rg_v3(0.0f, 1.0f, 0.0f);
	rg_vec3 side = rg_v3_normalize(rg_v3_cross(reference, axis));
	rg_vec3 up = rg_v3_cross(axis, side);

	for (uint32_t i = 0; i < 3; i++) {
		float t = (float)i / 2.0f;
		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = rg_v3_add(base, rg_v3_scale(axis, length * t));
		sections[i].side = side;
		sections[i].up = up;
		sections[i].rx = radius * (1.0f - t * 0.92f);
		sections[i].ry = sections[i].rx;
		sections[i].skin = skin;
		sections[i].u_base = u_base;
		sections[i].v = t * 0.2f;
	}
	emit_tube(builder, sections, 3, true, true);
}

/* A sphere: eyes and joint bulges. */
static void emit_sphere(mesh_builder *builder, rg_vec3 centre, float radius, rg_alien_skin skin,
			float u_base)
{
	mesh_section sections[7];

	for (uint32_t i = 0; i < 7; i++) {
		float v = (float)i / 6.0f;
		float angle = (v - 0.5f) * RG_PI;
		float ring = cosf(angle);
		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = rg_v3(centre.x, centre.y + sinf(angle) * radius, centre.z);
		sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
		sections[i].up = rg_v3(0.0f, 0.0f, 1.0f);
		sections[i].rx = radius * ring;
		sections[i].ry = radius * ring;
		sections[i].skin = skin;
		sections[i].u_base = u_base;
		sections[i].v = v * 0.04f;
	}
	emit_tube(builder, sections, 7, false, false);
}

/* Both eyes, seated on the skull's own lofted brow section. Split out so the
 * globes can be built as their own mesh and drawn with a lens material while the
 * rest of the head keeps the hide. */
static void emit_eyes(mesh_builder *builder, const rg_alien_genome *genome,
		      const rg_alien_skeleton *skeleton, const mesh_section *brow)
{
	float radius = skeleton->joints[skeleton->head_joint].radius;
	float eye_radius = radius * 0.22f;

	for (uint32_t eye = 0; eye < genome->eyes; eye++) {
		float lane = genome->eyes == 1
				     ? 0.0f
				     : ((float)eye / (float)(genome->eyes - 1)) * 2.0f - 1.0f;
		float side = lane <= 0.0f ? -1.0f : 1.0f;
		float height = 0.34f + fabsf(lane) * 0.10f;
		float across = sqrtf(rg_clamp01(1.0f - height * height));
		rg_vec3 centre = rg_v3_add(
			brow->centre,
			rg_v3_add(rg_v3_scale(brow->side, side * across * brow->rx * 0.96f),
				  rg_v3_scale(brow->up, height * brow->ry * 0.96f)));

		{
			/* Set the eye into a socket: a raised rim on the brow and the
			 * globe recessed inside it. A bare sphere on the skull reads as
			 * a bead glued on, however well the surface is shaded. */
			rg_vec3 outward = rg_v3_normalize(rg_v3_sub(centre, brow->centre));
			rg_vec3 rim = rg_v3_sub(centre, rg_v3_scale(outward,
								   eye_radius * 0.30f));
			rg_vec3 globe = rg_v3_sub(centre, rg_v3_scale(outward,
								      eye_radius * 0.55f));

			/* The rim stays on the hide and the globe becomes the lens mesh,
			 * so the socket boundary reads as skin and the eye as glass. */
			if (!builder->eyes_only) {
				emit_sphere(builder, rim, eye_radius * 1.30f,
					    skin_one(skeleton->head_joint), 0.55f);
			}
			emit_sphere(builder, globe, eye_radius * 0.92f,
				    skin_one(skeleton->head_joint), 0.85f);
		}
	}
}

/* Head: a tapered skull along -Z with a brow ridge, plus a jaw that opens. */
static void emit_head(mesh_builder *builder, const rg_alien_genome *genome,
		      const rg_alien_skeleton *skeleton, const rg_vec3 *rest)
{
	rg_vec3 head = rest[skeleton->head_joint];
	rg_vec3 neck = rest[skeleton->head_joint > skeleton->root_joint
				     ? (uint32_t)skeleton->head_joint - 1u
				     : (uint32_t)skeleton->root_joint];
	float radius = skeleton->joints[skeleton->head_joint].radius;
	float neck_radius = skeleton->joints[skeleton->head_joint > skeleton->root_joint
						  ? (uint32_t)skeleton->head_joint - 1u
						  : (uint32_t)skeleton->root_joint].radius;
	rg_alien_skin skin = skin_one(skeleton->head_joint);
	mesh_section sections[8];
	/* The first ring sits back inside the neck, at the neck's own radius: a skull
	 * that starts exactly at the head joint leaves a ring-shaped seam. */
	const float profile[8] = { 1.02f, 0.86f, 0.92f, 1.0f, 1.0f, 0.86f, 0.58f, 0.22f };
	/* A slitherer's head has to stand out from a body of the same radius, so it
	 * is given a longer skull than a legged species needs. */
	float length = radius *
		       (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER ? 4.4f : 2.6f);

	for (uint32_t i = 0; i < 8; i++) {
		float t = (float)i / 7.0f;
		float skull = rg_clamp01((t - 0.14f) / 0.86f);
		rg_vec3 start = rg_v3(neck.x, neck.y, neck.z);
		float start_radius = neck_radius * 1.02f;
		/* The snout runs out low rather than curling up: a skull whose tip
		 * rises leaves the jaw hanging under it as a plank, and the mouth line
		 * never closes. */
		rg_vec3 centre = rg_v3(head.x,
				      head.y + radius * 0.10f * sinf(skull * RG_PI) -
					      radius * 0.30f * skull,
				      head.z - length * skull + radius * 0.9f);

		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = rg_v3_lerp(start, centre, rg_clamp01(t / 0.14f));
		sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
		sections[i].up = rg_v3(0.0f, 1.0f, 0.0f);
		sections[i].rx = rg_lerp_f(start_radius, radius * profile[i], rg_clamp01(t / 0.14f));
		sections[i].ry = radius * profile[i] * 0.86f;
		if (genome->species == RG_ALIEN_SPECIES_TITAN) {
			sections[i].plate = 0.10f;
			sections[i].lobes = 4.0f;
			sections[i].lobe_phase = 0.7f;
		}
		sections[i].skin = skin;
		sections[i].u_base = 0.26f;
		sections[i].v = t * 0.2f;
	}
	if (!builder->eyes_only) {
		emit_tube(builder, sections, 8, true, true);
	}

	{
		rg_vec3 jaw = rest[skeleton->jaw_joint];
		float jaw_radius = skeleton->joints[skeleton->jaw_joint].radius;
		mesh_section jaw_sections[4];

		/* The lower jaw spans most of the snout and starts back inside the
		 * skull: a narrow cone under the chin reads as an open mouth with no
		 * hinge, and its rear cap leaves a seam across the throat. It follows
		 * the skull's own underside rather than a fixed drop — a lower jaw that
		 * hangs on its own line reads as a plank bolted under the snout, and one
		 * that lies flush reads as no mouth at all. */
		for (uint32_t i = 0; i < 4; i++) {
			float t = (float)i / 3.0f;
			float z = rg_lerp_f(head.z - radius * 0.10f, head.z - length * 0.72f, t);
			float underside = head.y;
			uint32_t nearest = 0u;

			for (uint32_t k = 0; k < 8u; k++) {
				if (k == 0u ||
				    fabsf(sections[k].centre.z - z) <
					    fabsf(sections[nearest].centre.z - z)) {
					nearest = k;
				}
			}
			underside = sections[nearest].centre.y - sections[nearest].ry * 0.62f;

			memset(&jaw_sections[i], 0, sizeof(jaw_sections[i]));
			jaw_sections[i].centre = rg_v3(jaw.x, underside - radius * 0.04f, z);
			jaw_sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
			jaw_sections[i].up = rg_v3(0.0f, 1.0f, 0.0f);
			jaw_sections[i].rx = rg_lerp_f(jaw_radius * 1.90f, jaw_radius * 0.62f, t);
			jaw_sections[i].ry = rg_lerp_f(jaw_radius * 0.62f, jaw_radius * 0.24f, t);
			jaw_sections[i].skin = skin_one(skeleton->jaw_joint);
			jaw_sections[i].u_base = 0.30f;
			jaw_sections[i].v = t * 0.1f;
		}
		if (!builder->eyes_only) {
			emit_tube(builder, jaw_sections, 4, true, true);
		}
	}

	if (!builder->skip_eyes) {
		emit_eyes(builder, genome, skeleton, &sections[5]);
	}
}

/* Body loft through the spine chain, plated for the armoured species. */
static void emit_body(mesh_builder *builder, const rg_alien_genome *genome,
		      const rg_alien_skeleton *skeleton, const rg_vec3 *rest, uint32_t samples)
{
	uint8_t chain[8];
	rg_vec3 points[8];
	mesh_section sections[24];
	uint32_t chain_length = 0;
	uint32_t count = samples < 24 ? samples : 24;
	float total = 0.0f;
	float plate = 0.0f;

	chain[chain_length++] = skeleton->root_joint;
	for (uint32_t i = 1; i <= skeleton->spine_count; i++) {
		chain[chain_length++] = (uint8_t)(skeleton->root_joint + i);
	}
	chain[chain_length++] = skeleton->head_joint;

	if (genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL ||
	    genome->species == RG_ALIEN_SPECIES_TITAN) {
		plate = 0.16f;
	}
	for (uint32_t i = 0; i < chain_length; i++) {
		points[i] = rest[chain[i]];
		if (i > 0) {
			total += rg_v3_distance(points[i], points[i - 1]);
		}
	}

	for (uint32_t i = 0; i < count; i++) {
		float t = count == 1 ? 0.0f : (float)i / (float)(count - 1u);
		float along = t * (float)(chain_length - 1u);
		uint32_t segment = (uint32_t)along;
		float local = along - (float)segment;
		uint32_t next = segment + 1u < chain_length ? segment + 1u : segment;
		float radius_profile =
			0.40f + 0.55f * sinf(rg_clamp01(t * 0.80f + 0.10f) * RG_PI);
		/* Shoulders and haunches: a swell at each end of the trunk, a waist
		 * between them, which is what makes a body read as an animal. */
		radius_profile += 0.22f * expf(-powf((t - 0.20f) * 6.0f, 2.0f));
		radius_profile += 0.16f * expf(-powf((t - 0.72f) * 7.0f, 2.0f));

		if (genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER) {
			radius_profile = 0.58f + 0.42f * sinf(rg_clamp01(t) * RG_PI * 0.85f + 0.2f);
		}
		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = rg_v3_lerp(points[segment], points[next], local);
		sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
		sections[i].up = rg_v3(0.0f, 1.0f, 0.0f);
		sections[i].rx = skeleton->body_radius * radius_profile;
		sections[i].ry = sections[i].rx *
				 (genome->locomotion == RG_ALIEN_LOCOMOTION_CRAWL   ? 0.58f
				  : genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER ? 0.92f
									      : 1.06f);
		sections[i].plate = plate;
		sections[i].lobes = 5.0f;
		sections[i].lobe_phase = (float)i * 0.9f;
		sections[i].skin = skin_blend(chain[segment], chain[next], local);
		sections[i].u_base = 0.0f;
		/* One UV unit must cover the same distance around the trunk as along
		 * it, or the hide's cells stretch into ribbons. */
		sections[i].u_scale = 0.35f * RG_TAU * 0.5f * (sections[i].rx + sections[i].ry);
		sections[i].v = t * total * 0.35f;
	}
	emit_tube(builder, sections, count, true, true);
}

/* One limb: upper, lower, foot as a tapered tube with a claw. */
static void emit_limb(mesh_builder *builder, const rg_alien_genome *genome,
		      const rg_alien_skeleton *skeleton, const rg_alien_limb *limb,
		      const rg_vec3 *rest)
{
	rg_vec3 path[3] = { rest[limb->upper], rest[limb->lower], rest[limb->tip] };
	mesh_section sections[12];
	uint32_t count = builder->ring > 20 ? 11u : (builder->ring > 9 ? 6u : 4u);
	float radius = skeleton->joints[limb->upper].radius;

	if (count > 12u) {
		count = 12u;
	}

	for (uint32_t i = 0; i < count; i++) {
		float t = (float)i / (float)(count - 1u);
		float along = t * 2.0f;
		uint32_t segment = along >= 2.0f ? 1u : (uint32_t)along;
		float local = rg_clamp01(along - (float)segment);
		uint16_t near_joint = (uint16_t)(segment == 0 ? limb->upper : limb->lower);
		uint16_t far_joint = (uint16_t)(segment == 0 ? limb->lower : limb->tip);
		float bulge = local > 0.42f && local < 0.58f ? 1.34f : 1.0f;

		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = rg_v3_lerp(path[segment], path[segment + 1u], local);
		sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
		sections[i].up = rg_v3(0.0f, 0.0f, 1.0f);
		sections[i].rx = radius * rg_lerp_f(1.25f, 0.40f, powf(t, 0.8f)) * bulge;
		sections[i].ry = sections[i].rx;
		sections[i].skin = skin_blend(near_joint, far_joint, local);
		sections[i].u_base = 0.55f;
		sections[i].v = t * 0.25f;
	}
	emit_tube(builder, sections, count, true, true);

	/* A foot: a flattened pad at the end of the limb with toes fanning forward,
	 * so a leg does not end in a bare nub. Walkers get toes, the rest a claw. */
	{
		rg_vec3 down = rg_v3(0.0f, -1.0f, 0.0f);
		rg_vec3 along = rg_v3_sub(path[2], path[1]);
		rg_vec3 toe_dir;
		float pad = radius * 0.62f;

		if (rg_v3_length_sq(along) < 1e-6f) {
			along = rg_v3(0.0f, 0.0f, 1.0f);
		}
		toe_dir = rg_v3_normalize(along);
		emit_sphere(builder, rg_v3_add(path[2], rg_v3_scale(down, pad * 0.15f)),
			    pad, skin_one(limb->tip), 0.55f);
		if (genome->locomotion == RG_ALIEN_LOCOMOTION_WALK) {
			for (uint32_t toe = 0; toe < 3; toe++) {
				float spread = ((float)toe - 1.0f) * 0.45f;
				rg_vec3 dir = rg_v3_normalize(rg_v3_add(toe_dir,
									rg_v3(spread, -0.45f, 0.0f)));

				emit_cone(builder, rg_v3_add(path[2], rg_v3_scale(down, pad * 0.2f)),
					  dir, radius * 0.20f, radius * 1.15f,
					  skin_one(limb->tip), 0.55f);
			}
		} else {
			rg_vec3 claw = rg_v3_normalize(rg_v3_add(toe_dir, rg_v3(0.0f, -0.5f, 0.0f)));

			emit_cone(builder, rg_v3_add(path[2], rg_v3_scale(down, pad * 0.2f)), claw,
				  radius * 0.40f, radius * 1.5f, skin_one(limb->tip), 0.55f);
		}
	}
}

/* Dorsal spines: rows of horns from the spine joints, leaning back. */
static void emit_spines(mesh_builder *builder, const rg_alien_genome *genome,
			const rg_alien_skeleton *skeleton, const rg_vec3 *rest)
{
	float radius = skeleton->body_radius;

	for (uint32_t i = 0; i < genome->spines; i++) {
		float t = (float)(i + 1) / (float)(genome->spines + 1u);
		uint32_t spine_index =
			1u + (uint32_t)(t * (float)(skeleton->spine_count - 1u));
		uint32_t joint = skeleton->root_joint + spine_index;
		rg_vec3 centre = rest[joint];
		float height = radius * rg_lerp_f(1.5f, 0.7f, t);

		/* Base sunk into the hull so the cone grows out of the back rather than
		 * sitting on it like a hat. */
		centre = rg_v3_add(centre, rg_v3(0.0f, radius * 0.42f, 0.0f));
		emit_cone(builder, centre, rg_v3(0.0f, 0.86f, 0.50f), radius * 0.34f,
			  height * 0.95f, skin_one((uint16_t)joint), 0.6f);
	}
}

/* Wing: a membrane between the leading edge and a trailing edge, built as a thin
 * two-layer shell so it is lit from both sides. */
static void emit_wing(mesh_builder *builder, const rg_alien_skeleton *skeleton,
		      const rg_alien_limb *wing, const rg_vec3 *rest, uint32_t columns)
{
	rg_vec3 leading[3] = { rest[wing->upper], rest[wing->lower], rest[wing->tip] };
	uint16_t joints[3] = { wing->upper, wing->lower, wing->tip };
	float chord = skeleton->body_radius * 2.4f;
	float thickness = skeleton->body_radius * 0.06f;
	uint32_t rows = 4;
	rg_vec3 back = rg_v3(0.0f, -0.28f, 0.96f);

	if (columns < 2) {
		columns = 2;
	}

	for (uint32_t layer = 0; layer < 2; layer++) {
		float offset = layer == 0 ? thickness : -thickness;
		uint32_t previous_row = 0;

		for (uint32_t row = 0; row < rows; row++) {
			float span = (float)row / (float)(rows - 1u);
			rg_vec3 leading_point;
			uint16_t near_joint;
			uint16_t far_joint;
			float blend;
			uint32_t first = 0;

			/* Leading edge: upper->lower for the inner half, lower->tip for the
			 * outer half, so the chord follows the wing bones. */
			if (span <= 0.5f) {
				float t = span * 2.0f;
				leading_point = rg_v3_lerp(leading[0], leading[1], t);
				near_joint = joints[0];
				far_joint = joints[1];
				blend = t;
			} else {
				float t = (span - 0.5f) * 2.0f;
				leading_point = rg_v3_lerp(leading[1], leading[2], t);
				near_joint = joints[1];
				far_joint = joints[2];
				blend = t;
			}
			{
				rg_alien_skin skin = skin_blend(near_joint, far_joint, blend);
				float chord_profile =
					chord * (0.35f + 0.65f * sinf(span * RG_PI * 0.85f + 0.25f));

				for (uint32_t column = 0; column <= columns; column++) {
					float u = (float)column / (float)columns;
					rg_vec3 trailing =
						rg_v3_scale(rg_v3_normalize(back), chord_profile * u);
					rg_vec3 point = rg_v3_add(leading_point, trailing);
					uint32_t index;

					point = rg_v3_add(point, rg_v3(0.0f, offset, offset * 0.4f));
					index = builder_vertex(
						builder, point,
						rg_v2(u * 0.22f,
						      0.90f + span * 0.02f + (layer ? 0.005f : 0.0f)),
						skin);
					if (column == 0) {
						first = index;
					}
				}
			}
			if (row > 0) {
				for (uint32_t column = 0; column < columns; column++) {
					uint32_t a = previous_row + column;
					uint32_t b = previous_row + column + 1u;
					uint32_t c = first + column + 1u;
					uint32_t d = first + column;

					if (layer == 0) {
						builder_triangle(builder, a, b, c);
						builder_triangle(builder, a, c, d);
					} else {
						builder_triangle(builder, a, c, b);
						builder_triangle(builder, a, d, c);
					}
				}
			}
			previous_row = first;
		}
	}
}

/* Tail loft through the tail chain. */
static void emit_tail(mesh_builder *builder, const rg_alien_skeleton *skeleton,
		      const rg_vec3 *rest)
{
	mesh_section sections[8];
	uint32_t count;
	rg_vec3 previous;
	float previous_radius;

	if (skeleton->tail_count == 0) {
		return;
	}
	/* Start the tail at the body's own rear so the two lofts meet: anchoring it
	 * half a body-length behind the hip leaves a visible gap and a stray cap. */
	previous = rest[skeleton->root_joint];
	previous_radius = skeleton->joints[skeleton->root_joint].radius;
	count = skeleton->tail_count + 2u;
	if (count > 8) {
		count = 8;
	}
	for (uint32_t i = 0; i < count; i++) {
		rg_vec3 centre;
		float radius;
		uint16_t joint;

		if (i + 1u >= count) {
			joint = (uint16_t)(skeleton->tail_first + skeleton->tail_count - 1u);
			centre = rest[joint];
			radius = skeleton->joints[joint].radius * 0.7f;
		} else if (i == 0) {
			joint = skeleton->root_joint;
			centre = previous;
			radius = previous_radius * 0.92f;
		} else {
			uint32_t step = i - 1u;

			step = step * skeleton->tail_count / (count - 2u);
			joint = (uint16_t)(skeleton->tail_first + step);
			centre = rest[joint];
			radius = skeleton->joints[joint].radius;
		}
		memset(&sections[i], 0, sizeof(sections[i]));
		sections[i].centre = centre;
		sections[i].side = rg_v3(1.0f, 0.0f, 0.0f);
		sections[i].up = rg_v3(0.0f, 1.0f, 0.0f);
		sections[i].rx = radius;
		sections[i].ry = radius * 0.85f;
		sections[i].skin = skin_one(joint);
		sections[i].u_base = 0.42f;
		sections[i].v = (float)i / (float)count * 0.2f;
	}
	emit_tube(builder, sections, count, true, true);
}

static void build_parts(mesh_builder *builder, const rg_alien_genome *genome,
			const rg_alien_skeleton *skeleton, const rg_vec3 *rest, uint32_t samples,
			uint32_t columns)
{
	if (builder->eyes_only) {
		emit_head(builder, genome, skeleton, rest);
		return;
	}

	emit_body(builder, genome, skeleton, rest, samples);
	emit_head(builder, genome, skeleton, rest);
	for (uint32_t i = 0; i < skeleton->limb_count; i++) {
		const rg_alien_limb *limb = &skeleton->limbs[i];

		if (skeleton->wing_limb[0] == i || skeleton->wing_limb[1] == i) {
			emit_wing(builder, skeleton, limb, rest, columns);
		} else {
			emit_limb(builder, genome, skeleton, limb, rest);
		}
	}
	emit_spines(builder, genome, skeleton, rest);
	emit_tail(builder, skeleton, rest);
}

/* Face normals and UV-gradient tangents, accumulated straight into the vertex
 * array, then normalised. */
static void finish_vertices(rg_alien_mesh *mesh)
{
	rg_vec3 *bitangents = mesh->scratch_bitangents;

	for (uint32_t i = 0; i + 2u < mesh->index_count; i += 3u) {
		uint32_t ia = mesh->indices[i];
		uint32_t ib = mesh->indices[i + 1u];
		uint32_t ic = mesh->indices[i + 2u];
		rg_vec3 pa = mesh->vertices[ia].position;
		rg_vec3 pb = mesh->vertices[ib].position;
		rg_vec3 pc = mesh->vertices[ic].position;
		rg_vec3 edge1 = rg_v3_sub(pb, pa);
		rg_vec3 edge2 = rg_v3_sub(pc, pa);
		rg_vec3 face = rg_v3_cross(edge1, edge2);
		rg_vec3 bitangent = rg_v3(0.0f, 0.0f, 0.0f);
		rg_vec2 duv1 = rg_v2_sub(mesh->vertices[ib].uv, mesh->vertices[ia].uv);
		rg_vec2 duv2 = rg_v2_sub(mesh->vertices[ic].uv, mesh->vertices[ia].uv);
		float determinant = duv1.x * duv2.y - duv1.y * duv2.x;
		rg_vec3 tangent = rg_v3(0.0f, 0.0f, 0.0f);

		if (fabsf(determinant) > 1e-8f) {
			float r = 1.0f / determinant;

			tangent = rg_v3_scale(
				rg_v3_sub(rg_v3_scale(edge1, duv2.y), rg_v3_scale(edge2, duv1.y)),
				r);
			bitangent = rg_v3_scale(
				rg_v3_sub(rg_v3_scale(edge2, duv1.x), rg_v3_scale(edge1, duv2.x)),
				r);
		}
		mesh->vertices[ia].normal = rg_v3_add(mesh->vertices[ia].normal, face);
		mesh->vertices[ib].normal = rg_v3_add(mesh->vertices[ib].normal, face);
		mesh->vertices[ic].normal = rg_v3_add(mesh->vertices[ic].normal, face);
		mesh->vertices[ia].tangent.x += tangent.x;
		mesh->vertices[ia].tangent.y += tangent.y;
		mesh->vertices[ia].tangent.z += tangent.z;
		mesh->vertices[ib].tangent.x += tangent.x;
		mesh->vertices[ib].tangent.y += tangent.y;
		mesh->vertices[ib].tangent.z += tangent.z;
		mesh->vertices[ic].tangent.x += tangent.x;
		mesh->vertices[ic].tangent.y += tangent.y;
		mesh->vertices[ic].tangent.z += tangent.z;
		bitangents[ia] = rg_v3_add(bitangents[ia], bitangent);
		bitangents[ib] = rg_v3_add(bitangents[ib], bitangent);
		bitangents[ic] = rg_v3_add(bitangents[ic], bitangent);
	}

	for (uint32_t i = 0; i < mesh->vertex_count; i++) {
		rg_vec3 normal = mesh->vertices[i].normal;
		rg_vec3 tangent = rg_v4_xyz(mesh->vertices[i].tangent);
		rg_vec3 side;
		rg_vec3 up;
		float handedness;

		if (rg_v3_length_sq(normal) < 1e-12f) {
			normal = rg_v3(0.0f, 1.0f, 0.0f);
		}
		normal = rg_v3_normalize(normal);
		if (rg_v3_length_sq(tangent) < 1e-12f) {
			tangent = rg_v3_orthogonal(normal);
		}
		tangent = rg_v3_normalize(
			rg_v3_sub(tangent, rg_v3_scale(normal, rg_v3_dot(tangent, normal))));
		side = rg_v3_normalize(rg_v3_cross(normal, tangent));
		up = rg_v3_cross(tangent, side);
		/* The sign comes from the UV gradient, which is what mirrored islands
		 * change: the tangent frame alone cannot tell you. */
		handedness = rg_v3_dot(side, bitangents[i]) < 0.0f ? -1.0f : 1.0f;
		(void)up;
		mesh->vertices[i].normal = normal;
		mesh->vertices[i].tangent = rg_v4(tangent.x, tangent.y, tangent.z, handedness);
	}
}

static bool mesh_build(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
		       bool eyes_only, bool skip_eyes, rg_alien_mesh *out)
{
	rg_alien_skeleton skeleton;
	mesh_builder builder;
	rg_vec3 rest[RG_ALIEN_MAX_JOINTS];
	uint32_t samples;
	uint32_t columns;

	if (!arena || !genome || !out) {
		return false;
	}
	if (lod > 2) {
		lod = 2;
	}
	memset(out, 0, sizeof(*out));
	rg_alien_skeleton_build(genome, &skeleton);
	rest_positions(&skeleton, rest);

	memset(&builder, 0, sizeof(builder));
	builder.eyes_only = eyes_only;
	builder.skip_eyes = skip_eyes;
	builder.ring = eyes_only ? 12u : (lod == 0 ? 28u : (lod == 1 ? 12u : 6u));
	samples = lod == 0 ? (uint32_t)skeleton.spine_count * 6u + 5u : (lod == 1 ? 7u : 4u);
	if (samples > 24) {
		samples = 24;
	}
	columns = lod == 0 ? 8u : 3u;

	/* Pass one: count. */
	build_parts(&builder, genome, &skeleton, rest, samples, columns);
	if (builder.vertex_count == 0 || builder.index_count < 3) {
		return false;
	}

	out->vertices = rg_arena_alloc_zero(arena, (size_t)builder.vertex_count *
							   sizeof(rg_alien_vertex),
					    RG_ARENA_DEFAULT_ALIGN);
	out->skin = rg_arena_alloc_zero(arena,
					(size_t)builder.vertex_count * sizeof(rg_alien_skin),
					RG_ARENA_DEFAULT_ALIGN);
	out->indices = rg_arena_alloc_zero(arena,
					   (size_t)builder.index_count * sizeof(uint32_t),
					   RG_ARENA_DEFAULT_ALIGN);
	if (!out->vertices || !out->skin || !out->indices) {
		memset(out, 0, sizeof(*out));
		return false;
	}

	/* Pass two: fill. */
	builder.vertices = out->vertices;
	builder.skins = out->skin;
	builder.indices = out->indices;
	builder.vertex_count = 0;
	builder.index_count = 0;
	build_parts(&builder, genome, &skeleton, rest, samples, columns);

	out->vertex_count = builder.vertex_count;
	out->index_count = builder.index_count;
	out->lod = lod;
	out->species = genome->species;
	out->variant = genome->variant;
	out->scratch_bitangents = rg_arena_alloc_zero(
		arena, (size_t)out->vertex_count * sizeof(rg_vec3), RG_ARENA_DEFAULT_ALIGN);
	if (!out->scratch_bitangents) {
		memset(out, 0, sizeof(*out));
		return false;
	}
	finish_vertices(out);

	out->bounds_min = rg_v3(1e30f, 1e30f, 1e30f);
	out->bounds_max = rg_v3(-1e30f, -1e30f, -1e30f);
	for (uint32_t i = 0; i < out->vertex_count; i++) {
		out->bounds_min = rg_v3_min(out->bounds_min, out->vertices[i].position);
		out->bounds_max = rg_v3_max(out->bounds_max, out->vertices[i].position);
	}
	return true;
}

bool rg_alien_mesh_build(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			 rg_alien_mesh *out)
{
	return mesh_build(arena, genome, lod, false, false, out);
}

/* The eyes as their own mesh, so they can be drawn with a lens material while the
 * rest of the head keeps the hide. Weighted to the head joint alone, so they
 * follow the skull without a second skeleton. */
bool rg_alien_mesh_build_eyes(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			      rg_alien_mesh *out)
{
	return mesh_build(arena, genome, lod, true, false, out);
}

/* The body without its eyes, for a renderer that draws them separately with a
 * lens material. */
bool rg_alien_mesh_build_body(rg_arena *arena, const rg_alien_genome *genome, uint32_t lod,
			      rg_alien_mesh *out)
{
	return mesh_build(arena, genome, lod, false, true, out);
}

void rg_alien_surface_from_genome(const rg_alien_genome *genome, rg_alien_surface *out)
{
	const rg_alien_species_def *def = rg_alien_species_info(genome->species);

	memset(out, 0, sizeof(*out));
	out->skin_albedo = genome->skin_albedo;
	out->shell_albedo = genome->shell_albedo;
	out->accent = genome->accent;
	out->roughness = genome->roughness;
	out->metallic = genome->locomotion == RG_ALIEN_LOCOMOTION_SLITHER ? 0.25f : 0.05f;
	out->glow = def->aggression_min > 0.4f ? 0.6f + genome->aggression * 0.4f : 0.25f;
	out->pattern_scale = genome->pattern_scale;
	out->pattern_seed = rg_hash_u32(genome->seed ^ (genome->species << 8));
}
