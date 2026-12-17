/* Species archetypes and the genome that individualises them.
 *
 * Every number a creature has comes from here, through one deterministic stream
 * seeded by (species, individual seed). The meshes are shared per morph variant,
 * so the genome is also what makes a pack of eight swarmers read as eight
 * different animals without eight meshes: scale, proportions, limb count and
 * palette all vary continuously, and the variant only decides the silhouette. */

#include <string.h>

#include "rg_alien.h"

/* A SplitMix64 stream. Local, tiny, and identical on every thread. */
typedef struct {
	uint64_t state;
} gene_stream;

static void stream_seed(gene_stream *stream, uint32_t species, uint32_t seed)
{
	stream->state = rg_hash_u64(((uint64_t)species << 40) ^ ((uint64_t)seed * 0x9E3779B97F4A7C15ull));
}

static uint32_t stream_u32(gene_stream *stream)
{
	stream->state += 0x9E3779B97F4A7C15ull;
	uint64_t z = stream->state;
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	z = z ^ (z >> 31);
	return (uint32_t)(z >> 32);
}

static float stream_unit(gene_stream *stream)
{
	return (float)(stream_u32(stream) >> 8) * (1.0f / 16777216.0f);
}

static float stream_range(gene_stream *stream, float lo, float hi)
{
	return lo + (hi - lo) * stream_unit(stream);
}

static uint32_t stream_range_u32(gene_stream *stream, uint32_t lo, uint32_t hi)
{
	if (hi <= lo) {
		return lo;
	}
	return lo + stream_u32(stream) % (hi - lo + 1u);
}

static float stream_signed(gene_stream *stream, float magnitude)
{
	return (stream_unit(stream) * 2.0f - 1.0f) * magnitude;
}

static rg_vec3 mix_colour(rg_vec3 a, rg_vec3 b, float t)
{
	return rg_v3_lerp(a, b, rg_clamp01(t));
}

/* Slight hue rotation so no two species' palettes collapse into each other. */
static rg_vec3 tint(rg_vec3 colour, float amount)
{
	rg_vec3 shifted = rg_v3(colour.z, colour.x, colour.y);
	return rg_v3_lerp(colour, shifted, rg_clamp_f(amount, -0.35f, 0.35f));
}

static const rg_alien_species_def g_species[RG_ALIEN_SPECIES_COUNT] = {
	{
		.name = "stalker",
		.locomotion = RG_ALIEN_LOCOMOTION_WALK,
		.scale_min = 0.86f, .scale_max = 1.18f,
		.body_length_min = 1.10f, .body_length_max = 1.55f,
		.body_radius_min = 0.34f, .body_radius_max = 0.48f,
		.limb_length_min = 1.05f, .limb_length_max = 1.45f,
		.hip_height_min = 1.00f, .hip_height_max = 1.40f,
		.limbs_min = 2, .limbs_max = 4,
		.segments_min = 2, .segments_max = 3,
		.tail_min = 1, .tail_max = 2,
		.eyes_min = 2, .eyes_max = 4,
		.spines_min = 2, .spines_max = 6,
		.mass_min = 180.0f, .mass_max = 320.0f,
		.aggression_min = 0.62f, .aggression_max = 0.95f,
		.sensory_min = 1.0f, .sensory_max = 1.25f,
		.speed_min = 7.0f, .speed_max = 10.5f,
		.health_min = 150.0f, .health_max = 220.0f,
		.damage_min = 22.0f, .damage_max = 34.0f,
		.reach_min = 2.3f, .reach_max = 3.0f,
		.pitch_min = 74.0f, .pitch_max = 108.0f,
		.skin_dark = { 0.13f, 0.10f, 0.11f }, .skin_light = { 0.42f, 0.36f, 0.33f },
		.shell_dark = { 0.08f, 0.09f, 0.10f }, .shell_light = { 0.28f, 0.31f, 0.34f },
		.accent_dark = { 0.35f, 0.04f, 0.03f }, .accent_light = { 0.95f, 0.42f, 0.12f },
		.roughness_min = 0.42f, .roughness_max = 0.62f,
		.pattern_min = 3.5f, .pattern_max = 8.0f,
		.approach_radius = 9.0f, .sense_radius = 34.0f, .flee_health = 0.18f,
		.attack_cooldown = 2.4f, .windup_seconds = 0.55f, .recovery_seconds = 0.75f,
		.migration_weight = 0.05f,
		.posture = 0.95f,
	},
	{
		.name = "swarmer",
		.locomotion = RG_ALIEN_LOCOMOTION_WALK,
		.scale_min = 0.72f, .scale_max = 0.98f,
		.body_length_min = 0.42f, .body_length_max = 0.62f,
		.body_radius_min = 0.15f, .body_radius_max = 0.22f,
		.limb_length_min = 0.42f, .limb_length_max = 0.60f,
		.hip_height_min = 0.34f, .hip_height_max = 0.50f,
		.limbs_min = 6, .limbs_max = 6,
		.segments_min = 2, .segments_max = 3,
		.tail_min = 0, .tail_max = 1,
		.eyes_min = 3, .eyes_max = 6,
		.spines_min = 0, .spines_max = 3,
		.mass_min = 24.0f, .mass_max = 44.0f,
		.aggression_min = 0.55f, .aggression_max = 0.85f,
		.sensory_min = 1.0f, .sensory_max = 1.15f,
		.speed_min = 8.5f, .speed_max = 12.5f,
		.health_min = 34.0f, .health_max = 58.0f,
		.damage_min = 6.0f, .damage_max = 11.0f,
		.reach_min = 0.9f, .reach_max = 1.3f,
		.pitch_min = 330.0f, .pitch_max = 470.0f,
		.skin_dark = { 0.16f, 0.20f, 0.10f }, .skin_light = { 0.48f, 0.55f, 0.24f },
		.shell_dark = { 0.10f, 0.13f, 0.07f }, .shell_light = { 0.30f, 0.36f, 0.16f },
		.accent_dark = { 0.55f, 0.55f, 0.05f }, .accent_light = { 0.95f, 0.90f, 0.25f },
		.roughness_min = 0.52f, .roughness_max = 0.72f,
		.pattern_min = 5.0f, .pattern_max = 12.0f,
		.approach_radius = 4.0f, .sense_radius = 20.0f, .flee_health = 0.30f,
		.attack_cooldown = 1.2f, .windup_seconds = 0.28f, .recovery_seconds = 0.40f,
		.migration_weight = 0.35f,
		.posture = 0.22f,
	},
	{
		.name = "burrower",
		.locomotion = RG_ALIEN_LOCOMOTION_CRAWL,
		.scale_min = 0.9f, .scale_max = 1.2f,
		.body_length_min = 1.0f, .body_length_max = 1.4f,
		.body_radius_min = 0.34f, .body_radius_max = 0.48f,
		.limb_length_min = 0.30f, .limb_length_max = 0.46f,
		.hip_height_min = 0.28f, .hip_height_max = 0.40f,
		.limbs_min = 6, .limbs_max = 6,
		.segments_min = 3, .segments_max = 4,
		.tail_min = 1, .tail_max = 2,
		.eyes_min = 1, .eyes_max = 2,
		.spines_min = 3, .spines_max = 7,
		.mass_min = 210.0f, .mass_max = 360.0f,
		.aggression_min = 0.40f, .aggression_max = 0.70f,
		.sensory_min = 0.9f, .sensory_max = 1.1f,
		.speed_min = 2.4f, .speed_max = 3.8f,
		.health_min = 240.0f, .health_max = 360.0f,
		.damage_min = 14.0f, .damage_max = 22.0f,
		.reach_min = 1.2f, .reach_max = 1.7f,
		.pitch_min = 120.0f, .pitch_max = 190.0f,
		.skin_dark = { 0.20f, 0.14f, 0.10f }, .skin_light = { 0.55f, 0.42f, 0.30f },
		.shell_dark = { 0.14f, 0.12f, 0.11f }, .shell_light = { 0.44f, 0.40f, 0.35f },
		.accent_dark = { 0.30f, 0.12f, 0.02f }, .accent_light = { 0.85f, 0.55f, 0.10f },
		.roughness_min = 0.62f, .roughness_max = 0.85f,
		.pattern_min = 2.0f, .pattern_max = 5.0f,
		.approach_radius = 3.0f, .sense_radius = 16.0f, .flee_health = 0.12f,
		.attack_cooldown = 1.8f, .windup_seconds = 0.45f, .recovery_seconds = 0.60f,
		.migration_weight = 0.0f,
		.posture = 0.02f,
	},
	{
		.name = "serpent",
		.locomotion = RG_ALIEN_LOCOMOTION_SLITHER,
		.scale_min = 0.85f, .scale_max = 1.15f,
		.body_length_min = 3.2f, .body_length_max = 4.4f,
		.body_radius_min = 0.26f, .body_radius_max = 0.38f,
		.limb_length_min = 0.0f, .limb_length_max = 0.0f,
		.hip_height_min = 0.30f, .hip_height_max = 0.40f,
		.limbs_min = 0, .limbs_max = 0,
		.segments_min = 4, .segments_max = 4,
		.tail_min = 3, .tail_max = 3,
		.eyes_min = 2, .eyes_max = 4,
		.spines_min = 1, .spines_max = 4,
		.mass_min = 120.0f, .mass_max = 210.0f,
		.aggression_min = 0.60f, .aggression_max = 0.90f,
		.sensory_min = 1.05f, .sensory_max = 1.25f,
		.speed_min = 8.0f, .speed_max = 11.5f,
		.health_min = 90.0f, .health_max = 150.0f,
		.damage_min = 16.0f, .damage_max = 26.0f,
		.reach_min = 2.0f, .reach_max = 2.8f,
		.pitch_min = 200.0f, .pitch_max = 320.0f,
		.skin_dark = { 0.10f, 0.14f, 0.18f }, .skin_light = { 0.34f, 0.48f, 0.55f },
		.shell_dark = { 0.07f, 0.10f, 0.13f }, .shell_light = { 0.22f, 0.32f, 0.38f },
		.accent_dark = { 0.12f, 0.35f, 0.38f }, .accent_light = { 0.35f, 0.90f, 0.92f },
		.roughness_min = 0.30f, .roughness_max = 0.48f,
		.pattern_min = 4.0f, .pattern_max = 9.0f,
		.approach_radius = 6.5f, .sense_radius = 26.0f, .flee_health = 0.22f,
		.attack_cooldown = 2.0f, .windup_seconds = 0.50f, .recovery_seconds = 0.55f,
		.migration_weight = 0.15f,
		.posture = 0.05f,
	},
	{
		.name = "winged",
		.locomotion = RG_ALIEN_LOCOMOTION_FLY,
		.scale_min = 0.8f, .scale_max = 1.15f,
		.body_length_min = 0.70f, .body_length_max = 1.0f,
		.body_radius_min = 0.18f, .body_radius_max = 0.26f,
		.limb_length_min = 0.22f, .limb_length_max = 0.34f,
		.hip_height_min = 0.55f, .hip_height_max = 0.75f,
		.limbs_min = 2, .limbs_max = 4,
		.segments_min = 1, .segments_max = 2,
		.tail_min = 2, .tail_max = 3,
		.eyes_min = 2, .eyes_max = 4,
		.spines_min = 0, .spines_max = 2,
		.mass_min = 18.0f, .mass_max = 32.0f,
		.aggression_min = 0.55f, .aggression_max = 0.85f,
		.sensory_min = 1.1f, .sensory_max = 1.35f,
		.speed_min = 11.0f, .speed_max = 16.0f,
		.health_min = 40.0f, .health_max = 70.0f,
		.damage_min = 8.0f, .damage_max = 15.0f,
		.reach_min = 1.2f, .reach_max = 1.8f,
		.pitch_min = 640.0f, .pitch_max = 990.0f,
		.skin_dark = { 0.16f, 0.10f, 0.20f }, .skin_light = { 0.46f, 0.32f, 0.55f },
		.shell_dark = { 0.11f, 0.07f, 0.15f }, .shell_light = { 0.30f, 0.20f, 0.38f },
		.accent_dark = { 0.45f, 0.10f, 0.55f }, .accent_light = { 0.90f, 0.45f, 0.98f },
		.roughness_min = 0.35f, .roughness_max = 0.55f,
		.pattern_min = 6.0f, .pattern_max = 14.0f,
		.approach_radius = 11.0f, .sense_radius = 38.0f, .flee_health = 0.35f,
		.attack_cooldown = 3.0f, .windup_seconds = 0.60f, .recovery_seconds = 0.90f,
		.migration_weight = 0.25f,
		.posture = 0.35f,
	},
	{
		.name = "grazer",
		.locomotion = RG_ALIEN_LOCOMOTION_WALK,
		.scale_min = 0.9f, .scale_max = 1.25f,
		.body_length_min = 1.10f, .body_length_max = 1.55f,
		.body_radius_min = 0.38f, .body_radius_max = 0.52f,
		.limb_length_min = 0.70f, .limb_length_max = 1.00f,
		.hip_height_min = 0.85f, .hip_height_max = 1.20f,
		.limbs_min = 4, .limbs_max = 4,
		.segments_min = 2, .segments_max = 3,
		.tail_min = 1, .tail_max = 2,
		.eyes_min = 2, .eyes_max = 4,
		.spines_min = 0, .spines_max = 2,
		.mass_min = 260.0f, .mass_max = 420.0f,
		.aggression_min = 0.00f, .aggression_max = 0.05f,
		.sensory_min = 0.9f, .sensory_max = 1.15f,
		.speed_min = 6.0f, .speed_max = 9.0f,
		.health_min = 60.0f, .health_max = 100.0f,
		.damage_min = 0.0f, .damage_max = 0.0f,
		.reach_min = 0.0f, .reach_max = 0.0f,
		.pitch_min = 190.0f, .pitch_max = 270.0f,
		.skin_dark = { 0.26f, 0.24f, 0.16f }, .skin_light = { 0.66f, 0.60f, 0.40f },
		.shell_dark = { 0.18f, 0.16f, 0.12f }, .shell_light = { 0.50f, 0.46f, 0.34f },
		.accent_dark = { 0.25f, 0.30f, 0.10f }, .accent_light = { 0.70f, 0.80f, 0.30f },
		.roughness_min = 0.55f, .roughness_max = 0.78f,
		.pattern_min = 1.5f, .pattern_max = 4.0f,
		.approach_radius = 6.0f, .sense_radius = 28.0f, .flee_health = 0.95f,
		.attack_cooldown = 0.0f, .windup_seconds = 0.0f, .recovery_seconds = 0.0f,
		.migration_weight = 1.0f,
		.posture = 0.16f,
	},
	{
		.name = "titan",
		.locomotion = RG_ALIEN_LOCOMOTION_WALK,
		.scale_min = 0.9f, .scale_max = 1.15f,
		.body_length_min = 2.6f, .body_length_max = 3.4f,
		.body_radius_min = 0.80f, .body_radius_max = 1.05f,
		.limb_length_min = 1.8f, .limb_length_max = 2.4f,
		.hip_height_min = 1.90f, .hip_height_max = 2.40f,
		.limbs_min = 4, .limbs_max = 4,
		.segments_min = 2, .segments_max = 3,
		.tail_min = 1, .tail_max = 2,
		.eyes_min = 2, .eyes_max = 6,
		.spines_min = 4, .spines_max = 8,
		.mass_min = 1800.0f, .mass_max = 3200.0f,
		.aggression_min = 0.70f, .aggression_max = 1.0f,
		.sensory_min = 0.9f, .sensory_max = 1.1f,
		.speed_min = 3.2f, .speed_max = 5.0f,
		.health_min = 900.0f, .health_max = 1400.0f,
		.damage_min = 55.0f, .damage_max = 85.0f,
		.reach_min = 3.5f, .reach_max = 4.6f,
		.pitch_min = 34.0f, .pitch_max = 62.0f,
		.skin_dark = { 0.12f, 0.10f, 0.09f }, .skin_light = { 0.38f, 0.33f, 0.28f },
		.shell_dark = { 0.09f, 0.08f, 0.08f }, .shell_light = { 0.30f, 0.28f, 0.26f },
		.accent_dark = { 0.40f, 0.10f, 0.02f }, .accent_light = { 0.98f, 0.50f, 0.10f },
		.roughness_min = 0.50f, .roughness_max = 0.72f,
		.pattern_min = 1.0f, .pattern_max = 3.0f,
		.approach_radius = 7.0f, .sense_radius = 30.0f, .flee_health = 0.02f,
		.attack_cooldown = 4.2f, .windup_seconds = 1.0f, .recovery_seconds = 1.3f,
		.migration_weight = 0.0f,
		.posture = 0.20f,
	},
};

const rg_alien_species_def *rg_alien_species_info(uint32_t species)
{
	if (species >= RG_ALIEN_SPECIES_COUNT) {
		return &g_species[0];
	}
	return &g_species[species];
}

const char *rg_alien_species_name(uint32_t species)
{
	return rg_alien_species_info(species)->name;
}

const char *rg_alien_state_name(rg_alien_state state)
{
	switch (state) {
	case RG_ALIEN_STATE_SPAWN: return "spawn";
	case RG_ALIEN_STATE_PATROL: return "patrol";
	case RG_ALIEN_STATE_MIGRATE: return "migrate";
	case RG_ALIEN_STATE_HUNT: return "hunt";
	case RG_ALIEN_STATE_APPROACH: return "approach";
	case RG_ALIEN_STATE_ATTACK: return "attack";
	case RG_ALIEN_STATE_FLEE: return "flee";
	case RG_ALIEN_STATE_STUNNED: return "stunned";
	case RG_ALIEN_STATE_DEAD: return "dead";
	}
	return "unknown";
}

const char *rg_alien_locomotion_name(uint32_t locomotion)
{
	switch (locomotion) {
	case RG_ALIEN_LOCOMOTION_WALK: return "walk";
	case RG_ALIEN_LOCOMOTION_CRAWL: return "crawl";
	case RG_ALIEN_LOCOMOTION_SLITHER: return "slither";
	case RG_ALIEN_LOCOMOTION_FLY: return "fly";
	}
	return "unknown";
}

void rg_alien_genome_make(uint32_t species, uint32_t seed, rg_alien_genome *out)
{
	const rg_alien_species_def *def = rg_alien_species_info(species);
	gene_stream stream;
	memset(out, 0, sizeof(*out));

	if (species >= RG_ALIEN_SPECIES_COUNT) {
		species = 0;
	}
	stream_seed(&stream, species, seed);

	out->seed = seed;
	out->species = (uint8_t)species;
	out->locomotion = def->locomotion;
	out->variant = stream_u32(&stream) % RG_ALIEN_MORPH_VARIANTS;

	out->limbs = (uint8_t)stream_range_u32(&stream, def->limbs_min, def->limbs_max);
	/* Limbs come in pairs; the pair count is what the body plan uses. */
	out->limbs &= (uint8_t)~1u;
	if (out->limbs < def->limbs_min) {
		out->limbs = def->limbs_min;
	}
	out->segments = (uint8_t)stream_range_u32(&stream, def->segments_min, def->segments_max);
	out->tail = (uint8_t)stream_range_u32(&stream, def->tail_min, def->tail_max);
	out->eyes = (uint8_t)stream_range_u32(&stream, def->eyes_min, def->eyes_max);
	out->spines = (uint8_t)stream_range_u32(&stream, def->spines_min, def->spines_max);

	out->scale = stream_range(&stream, def->scale_min, def->scale_max);
	out->body_length = stream_range(&stream, def->body_length_min, def->body_length_max);
	out->body_radius = stream_range(&stream, def->body_radius_min, def->body_radius_max);
	out->limb_length = stream_range(&stream, def->limb_length_min, def->limb_length_max);
	out->mass = stream_range(&stream, def->mass_min, def->mass_max);
	out->aggression = stream_range(&stream, def->aggression_min, def->aggression_max);
	out->sensory = stream_range(&stream, def->sensory_min, def->sensory_max);
	out->speed = stream_range(&stream, def->speed_min, def->speed_max);
	out->health = stream_range(&stream, def->health_min, def->health_max);
	out->damage = stream_range(&stream, def->damage_min, def->damage_max);
	out->reach = stream_range(&stream, def->reach_min, def->reach_max);
	out->pitch = stream_range(&stream, def->pitch_min, def->pitch_max);
	out->roughness = stream_range(&stream, def->roughness_min, def->roughness_max);
	out->pattern_scale = stream_range(&stream, def->pattern_min, def->pattern_max);

	/* Hip height must track the legs, or a short-legged variant stands in the
	 * ground. Legs shorter than the body need less clearance, so scale the
	 * species' rest height with the leg length the individual actually got. */
	{
		float leg_mid = (def->limb_length_min + def->limb_length_max) * 0.5f;
		float hip_mid = (def->hip_height_min + def->hip_height_max) * 0.5f;
		float ratio = leg_mid > 0.001f ? out->limb_length / leg_mid : 1.0f;
		out->hip_height = hip_mid * rg_lerp_f(1.0f, ratio, 0.6f) *
				  stream_range(&stream, 0.94f, 1.06f);
	}

	{
		float skin_t = stream_unit(&stream);
		float shell_t = stream_unit(&stream);
		float accent_t = stream_unit(&stream);
		float tint_amount = stream_signed(&stream, 0.12f);
		out->skin_albedo = tint(mix_colour(def->skin_dark, def->skin_light, skin_t), tint_amount);
		out->shell_albedo =
			tint(mix_colour(def->shell_dark, def->shell_light, shell_t), tint_amount * 0.6f);
		out->accent = tint(mix_colour(def->accent_dark, def->accent_light, accent_t),
				   -tint_amount * 0.5f);
	}

	/* A third of every population leans a little larger and rougher, which is what
	 * makes a herd read as individuals rather than clones. */
	if (stream_unit(&stream) < 0.33f) {
		float bulk = stream_range(&stream, 0.06f, 0.16f);
		out->scale *= 1.0f + bulk;
		out->body_radius *= 1.0f + bulk * 0.8f;
		out->mass *= 1.0f + bulk * 2.0f;
		out->health *= 1.0f + bulk * 1.5f;
	}
}

void rg_alien_genome_variant(uint32_t species, uint32_t population_seed, uint32_t variant,
			     rg_alien_genome *out)
{
	if (variant >= RG_ALIEN_MORPH_VARIANTS) {
		variant = variant % RG_ALIEN_MORPH_VARIANTS;
	}
	uint32_t seed = rg_hash_u32(population_seed ^ (variant * 0x9E3779B9u) ^ (species << 16));
	rg_alien_genome_make(species, seed, out);
	/* The variant picks the shared mesh, so it must survive the genome stream. */
	out->variant = variant;
}

float rg_alien_genome_max_health(const rg_alien_genome *genome)
{
	return genome ? genome->health : 1.0f;
}

float rg_alien_genome_sense_radius(const rg_alien_genome *genome)
{
	const rg_alien_species_def *def = rg_alien_species_info(genome ? genome->species : 0);
	float sensory = genome ? genome->sensory : 1.0f;
	float scale = genome ? genome->scale : 1.0f;
	return def->sense_radius * sensory * rg_lerp_f(1.0f, scale, 0.5f);
}
