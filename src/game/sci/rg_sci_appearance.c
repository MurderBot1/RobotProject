#include "rg_sci_appearance.h"

#include <math.h>
#include <string.h>

/* --- colour -----------------------------------------------------------------
 *
 * Skin is a melanin/haemoglobin mix evaluated through CIELAB. Lerping between two
 * RGB endpoints is what produces either grey or orange in the middle of the range;
 * varying lightness, chroma and hue separately does not.
 */

rg_vec3 rg_sci_lab_to_rgb(float l, float a, float b)
{
	/* CIE Lab (D65 white) -> XYZ -> linear sRGB. */
	const float xn = 0.95047f;
	const float yn = 1.0f;
	const float zn = 1.08883f;
	float fy = (l + 16.0f) / 116.0f;
	float fx = fy + a / 500.0f;
	float fz = fy - b / 200.0f;
	float x;
	float y;
	float z;
	float r;
	float g;
	float blue;
	rg_vec3 out;

	x = xn * (fx * fx * fx > 0.008856f ? fx * fx * fx : (fx - 16.0f / 116.0f) / 7.787f);
	y = yn * (fy * fy * fy > 0.008856f ? fy * fy * fy : (fy - 16.0f / 116.0f) / 7.787f);
	z = zn * (fz * fz * fz > 0.008856f ? fz * fz * fz : (fz - 16.0f / 116.0f) / 7.787f);

	r = 3.2406f * x - 1.5372f * y - 0.4986f * z;
	g = -0.9689f * x + 1.8758f * y + 0.0415f * z;
	blue = 0.0557f * x - 0.2040f * y + 1.0570f * z;

	out.x = rg_clamp01(r);
	out.y = rg_clamp01(g);
	out.z = rg_clamp01(blue);
	return out;
}

rg_vec3 rg_sci_skin_colour(float melanin, float undertone, float redness)
{
	/* Lightness falls with melanin from a very pale 84 to a very deep 21; chroma
	   rises slightly with depth, as it does in real skin. Undertone shifts the
	   yellow-blue axis, and haemoglobin adds red without adding lightness, which is
	   what keeps a flushed face from turning orange. */
	float l = 84.0f - 63.0f * melanin;
	float a = 6.0f + 6.0f * redness + 3.0f * melanin;
	float b = 10.0f + 8.0f * undertone + 5.0f * melanin - 3.0f * (1.0f - redness);
	rg_vec3 colour = rg_sci_lab_to_rgb(l, a, b);

	/* A very light skin at the top of the range is nearly white in linear light and
	   reads plastic in a render, so pull a touch of saturation back in. */
	if (melanin < 0.12f) {
		float grey = colour.y;
		colour.x = rg_lerp_f(colour.x, grey * 1.02f, 0.12f);
		colour.z = rg_lerp_f(colour.z, grey * 0.98f, 0.12f);
	}
	return colour;
}

/* --- small helpers --------------------------------------------------------- */

static float unit_of(uint16_t word)
{
	return (float)word * (1.0f / 65535.0f);
}

/* Uniform draw pushed gently towards the middle, so a squad has a believable
   spread with few extremes rather than a flat distribution. Power 1 is the plain
   uniform draw, which is what the silhouette fields are decoded with: a range the
   brief asks for has to actually be reached, not merely be possible. */
static float shaped(uint16_t word, float power)
{
	float v = unit_of(word) * 2.0f - 1.0f;
	float m = fabsf(v);

	m = powf(m, power);
	return (v < 0.0f ? -m : m) * 0.5f + 0.5f;
}

/* A second, decorrelated draw from the genome. Structural choices that must not
   ride on a field that already sets something else - head size against body
   height, belly depth against fat, chest depth against shoulder width - take
   their randomness from here, so the two are independent within one person. */
static float spread01(const rg_sci_genome *genome, uint32_t salt)
{
	return rg_sci_genome_hash01(genome, salt, 0);
}

static float mix_range(float value, float lo, float hi)
{
	return lo + (hi - lo) * rg_clamp01(value);
}

/* --- appearance ------------------------------------------------------------ */

void rg_sci_appearance_build(rg_sci_appearance *out, const rg_sci_genome *genome)
{
	float h;
	float torso_bias;
	float leg_bias;
	float shoulder_bias;
	float hip_bias;
	float muscle;
	float fat;
	float level_y[RG_SCI_BODY_LEVELS];
	float level_x[RG_SCI_BODY_LEVELS];
	float level_z[RG_SCI_BODY_LEVELS];
	float level_round[RG_SCI_BODY_LEVELS];
	float pelvis_y;
	float neck_y;
	uint32_t i;

	if (!out || !genome) {
		return;
	}
	memset(out, 0, sizeof(*out));

	muscle = shaped(genome->muscle, 1.0f);
	fat = shaped(genome->build, 1.0f);
	torso_bias = shaped(genome->torso, 1.0f);
	leg_bias = 1.0f - torso_bias;
	shoulder_bias = shaped(genome->shoulder, 1.0f);
	hip_bias = shaped(genome->hip, 1.0f);

	/* Face drivers first: head width and depth are derived from them, so a wide
	   skull has to be known before the head is sized. */
	for (i = 0; i < RG_SCI_FACE_PARAM_COUNT; i++) {
		((float *)&out->face)[i] = unit_of(genome->face[i]);
	}

	out->sex = genome->sex;
	out->role = genome->role;
	out->fat = fat;
	out->muscle = muscle;
	/* Where the fat sits. Two heavy people are not the same heavy person: one
	   carries it in front of the belt, the other round the whole waist. */
	out->belly = rg_clamp01(fat * (0.20f + 1.05f * spread01(genome, 0x61u)));

	/* Height: the whole adult range, 1.55-1.95 m, with the modest sex offset the
	   population has rather than two separate worlds. Height is the read at ten
	   paces, so a squad that spans it reads as eight people before anything else
	   on them is legible. */
	{
		float t = shaped(genome->height, 1.0f);
		float sex_offset = genome->sex == RG_SCI_SEX_MALE ? 0.016f : -0.016f;

		h = rg_clamp_f(1.55f + 0.40f * t + sex_offset, 1.55f, 1.95f);
	}
	out->height = h;

	out->shoulder_width = h * mix_range(shoulder_bias, 0.198f, 0.258f) *
			      (genome->sex == RG_SCI_SEX_MALE ? 1.03f : 0.97f) * (1.0f + 0.04f * muscle);
	out->hip_width = h * mix_range(hip_bias, 0.145f, 0.212f) *
			 (genome->sex == RG_SCI_SEX_MALE ? 0.96f : 1.06f) * (1.0f + 0.05f * fat);
	/* Frame: broad versus narrow and shallow versus deep are two separate axes,
	   which is what makes a wide man and a thin deep-chested one read differently
	   from the front as well as from the side. */
	out->chest_width = out->shoulder_width * mix_range(spread01(genome, 0x62u), 0.66f, 0.78f);
	out->chest_depth = out->chest_width * mix_range(spread01(genome, 0x63u), 0.50f, 0.80f);
	out->waist_width = out->chest_width * (0.60f + 0.12f * fat + 0.15f * out->belly - 0.05f * muscle);
	out->waist_depth = out->chest_depth * (0.66f + 0.14f * fat + 0.22f * out->belly);
	out->hip_depth = out->hip_width * (0.58f + 0.10f * fat);

	/* Limb length against torso length, and the arms against the legs, so the
	   person is a set of proportions rather than one scaled body. */
	out->leg_length = h * (0.442f + 0.058f * leg_bias - 0.012f * fat);
	out->arm_length = h * (0.422f + 0.048f * torso_bias);
	out->neck_length = h * (0.028f + 0.026f * unit_of(genome->neck));
	out->neck_radius = h * (0.031f + 0.007f * unit_of(genome->neck)) * (0.90f + 0.20f * muscle);

	/* Head: 7.1 to 8.55 heads tall, drawn independently of body height, because a
	   short person with a large head and a tall one with a small head are both
	   ordinary and in a line-up they are unmistakably two people. */
	{
		float heads = mix_range(spread01(genome, 0x64u), 7.1f, 8.55f);

		out->head_height = h / heads;
		out->head_width = out->head_height * mix_range(out->face.skull_width, 0.58f, 0.76f);
		out->head_depth = out->head_height * mix_range(out->face.skull_length, 0.70f, 0.90f);
	}
	out->eye_height = h * 0.936f - out->head_height * 0.05f;
	out->shoulder_y = h * (0.802f + 0.026f * leg_bias);
	out->arm_splay = 0.52f + 0.26f * spread01(genome, 0x65u) + 0.06f * out->muscle;

	{
		float limb = shaped(genome->limb, 1.0f);
		float limb_scale = mix_range(limb, 0.78f, 1.24f);

		out->upperarm_radius = h * 0.026f * limb_scale * (0.92f + 0.22f * muscle);
		out->forearm_radius = h * 0.022f * limb_scale * (0.9f + 0.2f * muscle);
		out->wrist_radius = h * 0.0155f * limb_scale;
		out->thigh_radius = h * 0.045f * limb_scale * (0.9f + 0.26f * muscle + 0.1f * fat);
		out->calf_radius = h * 0.031f * limb_scale * (0.88f + 0.22f * muscle);
		out->ankle_radius = h * 0.0185f * limb_scale;
	}

	out->hand_length = h * mix_range(unit_of(genome->hand), 0.095f, 0.120f);
	out->hand_width = out->hand_length * 0.46f;
	out->palm_thickness = out->hand_length * 0.19f;
	out->foot_length = h * mix_range(unit_of(genome->foot), 0.136f, 0.163f);
	out->foot_width = out->foot_length * 0.36f;

	/* Torso profile, pelvis floor to neck base. The levels are what the body loft and
	   the suit both read, so the garment cannot clip. Their heights are fractions of
	   the torso's own span, because a long-legged person has a short torso: absolute
	   steps would put the shoulder ring below the chest ring on a short-legged
	   build and fold the loft back on itself. */
	pelvis_y = out->leg_length * 0.94f;
	neck_y = out->shoulder_y + 0.012f * h;
	{
		static const float level_frac[RG_SCI_BODY_LEVELS] = { 0.00f, 0.105f, 0.21f, 0.315f,
								      0.42f, 0.52f,  0.62f, 0.72f,
								      0.81f, 0.925f, 1.00f };
		float bottom = pelvis_y - 0.055f * h;
		float span = rg_max_f(neck_y - bottom, 0.20f * h);

		for (i = 0; i < RG_SCI_BODY_LEVELS; i++) {
			level_y[i] = bottom + span * level_frac[i];
		}
	}

	{
		float hipx = out->hip_width * 0.5f;
		float waistx = out->waist_width * 0.5f;
		float chestx = out->chest_width * 0.5f;
		float shoulderx = out->shoulder_width * 0.46f;

		level_x[0] = hipx * 0.86f;
		level_x[1] = hipx * 1.0f;
		level_x[2] = hipx * 0.99f;
		level_x[3] = rg_lerp_f(hipx, waistx, 0.35f);
		level_x[4] = waistx;
		level_x[5] = rg_lerp_f(waistx, chestx, 0.45f);
		level_x[6] = chestx;
		level_x[7] = rg_lerp_f(chestx, shoulderx, 0.55f);
		level_x[8] = shoulderx;
		level_x[9] = rg_lerp_f(shoulderx, out->neck_radius * 1.7f, 0.62f);
		level_x[10] = out->neck_radius * 1.25f;

		level_z[0] = out->hip_depth * 0.46f;
		level_z[1] = out->hip_depth * 0.5f;
		level_z[2] = out->hip_depth * 0.49f;
		level_z[3] = rg_lerp_f(out->hip_depth * 0.48f, out->waist_depth * 0.5f, 0.4f);
		level_z[4] = out->waist_depth * 0.5f;
		level_z[5] = rg_lerp_f(out->waist_depth * 0.5f, out->chest_depth * 0.5f, 0.5f);
		level_z[6] = out->chest_depth * 0.5f;
		level_z[7] = out->chest_depth * 0.48f;
		level_z[8] = out->chest_depth * 0.44f;
		level_z[9] = out->neck_radius * 1.1f;
		level_z[10] = out->neck_radius * 1.0f;
	}

	for (i = 0; i < RG_SCI_BODY_LEVELS; i++) {
		level_round[i] = i <= 2 ? 0.55f : (i >= 8 ? 0.85f : 0.7f);
		out->torso[i].y = level_y[i];
		out->torso[i].half_x = level_x[i];
		out->torso[i].half_z = level_z[i];
		out->torso[i].round = level_round[i];
	}

	/* Colours. */
	{
		float melanin = shaped(genome->melanin, 0.95f);
		float undertone = shaped(genome->undertone, 0.9f);
		float redness = shaped(genome->redness, 1.0f);

		out->skin = rg_sci_skin_colour(melanin, undertone, redness);
		out->skin_shadow = rg_v3(out->skin.x * 0.72f, out->skin.y * 0.62f, out->skin.z * 0.66f);
		/* Lips carry less melanin and more blood than the surrounding face. */
		out->lip = rg_v3(rg_clamp01(out->skin.x * 0.80f + 0.10f),
				 rg_clamp01(out->skin.y * 0.62f + 0.02f),
				 rg_clamp01(out->skin.z * 0.66f + 0.03f));
		out->sclera = rg_v3(0.82f, 0.80f, 0.77f);
		out->freckles = shaped(genome->freckles, 1.0f);
		if (melanin > 0.55f) {
			out->freckles *= 0.35f;
		}
	}

	/* Hair: natural palette, greyed by age rather than by a separate switch. */
	{
		static const float hair_palette[8][3] = {
			{ 0.020f, 0.014f, 0.012f }, /* jet */
			{ 0.062f, 0.038f, 0.024f }, /* dark brown */
			{ 0.115f, 0.070f, 0.040f }, /* brown */
			{ 0.190f, 0.115f, 0.062f }, /* mid brown */
			{ 0.250f, 0.140f, 0.070f }, /* auburn */
			{ 0.300f, 0.120f, 0.045f }, /* copper */
			{ 0.330f, 0.235f, 0.120f }, /* dark blonde */
			{ 0.470f, 0.360f, 0.210f }, /* blonde */
		};
		uint32_t index = (uint32_t)(unit_of(genome->hair_colour) * 8.0f);
		float grey;
		rg_vec3 base;

		if (index > 7) {
			index = 7;
		}
		base = rg_v3(hair_palette[index][0], hair_palette[index][1], hair_palette[index][2]);
		grey = rg_clamp01(unit_of(genome->hair_grey) * 0.55f +
				  out->age * out->age * 0.55f);
		out->hair_grey = grey;
		out->hair = rg_v3(rg_lerp_f(base.x, 0.55f, grey), rg_lerp_f(base.y, 0.52f, grey),
				  rg_lerp_f(base.z, 0.49f, grey));
		out->brow = rg_v3(out->hair.x * 0.9f, out->hair.y * 0.85f, out->hair.z * 0.8f);
		out->hair_density = shaped(genome->hair_density, 0.9f);
	}

	/* Iris palette: brown, dark brown, hazel, amber, green, grey, blue, pale blue. */
	{
		static const float iris_palette[8][3] = {
			{ 0.085f, 0.048f, 0.024f }, { 0.040f, 0.024f, 0.014f },
			{ 0.135f, 0.098f, 0.042f }, { 0.230f, 0.140f, 0.038f },
			{ 0.070f, 0.130f, 0.060f }, { 0.150f, 0.158f, 0.155f },
			{ 0.055f, 0.110f, 0.190f }, { 0.105f, 0.170f, 0.240f },
		};
		uint32_t index = (uint32_t)(unit_of(genome->eye_colour) * 8.0f);

		if (index > 7) {
			index = 7;
		}
		out->iris = rg_v3(iris_palette[index][0], iris_palette[index][1],
				  iris_palette[index][2]);
	}

	/* Age drives the face as well as the hair: folds, jowls, lid hooding and a
	   slightly lower brow. 0 at 24, 1 at 62. */
	out->age = shaped(genome->age, 1.05f);
	out->wrinkles = rg_clamp01(out->age * 0.85f + shaped(genome->wrinkles, 1.0f) * 0.3f);

	{
		float posture = shaped(genome->posture, 1.0f);

		/* Posture spans from a straight-backed 24-year-old to a heavily stooped
		   one: it is the second thing a line-up reads after height, because it
		   changes where the head sits over the feet. */
		out->stoop = rg_clamp01(0.06f + 0.62f * posture + 0.30f * out->age);
		out->head_forward = rg_clamp01(0.05f + 0.62f * posture);
		out->shoulder_roll = rg_clamp01(0.08f + 0.70f * posture + 0.10f * spread01(genome, 0x66u));
	}
	out->hip_tilt = rg_clamp01(0.70f * unit_of(genome->posture) + 0.30f * spread01(genome, 0x67u));
	out->knee_bend = rg_clamp01(0.04f + 0.16f * spread01(genome, 0x68u));
	out->weight_shift = rg_clamp01(0.50f * unit_of(genome->posture) + 0.50f * spread01(genome, 0x69u));

	out->hair_style = (uint32_t)(unit_of(genome->hair_style) * 12.0f);
	if (out->hair_style > 11) {
		out->hair_style = 11;
	}
	out->facial_hair = (uint32_t)(unit_of(genome->facial_hair) * 5.0f);
	if (out->facial_hair > 4) {
		out->facial_hair = 4;
	}
	/* Women in a field crew wear their hair tied or short far more often than not,
	   and the ones who do grow beard hair are rare enough to skip. */
	if (genome->sex == RG_SCI_SEX_FEMALE && out->facial_hair > 1u) {
		out->facial_hair = 0;
	}
	out->helmet = (uint32_t)(unit_of(genome->helmet) * 4.0f);
	if (out->helmet > 3) {
		out->helmet = 3;
	}
	out->glove = (uint32_t)(unit_of(genome->glove) * 3.0f);
	out->gear_variant = (uint32_t)(unit_of(genome->gear_variant) * 3.0f);
	out->suit_palette = (uint32_t)(unit_of(genome->suit_palette) * 4.0f);
	out->suit_accent = (uint32_t)(unit_of(genome->suit_accent) * 6.0f);
	out->iris_size_scale = 0.9f + 0.2f * unit_of(genome->iris_size);
	out->pupil_scale = 0.85f + 0.3f * unit_of(genome->pupil_size);
	out->brow_thickness = 0.35f + 0.65f * unit_of(genome->brow_thickness);
}

/* --- skeleton --------------------------------------------------------------
 *
 * Absolute landmark positions first, then the rest offsets are derived from them,
 * so the rig always matches the body the mesh was built from.
 */

typedef struct {
	rg_vec3 position;
	rg_quat rotation;
} landmark;

static void push_bone(rg_skeleton *skeleton, uint8_t parent, uint8_t index_bone,
		      const landmark *landmarks, float length, float radius, float swing, float twist)
{
	rg_vec3 offset = landmarks[index_bone].position;
	rg_quat rotation = landmarks[index_bone].rotation;

	if (parent == index_bone) {
		/* The root is its own parent in the landmark table; in the skeleton it has
		   none. */
		parent = RG_SKELETON_NONE;
	}
	if (parent != RG_SKELETON_NONE) {
		rg_quat inverse = rg_quat_conjugate(landmarks[parent].rotation);
		offset = rg_quat_rotate_vec3(inverse, rg_v3_sub(landmarks[index_bone].position,
								landmarks[parent].position));
		rotation = rg_quat_normalize(rg_quat_mul(inverse, landmarks[index_bone].rotation));
	}
	(void)rg_skeleton_add_bone(skeleton, parent, offset, rotation, length, radius, swing, twist);
}

static void finger_chain(rg_skeleton *skeleton, landmark *landmarks, uint8_t hand_bone,
			 uint8_t first_bone, rg_vec3 base, rg_vec3 direction, rg_vec3 sideways,
			 float spread, float segment, uint32_t segments, float radius)
{
	rg_vec3 cursor = base;
	uint8_t parent = hand_bone;
	uint32_t i;
	rg_quat rotation = rg_quat_from_to(rg_v3(0.0f, -1.0f, 0.0f), direction);

	for (i = 0; i < segments; i++) {
		uint8_t bone = (uint8_t)(first_bone + i);
		landmarks[bone].position = cursor;
		landmarks[bone].rotation = rotation;
		push_bone(skeleton, parent, bone, landmarks, segment, radius, 1.5f, 0.5f);
		parent = bone;
		cursor = rg_v3_add(cursor, rg_v3_add(rg_v3_scale(direction, segment),
						     rg_v3_scale(sideways, spread * segment)));
	}
}

void rg_sci_skeleton_build(rg_skeleton *out_skeleton, const rg_sci_appearance *look)
{
	landmark marks[RG_SCI_BONE_COUNT];
	float h;
	float arm_splay;
	float leg_side;
	float hip_y;
	float ankle_y;
	float knee_y;
	rg_vec3 shoulder_l;
	rg_vec3 shoulder_r;
	rg_vec3 elbow_l;
	rg_vec3 elbow_r;
	rg_vec3 wrist_l;
	rg_vec3 wrist_r;
	rg_vec3 hand_end_l;
	rg_vec3 hand_end_r;
	rg_quat arm_rotation_l;
	rg_quat arm_rotation_r;
	rg_quat identity;
	float upper_len;
	float fore_len;
	float hand_len;
	uint32_t i;

	if (!out_skeleton || !look) {
		return;
	}
	rg_skeleton_reset(out_skeleton);
	memset(marks, 0, sizeof(marks));
	identity = rg_quat_identity();
	h = look->height;

	arm_splay = look->arm_splay > 0.0f ? look->arm_splay : 0.60f + 0.12f * look->muscle;
	leg_side = look->hip_width * 0.30f;
	hip_y = look->leg_length * 0.94f - 0.02f * h;
	ankle_y = 0.038f * h;
	knee_y = (hip_y + ankle_y) * 0.52f;

	/* Spine. Posture is baked into the rest rotations, so a stooped person is
	   stooped before the animator does anything. */
	marks[RG_SCI_BONE_PELVIS].position = rg_v3(0.0f, hip_y, 0.0f);
	marks[RG_SCI_BONE_PELVIS].rotation = identity;

	for (i = 0; i < RG_SCI_BONE_COUNT; i++) {
		marks[i].rotation = identity;
	}

	{
		float stoop = look->stoop * 0.10f;
		rg_quat lean = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), stoop);
		rg_quat lean_mid = rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), stoop * 0.5f);

		marks[RG_SCI_BONE_SPINE_LOW].position =
			rg_v3(0.0f, hip_y + 0.045f * h, 0.0f);
		marks[RG_SCI_BONE_SPINE_LOW].rotation = lean_mid;
		marks[RG_SCI_BONE_SPINE_MID].position =
			rg_v3(0.0f, hip_y + 0.115f * h, -0.004f * h);
		marks[RG_SCI_BONE_SPINE_MID].rotation = lean;
		marks[RG_SCI_BONE_SPINE_HIGH].position =
			rg_v3(0.0f, hip_y + 0.19f * h, -0.010f * h);
		marks[RG_SCI_BONE_SPINE_HIGH].rotation = lean;
		marks[RG_SCI_BONE_NECK].position =
			rg_v3(0.0f, look->shoulder_y - 0.008f * h, -0.014f * h);
		marks[RG_SCI_BONE_NECK].rotation =
			rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), look->head_forward * 0.16f + stoop * 0.4f);
		marks[RG_SCI_BONE_HEAD].position = rg_v3(
			0.0f, look->shoulder_y - 0.008f * h + look->neck_length, -0.012f * h);
		marks[RG_SCI_BONE_HEAD].rotation =
			rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), look->head_forward * 0.20f);
	}

	/* Arms: clavicle out to the shoulder, then down and out in the A-pose. */
	/* A positive rotation about +Z swings a downward-hanging bone towards +X, which is
	   the character's own left. */
	arm_rotation_l = rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), arm_splay);
	arm_rotation_r = rg_quat_axis_angle(rg_v3(0.0f, 0.0f, 1.0f), -arm_splay);

	shoulder_l = rg_v3(look->shoulder_width * 0.5f, look->shoulder_y, -0.005f * h);
	shoulder_r = rg_v3(-look->shoulder_width * 0.5f, look->shoulder_y, -0.005f * h);

	upper_len = look->arm_length * 0.425f;
	fore_len = look->arm_length * 0.335f;
	hand_len = look->hand_length;

	elbow_l = rg_v3_add(shoulder_l, rg_quat_rotate_vec3(arm_rotation_l,
							    rg_v3(0.0f, -upper_len, 0.0f)));
	elbow_r = rg_v3_add(shoulder_r, rg_quat_rotate_vec3(arm_rotation_r,
							    rg_v3(0.0f, -upper_len, 0.0f)));
	wrist_l = rg_v3_add(elbow_l, rg_quat_rotate_vec3(arm_rotation_l,
							 rg_v3(0.0f, -fore_len, 0.0f)));
	wrist_r = rg_v3_add(elbow_r, rg_quat_rotate_vec3(arm_rotation_r,
							 rg_v3(0.0f, -fore_len, 0.0f)));
	hand_end_l = rg_v3_add(wrist_l, rg_quat_rotate_vec3(arm_rotation_l,
							    rg_v3(0.0f, -hand_len, 0.0f)));
	hand_end_r = rg_v3_add(wrist_r, rg_quat_rotate_vec3(arm_rotation_r,
							    rg_v3(0.0f, -hand_len, 0.0f)));

	marks[RG_SCI_BONE_CLAVICLE_L].position =
		rg_v3(look->shoulder_width * 0.16f, look->shoulder_y - 0.018f * h, -0.004f * h);
	marks[RG_SCI_BONE_CLAVICLE_L].rotation = identity;
	marks[RG_SCI_BONE_UPPERARM_L].position = shoulder_l;
	marks[RG_SCI_BONE_UPPERARM_L].rotation = arm_rotation_l;
	marks[RG_SCI_BONE_FOREARM_L].position = elbow_l;
	marks[RG_SCI_BONE_FOREARM_L].rotation = arm_rotation_l;
	marks[RG_SCI_BONE_HAND_L].position = wrist_l;
	marks[RG_SCI_BONE_HAND_L].rotation = rg_quat_mul(
		arm_rotation_l, rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 0.12f));

	marks[RG_SCI_BONE_CLAVICLE_R].position =
		rg_v3(-look->shoulder_width * 0.16f, look->shoulder_y - 0.018f * h, -0.004f * h);
	marks[RG_SCI_BONE_CLAVICLE_R].rotation = identity;
	marks[RG_SCI_BONE_UPPERARM_R].position = shoulder_r;
	marks[RG_SCI_BONE_UPPERARM_R].rotation = arm_rotation_r;
	marks[RG_SCI_BONE_FOREARM_R].position = elbow_r;
	marks[RG_SCI_BONE_FOREARM_R].rotation = arm_rotation_r;
	marks[RG_SCI_BONE_HAND_R].position = wrist_r;
	marks[RG_SCI_BONE_HAND_R].rotation = rg_quat_mul(
		arm_rotation_r, rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 0.12f));

	push_bone(out_skeleton, RG_SCI_BONE_PELVIS, RG_SCI_BONE_PELVIS, marks, 0.0f, 0.11f,
		  0.90f, 0.45f);
	push_bone(out_skeleton, RG_SCI_BONE_PELVIS, RG_SCI_BONE_SPINE_LOW, marks, 0.07f * h, 0.10f,
		  0.4f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_SPINE_LOW, RG_SCI_BONE_SPINE_MID, marks, 0.075f * h,
		  0.11f, 0.35f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_SPINE_MID, RG_SCI_BONE_SPINE_HIGH, marks, 0.075f * h,
		  0.13f, 0.3f, 0.25f);
	push_bone(out_skeleton, RG_SCI_BONE_SPINE_HIGH, RG_SCI_BONE_NECK, marks, 0.05f * h, 0.055f,
		  0.5f, 0.4f);
	push_bone(out_skeleton, RG_SCI_BONE_NECK, RG_SCI_BONE_HEAD, marks, 0.07f * h, 0.09f, 0.6f,
		  0.5f);

	push_bone(out_skeleton, RG_SCI_BONE_SPINE_HIGH, RG_SCI_BONE_CLAVICLE_L, marks, 0.06f * h,
		  0.045f, 0.3f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_CLAVICLE_L, RG_SCI_BONE_UPPERARM_L, marks, upper_len,
		  look->upperarm_radius * 1.1f, 1.90f, 0.90f);
	push_bone(out_skeleton, RG_SCI_BONE_UPPERARM_L, RG_SCI_BONE_FOREARM_L, marks, fore_len,
		  look->forearm_radius, 2.20f, 0.60f);
	push_bone(out_skeleton, RG_SCI_BONE_FOREARM_L, RG_SCI_BONE_HAND_L, marks, hand_len * 0.5f,
		  look->wrist_radius, 1.4f, 0.3f);

	push_bone(out_skeleton, RG_SCI_BONE_SPINE_HIGH, RG_SCI_BONE_CLAVICLE_R, marks, 0.06f * h,
		  0.045f, 0.3f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_CLAVICLE_R, RG_SCI_BONE_UPPERARM_R, marks, upper_len,
		  look->upperarm_radius * 1.1f, 1.90f, 0.90f);
	push_bone(out_skeleton, RG_SCI_BONE_UPPERARM_R, RG_SCI_BONE_FOREARM_R, marks, fore_len,
		  look->forearm_radius, 2.20f, 0.60f);
	push_bone(out_skeleton, RG_SCI_BONE_FOREARM_R, RG_SCI_BONE_HAND_R, marks, hand_len * 0.5f,
		  look->wrist_radius, 1.4f, 0.3f);

	/* Fingers. The palm axis runs on down the arm; fingers fan across it. */
	{
		float palm_width = look->hand_width;
		float finger_len = hand_len * 0.52f;
		float segment = finger_len / 3.0f;
		uint32_t side;

		for (side = 0; side < 2; side++) {
			rg_vec3 wrist = side == 0 ? wrist_l : wrist_r;
			rg_vec3 end = side == 0 ? hand_end_l : hand_end_r;
			rg_quat rotation = marks[side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R]
						   .rotation;
			rg_vec3 down = rg_v3_normalize(rg_v3_sub(end, wrist));
			rg_vec3 across = rg_quat_rotate_vec3(rotation, rg_v3(1.0f, 0.0f, 0.0f));
			rg_vec3 front = rg_v3_normalize(rg_v3_cross(across, down));
			uint8_t hand = (uint8_t)(side == 0 ? RG_SCI_BONE_HAND_L : RG_SCI_BONE_HAND_R);
			uint8_t first_index =
				(uint8_t)(side == 0 ? RG_SCI_BONE_THUMB_1_L : RG_SCI_BONE_THUMB_1_R);
			float sign = side == 0 ? 1.0f : -1.0f;
			uint32_t f;
			rg_vec3 base;

			/* Thumb: two phalanges, rooted at the side of the palm and angled
			   across it. */
			base = rg_v3_add(rg_v3_add(wrist, rg_v3_scale(down, hand_len * 0.26f)),
					 rg_v3_scale(rg_v3_scale(across, -sign), palm_width * 0.30f));
			{
				rg_vec3 direction = rg_v3_normalize(rg_v3_add(
					rg_v3_scale(down, 0.68f),
					rg_v3_add(rg_v3_scale(rg_v3_scale(across, sign), 0.42f),
						  rg_v3_scale(front, 0.25f))));
				finger_chain(out_skeleton, marks, hand, first_index, base, direction,
					     front, 0.06f, finger_len * 0.30f, 2,
					     look->wrist_radius * 0.52f);
			}

			/* Four fingers, three phalanges each, fanning from index to pinky. */
			for (f = 0; f < 4; f++) {
				uint8_t first = (uint8_t)(first_index + 2u + f * 3u);
				float t = (float)f / 3.0f;
				float reach = f == 1 ? 1.0f : (f == 0 ? 0.94f : (f == 2 ? 0.92f : 0.74f));
				rg_vec3 direction;

				base = rg_v3_add(wrist, rg_v3_scale(down, hand_len * 0.46f));
				base = rg_v3_add(base, rg_v3_scale(rg_v3_scale(across, sign),
								   palm_width * (0.34f - 0.24f * t)));
				direction = rg_v3_normalize(rg_v3_add(
					rg_v3_scale(down, 1.0f),
					rg_v3_add(rg_v3_scale(rg_v3_scale(across, sign), 0.04f + 0.16f * t),
						  rg_v3_scale(front, -0.10f))));
				finger_chain(out_skeleton, marks, f == 0 ? hand : (uint8_t)(first - 3u),
					     first, base, direction, front, 0.04f, segment * reach, 3,
					     look->wrist_radius * (0.42f - 0.05f * t));
			}
		}
	}

	/* Legs. */
	marks[RG_SCI_BONE_THIGH_L].position = rg_v3(leg_side, hip_y, 0.0f);
	marks[RG_SCI_BONE_SHIN_L].position = rg_v3(leg_side * 1.02f, knee_y, 0.004f * h);
	marks[RG_SCI_BONE_FOOT_L].position = rg_v3(leg_side * 0.98f, ankle_y, 0.008f * h);
	marks[RG_SCI_BONE_TOE_L].position =
		rg_v3(leg_side * 0.98f, ankle_y * 0.55f, 0.008f * h - look->foot_length * 0.62f);
	marks[RG_SCI_BONE_TOE_L].rotation =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 0.35f);

	marks[RG_SCI_BONE_THIGH_R].position = rg_v3(-leg_side, hip_y, 0.0f);
	marks[RG_SCI_BONE_SHIN_R].position = rg_v3(-leg_side * 1.02f, knee_y, 0.004f * h);
	marks[RG_SCI_BONE_FOOT_R].position = rg_v3(-leg_side * 0.98f, ankle_y, 0.008f * h);
	marks[RG_SCI_BONE_TOE_R].position =
		rg_v3(-leg_side * 0.98f, ankle_y * 0.55f, 0.008f * h - look->foot_length * 0.62f);
	marks[RG_SCI_BONE_TOE_R].rotation =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 0.35f);

	marks[RG_SCI_BONE_FOOT_L].rotation =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 1.45f);
	marks[RG_SCI_BONE_FOOT_R].rotation =
		rg_quat_axis_angle(rg_v3(1.0f, 0.0f, 0.0f), 1.45f);

	push_bone(out_skeleton, RG_SCI_BONE_PELVIS, RG_SCI_BONE_THIGH_L, marks, hip_y - knee_y,
		  look->thigh_radius, 1.1f, 0.5f);
	push_bone(out_skeleton, RG_SCI_BONE_THIGH_L, RG_SCI_BONE_SHIN_L, marks, knee_y - ankle_y,
		  look->calf_radius, 2.5f, 0.2f);
	push_bone(out_skeleton, RG_SCI_BONE_SHIN_L, RG_SCI_BONE_FOOT_L, marks, look->foot_length * 0.6f,
		  look->ankle_radius, 0.9f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_FOOT_L, RG_SCI_BONE_TOE_L, marks, look->foot_length * 0.35f,
		  0.025f, 1.0f, 0.2f);

	push_bone(out_skeleton, RG_SCI_BONE_PELVIS, RG_SCI_BONE_THIGH_R, marks, hip_y - knee_y,
		  look->thigh_radius, 1.1f, 0.5f);
	push_bone(out_skeleton, RG_SCI_BONE_THIGH_R, RG_SCI_BONE_SHIN_R, marks, knee_y - ankle_y,
		  look->calf_radius, 2.5f, 0.2f);
	push_bone(out_skeleton, RG_SCI_BONE_SHIN_R, RG_SCI_BONE_FOOT_R, marks, look->foot_length * 0.6f,
		  look->ankle_radius, 0.9f, 0.3f);
	push_bone(out_skeleton, RG_SCI_BONE_FOOT_R, RG_SCI_BONE_TOE_R, marks, look->foot_length * 0.35f,
		  0.025f, 1.0f, 0.2f);

	out_skeleton->height = look->height;
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_HEAD,
				     rg_v3(0.0f, look->head_height * 0.42f, 0.0f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_HEAD,
				     rg_v3(0.0f, look->head_height * 0.06f,
					   -look->head_depth * 0.46f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_HEAD,
				     rg_v3(0.0f, -look->head_height * 0.18f,
					   -look->head_depth * 0.44f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_SPINE_HIGH,
				     rg_v3(0.0f, 0.0f, -look->chest_depth * 0.42f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_SPINE_HIGH,
				     rg_v3(0.0f, 0.0f, look->chest_depth * 0.46f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_HAND_L, rg_v3(0.0f, -0.05f, 0.0f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_HAND_R, rg_v3(0.0f, -0.05f, 0.0f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_FOOT_L, rg_v3(0.0f, 0.0f, 0.0f));
	(void)rg_skeleton_add_socket(out_skeleton, RG_SCI_BONE_FOOT_R, rg_v3(0.0f, 0.0f, 0.0f));
}
