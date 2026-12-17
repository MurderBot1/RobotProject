#ifndef RG_SCI_IDENTITY_H
#define RG_SCI_IDENTITY_H

/* Who a scientist is: a genome derived from (mission seed, roster slot), their
 * name, their specialism, and the roster that persists them.
 *
 * Contract
 *  - A genome is a pure function of (mission_seed, slot, RG_SCI_ROSTER_VERSION).
 *    Same inputs, same bytes, on every machine and in every process: no clock, no
 *    address, no call order, no global state.
 *  - A genome is self-contained: every appearance and gear decision is decoded
 *    from it, so a roster serialised and reloaded produces the same people.
 *  - Names are generated from a syllable model into three phonotactic pools
 *    rather than drawn from a list, and the roster guarantees a unique full name
 *    inside a squad by construction (a colliding name is redrawn with a
 *    deterministic salt). Duplicates across different squads are allowed and
 *    expected.
 *  - Normalised genome fields are 0..65535 and decode to their physical range in
 *    rg_sci_appearance; a quantisation of 1/65535 is far below any perceptual step
 *    at this scale.
 *
 * Threading: every function is pure over its arguments except the roster builders,
 * which write only the roster passed in. Roster save/load is safe from any thread.
 *
 * Allocation: none; all storage is caller-supplied (the roster is a plain struct,
 * the save buffer is caller memory).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RG_SCI_ROSTER_VERSION 1u
#define RG_SCI_MAX_ROSTER 16
#define RG_SCI_NAME_MAX 20
#define RG_SCI_FULL_NAME_MAX 44
#define RG_SCI_SPECIALITY_MAX 28

/* Extra draws appended to a name when a squad collides on one. */
#define RG_SCI_RNG_SALT_NAME 0x51u

typedef enum {
	RG_SCI_ROLE_BOTANIST = 0,
	RG_SCI_ROLE_GEOLOGIST = 1,
	RG_SCI_ROLE_XENOBIOLOGIST = 2,
	RG_SCI_ROLE_MEDIC = 3,
	RG_SCI_ROLE_ENGINEER = 4,
	RG_SCI_ROLE_CLIMATOLOGIST = 5,
	RG_SCI_ROLE_CARTOGRAPHER = 6,
	RG_SCI_ROLE_PILOT = 7,
	RG_SCI_ROLE_COUNT = 8
} rg_sci_role;

enum {
	RG_SCI_SEX_MALE = 0,
	RG_SCI_SEX_FEMALE = 1,
	RG_SCI_SEX_COUNT = 2
};

/* Facial structure parameters. Each is a normalised 0..65535 drive that the
 * appearance decoder maps onto an anatomical range; the mesh generator reads the
 * decoded float, never the raw word. */
enum {
	RG_SCI_FACE_SKULL_WIDTH = 0,	/* bizygomatic breadth */
	RG_SCI_FACE_SKULL_LENGTH,	/* glabella to occiput */
	RG_SCI_FACE_SKULL_HEIGHT,	/* chin to crown */
	RG_SCI_FACE_FOREHEAD_SLOPE,	/* recessive .. vertical */
	RG_SCI_FACE_FOREHEAD_HEIGHT,	/* hairline to brow */
	RG_SCI_FACE_BROW_RIDGE,		/* supraorbital projection */
	RG_SCI_FACE_BROW_HEIGHT,
	RG_SCI_FACE_ORBIT_DEPTH,	/* how deep-set the eyes sit */
	RG_SCI_FACE_ORBIT_TILT,		/* canthal tilt */
	RG_SCI_FACE_CHEEKBONE_HEIGHT,	/* malar position */
	RG_SCI_FACE_CHEEKBONE_FLARE,
	RG_SCI_FACE_CHEEK_FULLNESS,	/* buccal fat, falls with age */
	RG_SCI_FACE_JAW_WIDTH,		/* bigonial breadth */
	RG_SCI_FACE_JAW_ANGLE,		/* gonial: square .. tapered */
	RG_SCI_FACE_CHIN_PROJECTION,
	RG_SCI_FACE_CHIN_WIDTH,
	RG_SCI_FACE_CHIN_CLEFT,
	RG_SCI_FACE_MIDFACE_LENGTH,	/* subnasale to glabella */
	RG_SCI_FACE_DENTAL_ARCH,	/* width of the mouth's supporting structure */
	RG_SCI_FACE_NASAL_BRIDGE_HEIGHT,
	RG_SCI_FACE_NASAL_BRIDGE_WIDTH,
	RG_SCI_FACE_NASAL_DORSAL,	/* concave .. convex */
	RG_SCI_FACE_NOSE_LENGTH,
	RG_SCI_FACE_NOSE_TIP_PROJECTION,
	RG_SCI_FACE_NOSE_TIP_ROTATION,	/* upturned .. drooping */
	RG_SCI_FACE_NOSE_WIDTH,		/* alar breadth */
	RG_SCI_FACE_NOSTRIL_FLARE,
	RG_SCI_FACE_UPPER_LIP,
	RG_SCI_FACE_LOWER_LIP,
	RG_SCI_FACE_MOUTH_WIDTH,
	RG_SCI_FACE_PHILTRUM,		/* nose to lip */
	RG_SCI_FACE_LIP_CURL,		/* vermilion border */
	RG_SCI_FACE_EYE_WIDTH,
	RG_SCI_FACE_EYE_HEIGHT,		/* lid opening */
	RG_SCI_FACE_EYE_SPACING,
	RG_SCI_FACE_LID_CREASE,		/* hooded .. deep double lid */
	RG_SCI_FACE_EAR_SIZE,
	RG_SCI_FACE_EAR_PROTRUSION,
	RG_SCI_FACE_EAR_ANGLE,
	RG_SCI_FACE_ASYMMETRY,		/* how far the two halves differ */
	RG_SCI_FACE_PARAM_COUNT
};

/* The genome. Fixed layout: the roster serialiser writes it verbatim, so reordering
 * a field breaks saved rosters and requires a version bump. */
typedef struct {
	uint32_t version;
	uint32_t seed;
	uint32_t slot;

	uint8_t sex;	   /* RG_SCI_SEX_* */
	uint8_t role;	   /* rg_sci_role */
	uint8_t speciality; /* index into the role's speciality list */
	uint8_t build_class; /* 0 ectomorph, 1 mesomorph, 2 endomorph, from `build` */

	/* Body, normalised. */
	uint16_t height;
	uint16_t build;
	uint16_t muscle;
	uint16_t shoulder;
	uint16_t hip;
	uint16_t torso;	 /* torso vs leg length */
	uint16_t limb;	 /* limb thickness */
	uint16_t neck;
	uint16_t hand;
	uint16_t foot;
	uint16_t age;
	uint16_t posture;
	uint16_t width_bias; /* how much the frame reads wide vs deep */

	/* Skin: a melanin/haemoglobin mix, not a grey ramp. */
	uint16_t melanin;
	uint16_t undertone;  /* cool .. warm, in CIELAB b* */
	uint16_t redness;
	uint16_t freckles;
	uint16_t wrinkles;

	/* Hair and facial hair. */
	uint16_t hair_style;
	uint16_t hair_colour;
	uint16_t hair_grey;
	uint16_t hair_density;
	uint16_t facial_hair;
	uint16_t brow_thickness;

	/* Eyes. */
	uint16_t eye_colour; /* index into the iris palette */
	uint16_t iris_size;
	uint16_t pupil_size;

	/* Suit and gear. */
	uint16_t suit_palette;
	uint16_t suit_accent;
	uint16_t gear_variant;
	uint16_t helmet;
	uint16_t glove;

	uint16_t face[RG_SCI_FACE_PARAM_COUNT];
	/* Reserved so a later version can add fields without reflowing the layout of
	   an existing genome; always zero in version 1. */
	uint16_t reserved[8];
} rg_sci_genome;

typedef struct {
	rg_sci_genome people[RG_SCI_MAX_ROSTER];
	char given[RG_SCI_MAX_ROSTER][RG_SCI_NAME_MAX];
	char family[RG_SCI_MAX_ROSTER][RG_SCI_NAME_MAX];
	char full[RG_SCI_MAX_ROSTER][RG_SCI_FULL_NAME_MAX];
	char speciality_name[RG_SCI_MAX_ROSTER][RG_SCI_SPECIALITY_MAX];
	uint32_t count;
	uint32_t seed;
} rg_sci_roster;

/* --- derivation --- */
/* Fills a genome from a mission seed and roster slot. Slot is the identity: the
 * same slot in a different seed is a different person, and the same seed and slot
 * is always the same person. */
void rg_sci_genome_derive(rg_sci_genome *out_genome, uint32_t mission_seed, uint32_t slot);

/* FNV-1a over the genome's bytes, for stability and variety tests. */
uint32_t rg_sci_genome_hash(const rg_sci_genome *genome);

/* Deterministic value in [0, 1) from the genome plus a salt and index. This is the
 * only randomness downstream code (mesh jitter, gear placement, idle phrasing)
 * may use, so everything a person is stays a pure function of their genome. */
float rg_sci_genome_hash01(const rg_sci_genome *genome, uint32_t salt, uint32_t index);

/* --- names --- */
void rg_sci_name_generate(const rg_sci_genome *genome, char *out_given, size_t given_size,
			  char *out_family, size_t family_size);

const char *rg_sci_role_name(rg_sci_role role);
/* The narrow specialism string for this role, e.g. "lichen ecology". */
const char *rg_sci_speciality_name(rg_sci_role role, uint32_t index);

/* --- roster --- */
/* Derives `count` people from `mission_seed` into slots 0..count-1 and generates
 * their names, re-drawing on a collision so no two people in the roster share a
 * full name. Returns false when count is 0, above RG_SCI_MAX_ROSTER, or the roster
 * is null. */
bool rg_sci_roster_build(rg_sci_roster *roster, uint32_t mission_seed, uint32_t count);

/* Index of the person with this full name, or RG_SCI_MAX_ROSTER when absent. */
uint32_t rg_sci_roster_find(const rg_sci_roster *roster, const char *full_name);

/* Serialises the roster. Writes nothing and reports the size when buffer is NULL.
 * Header: magic "RGSR", version, seed, count, then per slot the genome, the given
 * name and the family name as fixed-size byte blocks. */
bool rg_sci_roster_save(const rg_sci_roster *roster, void *buffer, size_t buffer_size,
			size_t *out_size);

/* Restores a roster written by rg_sci_roster_save. Fails on a bad magic, a version
 * mismatch, a count above the maximum, or a truncated buffer, and leaves the
 * roster untouched when it fails. */
bool rg_sci_roster_load(rg_sci_roster *roster, const void *buffer, size_t size);

/* Bytes a saved roster of `count` people occupies, so a caller can size its
 * buffer without a probe call. */
size_t rg_sci_roster_saved_size(uint32_t count);

#endif
