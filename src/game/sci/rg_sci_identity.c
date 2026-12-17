#include "rg_sci_identity.h"

#include <stdio.h>
#include <string.h>

/* --- deterministic integer stream -------------------------------------------
 *
 * splitmix64. One draw per field, in a fixed order, from a state seeded by the
 * mission seed and the slot, so a person is a pure function of those two numbers.
 */

typedef struct {
	uint64_t state;
} sci_rng;

static uint64_t rng_next(sci_rng *rng)
{
	uint64_t z;

	rng->state += 0x9E3779B97F4A7C15ull;
	z = rng->state;
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return z ^ (z >> 31);
}

static uint32_t rng_u32(sci_rng *rng, uint32_t bound)
{
	/* Multiply-shift rather than modulo: unbiased enough for these counts and
	   identical on every machine. */
	return (uint32_t)(((rng_next(rng) >> 32) * (uint64_t)bound) >> 32);
}

static uint16_t rng_word(sci_rng *rng)
{
	return (uint16_t)(rng_next(rng) >> 48);
}

static uint64_t mix64(uint64_t x)
{
	x += 0x9E3779B97F4A7C15ull;
	x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
	x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
	return x ^ (x >> 31);
}

/* --- specialities ---------------------------------------------------------- */

static const char *const specialities[RG_SCI_ROLE_COUNT][6] = {
	{ "lichen ecology", "canopy survey", "spore pathology", "mycology", "growth trials",
	  "seed banking" },
	{ "seismic refraction", "core sampling", "stratigraphy", "mineral assay", "tectonics",
	  "regolith analysis" },
	{ "xeno-fauna observation", "microbial survey", "specimen containment", "tissue culture",
	  "behaviour study", "genome sampling" },
	{ "field surgery", "trauma care", "toxicology", "immunology", "flight medicine",
	  "quarantine protocol" },
	{ "power systems", "life support", "structural survey", "drone repair", "comms array",
	  "fabrication" },
	{ "atmospheric chemistry", "weather modelling", "radiation survey", "ice cores",
	  "storm tracking", "isotope analysis" },
	{ "topographic survey", "relay placement", "orbital imaging", "route planning",
	  "terrain mapping", "geodesy" },
	{ "shuttle piloting", "orbital insertion", "evasive flight", "cargo handling",
	  "approach systems", "drone command" }
};

const char *rg_sci_role_name(rg_sci_role role)
{
	static const char *const names[RG_SCI_ROLE_COUNT] = {
		"Botanist", "Geologist", "Xenobiologist", "Medic",
		"Engineer", "Climatologist", "Cartographer", "Pilot",
	};

	if ((uint32_t)role >= RG_SCI_ROLE_COUNT) {
		return "Specialist";
	}
	return names[(uint32_t)role];
}

const char *rg_sci_speciality_name(rg_sci_role role, uint32_t index)
{
	if ((uint32_t)role >= RG_SCI_ROLE_COUNT) {
		return "field work";
	}
	return specialities[(uint32_t)role][index % 6u];
}

/* --- names -----------------------------------------------------------------
 *
 * Six tradition pools, each with its own curated syllable inventory and its own
 * family-name morphology, so "Marit Sundqvist" and "Tobenna Okonkwo" both read as
 * names a real person would have instead of two draws from one blender. A pool
 * picks both the given name and the family name, so they belong together.
 *
 * Syllables are whole units rather than an onset, a nucleus and a coda drawn
 * independently: independent assembly is what produces "Vlibiaziaka". Every
 * component here is a syllable that exists, so every name is pronounceable.
 */

typedef struct {
	const char *syllables[32];
	uint32_t syllable_count;
	const char *endings_feminine[10];
	uint32_t feminine_count;
	const char *endings_masculine[10];
	uint32_t masculine_count;
	const char *endings_neutral[10];
	uint32_t neutral_count;
	const char *family_stems[24];
	uint32_t family_stem_count;
	const char *family_suffixes[16];
	uint32_t family_suffix_count;
} name_pool;

static const name_pool pools[6] = {
	/* 0: Anglo-Germanic */
	{
		{ "an", "ber", "dar", "ed", "el", "gar", "gwen", "hal", "in", "is", "kel",
		  "lan", "mar", "ned", "os", "ric", "row", "sel", "tam", "wen", "wil", "ald",
		  "eth", "il", "ard", "eve", "lyn", "ros", "hay", "col", "rayn", "bert" },
		32,
		{ "a", "ina", "yn", "elle" },
		4,
		{ "an", "ard", "on", "er" },
		4,
		{ "en", "ith", "ley" },
		3,
		{ "hart", "whit", "ash", "black", "green", "red", "stan", "wold", "mars", "bram",
		  "holl", "thorn", "kell", "west", "fen", "kirk", "bray", "ald", "crom", "den",
		  "fyrd", "gale", "han", "orton" },
		24,
		{ "ley", "field", "ford", "down", "wood", "ton", "well", "hurst", "bury", "wick",
		  "ridge", "shaw", "mere", "combe", "holm", "stead" },
		16,
	},
	/* 1: Romance */
	{
		{ "bel", "car", "dan", "el", "fi", "gio", "lu", "mar", "ni", "pa", "ri", "ro",
		  "sa", "te", "vi", "an", "in", "or", "et", "val", "cor", "luc", "mi", "na",
		  "se", "ta", "ra", "lo", "ca", "ve", "do", "ni" },
		32,
		{ "a", "ina", "ella", "ia" },
		4,
		{ "o", "ino", "io", "ello" },
		4,
		{ "e", "an", "eno" },
		3,
		{ "val", "mon", "sal", "cor", "per", "bona", "vita", "rosa", "lom", "mar", "tor",
		  "cam", "gar", "fres", "bel", "nov", "cas", "luc", "dor", "pan", "bal", "ser",
		  "tri", "ven" },
		24,
		{ "etti", "elli", "ini", "aro", "osa", "ez", "ado", "ato", "oni", "ucci", "anda",
		  "agli", "oro", "es", "ano", "engo" },
		16,
	},
	/* 2: Slavic */
	{
		{ "bor", "vlad", "mir", "jar", "ost", "bel", "rad", "svet", "tich", "vol", "mor",
		  "kam", "zlat", "dub", "gor", "les", "stam", "mil", "nen", "yar", "kras", "nov",
		  "bog", "dan", "iv", "ros", "sta", "vla", "dmi", "ma", "li", "pe" },
		32,
		{ "a", "ia", "na", "usha" },
		4,
		{ "an", "ko", "slav", "en" },
		4,
		{ "o", "ya" },
		2,
		{ "kras", "nov", "bor", "vlad", "mir", "jar", "ostr", "bel", "cher", "zlat", "dub",
		  "gor", "les", "rad", "svet", "tich", "vol", "mor", "kamen", "svob", "vnuk",
		  "med", "skal", "znan" },
		24,
		{ "ov", "ova", "ev", "eva", "enko", "ich", "sky", "ska", "ak", "yuk", "in", "ina",
		  "chuk", "nik", "ovich", "anka" },
		16,
	},
	/* 3: Nordic */
	{
		{ "bjor", "dag", "eir", "fro", "gun", "hal", "ing", "jar", "kje", "lar", "mag",
		  "nils", "odd", "rag", "sig", "tor", "ul", "vig", "yngv", "snor", "hil", "arn",
		  "stein", "ast", "gud", "kris", "tho", "vald", "lif", "mar", "sve", "run" },
		32,
		{ "a", "e", "dis", "i" },
		4,
		{ "ar", "ur", "en", "ve" },
		4,
		{ "o", "ia" },
		2,
		{ "berg", "lund", "stad", "holm", "strand", "dal", "vik", "fjord", "skog", "haug",
		  "sand", "brunn", "nord", "sol", "hild", "ek", "lind", "myr", "sten", "vig",
		  "berg", "heim", "mork", "foss" },
		24,
		{ "sson", "sdottir", "qvist", "gren", "berg", "lund", "strom", "by", "rud", "sen",
		  "man", "feldt", "heim", "dal", "vik", "set" },
		16,
	},
	/* 4: Japanese */
	{
		{ "ak", "har", "kaz", "ken", "mak", "mik", "nao", "rik", "sak", "tad", "tak",
		  "tom", "yas", "yuk", "hik", "rei", "kiy", "shin", "nor", "ryo", "mi", "ka",
		  "to", "yu", "su", "ta", "ha", "shi", "ma", "ru", "i", "o" },
		32,
		{ "ko", "mi", "e", "yo" },
		4,
		{ "o", "to", "ki", "ya" },
		4,
		{ "a", "i" },
		2,
		{ "hara", "yama", "kawa", "mori", "taka", "naka", "matsu", "ishi", "kuro", "shiro",
		  "aoki", "fuji", "hashi", "kubo", "mura", "sato", "sawa", "tani", "wata", "yoshi",
		  "moto", "osawa", "ikeda", "kazan" },
		24,
		{ "da", "ta", "moto", "naka", "zaki", "guchi", "oka", "shima", "uchi", "kami",
		  "shita", "ura", "be", "no", "hara", "mori" },
		16,
	},
	/* 5: West African */
	{
		{ "ade", "chi", "nwa", "obi", "eze", "ama", "ife", "nko", "tun", "bari", "bole",
		  "kalu", "mba", "ndo", "sola", "teye", "wale", "yemi", "zuba", "oka", "femi",
		  "chuk", "nnam", "bola", "eni", "olu", "aba", "kwe", "mbe", "nya", "osi", "tan" },
		32,
		{ "a", "no", "wa", "i" },
		4,
		{ "u", "de", "bo", "e" },
		4,
		{ "", "eo" },
		2,
		{ "oka", "ade", "chi", "nwa", "obi", "eze", "ama", "ife", "nko", "tun", "bari",
		  "bole", "kalu", "mba", "ndo", "sola", "teye", "wale", "yemi", "zuba", "ogun",
		  "nkechi", "bala", "tunde" },
		24,
		{ "nkwu", "kwo", "ndo", "chi", "mba", "le", "ni", "ya", "wu", "ke", "tu", "de",
		  "bo", "sa", "yo", "mo" },
		16,
	},
};

static void append_text(char *buffer, size_t size, size_t *used, const char *text)
{
	size_t length = strlen(text);
	size_t room;

	if (size == 0) {
		return;
	}
	room = size - 1 - *used;
	if (length > room) {
		length = room;
	}
	memcpy(buffer + *used, text, length);
	*used += length;
	buffer[*used] = '\0';
}

static void title_case(char *text)
{
	bool start = true;
	size_t i;

	for (i = 0; text[i]; i++) {
		unsigned char c = (unsigned char)text[i];
		if (c == ' ' || c == '-' || c == '\'') {
			start = true;
			continue;
		}
		if (start) {
			if (c >= 'a' && c <= 'z') {
				text[i] = (char)(c - 'a' + 'A');
			}
			start = false;
		}
	}
}

static bool is_vowel(char c)
{
	return c == 'a' || c == 'e' || c == 'i' || c == 'o' || c == 'u' || c == 'y';
}

/* Rejects a name that would read as a typo: a doubled letter, a vowel running into
   another vowel, or three consonants in a row. */
static bool spelling_ok(const char *text)
{
	size_t length = strlen(text);
	size_t i;
	int run = 0;

	if (length < 3 || length > 12) {
		return false;
	}
	for (i = 1; i < length; i++) {
		if (text[i] == text[i - 1]) {
			return false;
		}
		if (is_vowel(text[i]) && is_vowel(text[i - 1]) && text[i - 1] != 'i') {
			return false;
		}
	}
	for (i = 0; i < length; i++) {
		run = is_vowel(text[i]) ? 0 : run + 1;
		if (run >= 3) {
			return false;
		}
	}
	return true;
}

static void build_given(const name_pool *pool, sci_rng *rng, uint32_t sex, char *out,
			size_t size)
{
	uint32_t attempt;

	out[0] = '\0';
	for (attempt = 0; attempt < 32; attempt++) {
		uint32_t draw = rng_u32(rng, 100);
		uint32_t syllables = draw < 62 ? 2 : draw < 96 ? 1 : 3;
		const char *first = pool->syllables[rng_u32(rng, pool->syllable_count)];
		const char *second = pool->syllables[rng_u32(rng, pool->syllable_count)];
		const char *ending;
		size_t used = 0;

		if (rng_u32(rng, 100) < 78) {
			ending = sex == RG_SCI_SEX_FEMALE
					 ? pool->endings_feminine[rng_u32(rng, pool->feminine_count)]
					 : pool->endings_masculine[rng_u32(rng, pool->masculine_count)];
		} else {
			ending = pool->endings_neutral[rng_u32(rng, pool->neutral_count)];
		}

		out[0] = '\0';
		append_text(out, size, &used, first);
		if (syllables >= 2 && strcmp(first, second) != 0) {
			append_text(out, size, &used, second);
		}
		append_text(out, size, &used, ending);
		if (spelling_ok(out)) {
			title_case(out);
			return;
		}
	}
	strncpy(out, "Ariel", size - 1);
	out[size - 1] = '\0';
}

static void build_family(const name_pool *pool, sci_rng *rng, char *out, size_t size)
{
	uint32_t attempt;

	out[0] = '\0';
	for (attempt = 0; attempt < 32; attempt++) {
		const char *stem = pool->family_stems[rng_u32(rng, pool->family_stem_count)];
		const char *suffix = pool->family_suffixes[rng_u32(rng, pool->family_suffix_count)];
		size_t used = 0;

		out[0] = '\0';
		append_text(out, size, &used, stem);
		append_text(out, size, &used, suffix);
		if (spelling_ok(out)) {
			title_case(out);
			return;
		}
	}
	strncpy(out, "Adeyemi", size - 1);
	out[size - 1] = '\0';
}

static void name_generate_salted(const rg_sci_genome *genome, uint32_t salt, char *out_given,
				 size_t given_size, char *out_family, size_t family_size)
{
	sci_rng rng;
	uint32_t pool;

	if (!genome) {
		if (out_given && given_size > 0) {
			out_given[0] = '\0';
		}
		if (out_family && family_size > 0) {
			out_family[0] = '\0';
		}
		return;
	}

	rng.state = mix64(((uint64_t)genome->seed << 32) ^ (uint64_t)genome->slot ^
			  ((uint64_t)salt * 0x51ED270BC9F7D0B5ull) ^
			  ((uint64_t)RG_SCI_ROSTER_VERSION << 56));
	pool = rng_u32(&rng, 6);

	if (out_given && given_size > 0) {
		build_given(&pools[pool], &rng, genome->sex, out_given, given_size);
	}
	if (out_family && family_size > 0) {
		build_family(&pools[pool], &rng, out_family, family_size);
	}
}

void rg_sci_name_generate(const rg_sci_genome *genome, char *out_given, size_t given_size,
			  char *out_family, size_t family_size)
{
	name_generate_salted(genome, 0, out_given, given_size, out_family, family_size);
}

/* --- genome ---------------------------------------------------------------- */

void rg_sci_genome_derive(rg_sci_genome *out_genome, uint32_t mission_seed, uint32_t slot)
{
	sci_rng rng;
	uint32_t i;

	if (!out_genome) {
		return;
	}
	memset(out_genome, 0, sizeof(*out_genome));
	rng.state = mix64(((uint64_t)mission_seed << 32) ^ (uint64_t)slot ^
			  0xA5A5F00DDEAD11ull);

	out_genome->version = RG_SCI_ROSTER_VERSION;
	out_genome->seed = mission_seed;
	out_genome->slot = slot;

	out_genome->sex = (uint8_t)rng_u32(&rng, RG_SCI_SEX_COUNT);
	out_genome->role = (uint8_t)rng_u32(&rng, RG_SCI_ROLE_COUNT);
	out_genome->speciality = (uint8_t)rng_u32(&rng, 6);

	out_genome->height = rng_word(&rng);
	out_genome->build = rng_word(&rng);
	out_genome->muscle = rng_word(&rng);
	out_genome->shoulder = rng_word(&rng);
	out_genome->hip = rng_word(&rng);
	out_genome->torso = rng_word(&rng);
	out_genome->limb = rng_word(&rng);
	out_genome->neck = rng_word(&rng);
	out_genome->hand = rng_word(&rng);
	out_genome->foot = rng_word(&rng);
	out_genome->age = rng_word(&rng);
	out_genome->posture = rng_word(&rng);
	out_genome->width_bias = rng_word(&rng);

	out_genome->melanin = rng_word(&rng);
	out_genome->undertone = rng_word(&rng);
	out_genome->redness = rng_word(&rng);
	out_genome->freckles = rng_word(&rng);
	out_genome->wrinkles = rng_word(&rng);

	out_genome->hair_style = rng_word(&rng);
	out_genome->hair_colour = rng_word(&rng);
	out_genome->hair_grey = rng_word(&rng);
	out_genome->hair_density = rng_word(&rng);
	out_genome->facial_hair = rng_word(&rng);
	out_genome->brow_thickness = rng_word(&rng);

	out_genome->eye_colour = rng_word(&rng);
	out_genome->iris_size = rng_word(&rng);
	out_genome->pupil_size = rng_word(&rng);

	out_genome->suit_palette = rng_word(&rng);
	out_genome->suit_accent = rng_word(&rng);
	out_genome->gear_variant = rng_word(&rng);
	out_genome->helmet = rng_word(&rng);
	out_genome->glove = rng_word(&rng);

	for (i = 0; i < RG_SCI_FACE_PARAM_COUNT; i++) {
		out_genome->face[i] = rng_word(&rng);
	}

	/* Derived, so nothing downstream has to re-derive it: three build classes with
	   soft boundaries rather than a cut at 0.5. */
	out_genome->build_class = (uint8_t)(out_genome->build < 21845 ? 0
					    : out_genome->build < 43690 ? 1
								       : 2);
	for (i = 0; i < 8; i++) {
		out_genome->reserved[i] = 0;
	}
}

uint32_t rg_sci_genome_hash(const rg_sci_genome *genome)
{
	const unsigned char *bytes;
	uint32_t hash = 2166136261u;
	size_t i;

	if (!genome) {
		return 0;
	}
	bytes = (const unsigned char *)genome;
	for (i = 0; i < sizeof(*genome); i++) {
		hash ^= bytes[i];
		hash *= 16777619u;
	}
	return hash;
}

float rg_sci_genome_hash01(const rg_sci_genome *genome, uint32_t salt, uint32_t index)
{
	uint64_t base;
	uint64_t value;

	if (!genome) {
		return 0.0f;
	}
	base = ((uint64_t)rg_sci_genome_hash(genome) << 20) ^ ((uint64_t)genome->slot << 8) ^
	       (uint64_t)genome->seed;
	value = mix64(base ^ ((uint64_t)salt << 32) ^ (uint64_t)index);
	return (float)(value >> 40) * (1.0f / 16777216.0f);
}

/* --- roster ---------------------------------------------------------------- */

size_t rg_sci_roster_saved_size(uint32_t count)
{
	return 16u + (size_t)count *
			     (sizeof(rg_sci_genome) + RG_SCI_NAME_MAX + RG_SCI_NAME_MAX);
}

bool rg_sci_roster_build(rg_sci_roster *roster, uint32_t mission_seed, uint32_t count)
{
	uint32_t slot;

	if (!roster || count == 0 || count > RG_SCI_MAX_ROSTER) {
		return false;
	}
	memset(roster, 0, sizeof(*roster));
	roster->seed = mission_seed;
	roster->count = count;

	for (slot = 0; slot < count; slot++) {
		rg_sci_genome *genome = &roster->people[slot];
		uint32_t salt = 0;
		bool unique = false;

		rg_sci_genome_derive(genome, mission_seed, slot);
		while (!unique) {
			uint32_t other;
			uint32_t length;

			name_generate_salted(genome, salt, roster->given[slot], RG_SCI_NAME_MAX,
					     roster->family[slot], RG_SCI_NAME_MAX);
			length = (uint32_t)snprintf(roster->full[slot], RG_SCI_FULL_NAME_MAX, "%s %s",
						    roster->given[slot], roster->family[slot]);
			(void)length;
			unique = true;
			for (other = 0; other < slot; other++) {
				if (strcmp(roster->full[other], roster->full[slot]) == 0) {
					unique = false;
					break;
				}
			}
			/* A collision is resolved by re-drawing from a new deterministic salt, so
			   uniqueness is a property of the build, not of luck. */
			salt++;
		}
		snprintf(roster->speciality_name[slot], RG_SCI_SPECIALITY_MAX, "%s",
			 rg_sci_speciality_name((rg_sci_role)genome->role, genome->speciality));
	}
	return true;
}

uint32_t rg_sci_roster_find(const rg_sci_roster *roster, const char *full_name)
{
	uint32_t i;

	if (!roster || !full_name) {
		return RG_SCI_MAX_ROSTER;
	}
	for (i = 0; i < roster->count && i < RG_SCI_MAX_ROSTER; i++) {
		if (strcmp(roster->full[i], full_name) == 0) {
			return i;
		}
	}
	return RG_SCI_MAX_ROSTER;
}

typedef struct {
	char magic[4];
	uint32_t version;
	uint32_t seed;
	uint32_t count;
} roster_header;

bool rg_sci_roster_save(const rg_sci_roster *roster, void *buffer, size_t buffer_size,
			size_t *out_size)
{
	unsigned char *cursor = (unsigned char *)buffer;
	size_t needed;
	uint32_t slot;

	if (!roster) {
		return false;
	}
	needed = rg_sci_roster_saved_size(roster->count);
	if (out_size) {
		*out_size = needed;
	}
	if (!buffer) {
		return true;
	}
	if (buffer_size < needed) {
		return false;
	}

	{
		roster_header header;
		memcpy(header.magic, "RGSR", 4);
		header.version = RG_SCI_ROSTER_VERSION;
		header.seed = roster->seed;
		header.count = roster->count;
		memcpy(cursor, &header, sizeof(header));
		cursor += sizeof(header);
	}

	for (slot = 0; slot < roster->count; slot++) {
		memcpy(cursor, &roster->people[slot], sizeof(rg_sci_genome));
		cursor += sizeof(rg_sci_genome);
		memset(cursor, 0, RG_SCI_NAME_MAX);
		memcpy(cursor, roster->given[slot],
		       strnlen(roster->given[slot], RG_SCI_NAME_MAX - 1));
		cursor += RG_SCI_NAME_MAX;
		memset(cursor, 0, RG_SCI_NAME_MAX);
		memcpy(cursor, roster->family[slot],
		       strnlen(roster->family[slot], RG_SCI_NAME_MAX - 1));
		cursor += RG_SCI_NAME_MAX;
	}
	return true;
}

bool rg_sci_roster_load(rg_sci_roster *roster, const void *buffer, size_t size)
{
	roster_header header;
	const unsigned char *cursor = (const unsigned char *)buffer;
	uint32_t slot;

	if (!roster || !buffer || size < sizeof(roster_header)) {
		return false;
	}
	memcpy(&header, cursor, sizeof(header));
	if (memcmp(header.magic, "RGSR", 4) != 0 ||
	    header.version != RG_SCI_ROSTER_VERSION || header.count > RG_SCI_MAX_ROSTER ||
	    size < rg_sci_roster_saved_size(header.count)) {
		return false;
	}
	cursor += sizeof(header);

	{
		rg_sci_roster loaded;
		memset(&loaded, 0, sizeof(loaded));
		loaded.seed = header.seed;
		loaded.count = header.count;

		for (slot = 0; slot < header.count; slot++) {
			memcpy(&loaded.people[slot], cursor, sizeof(rg_sci_genome));
			cursor += sizeof(rg_sci_genome);
			if (loaded.people[slot].version != RG_SCI_ROSTER_VERSION) {
				return false;
			}
			memcpy(loaded.given[slot], cursor, RG_SCI_NAME_MAX);
			loaded.given[slot][RG_SCI_NAME_MAX - 1] = '\0';
			cursor += RG_SCI_NAME_MAX;
			memcpy(loaded.family[slot], cursor, RG_SCI_NAME_MAX);
			loaded.family[slot][RG_SCI_NAME_MAX - 1] = '\0';
			cursor += RG_SCI_NAME_MAX;
			snprintf(loaded.full[slot], RG_SCI_FULL_NAME_MAX, "%s %s",
				 loaded.given[slot], loaded.family[slot]);
			snprintf(loaded.speciality_name[slot], RG_SCI_SPECIALITY_MAX, "%s",
				 rg_sci_speciality_name((rg_sci_role)loaded.people[slot].role,
							loaded.people[slot].speciality));
		}
		*roster = loaded;
	}
	return true;
}
