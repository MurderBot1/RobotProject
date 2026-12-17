#ifndef RG_SCI_BUILD_H
#define RG_SCI_BUILD_H

/* Internal geometry contract shared by the body generator, the garment generator
 * and the gear generator. Not a public module: nothing outside src/game/sci
 * includes it.
 *
 * Contract
 *  - Everything is in the character's rest space (feet at y = 0, facing -Z), so a
 *    garment built against a body sits on that body no matter which build, height
 *    or posture the person has.
 *  - The torso and limb rings are the single source of cross-section shape. The
 *    body skin, the suit shell and the gear straps all ask for the same ring at the
 *    same parameter with a different outward offset, which is why clothing always
 *    fits and never clips.
 *  - Pure functions of the frame. No allocation, no state.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_meshbuild.h"
#include "rg_sci_appearance.h"
#include "rg_skeleton.h"

typedef struct {
	const rg_sci_appearance *look;
	const rg_skeleton *skeleton;
	/* Rest-pose world transforms, so a builder can find any joint without
	   re-evaluating the chain. */
	rg_transform rest[RG_SKELETON_MAX_BONES];
	/* Skull centre in rest space and its radii; the head generator sets these and
	   hair, helmet and goggles read them. */
	rg_vec3 head_center;
	rg_vec3 head_radii;
} rg_sci_frame;

void rg_sci_frame_init(rg_sci_frame *frame, const rg_sci_appearance *look,
		       const rg_skeleton *skeleton);

/* A point `along` metres down a bone from its joint, in rest space. */
rg_vec3 rg_sci_bone_point(const rg_sci_frame *frame, rg_sci_bone bone, float along);

/* Torso cross-section at parameter t (0 = pelvis floor, 1 = neck base), expanded
 * outward by `offset` metres. `segments` points are written, counter-clockwise seen
 * from above, starting at the front (-Z). */
void rg_sci_torso_ring(const rg_sci_frame *frame, float t, float offset, uint32_t segments,
		       rg_vec3 *out);

/* Limb cross-section: `t` from 0 at the bone's joint to 1 at its far end, radius
 * taken from the appearance for that limb, scaled by radius_scale, expanded by
 * offset. Points run counter-clockwise around the bone's axis, starting on the
 * lateral side. */
void rg_sci_limb_ring(const rg_sci_frame *frame, rg_sci_bone bone, float t, float radius_scale,
		      float offset, uint32_t segments, rg_vec3 *out);
float rg_sci_limb_radius(const rg_sci_frame *frame, rg_sci_bone bone, float t);

/* Bone-local axis frame at parameter t: the frame's Y is along the bone (towards its
 * far end), X is lateral and Z is the bone's front. */
void rg_sci_limb_frame(const rg_sci_frame *frame, rg_sci_bone bone, float t, rg_vec3 *out_origin,
		       rg_vec3 *out_axis, rg_vec3 *out_right, rg_vec3 *out_front);

/* Height of the highest point of the shoulders, for straps that have to clear them. */
float rg_sci_shoulder_height(const rg_sci_frame *frame);

/* --- part builders, each filling one builder so one material is one draw --- */
void rg_sci_build_suit(const rg_sci_frame *frame, rg_mb *mb);
void rg_sci_build_boots(const rg_sci_frame *frame, rg_mb *mb);
void rg_sci_build_gloves(const rg_sci_frame *frame, rg_mb *mb);
void rg_sci_build_gear(const rg_sci_frame *frame, rg_mb *mb);
void rg_sci_build_helmet(const rg_sci_frame *frame, rg_mb *mb);
/* Accent-coloured trims, insignia and the team stripe, kept separate so they can be
 * drawn with the accent material. */
void rg_sci_build_accents(const rg_sci_frame *frame, rg_mb *mb);

#endif
