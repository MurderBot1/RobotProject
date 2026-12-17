#ifndef RG_SCI_PARTS_H
#define RG_SCI_PARTS_H

/* Internal part generators for the scientist body. Not a public module. */

#include "rg_meshbuild.h"
#include "rg_sci_build.h"

/* Head: the skull surface, the eyes (whites and irises separately so the iris can
 * take its own material), the brows and the hair. `hair` may be NULL. */
void rg_sci_build_head(const rg_sci_frame *frame, rg_mb *head_skin, rg_mb *eye_whites,
		       rg_mb *irises, rg_mb *brows, rg_mb *hair);

/* Torso, neck, arms, hands, legs and feet. */
void rg_sci_build_body_skin(const rg_sci_frame *frame, rg_mb *skin);

/* --- the head surface other parts build against ----------------------------
 *
 * The skull is one displaced loft, so its surface is not an ellipsoid: the nose
 * stands 10-15 mm proud of one, the sockets are recessed, the brow is a ridge.
 * Anything laid over the head — hair, hood, helmet, visor, goggles, a survey hat —
 * has to be positioned against that real surface or it cuts through the face and
 * z-fights a centimetre of skin. These are the only way to ask where the head is.
 *
 * `theta` runs from the face (0) to the back of the skull (pi), positive towards
 * the character's left; `phi` from the crown (0) to under the chin (pi). The point
 * returned is on the displaced skull, moved `offset` metres out along the true
 * surface normal, in rest space. `out_normal` may be NULL.
 */
void rg_sci_head_point(const rg_sci_frame *frame, float theta, float phi, float offset,
		       rg_vec3 *out_point, rg_vec3 *out_normal);

/* Where the eyes sit on that surface, in the same convention, and the eyeball
 * radius. Goggles, visor rims and brow pieces have to be placed against this or
 * they land at the wrong height on the face � which is how a pair of goggles ends
 * up on a forehead. */
void rg_sci_head_eye(const rg_sci_frame *frame, float *out_theta, float *out_phi,
		     float *out_radius);

/* How far the surface rises above its own base ellipsoid within `radius` radians
 * of (theta, phi), in metres. A shell laid over the face has to clear this, not
 * the smooth ellipsoid, or the nose comes through it. */
float rg_sci_head_relief(const rg_sci_frame *frame, float theta, float phi, float radius);

#endif
