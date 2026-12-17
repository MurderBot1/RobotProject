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

#endif
