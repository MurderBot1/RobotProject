#ifndef RG_SKELETON_H
#define RG_SKELETON_H

/* A deformable skeleton: rigid bones with rest rotations, forward kinematics,
 * joint limits and skinning matrices. This is the piece the foundation does not
 * have (`docs/architecture.md` §12 leaves skinning to the feature threads), kept
 * generic so the scientists, the aliens and anything else fleshy share one
 * implementation instead of three private rigs.
 *
 * Contract
 *  - Rest frames carry a position *and* a rotation, because flesh is not a
 *    translation-only chain: an arm in a relaxed A-pose has a real rest twist.
 *  - A bone points along **-Y** in its own frame, matching the robot's rig
 *    convention, so a limb hanging straight down has an identity rest rotation.
 *  - A pose is one local rotation delta per bone plus a root offset. Local =
 *    translate(rest.position) * rotate(rest.rotation * pose.rotation), so a pose
 *    rotation is expressed in the bone's own rest frame and bone lengths are
 *    invariant under any pose.
 *  - Limits are swing/twist, not Euler: pose quaternions are decomposed into a
 *    twist about the bone axis (-Y) and a swing, and each is clamped. No gimbal
 *    lock, no order argument to get wrong.
 *  - Pure maths, no allocation, no I/O, deterministic: the same skeleton and pose
 *    always produce bit-identical world transforms. Values are plain data owned
 *    by the caller; the same skeleton may be evaluated on any number of threads
 *    at once.
 *
 * Threading: evaluate per entity on whichever thread owns the entity. Nothing
 * here is shared mutable state.
 *
 * Allocation: none. All arrays are caller storage sized by RG_SKELETON_MAX_*.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"

#define RG_SKELETON_MAX_BONES 64
/* Influences per vertex a skinned mesh may use; the skeleton's weight solve never
   writes more than this many candidates even if a caller asks for more. */
#define RG_SKELETON_MAX_INFLUENCES 4
#define RG_SKELETON_MAX_SOCKETS 16
#define RG_SKELETON_NONE 0xFFu

typedef struct {
	uint8_t parent; /* RG_SKELETON_NONE for the root */
	/* Rest transform in the parent's frame. Scale is always 1. */
	rg_transform rest;
	/* Distance from this joint to its primary child, i.e. the bone's own length.
	   Leaf bones use their visual extent so capsules cover them. */
	float length;
	/* Capsule radius used by automatic skin weighting and by hit tests. */
	float radius;
	/* Joint limits, radians. swing = maximum total deviation from rest, twist =
	   maximum rotation about the bone's own -Y axis. */
	float limit_swing;
	float limit_twist;
	/* 0 disables the bone as a skin-weight candidate (helpers, sockets-only). */
	uint8_t bind;
} rg_skeleton_bone;

typedef struct {
	rg_skeleton_bone bones[RG_SKELETON_MAX_BONES];
	uint32_t count;
	/* Named attachment points: a bone plus an offset in that bone's local frame. */
	uint8_t socket_bone[RG_SKELETON_MAX_SOCKETS];
	rg_vec3 socket_offset[RG_SKELETON_MAX_SOCKETS];
	uint32_t socket_count;
	/* Rest-pose height of the highest point, metres. Used to scale HUD labels,
	   camera framing and the render harness. */
	float height;
} rg_skeleton;

typedef struct {
	rg_quat rotation[RG_SKELETON_MAX_BONES];
	/* Root translation in world space; the animator writes the capsule-derived
	   position here so the mesh and the collision capsule never disagree. */
	rg_vec3 root_position;
} rg_pose;

/* --- construction --- */
/* Clears to an empty skeleton with every bone parented to NONE and no limits. */
void rg_skeleton_reset(rg_skeleton *skeleton);

/* Appends a bone and returns its index, or RG_SKELETON_NONE when full or when
 * `parent` is out of range (a child may never precede its parent). */
uint8_t rg_skeleton_add_bone(rg_skeleton *skeleton, uint8_t parent, rg_vec3 rest_position,
			     rg_quat rest_rotation, float length, float radius, float limit_swing,
			     float limit_twist);

uint8_t rg_skeleton_add_socket(rg_skeleton *skeleton, uint8_t bone, rg_vec3 local_offset);

/* --- posing --- */
void rg_skeleton_pose_rest(const rg_skeleton *skeleton, rg_pose *pose);

/* World transform per bone, parents before children. `out_world` holds
   `skeleton->count` entries. */
void rg_skeleton_evaluate(const rg_skeleton *skeleton, const rg_pose *pose,
			  rg_transform out_world[]);

/* Local transform of one bone; same rule as the evaluate pass. */
rg_transform rg_skeleton_local(const rg_skeleton *skeleton, const rg_pose *pose, uint32_t bone);

/* World transform of a socket, given already-evaluated world transforms. */
rg_transform rg_skeleton_socket(const rg_skeleton *skeleton,
				const rg_transform world[RG_SKELETON_MAX_BONES], uint32_t socket);

/* Clamps every pose rotation to its bone's limits, in place. Returns true when
   nothing had to be clamped. */
bool rg_skeleton_clamp_pose(const rg_skeleton *skeleton, rg_pose *pose);

/* Rest-pose world position of a bone, from the table alone (no pose needed). */
rg_vec3 rg_skeleton_rest_position(const rg_skeleton *skeleton, uint32_t bone);

/* --- skinning --- */
/* Inverse bind matrices from the rest pose: `out` holds `skeleton->count`
   matrices and is what `rg_skin_deform` composes with a live pose. */
void rg_skeleton_inverse_bind(const rg_skeleton *skeleton, rg_mat4 out_inverse_bind[]);

/* skin[i] = world[i] * inverse_bind[i]. `scratch_inverse_bind` may be NULL only if
   the caller already owns the bind matrices; passing both is the normal path. */
void rg_skeleton_skinning_matrices(const rg_skeleton *skeleton,
				   const rg_transform world[RG_SKELETON_MAX_BONES],
				   const rg_mat4 inverse_bind[RG_SKELETON_MAX_BONES],
				   rg_mat4 out_skin[RG_SKELETON_MAX_BONES]);

/* Blended skin weight for one point, used by the automatic binding and by
   anyone attaching a prop to the body. Fills the best `count` (<= 4) bones,
   sorted by descending weight, normalised to 1. Returns the number written. */
uint32_t rg_skeleton_weights_for_point(const rg_skeleton *skeleton,
				       const rg_transform world[RG_SKELETON_MAX_BONES],
				       rg_vec3 point, uint32_t count, uint16_t out_bones[4],
				       float out_weights[4]);

/* True when `point` is inside the bone capsule chain grown by `margin`. Used for
   targeting and for self-intersection checks. */
bool rg_skeleton_contains_point(const rg_skeleton *skeleton,
				const rg_transform world[RG_SKELETON_MAX_BONES], rg_vec3 point,
				float margin);

/* Bone capsule segment in world space (joint origin to joint origin + length
   along the bone's own axis). */
void rg_skeleton_bone_segment(const rg_skeleton *skeleton, uint32_t bone,
			      const rg_transform world[RG_SKELETON_MAX_BONES],
			      rg_vec3 *out_start, rg_vec3 *out_end);

#endif
