#ifndef RG_GAME_ROBOT_RIG_H
#define RG_GAME_ROBOT_RIG_H

/* The player robot's skeleton: 23 rigid bones, forward kinematics, joint limits,
 * sockets and two-bone IK.
 *
 * Contract
 *  - Frames are translation-only: a bone's local frame is its parent's frame
 *    moved by rest_offset and NOT rotated. A pose rotation is therefore a
 *    deviation from rest, expressed in a frame that is axis-aligned with the
 *    world when the robot stands at rest facing -Z (+Y up, +X right).
 *  - A bone points along -Y in its own frame (arms and legs hang, the spine
 *    stacks upward from the pelvis whose children are offset upward). IK uses
 *    that rest direction.
 *  - Rotations are applied about each joint's own origin, so bone lengths are
 *    invariant under any pose; the tests assert it.
 *  - Pure maths, no allocation, no I/O. Deterministic: the same pose always
 *    produces bit-identical world transforms.
 *  - Threading: rigs and poses are plain data owned by the caller. Evaluate on
 *    whichever thread owns them; no state is shared between calls.
 */

#include <stdbool.h>
#include <stdint.h>

#include "rg_math.h"

#define RG_BONE_COUNT 23

typedef enum {
	RG_BONE_ROOT = 0, /* pelvis, the pose root */
	RG_BONE_SPINE_LOW,
	RG_BONE_SPINE_MID,
	RG_BONE_SPINE_HIGH,
	RG_BONE_NECK,
	RG_BONE_HEAD,
	RG_BONE_CLAVICLE_L,
	RG_BONE_UPPERARM_L,
	RG_BONE_FOREARM_L,
	RG_BONE_HAND_L,
	RG_BONE_CLAVICLE_R,
	RG_BONE_UPPERARM_R,
	RG_BONE_FOREARM_R,
	RG_BONE_HAND_R,
	RG_BONE_BACKPOD,
	RG_BONE_CANNON_YAW,
	RG_BONE_CANNON_PITCH,
	RG_BONE_THIGH_L,
	RG_BONE_SHIN_L,
	RG_BONE_FOOT_L,
	RG_BONE_THIGH_R,
	RG_BONE_SHIN_R,
	RG_BONE_FOOT_R,
} rg_bone_id;

/* RG_BONE_NONE marks the pelvis as the root in a bone table. */
#define RG_BONE_NONE 0xFFu

typedef enum {
	RG_SIDE_LEFT = 0,
	RG_SIDE_RIGHT = 1,
} rg_side;

/* Sockets are named points on the rig that other systems attach to: muzzles,
 * grips, the head camera and the back cannon's yoke. */
typedef enum {
	RG_SOCKET_HEAD_CAMERA = 0,
	RG_SOCKET_CHEST,
	RG_SOCKET_HAND_L,
	RG_SOCKET_HAND_R,
	RG_SOCKET_MUZZLE_ARC_L,
	RG_SOCKET_MUZZLE_PULSE_R,
	RG_SOCKET_MUZZLE_CANNON,
	RG_SOCKET_CANNON_YOKE,
	RG_SOCKET_FOOT_L,
	RG_SOCKET_FOOT_R,
	RG_SOCKET_COUNT,
} rg_socket_id;

typedef struct {
	uint8_t parent;
	/* Joint origin in the parent's frame at rest. */
	rg_vec3 rest_offset;
	/* Distance from this joint to its child joint, i.e. the bone's own length.
	   Leaf bones use their visual extent. */
	float length;
	/* Per-axis local rotation limits, radians, applied in the bone's own frame. */
	rg_vec3 limit_min;
	rg_vec3 limit_max;
	/* Capsule radius used by the mesh builder and by melee/self-collision
	   probes; 0 on bones that are never probed. */
	float radius;
	/* A hinge is a revolute joint about the bone's own X axis whose travel can
	   exceed a right angle (elbow, knee, the cannon's elevation). Euler limits
	   cannot express that, so a hinge clamps the rotation's own angle against
	   limit_min.x/limit_max.x and drops any yaw or roll. First cut for a hinge is
	   0, which selects the per-axis Euler clamp. */
	uint8_t hinge;
} rg_bone;

typedef struct {
	rg_bone bones[RG_BONE_COUNT];
	/* Socket attachment: bone plus offset in that bone's local frame. */
	uint8_t socket_bone[RG_SOCKET_COUNT];
	rg_vec3 socket_offset[RG_SOCKET_COUNT];
	float height; /* rest-pose head height above the ground, metres */
} rg_rig;

typedef struct {
	rg_quat local[RG_BONE_COUNT];
	/* Root translation in world space; the animator writes the capsule-derived
	   position here so the mesh and the capsule never disagree. */
	rg_vec3 root_position;
} rg_pose;

/* Fills the canonical humanoid table. */
void rg_rig_init(rg_rig *rig);

/* Every local rotation to identity and the root at the origin. */
void rg_rig_pose_rest(rg_pose *pose);

/* Bone world transforms, parent before child, one pass. out_world is indexed by
   rg_bone_id and must hold RG_BONE_COUNT entries. */
void rg_rig_evaluate(const rg_rig *rig, const rg_pose *pose,
		     rg_transform out_world[RG_BONE_COUNT]);

/* Clamps every local rotation of a pose to its bone's limits, in place.
   Returns true when nothing had to be clamped. */
bool rg_rig_clamp_pose(const rg_rig *rig, rg_pose *pose);

/* World transform of a socket, given world transforms already evaluated. */
rg_transform rg_rig_socket(const rg_rig *rig, const rg_transform world[RG_BONE_COUNT],
			   rg_socket_id socket);

/* Rest-pose world position of a bone, from the table alone. */
rg_vec3 rg_rig_rest_position(const rg_rig *rig, rg_bone_id bone);

/* Two-bone IK: places the middle joint of a limb so the end joint reaches
   target_world. `pole_world` is a point the middle joint bends towards (knees
   forward, elbows out and back). Writes the local rotations of the upper and
   lower bone in `pose` and leaves the rest of the pose untouched.
   Returns false when the target is further than the limb can reach, after
   straightening the limb as far as it goes; callers use the return value to
   decide whether to show a "cannot reach" state, never to skip the solve. */
bool rg_rig_solve_two_bone(const rg_rig *rig, rg_pose *pose, rg_bone_id upper,
			   rg_bone_id lower, rg_bone_id end, rg_vec3 target_world,
			   rg_vec3 pole_world);

/* The limb names for rg_rig_solve_two_bone, so call sites read as intent. */
typedef struct {
	rg_bone_id upper;
	rg_bone_id lower;
	rg_bone_id end;
} rg_limb;

rg_limb rg_rig_arm(const rg_rig *rig, rg_side side);
rg_limb rg_rig_leg(const rg_rig *rig, rg_side side);

/* Aim: rotates the spine chain and head so the head's forward axis points at
   `forward_world` as closely as the limits allow, splitting yaw between spine
   and neck. Writes spine_low..head and returns how much of the requested yaw
   the spine took. */
float rg_rig_aim(const rg_rig *rig, rg_pose *pose, rg_vec3 forward_world);

/* True when `point` is inside the rig's capsule chain, used by the map view and
   by self-collision checks. */
bool rg_rig_contains_point(const rg_rig *rig, const rg_transform world[RG_BONE_COUNT],
			   rg_vec3 point, float margin);

#endif
