#ifndef RG_DRONE_INTERNAL_H
#define RG_DRONE_INTERNAL_H

/* Private to src/core/drone. The step pipeline is split across four files so each
 * one stays readable; these are the calls the flight step makes into them, in the
 * order it makes them. No other file outside src/core/drone includes this header.
 */

#include "drone/rg_drone.h"

/* Resolves who is flying this step: the player's sticks, or the autopilot when it
 * is engaged and the sticks are quiet. Also advances engagement state. */
void rg_drone_resolve_input(rg_drone *drone, const rg_drone_input *input, float dt,
			    rg_drone_input *out);

/* Aims, fires and accumulates recoil. */
void rg_drone_turret_update(rg_drone *drone, float dt);

/* Sweeps the scan fan. Contacts are rebuilt by rg_drone_scan, not here. */
void rg_drone_scanner_update(rg_drone *drone, float dt);

/* Stabilised gimbals for the four feeds, from the airframe pose. */
void rg_drone_cameras_update(rg_drone *drone, float dt);

/* The four rotor throttles and the body torque the control law wants. */
void rg_drone_control(const rg_drone *drone, const rg_drone_input *input, rg_vec3 *out_torque,
		      float out_rotor[RG_DRONE_ROTOR_COUNT], float *out_collective);

/* Airframe yaw in radians, 0 = looking along -Z. */
float rg_drone_heading_of(rg_quat orientation);

/* Hard points shared by the module behaviour and the part list, so the ray origin
   and the drawn surface cannot drift apart. */
#define RG_DRONE_SCANNER_LENS_REACH 0.09f
/* 0.42 m from the yoke: enough that the barrel tip clears the chin fairing and the
   gun is visible past the nose, which is what makes the turret state read at a
   glance. The part list and the firing point read the same number. */
#define RG_DRONE_MUZZLE_REACH 0.42f

/* The body-frame offset of the scanner lens and the turret muzzle, or false. */
bool rg_drone_scanner_mount(const rg_drone *drone, rg_vec3 *out);
bool rg_drone_turret_mount(const rg_drone *drone, rg_vec3 *out);

#endif
