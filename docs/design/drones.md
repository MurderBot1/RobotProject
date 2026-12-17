# Drones

The player launches drones to scout for the scientists and to help them. A drone is
a machine with mass, four counter-rotating rotors, four fixed cameras and two
optional modules. The player flies it directly, or lets one of four autonomy modes
fly it and takes over at any moment.

This document is the specification for `src/core/drone/`. It says what the flight
model, the cameras, the modules and the autonomy do, and how each is proven.
`docs/architecture.md` §11.3 is the contract I consume; this is what I own.

## Why the code lives in `src/core/drone/`

`rgcore`'s file glob is `src/core/**.c`, and `rgtests` links `rgcore` and nothing
else. Putting the drone logic there means the flight model, the camera rig, the
module behaviour and the autonomy are all exercised by the console test runner on
a CI machine with no GPU and no desktop, and no build-script edit is needed to get
them there. The device-side pieces (mesh upload, mixer voices, view registration)
are adapters that live with the game and are added when their headers land.

The module never allocates, never touches a device, and never reads a clock. The
game hands it a constant `1/60 s` step inside the fixed tick, as §7 requires.

## 1. Flight model

A quadrotor, not a free camera. State is position, velocity, orientation
quaternion, body-frame angular velocity, four rotor throttle levels, and the wind
velocity the world is currently blowing at the drone.

**Thrust.** Each rotor produces force along body `+Y`, linearly in its (lagged)
throttle. Total thrust vector is `sum(t_i) * up_body`, so tilting the machine
translates and tilting costs altitude — the coupling that makes it feel like mass.

**Rotor lag.** Commanded throttle is filtered into rotor throttle with a
first-order lag (`rotor_response`, per second). A collective demand therefore takes
visible time to arrive, and a hard yank cannot be infinite.

**Mixing.** The attitude controller asks for a body torque and a collective. A
quad-X mixer turns that into four rotor throttles through the physical moment arms
(front rotors pitch, left rotors roll, the counter-rotating diagonal pairs yaw).
The mixer is solved in closed form and saturated per rotor, so the machine loses
attitude authority before it loses thrust, exactly like a real quad.

**Attitude.** Cascaded: stick deflection sets a tilt *target* (roll/pitch clamped to
`tilt_max`), the yaw stick sets a heading *rate* that is integrated into a heading
target. A quaternion PD on the attitude error plus a rate damping term produces
body torque, clamped to the airframe's authority. Modules change the inertia
tensor, so the same torque produces less angular acceleration with a turret fitted.

**Drag.** Anisotropic quadratic drag against *air* velocity, so a drone pointed into
a 12 m/s wind reaches a slower ground speed upwind than downwind, and so the
terminal velocity is finite in every direction. Angular velocity is damped too —
the machine does not spin forever.

**Gravity** is applied by the physics layer, not here; this module reports the force
it wants and the adapter applies it. Lift and drag come from that layer already:
`rg_drone_forces_eval` calls `rg_phys_thrust_force` for the thrust vector and
`rg_phys_drag_force` twice over the body-local air velocity, once with the horizontal
cross-section and once with the vertical, taking each axis' component from the call
that has its area. So there is one definition of the lift and drag laws in the engine,
and `tests/test_drone_physics.c` pins the airframe's forces to it — if either side
changes its convention, that test fails rather than the handling drifting quietly.

**Mass and inertia from modules.** Hull mass plus whatever is fitted. The inertia
tensor is a box plus point masses at the module mounts (parallel axis), which is
why a scanner on top or a turret underneath changes handling measurably, not just
on paper.

## 2. Four cameras

One camera per direction: forward, back, left, right. Each is a real feed the
player can switch into; switching sets the active view, so the audio listener
follows (§10 of the architecture).

Each camera is mounted on a stabilised gimbal:

- **Horizon locked.** The camera's up vector is world up, so roll never enters the
  feed. A drone banking into a gust does not make its pilot seasick.
- **Slew-limited pitch.** The camera's pitch follows the airframe's pitch through a
  critically damped second-order spring with a rate limit, so a gust produces a
  slow nod instead of a shake.
- **Two modes per camera:** `STABILISED` (the default, as above) and `LOCKED`
  (rigid to the airframe), which the player can toggle per camera for a more raw
  feel.

The camera's world pose is fully determined by the drone's pose and the camera's
own gimbal state, so view and projection matrices are pure and tested headless.
Camera pitch stays within 4° of level in a 12 m/s gust — that is the acceptance
test for "usable in wind".

**Switching is a view switch.** `rg_drone_view_register` puts one `RG_VIEW_DRONE`
view into the engine's view stack per feed, with only the active feed enabled, and
`rg_drone_view_switch` moves the active view and the drone's camera choice together
so they cannot disagree. The renderer, the HUD and the audio listener therefore all
follow the feed the player is in, without any of them knowing what a drone is.
`rg_drone_view_sync` copies the four stabilised poses into their views once per
frame.

## 3. Two module slots, four states

| Slot | Module | Mass | Where |
| --- | --- | --- | --- |
| top | scanner | 1.1 kg | above the hull, ahead of the CoM |
| bottom | turret | 2.4 kg | under the hull, behind the CoM |

That gives exactly four states — both, scanner only, turret only, neither — and
each state changes four things at once:

- **geometry**: the module's parts appear in the drone's part list (§5), and the
  drone's bounding box and hard-point set change with them
- **mass and inertia**: total mass and the inertia tensor, so hover throttle,
  climb rate and angular response all differ
- **function**: the scanner sweeps and reports contacts; the turret aims and fires
- **handling**: the turret's recoil is a real impulse at the muzzle offset, so
  firing while hovering visibly jolts the machine

**Scanner.** Sweeps a fan in azimuth across ±70° at `sweep_rate`, in front of the
drone's heading, with a range of 90 m and a narrow elevation fan. Contacts are
supplied by the game as candidate points; the scanner decides what it sees by
range, bearing within the current sweep phase, and an optional occlusion ray. It
reports each contact's identity, position, range and bearing, and the time it was
first seen, so the HUD can show new versus tracked contacts. The sweep is state, so
it is deterministic and testable.

**Turret.** A two-axis gimbal with limited arcs (yaw ±120°, pitch −80°…+15°
relative to the airframe), rate-limited slew, and lead computation for a moving
target. It fires on a cooldown with a small cone of spread, consumes ammunition,
and produces a muzzle point and direction for the game to trace. Recoil is applied
to the airframe through the muzzle offset.

## 4. Autonomy the player can override

Four modes, each producing the same `rg_drone_input` a stick would, so the
autopilot is a virtual pilot rather than a second flight path:

| Mode | Behaviour |
| --- | --- |
| HOLD | station-keep at a world point: position PID to tilt demand, altitude PID to collective |
| ORBIT | hold a circle of given radius and height around a point, tangential heading |
| FOLLOW | hold a trailing offset from a moving world position, looking at it |
| RETURN | fly to the home point, then become HOLD |

Any stick deflection above the dead zone — including the collective — cancels
autonomy on that very tick, and it stays cancelled: only an explicit mode request
gives the machine back. A nudge must not silently resume the autopilot
mid-manoeuvre.

Station keeping in wind is the part that has to be engineered rather than tuned.
The position loop leans the airframe into an acceleration demand, and on top of
that the autopilot feeds forward the wind: holding station in a wind means flying
at an airspeed equal to it, which costs exactly the drag the airframe would feel at
that speed. That feed-forward is evaluated from the drone's own drag area and
mass, so it is the same quadratic law the flight model applies and not a tuned
gain. With it, a 12 m/s crosswind gusting to 18 m/s holds the machine inside 1.9 m
of its anchor; without it the same wind parks it 3.4 m downwind with the position
integrator pinned at its limit.

## 5. Geometry

Everything is generated. The body is a hull plate, four arms, four rotor nacelles,
a landing skid frame and a gimbal ball per camera; the scanner is a drum on a
gimbal with a lens band; the turret is a yoke, a barrel, a magazine block and a
muzzle brake.

The geometry is described as a **declarative part list** — primitive kind,
transform, dimensions, material slot, and the module state a part requires — which
the generator (`rg_mesh_gen` once it lands) turns into vertices. Two reasons:
the part list is testable headless (part counts per state, bounding box, hard
points, rotor hub positions), and it keeps my geometry out of the mesh generator's
job. Rotor blades spin from the rotor throttle, so the rotors visibly respond to
the flight model.

**Triangles.** `rg_drone_mesh` expands the part list into `rg_vertex` arrays for the
renderer: positions, normals, UVs and tangents, generated one primitive at a time
through the asset layer's primitive generator and transformed into body space, with
rotor-driven parts spun about their hub at the current blade phase and counter-rotating
pairs turning the other way. The vertices of each material slot are contiguous and each
slot's indices are relative to that slot's own first vertex, so the renderer draws the
drone as nine meshes with nine generated materials and never branches per triangle.
It is device-free and rebuilt from state, so the tests check it headless: every slot is
consistent, indices stay inside their slot, normals and tangents are unit length and
not parallel, the shell does not move when the rotors turn while the blades do, the
triangle count grows with the modules, and the triangles occupy exactly the box the
part list declares.

## 6. Audio

Thruster audio is one voice per drone, driven by `rg_synth_patch_thruster` with
the fundamental frequency and amplitude derived from the mean rotor speed and the
rotor differential, plus the doppler from the drone's velocity. The module emits
the parameters (`rg_drone_audio`) and `rg_drone_voices` feeds the mixer, so the
synthesis path stays device-free and testable.

One voice, not four: the rotors sit inside 0.34 m, which no listen range the
player hears them from can resolve into separate sources, and the differential
between them already reaches the patch as `noise_mix`.

The mixer has no per-voice parameter automation — a voice's patch is fixed when it
starts — so a continuous rotor level cannot be retuned mid-voice. `rg_drone_voices`
therefore quantises the mean rotor throttle into eight levels and starts a new
voice only when the bucket changes. The outgoing voice is stopped, which runs the
patch's 0.12 s release while the replacement attacks over 0.03 s, so a level change
is a crossfade and the mixer never holds more than the two voices of a transition.
The bucket is the only reason a drone restarts its voice: a held level costs
nothing, and the rig was written this way rather than adding automation to the
mixer because `rg_mixer.c` belongs to ROBO-5 and a per-voice retune would need
phase-continuous re-derivation inside the render thread. If ROBO-5 later adds
`rg_mixer_set_voice_patch`, the bucket in `rg_drone_voice_level` is the one line
that would change.

## 7. What is proven headless

- hover, climb, descent, top speed, drag and terminal velocity
- attitude response time, yaw rate, and the tilt limit
- module mass/inertia ordering across the four states
- wind rejection: the camera stays level and the drone holds station within a
  bounded radius in a gusting crosswind
- all four cameras: pose, view matrix, horizon, pitch limit, mode toggle, switching
- scanner sweep determinism, detection range and bearing, first-seen time
- turret gimbal arcs, slew rate, lead, fire cadence, ammunition, recoil coupling
- all four autonomy modes converging on their setpoint from a disturbed start, and
  player override cancelling them
- part list per module state: counts, bounding box, rotor hubs, muzzle point
- the four feeds registered as engine views, switching between them, and each view
  agreeing with its camera's pose and forward vector
- stick response independent of heading: the same pitch stick drops the nose at
  every heading, which is the regression test for body-frame attitude integration
- determinism: the same inputs replay to the same state bit-for-bit

Measured on the empty airframe, all from the same fixed-step model:

| modules fitted | mass | hover throttle | full climb | top speed (no wind) |
| --- | --- | --- | --- | --- |
| none | 4.60 kg | 0.35 | 21.2 m/s | 17.3 m/s |
| scanner | 5.70 kg | 0.44 | 19.8 m/s | 19.2 m/s |
| turret | 7.00 kg | 0.54 | 17.8 m/s | 21.1 m/s |
| both | 8.10 kg | 0.62 | 15.8 m/s | 22.6 m/s |

Top speed rises with mass because the machine is thrust-limited, not tilt-limited:
a heavier drone must make more total thrust to hold altitude at the same tilt, so
it also pushes harder horizontally. In a 12 m/s wind the same airframe makes
5.4 m/s of ground speed into the wind and 29.3 m/s with it, which is the property
that makes wind feel like weather rather than a constant offset.

## 8. Decisions taken with the Captain

- **Full view switch, no simultaneous game viewports.** The player flies one feed at
  a time and switching is a view switch; the map view is where everything is seen at
  once. No split-screen and no picture-in-picture game views.
- **Ammunition is per drone**, in its own magazine, drawn from the same ammunition
  family as the robot's hand weapons so tracers, audio and impacts are shared. It is
  resupplied by the robot or a rover. There is no global pool: a drone must not eat
  the player's rifle rounds.
- **Power is not modelled.** `rg_drone_state.charge` exists, never drains, and
  `rg_drone_charge_drain` is the single hook where drainage and a return-to-base
  policy would live if the game ever wants them. Nothing else reads it.
