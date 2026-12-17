# The humanoid robot

The player is the robot, so it is the object the camera spends every frame on and
the silhouette every scientist and every alien reads first. This is the spec for
its rig, its three weapons, its first-person presentation, and the map view it
switches out of into drones and rovers. It follows `docs/architecture.md`: it
consumes `rg_math`, `rg_mem`, `rg_views_*`, `rg_asset_*`, `rg_phys_character_*`
and `rg_mixer_play`, and adds no dependency of its own.

Everything here is headless logic in `rgcore` except the device-facing adapters,
so the rig maths, weapon fire logic and view transitions are all covered by
`bin/Release/rgtests.exe` on a machine with no GPU.

## Shape

1.86 m to the top of the head, 2.33 m to the tip of the stowed cannon, long-limbed
and narrow-waisted so it reads as a machine built to
reach into places a scientist cannot, not as a person in armour. Flat-panelled
hulls, exposed actuators at every joint, one continuous spine rail with a
vehicle-grade radiator fin down each side of the back between pelvis and
shoulder blades. The head is a low wedge with a single horizontal sensor bar
(no face), pivoting on a gimbal neck.

What breaks the silhouette, deliberately, and why the robot is recognisable at
40 m in fog:

- **Both forearms** carry the built-in weapons as an over-sized gauntlet: the
  left one is a wide-mouthed emitter (bulbous, glowing when charged), the right
  one a slim rotary pulse rifle with a long thin barrel past the fist. They are
  visually different lengths on purpose — an asymmetric silhouette reads twice
  as fast as a symmetric one.
- **The back cannon** is the big shape: a 0.95 m barrel in a yoke mount riding
  on the radiator spine, canted up and over the right shoulder when stowed and
  swinging down to fire. That mount is the highest point on the character at
  2.33 m and the only thing that can be seen over cover.

## Skeleton

22 bones, all rigid parts (no smooth skinning — this is a robot, so each hull
belongs to exactly one bone and joints read as metal gaps):

```
root(pelvis)
  spine_low -> spine_mid -> spine_high -> neck -> head
    clavicle_l -> upperarm_l -> forearm_l -> hand_l
    clavicle_r -> upperarm_r -> forearm_r -> hand_r
  backpod -> cannon_yaw -> cannon_pitch
  thigh_l -> shin_l -> foot_l
  thigh_r -> shin_r -> foot_r
```

Each bone carries a rest offset in parent space, a rest rotation, a length and a
per-axis limit set. A pose is one local rotation per bone plus a root offset;
`rg_rig_evaluate` walks the hierarchy once and writes a world transform per bone,
which is what both the mesh assembly and the socket lookups read.

Sockets (`rg_rig_socket`) give the muzzle, the magazine/exhaust and the two
hand grips as world transforms, so the weapon code never hardcodes an offset.

## Animation

No clip data exists and none will: poses are functions of state. One animator
takes a compact state block (planar velocity, turn rate, crouch fraction, aim
yaw/pitch, gait phase, recoil per weapon, deploy fraction) and writes a pose:

- **Idle**: slow servo drift on the spine and head, one incommensurate LFO per
  joint so it never visibly loops, plus a 2.5 s breathing tremble in the
  shoulders.
- **Locomotion**: phase advances with distance travelled divided by stride
  length, not with time, so the feet do not skate when speed changes. Legs are
  solved with two-bone IK onto foot targets, so slopes and steps are handled by
  the same code as flat ground.
- **Aim**: the spine twists up to 25° of the look yaw and the head covers the
  rest; shoulders rotate toward the aim pitch so the arms do not detach from the
  eyeline as the player looks up or down.
- **First person arms** are a separate presentation rig: only clavicle through
  hand, driven by the same solver, with recoil, sway (a lagged version of the
  look delta) and a settle spring back to rest.

Claimed and tested: bone lengths preserved, IK reach clamps, feet stay on the
terrain under the capsule, head stays within 8° of level while the torso leans,
pose output is deterministic, and no joint exceeds its limit.

## Weapons

Three, and they are three different feelings rather than three damage numbers.

| | Left hand: arc emitter | Right hand: pulse rifle | Back: linear cannon |
| --- | --- | --- | --- |
| Role | close defence | general purpose | deleting one thing |
| Fire | full auto, 6/s | 3/s, full auto | deploy 0.45 s + charge 0.55 s, then 1.6 s |
| Spread | 1.4° base, blooms fast | 0.35°, tight bloom | 0.04° |
| Range | 14 m, hard falloff from 6 to 12 m | 70 m, falloff 28 to 55 m | 160 m, no falloff |
| Recoil | small, lateral | moderate, vertical | 3× vertical, shoves the view |
| Cost | vent heat, clears in about 0.4 s | energy cell, 30 units, 22/s recharge | 2.2 s hard cycle |

- **Heat and energy replace magazines** on the hands, so there is no reload
  animation to hide a mechanical problem behind. The cannon has a deploy cycle:
  0.45 s folding out over the right shoulder, then charge, then a 0.7 s kick back
  into the shoulder before it can fire again.
- **Fire feel** is a per-weapon spring-damper: every shot adds angular impulse to
  the view and to the arm rig, and both settle with different stiffness so the
  hands keep moving after the camera has stopped. The camera peak of a shot is
  exactly the weapon's `camera_pitch`; 92% of it springs back and the remaining
  8% stays in the aim, so a burst walks up and the player pulls it back down.
- **Hits** are rays provided by the game through an injectable provider, so the
  fire logic, damage falloff, hit feedback and kill accounting are all testable
  against a fake world with no physics engine in the loop.

Claimed and tested: exact cadence, no fire while over-heated, deployed or on
cooldown, spread inside its cone over 10 000 deterministic shots, recoil decays
to zero, falloff monotonic, and identical output for identical input streams.

## First person

The camera sits at the head bone plus a 6 cm forward offset, with pitch clamped
to ±80°, and the presentation rig is drawn in a separate near pass with its own
depth range so nothing clips through the arms at 12 cm. Sway, bob, recoil and the
weapon settle are all applied to the presentation rig's root, never to the
simulation capsule.

## Map view

`M` (or the map button) pulls the camera up into a 120 m top-down perspective
framed near-orthographically, over a stylised grid of terrain, with every drone
and rover in the squad drawn as an icon carrying its state: kind, heading,
battery arc, and the two module pips (scanner, turret) for drones. Scientists are
drawn as a different, smaller mark.

- **Squad state** lives in `rg_squad`, a fixed-capacity registry the drone and
  rover threads write into each tick (position, heading, battery, module flags,
  view handle, alert level). The map reads it and never touches drone internals.
- **Switching** is a view transition: the map's selection is a squad unit, and
  confirming it makes that unit's view active and hands input to it. Leaving a
  drone returns to the map, and leaving the map returns to the robot. Backing out
  is always one key, and the transition is a 180 ms camera blend, not a cut.
- **Blends are computed as a camera**, not faked with a fade: position lerps,
  orientation slerps along the shortest arc, and the projection matrix
  interpolates between the orthographic map and the perspective view, so the
  framing morphs continuously and never jumps.

Claimed and tested: transitions complete in their stated time, the path is
C1-continuous (smoothstep, monotone along the endpoint segment, ortho mix monotone
0 to 1 and back, unit quaternions throughout) and ends exactly on the real camera
at both ends — a cut or a projection pop fails the test. A per-tick metre bound
would be a lie here, because the map camera rises 120 m in 0.18 s and *any*
interpolation of that must cover about 11 m per tick; what matters is that the
motion is smooth and the endpoints are exact. Input during a blend cannot
double-fire, selection picks the marker under the cursor rather than the nearest
unit in the world, the stack always unwinds to first person, and the audio
listener follows the active view.

## From the part table to pixels

`rg_robot_body` is geometry as data, which keeps the silhouette reviewable as
numbers but draws nothing. `rg_robot_mesh` is the bridge, and it deliberately does
not invent a second rendering path: it asks the asset layer for the meshes, and it
poses them into the matrix pairs `rg_gfx_draw` already takes.

- **One request per distinct shape.** Every part maps to an `rg_primitive_desc`.
  Boxes and cylinders are authored as unit primitives and scaled by their extents
  in the draw transform, so all of the robot's armour plates share one cube and
  every piston shares one cylinder: a 117-part body costs a handful of assets, and
  the asset cache answers the repeats. Capsules, spheres, cones and toruses are
  generated at their real size instead, because scaling a capsule non-uniformly
  turns its caps into ellipsoids — a visible defect at arm's length.
- **Detail tiers, not a second model.** `RG_ROBOT_LOD_HIGH` gives 24 segments
  around and 14 rings; `MEDIUM` and `LOW` cut that to 14/8 and 8/5 for the map
  view, where a limb is a few pixels. The tabs are the same geometry, so nothing
  pops shape when a unit changes view.
- **A sorted draw list.** Parts are rigid children of one bone, so each item is
  the bone's world transform times the part's offset, rotation and extent scale.
  `rg_robot_draw_list_build` sorts them near-pass first (the first-person arms and
  weapons), then by material, then by bone, so the renderer changes pipeline and
  constant state a few times per frame instead of 117. The order is stable frame
  to frame, which is what makes capture diffs meaningful.
- **A material table with a squad colour.** Six materials: painted hull (dielectric,
  rough), exposed actuator (metallic, tight highlight), weapon housing, emissive
  emitter, glass, and the bright trim that carries the squad tint. The tint reaches
  the trim and nothing else, so four robots on the map read apart at a glance.

Claimed and tested headlessly: every part resolves to an asset and identical parts
collapse onto one; bone ranges partition the parts exactly once; the low tier draws
less than half the segments of the high tier; boxes and cylinders map to unit
primitives while capsules and toruses keep real sizes; every part appears in the
draw list exactly once at the position the rig gives it; the list is sorted in the
stated order with the first-person items contiguous at the front; crouching the
pelvis moves the head parts by exactly the crouch distance; and the matrix handed
to the renderer reproduces each part's position and extent.

## What this thread does not own

Terrain, sky and biome (planet thread), flight and suspension physics (drone and
rover threads), creature models (alien thread), and the renderer itself. Where a
drone's own camera or a rover's mast camera is used, this thread only asks for
the view handle it registered.
