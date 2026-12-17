# Rovers

The rover is the heavy arm of the squad: it carries equipment to a site, it gets a
scientist out of a crevice, and it will not go where a drone could. It is driven by
the player from `RG_VIEW_ROVER`, and it is also what the squad map shows as a moving
icon. This document is the contract for `src/rover/`: the numbers in it are the ones
the code uses, and the tests listed at the end are the ones that must pass headless
before any of it is allowed to render.

Module ownership per §11.4 of `docs/architecture.md`. Foundation symbols consumed:
`rg_phys_*` for world queries, `rg_views_add(RG_VIEW_ROVER)`, `rg_assets_*` for the
chassis, `rg_mixer_play` for the motor. Nothing here generates its own renderer,
device, or maths.

## The vehicle

One class, the **hauler**: a 6×6 utility rover with a flat cargo deck, a mast light
bar and a driver station at the front right. It is built like an engineering vehicle,
not like a car — square shoulders, visible wishbones, wheel arches that are part of
the skin, a winch spine along the deck that stays clear of the cargo.

| Quantity | Value | Why |
| --- | --- | --- |
| Mass | 1400 kg | heavy enough that a scientist on the deck is 5% of it |
| Length × width × height | 4.6 × 2.4 × 1.85 m | fits one cargo pallet, wide track for roll stability |
| Axles (chassis z) | −1.8, 0, +1.8 m | equal spacing, 3.6 m wheelbase |
| Track (x) | ±1.05 m | 2.1 m between tyre centres |
| Wheel radius / width | 0.52 / 0.42 m | clears 0.30 m rocks without a ramp |
| Inertia (x, y, z) | 2731, 3141, 934 kg·m² | box estimate; roll is low, so the deck resists tipping |
| Centre of mass | 0.75 m above ground, 0.10 m forward of the middle axle | low and slightly nose-heavy, as a loaded utility vehicle is |

Three axles rather than four wheels: six contact patches means the rover keeps
driving with one wheel in the air, and the middle axle halves the peak load per
tyre on a crest. Equal spacing keeps the load share close to 1/6 each at rest,
which is what makes the hill-climb numbers below predictable.

## Suspension

Independent trailing arm per wheel, one wheel per corner — six corners. The arm is
not modelled as a linkage: the wheel hub is constrained to one axis in chassis
space (mostly down, 4° of camber), and the spring, damper and bump stop act along
that axis. That is enough to produce the behaviour (travel, bottoming, weight
transfer, wheel hop) without a constraint solver.

| Quantity | Value |
| --- | --- |
| Rest length (fully extended) | 0.62 m |
| Droop stop | 0.02 m of travel remaining |
| Bump stop starts | 0.34 m of compression |
| Hard stop | 0.40 m |
| Spring | `F = k₀·x + k₁·x²`, k₀ = 17.4 kN/m, k₁ = 30.8 kN/m² |
| Bump stop | 400 kN/m on top of the spring past 0.34 m |
| Damper, compressing | 1.8 kN·s/m |
| Damper, extending | 3.2 kN·s/m |
| Damper knee | coefficient × 0.6 above 0.6 m/s |

The springs are progressive and chosen so that the static load — 2289 N per wheel —
sits at **0.11 m of 0.34 m of usable travel**. That leaves 0.23 m of bump travel
to absorb a drop or a rock and only 0.09 m of droop, which is the right split for a
vehicle that spends its life loaded. Damping is 0.45 of critical in bump and 0.79 in
rebound: soft enough to ride gravel without shaking the camera, stiff enough that
the bump stop is the exception. Rebound is nearly twice bump so the wheel follows
the ground back down instead of skipping over it.

Bump stops are not a crash: past 0.34 m the rate is 23× the spring rate, which
arrests the wheel in a few centimetres and is felt as a thump, not a bounce.

## Rigid body

The rover owns its full rigid-body state: position, linear velocity, orientation
quaternion and angular velocity, integrated with a diagonal inertia tensor in body
space. §8 of the architecture exposes `rg_phys_apply_force_at` as a *linear* force
with no rotational integration, and ROBO-5's own report records that rotation is
left to the feature thread — so the rover integrates its own attitude from the
torque its six suspension anchors and six contact patches produce. Weight transfer
therefore is not a fudge factor: it is the moment of the tyre forces about the
centre of mass.

The step is sub-stepped internally at **240 Hz** (4 sub-steps per 1/60 s tick). The
bump-stop rate puts the wheel-hop mode near 6.6 Hz; at 60 Hz that is stable but
ringing, and at 240 Hz the implicit damper term stays under 0.5 of critical per
sub-step. Sub-stepping is cheaper than an implicit solver and keeps the tick
contract from §7.

Ground contact comes from raycasts only: six wheel probes plus four belly probes at
the chassis underside, so a convex crest lifts the body instead of letting it sink
through. Every probe reads the same heightfield the renderer draws.

## Wheels and friction

Each wheel is an independent hub motor. Per wheel:

| Quantity | Value |
| --- | --- |
| Peak torque | 1000 N·m |
| No-load speed | 32 rad/s (16.6 m/s at 0.52 m) |
| Torque fall-off | linear from peak at stall to zero at no-load speed |
| Service brake | 1400 N·m, applied at the wheel |
| Wheel inertia | 9 kg·m² |

Six of those at once is 166 kW, and 6 × 1000/0.52 = 11.5 kN of drive force against
13.0 kN of grip on rock: the wheels can always spin the tyres, which is what makes
the surface matter. Top speed on flat rock is drag- and rolling-limited, not
governed.

Friction is a single combined-slip model, not separate longitudinal and lateral
friction with ad-hoc clamps. Slip ratio `κ = (ωr − vx) / max(|vx|, 0.5)` and slip
angle `α = atan2(vy, |vx|)` are normalised together into one demand magnitude, and
the total tyre force is `μ·N` scaled by one curve:

```
s = sqrt((κ/κ_peak)² + (tan α / tan α_peak)²)
μ_ratio(s) = sin(1.6 · atan(1.4966 · s))     // 1.0 exactly at s = 1, 0.59 as s → ∞
```

One curve for both directions means the friction ellipse comes out of the maths
rather than a clamp: ask for full lateral and you get no longitudinal, and a wheel
that is spinning cannot also corner. The shape is the Pacejka magic formula with two
constants chosen so the peak of 1.0 lands exactly on the normalised slip of 1 and
the slide ratio lands on 0.59 — a tyre that has let go keeps most of its force,
which is what lets a sliding wheel still steer the vehicle instead of behaving like
ice. A rational `2s/(1+s²)` was tried first and rejected: it decays towards zero, so
a spinning wheel transfers almost nothing and a full-throttle start leaves the rover
standing still.

The slip reference of 0.5 m/s is the model's static stiffness. Too low and a parked
rover is numerically stiff enough to ring; too high and it creeps down slopes. At
0.5 m/s the tyre holds a 15° slope to within a couple of centimetres per second and
240 Hz integration stays clear of the stiffness.

Surfaces differ in peak friction, slip at the peak, and how much a slope costs:

| Surface | μ_peak | κ_peak | tan α_peak | Slope above 15° | Character |
| --- | --- | --- | --- | --- | --- |
| Rock | 0.95 | 0.14 | 0.20 | no penalty | climbs to ~43°, crisp breakaway |
| Scree | 0.75 | 0.20 | 0.18 | μ × (1 − 0.3·(θ−15°)/15°) | loose stone: lower peak, wider peak, slides further |
| Dust | 0.62 | 0.24 | 0.16 | μ × (1 − 0.5·(θ−18°)/12°) | fine regolith: needs more slip to bite, gives up on slopes of ~30° |

Two more real-tyre effects, both cheap: friction falls gently with load
(`μ × (N/N_ref)^−0.15`, `N_ref` = 2.3 kN), so an unloaded inside wheel does not grip
like a loaded one; and slide friction is 59% of peak, so a locked wheel takes longer
to stop than an ABS-cycled one — which is the entire reason the brake and the
throttle are separate axes. There is no ABS.

The surface class at a point comes from an `rg_rover_ground` sample supplied by the
world adapter. Until the planet thread owns biome selection, the default derives it
from the contact normal's slope and a position hash, so the model is self-contained
and the planet can override the callback later.

## Driving

| Control | Behaviour |
| --- | --- |
| Throttle | −1..1, torque demand split evenly across six motors, tapered by 16.6 m/s |
| Brake | 0..1, a service brake at the wheel; no regen blend yet |
| Steer | −1..1, front axle to 34°, rear axle to 22°, rate-limited at 90°/s, self-centring |
| Crab | rear axle steers with the front instead of against it, below 6 m/s |
| Handbrake | rear axle brake only, for a tight turn on loose ground |
| Parking hold | below 0.4 m/s with no input, all six brakes hold; released by throttle or pedal |

Two controllers sit between the driver and the wheels, because the motors are sized
so they can always spin the tyre — that is what makes the surface matter, and
without control a full-throttle start would sit at thirty times peak slip with no
force going anywhere:

- **Traction control**, per wheel: drive torque is scaled by `1/(1+x²)` where `x` is
  slip over 1.1 × the surface's peak slip, filtered with a 20 ms time constant. Full
  torque up to the peak of the friction curve, half at the peak, a fifth at twice
  it. The filter is not decoration: an unfiltered bang-bang cut chatters against the
  wheel's own inertia and turns a climb into an on-off shudder.
- **Wheel integration is implicit.** The tyre's slip response is roughly a thousand
  times faster than the body's, giving a wheel-hop mode near 1.6 kHz. Integrated
  explicitly at 240 Hz the wheel oscillates with an ±8 kN swing in force. Solving
  `I·Δω/h = T − r·F(ω)` against the local slip stiffness instead is unconditionally
  stable and costs one division per wheel per sub-step.

The parking hold is why a rover does not roll off a ledge while the player reads the
map: unlike a slip-based tyre, a real brake is a constraint.

Counter-phase rear steering brings the turn radius at full lock down to about 5 m,
which is what makes a 4.6 m vehicle usable between rocks. Crab steering exists
because a hauler on a ledge wants to slide sideways a metre without changing heading.

## Camera

One view, `rg_views_add(RG_VIEW_ROVER)`, two rigs behind the same view:

- **Driver** at chassis (0.62, 1.66, −1.05) looking forward, 75° vertical FOV. It is
  attached to the chassis, so the suspension moves the camera — the whole point of
  the suspension being visible.
- **Chase** at 5.2 m behind and 2.4 m above the chassis, 66° FOV, damped over 0.18 s
  and pulled in when a ray from the body hits terrain.

Neither rig is a second camera: they set the pose of the same `RG_VIEW_ROVER` view,
so the audio listener and the input routing follow through `rg_views_set_active`
exactly as §10 describes. Interpolation uses the stored previous/current pose from
the fixed-step contract.

## Audio

Three voices driven from telemetry, all synthetic through `rg_synth_patch_*`:

- **Motor**: a saw plus a second saw detuned by 7 cents at the average wheel speed,
  through a one-pole low-pass whose cutoff follows load. Six motors are one voice;
  six slightly detuned voices would beat against each other and cost six slots.
- **Gravel**: filtered white noise, gated by total wheel slip speed, band-passed
  between 400 Hz and 3 kHz, panned to the wheel doing the most slipping. Its level
  is the honest output of the friction model, not a speed lookup.
- **Suspension**: a short noise burst on a bump-stop hit, scaled by impact speed, on
  the SFX bus with a 40 ms attack so it reads as a thump.

The rover's world position feeds `rg_mixer_play` so distance and doppler come from
the mixer, and switching into it moves the ears with it. The model already exposes
what those voices need: `speed`, `slip_speed`, `bump_impact`, per-wheel `spin`,
`normal_load` and `surface`.

## What is deliberately not here

- No articulated rocker-bogie linkage. It is the right answer for a 30 kg Mars
  rover crawling at 5 cm/s and the wrong one for a 1.4 t vehicle at 16 m/s.
- No tyre deformation or suspension geometry animation beyond the wheel travelling
  along its axis.
- No terrain-aware AI beyond waypoint following with a slope and roughness cost; the
  rover is driven, and autonomy is a later decision.
- No ABS and no regen blend on the brake.
- No true static friction: a parked rover creeps at up to ~2 cm/s on a slope,
  because a slip-based tyre can only produce force from slip. The parking hold
  bounds it; a constraint solver is not worth its cost here.
- No wet or icy surfaces. If the planet thread adds weather, the surface table gains
  rows; the model does not change.

## Proof

Headless, in `tests/test_rover.c`, against analytic heightfields (flat, inclined,
and a rough field) — no device, no window, no GPU. Fourteen cases, run by
`bin/Release/rgtests.exe`:

1. At rest on flat rock the rover settles within 120 ticks and the last 30 ticks move
   the body less than 1 mm: no jitter.
2. Ride height matches the static-load prediction to within 6 mm on every wheel, the
   sum of the six normal loads equals `mg` to within 0.1%, and the body sits at
   0.75 m.
3. `μ_ratio` is monotone up to its peak, equals 1 at the peak, and decays to 0.59.
4. Peak traction orders rock > scree > dust, a slope costs dust friction and costs
   rock none, and load sensitivity reduces grip per newton as load rises.
5. Combined force never exceeds `μ·N` on any wheel over 240 ticks of alternating
   full throttle and reverse with the steering swept.
6. A 20° rock slope is climbed from a standstill: more than 2 m of height and 6 m
   along, all six wheels loaded, in 5 s.
7. A 30° dust slope is not climbed: less than 1 m of height gained in the same 5 s.
8. Parked nose-up on a 15° slope with no input, the ground forces satisfy
   `Σ z·N = m·g·h·sin θ` to within 5%, and the rear axle carries 15% more than the
   front.
9. Braking from speed: deceleration over 2 m/s², front axle load up by more than
   10%, rear down by more than 10%, and the wheels run at negative slip.
10. Driving 10 s across a rough field: the body never comes within 0.35 m of the
    ground and never rises above 1.6 m, and the wheels are on the ground on average.
11. A 1.2 m drop lands, never exceeds full bump travel, bottoms the bump stops
    briefly, and settles back to 0.75 m without rebounding above the drop height.
12. A wheel with the ground 3 m away spins up past 8 rad/s under throttle, and the
    rover drives away once it lands.
13. Identical inputs from identical state produce bit-identical state after 600
    ticks, including every wheel.
14. The driver rig sits where the driver's head is and looks down −Z; the chase rig
    is behind and above; interpolation stays between the last two tick states.

Measured on this machine, headless, with the same model the game will run:

| Measurement | Result |
| --- | --- |
| 0–10 m/s on flat rock | 4.47 s |
| Top speed | 15.5 m/s (56 km/h) |
| Full-lock turn radius, both axles steering | 5.18 m at 7.4 m/s |
| Body roll in that turn | 2.5° |
| Braking from 7.7 m/s, wheels locked | 4.35 m in 1.13 s |
| 15 s across a rough field | 143 m, mean 9.6 m/s |
| Body clearance over that field | 0.50–1.69 m, never below 0.35 m |
| Wheels in contact | 67% of wheel-ticks |
| Grade limit | 43.5° on rock, 31.8° on dust |

Still missing: the rover does not yet run on the physics layer or draw anything. It
is a model with a tested interface, and the remaining work is the adapter, the
geometry, the view, the audio and the 1440p captures.

## Module

`src/rover/rg_rover.{h,c}` — built into `rgcore`, because it is headless. It consumes
`rg_math` and nothing else yet: the world arrives through one raycast callback, so
the model compiles and is tested with no physics layer, no device and no window.
The adapter that binds that callback to `rg_phys_raycast` and the planet's terrain
lands with the chassis geometry.

## Order of work

1. This document, the model and its tests — landed headless, no renderer needed.
2. Chassis, wheel, suspension and mast geometry through `rg_assets_*`, once the
   procedural asset layer is in the tree.
3. The `rg_phys_*` world adapter, then `RG_VIEW_ROVER`, controls and audio.
4. 1440p captures and the driving pass.
