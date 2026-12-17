# Rovers

The rover is the heavy arm of the squad: it carries equipment to a site, it gets a
scientist out of a crevice, and it will not go where a drone could. It is driven by
the player from `RG_VIEW_ROVER`, and it is also what the squad map shows as a moving
icon. This document is the contract for `src/rover/`: the numbers in it are the ones
the code uses, and the measurements at the end are the ones the code produces.

Module ownership per §11.4 of `docs/architecture.md`. Foundation symbols: `rg_phys_*`
for world queries, `rg_views_add(RG_VIEW_ROVER)`, `rg_assets_*` for the chassis,
`rg_mixer_play` for the motor. Nothing here generates its own renderer, device or
maths.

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
| Inertia (pitch, yaw, roll) | 2731, 3141, 934 kg·m² | box estimate; roll is low, so the deck resists tipping |
| Centre of mass | 0.75 m above ground | low, as a loaded utility vehicle is |

Three axles rather than four wheels: six contact patches means the rover keeps
driving with one wheel in the air, and the middle axle halves the peak load per tyre
on a crest.

## Suspension

Independent trailing arm per wheel, one wheel per corner — six corners. The arm is
not modelled as a linkage: the wheel hub is constrained to one axis in chassis space
(mostly down, 4° of camber), and the spring, damper and bump stop act along that
axis. That is enough to produce the behaviour — travel, bottoming, weight transfer,
wheel hop — without a constraint solver.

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
sits at **0.11 m of 0.34 m of usable travel**, leaving 0.23 m of bump travel for a
drop or a rock and 0.09 m of droop. Damping is 0.38 of critical in bump and 0.67 in
rebound *at that operating point* (they are 0.45 and 0.79 against k₀ alone): soft
enough to ride gravel without shaking the camera, stiff enough that the bump stop is
the exception. Rebound is nearly twice bump so the wheel follows the ground back down
instead of skipping over it.

Bump stops are not a crash: past 0.34 m the rate is 23× the spring rate, which
arrests the wheel in a few centimetres and is felt as a thump. A 1.2 m drop stays
inside the travel; a 3 m drop reaches the stop and is arrested by it.

## Rigid body

The rover owns its full rigid-body state: position, linear velocity, orientation
quaternion and angular velocity, integrated with a diagonal inertia tensor in body
space. §8 of the architecture exposes `rg_phys_apply_force_at` as a *linear* force
with no rotational integration, and ROBO-5's own report records that rotation is left
to the feature thread, so the rover integrates its own attitude from the torque its
suspension anchors and contact patches produce. Weight transfer is then a consequence
of where those forces act, not a fudge factor.

**Drift from §11.4.** The architecture lists `rg_phys_wheel_probe` and
`rg_phys_suspension_force` as the rover's inputs. That file, `src/phys`, does not
exist in the tree — no branch has it — so this module carries the probe and the
spring itself, behind a one-function `rg_rover_world` seam. When the physics layer
lands, the seam binds to `rg_phys_raycast` and the rover registers a body for
body-body collision; the world queries become the physics world's, and the model
above does not change. That is a decision for the Captain, not a silent rewrite: it
is called out in the pull request.

The step is sub-stepped internally at **240 Hz** (4 sub-steps per 1/60 s tick). That
number is not decoration: the tyre's slip response is three orders of magnitude
faster than the body's, and the bump-stop rate puts a wheel-hop mode near 6.6 Hz.
See the implicit wheel solve below for what happens if you get it wrong.

Ground contact comes from raycasts only: six wheel probes plus four belly probes on
the 0.30 m underside, so a convex crest lifts the body instead of letting it sink
through. Every probe reads the same heightfield the renderer draws. One extra ray
upwards runs when no wheel is in contact, so a rover spawned inside the terrain
finds its way out instead of falling for ever.

## Wheels and friction

Each wheel is an independent hub motor. Per wheel:

| Quantity | Value |
| --- | --- |
| Peak torque | 1000 N·m |
| No-load speed | 32 rad/s (16.6 m/s at 0.52 m) |
| Torque fall-off | linear from peak at stall to zero at no-load speed |
| Service brake | 1400 N·m, applied at the wheel |
| Parking brake | 2600 N·m, all six, whenever there is no driver input |
| Wheel inertia | 9 kg·m² |

Six of those at once is 11.5 kN of drive force at a standstill, against 13.0 kN of
grip on rock: the motors can always spin the tyres, which is what makes the surface
matter. Peak mechanical power is 96 kW — six motors at half their no-load speed.
Top speed on flat rock is drag- and rolling-limited, not governed.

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
constants chosen so the peak of 1.0 lands exactly on the normalised slip of 1 and the
slide ratio lands on 0.59 — a tyre that has let go keeps most of its force, which is
what lets a sliding wheel still steer the vehicle instead of behaving like ice. A
rational `2s/(1+s²)` was tried first and rejected: it decays towards zero, so a
spinning wheel transfers almost nothing and a full-throttle start leaves the rover
standing still.

The slip reference of 0.5 m/s is the model's static stiffness. Too low and a parked
rover is numerically stiff enough to ring; too high and it creeps down slopes. An
extra damper acts on the *slip* velocity (not the rolling velocity, so a wheel rolling
at a crawl feels nothing) below 0.5 m/s of slip, which is the contact hysteresis the
slip curve does not model.

Surfaces differ in peak friction, slip at the peak, and how much a slope costs:

| Surface | μ_peak | κ_peak | tan α_peak | Slope above 15° | Character |
| --- | --- | --- | --- | --- | --- |
| Rock | 0.95 | 0.14 | 0.20 | no penalty | crisp breakaway, the reference surface |
| Scree | 0.75 | 0.20 | 0.18 | μ × (1 − 0.3·(θ−15°)/15°) | loose stone: lower peak, wider peak, slides further |
| Dust | 0.62 | 0.24 | 0.16 | μ × (1 − 0.5·(θ−18°)/12°) | fine regolith: needs more slip to bite, gives up on slopes |

Two more real-tyre effects, both cheap: friction falls gently with load
(`μ × (N/N_ref)^−0.15`, `N_ref` = 2.3 kN), so an unloaded inside wheel does not grip
like a loaded one; and slide friction is 59% of peak, so a locked wheel takes longer
to stop than an ABS-cycled one — which is the entire reason the brake and the
throttle are separate axes. There is no ABS.

The surface class at a point comes from an `rg_rover_ground` sample supplied by the
world adapter. Until the planet thread owns biome selection the default derives it
from the contact normal's slope and a position hash, so the model is self-contained
and the planet can override the callback later.

## Driving

| Control | Behaviour |
| --- | --- |
| Throttle | −1..1, torque demand split evenly across six motors, tapered by 16.6 m/s |
| Brake | 0..1, a service brake at the wheel; no regen blend yet |
| Steer | −1..1, front axle to 34°, rear axle to 22°, 90°/s at the wheel, self-centring |
| Crab | rear axle steers with the front instead of against it, below 6 m/s |
| Handbrake | rear axle only, for a tight turn on loose ground |
| Parking hold | with no throttle and no pedal, all six brakes hold |

Two controllers sit between the driver and the wheels, because the motors are sized
so they can always spin the tyre:

- **Traction control**, per wheel: full torque up to the peak of the surface's friction
  curve, then back off as `1/x` past it, filtered with a 20 ms time constant. Halving
  the torque exactly at the peak — which a `1/(1+x²)` envelope does — parks the wheel
  at about 70% of available grip and costs eighteen degrees of climbing. The filter is
  not decoration either: an unfiltered bang-bang cut chatters against the wheel's own
  inertia and turns a climb into an on-off shudder.
- **Wheel integration is implicit.** The tyre's slip response gives a wheel-hop mode
  near 1.6 kHz. Integrated explicitly at 240 Hz the wheel oscillates with a ±8 kN
  swing in force and the rover shudders up the hill at 0.15 m/s. Solving
  `I·Δω/h = T − r·F(ω)` against the local slip stiffness is unconditionally stable
  and costs one division per wheel per sub-step.

The parking hold is why a rover does not roll off a ledge while the player reads the
map: unlike a slip-based tyre, a real brake is a constraint. It releases the instant
there is throttle or pedal, and it holds the rover on any slope the tyres could hold
it on at all.

Counter-phase rear steering brings the turn radius at full lock down to about 3.7 m
at walking pace, which is what makes a 4.6 m vehicle usable between rocks. Crab
steering exists because a hauler on a ledge wants to slide sideways a metre without
changing heading.

## Camera

One view, `rg_views_add(RG_VIEW_ROVER)`, two rigs behind the same view:

- **Driver** at chassis (0.62, 0.91, −1.05) — 1.66 m above the ground, that is, at the
  driver's head — looking forward, 75° vertical FOV. It is attached to the chassis, so
  the suspension moves the camera, which is the point of the suspension being visible.
- **Chase** at 5.2 m behind and 2.4 m above the chassis, 66° FOV, damped over 0.18 s
  and pulled in when a ray from the body hits terrain.

Neither rig is a second camera: they set the pose of the same `RG_VIEW_ROVER` view, so
the audio listener and the input routing follow through `rg_views_set_active` exactly
as §10 describes. Interpolation uses the stored previous/current pose from the
fixed-step contract.

## Audio

`src/rover/rg_rover_audio.{h,c}` is the sound design: it watches the model once per
fixed tick and reports four continuous voices and two events to a sink. The game's
sink builds an `rg_synth_patch` per voice and plays the events; the tests' sink
records them, so the whole sound is provable without a device. Nothing is sampled.

- **Motor**, 46 Hz base: one voice, not six. Its pitch follows the mean spin of the
  *loaded* wheels — an unloaded wheel spins up freely and would drag the pitch with
  it, which is the wrong story. Gain is idle plus throttle plus a load term, so the
  rover is audibly running while parked and audibly working when it climbs.
- **Gravel**, 210 Hz base: level is total slip times the ground's coarseness times a
  speed gate, so a rover at walking pace on dust is nearly silent and the same speed
  on scree is the loudest thing in the frame. Coarseness comes from the tyre model's
  own grip, so the sound cannot drift away from the physics.
- **Brake**, 900 Hz base: only while it is actually slowing the rover.
- **Servo**, 320 Hz base: only while the steering rack is travelling.
- **Thump / impact**: events on the rising edge of a bump-stop hit, scaled by
  compression rate, with hysteresis — one thump per landing rather than a clatter for
  as long as the suspension is loaded.

`src/rover/rg_rover_audio_mixer.{h,c}` is the other half: one long-lived mixer voice
per continuous sound, started at level 0 at bind, then moved every tick through
`rg_mixer_set_voice`, which ramps level and pitch over 20 ms *inside* the block. That
setter was added to the audio layer for this: without it a held note can only be
retriggered, and a retrigger steps the waveform at a block edge, which on a sustained
engine note is heard as a zipper. Impacts stay one-shot plays.

The patches themselves are deliberately quiet — a detuned saw pair filtered dark for
the motors, band-limited noise for the tyres, a narrow high squeal for the brake, a
small triangle for the servo — because the level control does the mixing and the
master limiter is for peaks, not for headroom that should never have been asked for.

The rover's world position rides on every voice so the mixer supplies distance and
doppler, and the view's listener (from the rover's own camera, cell §11.4) is what
makes that mean anything.

## What is deliberately not here

- No articulated rocker-bogie linkage. It is the right answer for a 30 kg Mars rover
  crawling at 5 cm/s and the wrong one for a 1.4 t vehicle at 16 m/s.
- No tyre deformation or suspension geometry animation beyond the wheel travelling
  along its axis.
- No terrain-aware AI beyond waypoint following with a slope and roughness cost; the
  rover is driven, and autonomy is a later decision.
- No ABS and no regen blend on the brake.
- No true static friction: a slip-based tyre only makes force from slip, so a parked
  rover creeps — measured at 5 mm/s on a 10° rock slope and 11 mm/s on 20°. The parking
  hold bounds it and the load distribution stays correct, which a velocity clamp would
  ruin. A constraint solver is the real fix and is not worth its cost here.
- No wet or icy surfaces. If the planet thread adds weather, the surface table gains
  rows; the model does not change.

## Body

`src/rover/rg_rover_body.{h,c}` — the drawn rover as a table of primitives on seven
nodes (chassis plus six hubs) and the code that composes a node into one mesh. The
offsets are the model's own: hubs at 0.28 m, tyres of 0.52 m radius, tracks at
+-1.05 m, axles at -1.80, 0 and 1.80 m, belly plate at -0.45 m. So the thing on
screen sits on the wheels that carry it, and a wheel node can be turned about X
without the rest of the rover moving.

The silhouette is a two-layer hull — a 1.90 x 0.55 x 2.60 m main body over a belly
plate and under a deck — with side pods that double as fenders, a nose wedge with two
lamp housings, a rear rack with a canister and an exhaust, and a mast carrying a
sensor head, a glass lens and a beacon. Seven materials: hull, panel, tyre, actuator,
emissive, glass, trim. Forty-odd parts, which is enough for the shape to read at 1440p
without the wheels turning into thirty-two-sided cylinders.

Meshes are generated, never authored: each part becomes an `rg_primitive_desc`, the
nodes' vertices are transformed and merged into one buffer with tangents and a bounds
box, and the result is handed to the asset layer like any other procedural mesh. The
composition runs on an arena with a scratch arena it wipes per part, so it allocates
nothing that has to be freed.

The sound has its own five cases in `tests/test_rover_audio.c`, through a recording
sink: silence at rest with the motors idling, pitch and gain rising with the wheels,
tyre noise louder and brighter on rock than on dust at the same speed, one thump per
landing and none afterwards, and a bit-identical voice and event stream over 240 ticks
of driving.

## Proof

The binding has its own four cases in `tests/test_rover_phys.c`, run against a real
`rg_phys_world` over the generated terrain rather than the analytic fixture: the wheel
probes find the height field the physics layer knows about, a downward ray from above
stops on the chassis while the rover's own ray passes through it to the ground, the
synced body's position matches the model's pose, and a 600-tick full-throttle run
travels 105 m with clearance staying in 0.66..1.00 m and ten airborne ticks, which is
the same "does not sink, does not fly" bar the analytic driving case uses.

Headless, in `tests/test_rover.c` and `tests/test_rover_control.c`, against analytic
heightfields (flat, inclined and rippled) — no device, no window, no GPU. Twenty-two
cases, run by `bin/Release/rgtests.exe`:

1. At rest on flat rock the rover settles within 120 ticks and the last 30 ticks move
   the body less than 1 mm: no jitter.
2. Ride height matches the static-load prediction to within 6 mm on every wheel, the
   sum of the six normal loads equals `mg` to within 0.1%, and the body sits at 0.75 m.
3. `μ_ratio` is monotone up to its peak, equals 1 at the peak, and decays to 0.59.
4. Peak traction orders rock > scree > dust, a slope costs dust friction and costs rock
   none, and load sensitivity reduces grip per newton as load rises.
5. Combined force never exceeds `μ·N` on any wheel over 240 ticks of alternating full
   throttle and reverse with the steering swept.
6. A 20° rock slope is climbed from a standstill: more than 2 m of height and 6 m
   along, all six wheels loaded, in 5 s.
7. A 30° dust slope is not climbed: less than 1 m of height gained in the same 5 s.
8. Parked nose-up on a 15° slope with no input, the ground forces satisfy
   `Σ z·N = m·g·h·sin θ` to within 5%, and the rear axle carries 15% more than the
   front.
9. Braking from speed: deceleration over 2 m/s², front axle load up by more than 10%,
   rear down by more than 10%, and the wheels run at negative slip.
10. Driving 10 s across a rough field: the body never comes within 0.35 m of the
    ground and never rises above 1.6 m, and the wheels are on the ground on average.
11. A 1.2 m drop lands, never exceeds full bump travel, and settles back to 0.75 m
    without rebounding above the drop height.
12. A 3 m drop reaches the bump stop, is arrested by it, and still settles at 0.75 m.
13. A wheel with the ground 3 m away spins up past 8 rad/s under throttle, and the
    rover drives away once it lands.
14. Identical inputs from identical state produce bit-identical state after 600 ticks,
    including every wheel.
15. A right-hand steer moves the rover towards +X and yaws it about +Y negatively,
    with the rear axle steering the other way.
16. Crab steering produces lateral travel with almost no change of heading.
17. Reverse throttle drives the rover backwards and spins the wheels backwards.
18. The handbrake stops the rear wheels while the front wheels keep turning.
19. Full throttle on dust keeps every wheel within three times its peak slip, and the
    rover still accelerates.
20. A world that reports NaN normals is rejected: every state stays finite, and
    non-finite driver input reads as neutral rather than full lock.
21. A rover spawned 2 m inside the terrain climbs out and finds contact.
22. The driver rig sits where the driver's head is and looks down −Z; the chase rig is
    behind and above; interpolation stays between the last two tick states.

Measured on this machine, headless, with the same binary the game will run:

| Measurement | Result |
| --- | --- |
| 0–10 m/s on flat rock | 4.42 s |
| Top speed | 15.6 m/s (56 km/h) |
| Steady turn radius, full lock, 35% throttle | 3.66 m at 4.93 m/s |
| Braking from 7.7 m/s, wheels locked | 4.75 m in 1.33 s (6.0 m/s²) |
| Grade limit, rock | 35.9° |
| Grade limit, scree | 27.2° |
| Grade limit, dust | 23.3° |
| 10 s across a 0.22 m rough field | 78 m, mean 7.7 m/s |
| Body clearance over that field | 0.66–0.89 m, never below 0.35 m |
| Wheels in contact over that field | 89% of wheel-ticks |
| Deepest suspension travel used there | 0.362 m (the stop starts at 0.34) |

The grade limits are measured by bisection, not derived: full throttle from a
standstill for 8 s, climbing more than 3 m. They are well below `atan(μ_peak)` — 43.5°
on rock — because the pitch moment on a steep slope unloads the front axle until that
pair of tyres stops contributing, so the rover is effectively a four-wheel-drive
vehicle with the same total load. A real 6×6 of this shape has the same limit.

Still missing: the rover does not yet run on the physics layer or draw anything. It is
a model with a tested interface; the adapter, the geometry, the view, the audio and the
1440p captures remain.

## Module

`src/rover/rg_rover.{h,c}` — the model, built into `rgcore` because it is headless. It
consumes `rg_math` and nothing else: the world arrives through one raycast callback, so
the model compiles and is tested with no physics layer, no device and no window. The
test fixture is `tests/rover_fixture.h`, shared by the rover test files.

`src/rover/rg_rover_phys.{h,c}` — the adapter that supplies that callback from the
game's single `rg_phys_world`, and the chassis body other bodies collide with. Every
wheel probe, belly probe and occlusion ray becomes one `rg_phys_raycast` against the
same world the drones and the robot live in, so nothing has to know the rover exists
twice. The chassis is registered as a kinematic box over the wheels' footprint: it
carries the rover's pose and world velocity, so a drone that hits a rover hits the
thing it can see, and an impulse from a character shoves the body without a second
solver competing for the rover's mass. The rover's own rays skip that layer — a wheel
must find the ground under the body it is bolted to, not the body itself — which is the
one line of configuration the adapter exposes, along with the surface classifier the
tyre model reads.

## Order of work

1. This document, the model and its tests — landed headless, no renderer needed.
2. `RG_VIEW_ROVER`, the driver and chase rigs, and the audio listener — landed with the
   model's first PR.
3. The `rg_phys_*` world adapter and the registered chassis body, then the chassis,
   wheel and mast geometry through `rg_assets_*` — both landed once physics and the
   asset layer were in the tree.
4. Motor and gravel audio, controls, and the 1440p captures of a real driving pass.
