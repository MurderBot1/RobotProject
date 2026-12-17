# Aliens — creatures, animation, behaviour

The threat the player's robot and its drones exist to defend the scientists from.
This is the spec for `src/alien/`, the module ROBO-10 owns under §11.5 of
`docs/architecture.md`. It is written in the present tense for what will exist;
where something is deliberately deferred it says so.

## What the player sees

Creatures walk, slither, crawl or fly across the planet surface the planet thread
generates. They hold territory in small packs, hunt the scientists and the robot,
circle a target before they commit, lunge, recoil when hit, and a herd of grazers
runs as one when something spooks it. Nothing is baked: every polygon, joint
angle, gait phase and vocal is computed from a seed.

## Species

Seven archetypes, each a body plan plus a temperament, not a fixed model:

| Species | Locomotion | Size | Temperament |
| --- | --- | --- | --- |
| Stalker | walk (biped, digitigrade) | 2.4 m | ambusher, hunts alone, circles before it commits |
| Swarmer | walk (hexapod) | 0.9 m | pack hunter, swarms, panics late |
| Burrower | crawl (low, six short limbs) | 1.4 m | plated, slow, territorial, hard to stagger |
| Serpent | slither | 4.5 m | fast striker, no limbs, coils before a lunge |
| Winged | fly | 1.8 m wingspan | harasses, swoops, retreats upward |
| Grazer | walk (quadruped) | 2.0 m | migrates in herds, flees, never attacks |
| Titan | walk (quadruped, heavy) | 5.5 m | siege beast, slow, huge damage, long windup |

A species is a *range*, never a value: the genome pulls proportions, limb counts,
spike and plate density, eye count, jaw size, palette, aggression, speed, health
and damage from it, so a stalker pack is recognisable as stalkers and no two
individuals are identical.

## Genome

`rg_alien_genome` is the whole creature in one flat struct of about 112 bytes: 32-bit seed, species, morph
variant, limb/segment/tail counts, scale and proportion floats, temperament
floats, stats, and two palette colours. It is derived deterministically from
`(population seed, species, spawn index)` through SplitMix64, so a planet seed
replays the same fauna and the same individuals.

Meshes are **not** generated per individual: the genome is quantised to
`RG_ALIEN_MORPH_VARIANTS` (8) variants per species, so at most 56 LOD0 meshes
exist for the whole planet and the asset layer caches each one by descriptor
hash. Individuality inside a variant comes from continuous scale and proportion
applied by the skeleton, which costs nothing and cannot produce a bad mesh.

## Skeleton and skinning

`rg_alien_skeleton` is generated from the genome: a root, a spine chain (1-4),
head and jaw, 1-8 limbs of three joints each (upper, lower, foot), up to three
tail segments and, for flyers, two wing chains. Joints are ordered so a parent
always precedes its children, and each limb records its chain (anchor, upper,
lower, tip) plus its own gait phase offset.

Meshes are generated in the rest pose and carry four joint indices and four
weights per vertex (`rg_alien_skin_vertex`). The animated pose is a per-joint
rotation and scale plus a root offset; `rg_alien_pose_palette` turns that into
joint matrices, which is the input GPU skinning wants. Until the renderer grows a
skinning pass (§12), near creatures are skinned on the CPU into a per-frame
dynamic buffer through `rg_alien_skin_cpu`; the animation maths is identical in
both paths, which is why it is tested as maths.

## Geometry

Generated in the rest pose, per variant and LOD, from the skeleton: a lofted body
along the spine with per-ring radius from the genome, shell plates raised in bands
with displaced edges, a tapered skull with jaw and eye sockets, limbs as tapered
tubes with joint bulges and claw tips, spines on the back and shoulders, a
segmented tail, wing membranes for flyers. High detail means 8k-24k triangles at
LOD0 with smooth normals and world-scaled UVs; LOD1 is a quarter of that and LOD2
a sixteenth, both generated from the same code path with a coarser ring budget so
silhouettes stay consistent between levels.

Surfaces are described, not painted: `rg_alien_surface` carries skin and shell
albedo, roughness, metallic, pattern scale and seed, and an emissive accent for
the glow markings. The asset layer turns that descriptor into procedural albedo,
normal and ORM textures, so nothing is stored.

## Animation

Everything is procedural; there are no clips.

- **Gaits.** A walk cycle is phase plus contact schedule. Bipeds alternate at 0.5,
  quadrupeds trot (diagonal pairs), hexapods use a tripod (0, 0.5, 0 / 0.5, 0,
  0.5), and stride length comes from speed with a duty factor that drops as the
  creature runs, so feet stay planted instead of skating. The stance foot follows
  the terrain; the swing foot arcs over it. Feet are placed by a two-bone
  analytic IK solve from the hip, and the foot rolls to the ground normal.
- **Slither** is a travelling sine wave down the tail and spine, amplitude from
  speed and wavelength from body length, with a lateral snake track so the head
  leads the body.
- **Crawl** drags limbs in four-beat waves under a low body, with the plate rows
  rippling with a phase offset per segment.
- **Flight** is wing flapping (two-bone chain, out-of-phase with the body bob),
  banked by turn rate, pitch from vertical speed, and a hover envelope when slow.
- **Body motion.** Bob and sway scale with gait, the head counter-rotates to stay
  level and tracks a look target within joint limits, the jaw opens with vocal
  and attack telegraphs, and the spine breathes at rest.
- **Hit reaction** is an additive impulse in the hit direction: a spring that
  curls the spine, throws the head and flails the limbs, decaying in ~0.5 s, with
  the feet stepping to catch balance.
- **Death** collapses: over 1.2 s the limbs fold, the root sinks and the body
  rolls onto the ground normal, then it lies still while the corpse timer runs.
  Knockback impulses come from `rg_phys_apply_force_at` on the integration side.

## Behaviour

One deterministic state machine per creature, 60 Hz, with hysteresis on every
transition so nothing flickers at a boundary:

`SPAWN → PATROL ⇄ HUNT → APPROACH → ATTACK → (HUNT | APPROACH)`, `PATROL ⇄
MIGRATE`, any state `→ FLEE` when a threat is close and the creature is hurt or
timid, `→ STUNNED` on a heavy hit, `→ DEAD` at zero health.

- **Perception** is a stimulus list the game feeds in each tick (robot, drones,
  scientists: position, radius, hostility). Each creature keeps a last-known
  position with a decay timer, so a creature that loses sight still walks to where
  you were. Vision is a range plus a ±65° forward cone plus an all-round
  radius for anything close.
- **Patrol** wanders inside a home radius, pausing at intervals, choosing
  bearings from a hashed random stream (no hidden RNG state, so parallel ticks
  reproduce).
- **Hunt** closes on the last-known position at hunting speed; **approach**
  strafes and circles at a species-specific radius, keeping the target in the
  cone; **attack** telegraphs with a windup, lunges along a straight line and
  emits one damage event on the contact frame if the target is in reach, then
  recovers.
- **Flee** runs from the threat with a panic timer, and panic is contagious:
  neighbours inside the flee radius adopt it for a shorter period, which produces
  herd flight instead of seven independent sprinters.
- **Migration** is population-wide: a slow drift field from the noise library
  plus per-herd waypoints, so grazers and swarmers cross the planet over time
  rather than milling about their spawn point. Herds stay together by cohesion
  and alignment against the neighbour grid.
- **Locomotion** integrates desired velocity with an acceleration limit, terrain
  following through the ground callback, a slope limit that makes walkers steer
  around cliffs, separation from neighbours, and a hard radius from stimuli they
  are attacking so bodies do not interpenetrate. Flyers instead hold altitude
  over the terrain and swoop.

## Ticking thousands

The population is a preallocated structure-of-arrays store in one arena:
positions (double-buffered so a tick reads start-of-tick state and writes next
state), velocities, yaw, genome, state, timers, health, animation state, home
point, parenting of herds, and the neighbour grid. Capacity is fixed at create.
Spawn and despawn swap slots in a free list; nothing allocates at runtime.

Per tick:

1. serial: rebuild the uniform XZ hash grid by counting sort into preallocated
   bucket arrays (deterministic, stable order);
2. parallel: `rg_job_parallel_for` over index batches — perception, state
   transitions, steering, ground following, gait and reaction envelopes, written
   to the next-state buffers; each batch owns its slice of the attack-event array,
   so no locks and no allocation;
3. serial: swap buffers, apply spawns and despawns, collect events and vocabs,
   choose the pose budget for the frame.

Poses are only solved for the nearest `pose_budget` creatures (default 256, the
number that can be seen in detail at once); everything else is a behaviour-only
entity and costs an order of magnitude less. That is the LOD line: behaviour for
all, animation for those in view.

## Audio

Voices are synthesised: a pitch contour per species and state (stalker growl ~90
Hz, swarmer chirp ~420 Hz, winged shriek ~900 Hz, serpent hiss noise-dominant,
grazer bleat ~230 Hz, titan roar ~45 Hz) through a ring-modulated carrier with
noise grit and a one-pole formant sweep, shaped by an ADSR matched to the state
(attack screech rises and cuts, hit is a falling shriek, death is a gurgle).
Movement audio is a footstep/scuttle click train driven by the gait's contact
schedule, so what you hear is exactly when a foot lands. Both are pure DSP in
`rgcore` and tested headless; the mixer only has to play the buffer.

## Testing and the numbers

Headless, in `rgtests`:

- genome: deterministic for a seed, distinct across seeds and species, all values
  inside their declared ranges;
- geometry: indices in range, unit normals and tangents, skin weights summing to
  one, bones inside the skeleton, LOD triangle counts ordered, no NaN;
- animation: gait phase monotonic per cycle, stance feet at the ground within a
  tolerance, foot never planted inside the body, hit reaction returns to rest,
  death settles, pose is stable across 10 000 ticks;
- behaviour: every transition in the table fires under a scripted stimulus, no
  transition leaves a creature in a dead end, flee triggers on low health, panic
  propagates to a neighbour, zero allocation across a whole run;
- stress: thousands of creatures, hundreds of ticks, average and worst tick time
  reported and bounded, identical results at 1 and N workers.

The bar: 60 fps at 2560×1440 with headroom, thousands of creatures, no frame-time
spike — measured, not asserted by hand-waving.

## Deliberately not here

No ragdoll (collapse is procedural, knockback is physics), no pathfinding graph
(creatures steer and slide along terrain), no crowd animation retargeting, no
baked anything, and no allocation after population create.
