# The scientists

The scientists are the reason the game exists: the robot is a bodyguard, and every
mission's win condition is that these people come home. This document is the spec
for how they are generated, what makes eight of them read as eight different
people, how they move, and what they expose to the robot and alien threads.

It follows `docs/architecture.md` and consumes only what is already in `src/`:
`rg_math`, `rg_mem`, `rg_job`, `rg_vertex`/`rg_gfx_mesh_*`, `rg_scene`, and
`rg_phys_character_*`. Everything below is headless C11 and testable in
`bin/Release/rgtests.exe`; nothing here needs a GPU or a window.

## 1. Identity: a genome, not a random draw

Every scientist is one `rg_sci_genome`: a fixed-size block of integers
(~360 bytes) that is **the** person. Given the mission seed and a roster slot, the
genome is a pure function of both:

```
genome(slot) = derive(mission_seed, slot)
```

`derive` fills a `rg_sci_rng` (splitmix64) from
`hash(mission_seed, slot, ROSTER_VERSION)` and draws every field in a fixed order.
Nothing is read from wall-clock time, memory addresses or call order, so the same
seed and slot produce the same person on any machine, in any process, forever
within a `ROSTER_VERSION`.

Names are drawn from the same stream, out of a syllable model rather than a
word list, because a fixed list of 200 surnames repeats across a squad of eight
often enough to be noticed (~1 in 7 chance of a collision). Given names use
onset+vowel+coda assembly weighted by real English/Mediterranean/Nordic phonotactics
in three pools (masculine, feminine, neutral), and family names use a separate
morphology with consonant clusters per pool. The generator rejects any name whose
hash collides with one already in the roster, so **uniqueness inside a roster is
guaranteed by construction**, not by luck.

Each person also gets a **specialism** — one of eight roles (`rg_sci_role`): botanist,
geologist, xenobiologist, medic, engineer, climatologist, cartographer, pilot.
Role drives the gear, the accent colour of the suit, the working pose at a
station, and how the person behaves under threat. A second, narrower string of
speciality ("lichen ecology", "seismic refraction") is stored with the person and
shown in the HUD so the roster reads as a crew rather than as eight labels.

**Persistence.** `rg_sci_roster_save`/`load` serialise the whole roster (header
with `ROSTER_VERSION`, seed, count, then the genome and name bytes per slot) into
a caller-supplied buffer. A reload from the same seed and the same buffer yields
bit-identical people, which is the determinism the brief asks for. The format is
versioned; a mismatch fails the load instead of silently producing a different
crew.

## 2. Appearance: what actually varies

The genome holds more parameters than any single face needs, because the
variety is the point. The axes that matter visually, in the order they break the
"one person recoloured" look, are:

1. **Silhouette.** Height 1.55–1.95 m (sex-dependent mean, both sexes present),
   shoulder-to-hip ratio, torso length vs leg length, limb thickness, neck length,
   hand and foot size, and a build axis (lean → heavy) combined with a muscle axis.
   Two scientists of the same height still differ in where the mass sits.
2. **Face structure.** ~40 structural parameters: skull width/height/length,
   forehead slope, brow ridge, orbital depth, cheekbone height and flare, jaw
   width and gonial angle, chin projection and cleft, mid-face length, dental
   arch (which is what makes a mouth read as a mouth and not as a slot), plus a
   small three-axis asymmetry that stops faces looking mirrored.
3. **Nose and lips.** Bridge height/width, dorsal curve (concave/straight/convex),
   tip projection, tip rotation, nostril flare; lip fullness upper/lower, mouth
   width, philtrum length, vermilion border curl.
4. **Eyes.** Width, height, canthal tilt, lid opening, lid crease (double lid or
   hooded), iris diameter and colour, and small saccade behaviour.
5. **Skin.** A melanin/hemoglobin model — not a grey ramp. Tone comes from a
   Fitzpatrick-weighted melanin level with an undertone shift and a redness
   (haemoglobin) term, evaluated in CIELAB so the full realistic range from very
   pale cool to very deep warm is reachable without going grey or orange.
   Freckles, moles, rosacea and lip/tongue colour follow the same model.
6. **Hair.** 12 styles (bald, buzz, crop, short, side-part, medium, tied-back,
   bun, braids, curls, afro, long), each with its own silhouette geometry,
   hairline shape and recession, density, and a colour from a real hair palette
   mixed toward grey by age. Facial hair (clean, stubble, moustache, goatee,
   beard) is independent of head hair.
7. **Age, 24–62.** Drives skin laxity (nasolabial and forehead fold depth, under-eye
   bags, jowl softness), grey fraction, hairline recession, a slight forward
   posture and a slower gait — never a texture swap.
8. **Posture.** Rest-pose stoop, shoulder roll, head-forward offset, hip tilt,
   knee bend, weight-on-one-leg default, and a personal idle "tell" (hands on
   hips, arms crossed, playing with a glove cuff, scanning the horizon).

Skin tone, hair and the face structure parameters are drawn independently, so a
deep-skinned scientist with a narrow Nordic face and straight red hair is a
possible and correct outcome.

## 3. Geometry, in one path

A person is drawn from seven generated meshes against one shared skeleton, all
produced from the genome with no asset files:

| Part | Built from | Shared |
| --- | --- | --- |
| head | warped-loft skull with feature displacement | one per person |
| eyes | 2 spheres + lid geometry | one per person |
| hair | style shell over the skull | one per person |
| body | lofted torso + tapered limbs (skin) | one per person |
| suit | shell offset from the body, seams and panels | one per person |
| gear | role-specific pouches, packs, tools, helmet | one per person |
| hands/feet | small detailed lofts (fingers, boots) | one per person |

The head is the piece that decides whether the game looks finished, so it gets the
resolution: a loft whose parameterisation is warped to concentrate vertices in the
face (about 44 of 64 segments across the front 120°, and 30 of 56 rings across the
eye/nose/mouth band), with each feature added as a radial displacement field over
the skull so nose, brow, cheek and jaw are one continuous surface rather than
pasted-on parts. Eye openings are real: the socket is recessed, an almond lid
shell closes over the eyeball, and the crease above it is a displacement, so the
eye is an opening with a lid over it and not a painted circle. Lips are a separate
loft sitting in a mouth recess; ears are swept shells keyed to the skull's
temporal surface.

**Skinning.** Bony landmarks are anatomically placed per person (from the same
proportions that built the mesh), so the skeleton matches the body for a 1.58 m
scientist and a 1.92 m one alike. Vertices are bound with an automatic weight
solve: bone capsules plus a falloff field with a divisive-normalisation pass, then
a 4-influence clamp and renormalisation — the weights are computed once at
generation, never per frame. Deformation is CPU linear blend skinning into a
preallocated `rg_gfx_mesh_update` buffer: no renderer change is needed, no
skinning shader exists to keep in sync with the CPU pose, and the result is
bit-identical between the game and the headless tests.

## 4. Animation: state, not clips

There is no clip data. A pose is a function of state, solved every tick:

- **Idle** — weight shift on a 9-11 s cycle, breathing, a saccade-like head
  scan with a personal tell, and a slow settle of the arms. Two people standing
  next to each other are never in phase.
- **Walk** (1.1–1.4 m/s) and **Run** (4.2 m/s) — gait phase advances with distance
  travelled, so feet plant instead of skating; legs solved with two-bone IK onto
  world foot targets; pelvis rotation and list, counter-rotating shoulders, arm
  swing scaled by speed, and a run that adds forward lean, higher knee lift and a
  flight phase.
- **Work** — a station loop: lean in, reach, tap/scan/adjust with the reaching
  hand, look down, straighten. Role picks the loop (a geologist strikes a sample,
  a botanist lifts a seedling tray).
- **Hit** — a directional flinch layered additively over whatever the person was
  doing: spine recoil away from the impact, arms up, knee buckle, head snap and a
  stagger step. Severity scales with damage; a heavy hit drops the person into
  the death state.
- **Death** — a short physical collapse: knees fold, the body folds forward or
  falls sideways from the impact direction, the root rotates to the ground and the
  limbs settle. It is a pose solve over 1.1 s, not a ragdoll, and it never pops.

Animation is interpolation-safe: `rg_sci_anim_pose` is pure in its state, and
the render path lerps between the previous and current tick.

## 5. Presence

`rg_sci_world` owns a fixed pool sized at create (no allocation after that):

- roster spawn on a route network with named stations (survey point, sample
  table, med bay, relay);
- route following with waypoint waits, station dwell, and a threat response that
  moves them toward the nearest hard cover or the robot when something hostile is
  inside their awareness radius;
- a capsule collider and a target record per person (16 m interaction radius,
  ray test against the capsule, nearest-target and in-radius queries) so the robot's
  HUD, the aliens' attack logic and the mission tracker all read one source of
  truth;
- damage and death, with a death record (who, where, how) the mission tracker
  consumes — a dead scientist stays on the ground and stops animating.

What this module deliberately does not do: mission objectives, dialogue, path
finding around the planet (routes are authored in the mission definition and the
planet thread's heightfield is sampled through a callback), or ragdolls.

## 6. Tests

Console-only, per the rules:

- **names** — a roster of 8 from 500 seeds has no duplicate full name; every
  generated name is a plausible syllable sequence; the same (seed, slot) yields the
  same name across a save/load round trip.
- **identity stability** — genome and name hashes are identical for a repeated
  derive, and differ across slots and seeds.
- **variety** — across 2000 seeds, every appearance axis spans its range, the
  distribution is unimodal where anatomy is (height, build) and the pairwise
  distance between the 8 genomes of a squad is above a floor, so a squad is never
  accidentally eight copies.
- **mesh determinism** — the same genome produces byte-identical vertex data twice,
  and a different genome produces measurably different vertices.
- **mesh sanity** — closed-manifold head, outward winding, no degenerate
  triangles, normals unit length, UVs inside [0,1], bone weights normalised to 1
  and never more than 4 influences.
- **skinning** — a rest pose reproduces the bind pose exactly; bone lengths do not
  change under any pose; extremes never invert a triangle.
- **animation** — bone lengths preserved, feet planted within a tolerance during
  stance, phase is speed-independent (distance-driven), hit and death states
  terminate, death never leaves the body above the ground.
- **presence** — spawn/despawn stability, route progress, damage accumulation into
  death, and target queries returning the nearest valid person.
