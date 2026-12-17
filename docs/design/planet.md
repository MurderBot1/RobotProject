# Alien planet generator — design

Status: proposal for review. Contract: §11.1 of `docs/architecture.md`. Code:
`src/planet/`.

## What a planet is

A planet is a **spherical** body. A mission happens inside one cap of it: the
anchor's tangent frame gives local metres, `x` east, `z` south, `y` up. Curvature
is part of the surface, not a decoration on a plane:

```
y(x, z) = displacement(x, z) − (radius − sqrt(radius² − x² − z²)) + datum
```

So the ground falls away exactly as a sphere's does. On a 1 200 km planet the
horizon, `sqrt(2Rh)`, is 2.2 km from a 2 m eye and 4.9 km from a 10 m one; a ridge
2 km out is drawn below the skyline, and the far terrain disappears over the
horizon instead of fading into a fog wall. Streaming is capped at a quarter of the
radius, where the formula above is still exact to millimetres: it is evaluated in
double in the rationalised form `d2 / (R + sqrt(R2 - d2))`, because the obvious
form cancels and quantises the drop into 6 cm rings.

`rg_planet_def_from_seed(seed, archetype)` derives the entire definition from the
seed — relief amplitudes and frequencies, canyon and crater fields, terracing,
climate, palette, atmosphere coefficients, gravity, day length and axial tilt.
Archetypes (`rocky`, `volcanic`, `glacial`, `fungal`, `crystal`, `oceanic`) fix
the *character*; the seed perturbs every parameter inside a designed band and
drives the noise fields, so two rocky planets are recognisably the same kind of
world and nothing else about them matches.

## The surface function

One function, `rg_planet_sample_at`, is the planet. Its relief is built in layers,
coarse to fine:

| Layer | What it makes |
| --- | --- |
| domain warp | bends every later layer, so nothing looks like a noise lattice |
| continent mask | basins against uplands; sets where water can stand |
| ridged mountains | ranges, sharpened by `mountain_sharpness`, masked into belts by a tectonic field so ranges do not blanket the planet |
| canyons | drainage-like carving along the zero crossings of a ridged field, with the depth tapering where it meets water |
| terracing / strata | stepped benches on shallow ground, exposed as banded cliff faces on steep ground |
| craters | impact bowls with rims, one per jittered Worley cell, summed over a 3×3 neighbourhood |
| dunes | wind-aligned ripples keyed to the planet's prevailing wind |
| roughness | four octaves of fine detail down to ~0.4 m, without which close ground reads as a smooth balloon at 1440p |

Sampling returns relief, curvature-corrected height, normal, slope, water depth,
temperature, moisture, biome weights, vegetation density, strata phase, rock
exposure and wetness in a single pass, because every consumer wants several of
those together and evaluating the layers twice would double the cost.

**Cost.** A sample is ~1.7 microseconds: three relief evaluations at ~0.55 us each,
because the normal is a forward difference of the same relief, plus two noise
fields for the climate. Anything sampling thousands of points uses
`rg_planet_height` (one evaluation) plus `rg_planet_climate_at` (two noise fields)
instead; the chunk mesher builds a level-0 chunk that way in ~10.8 ms. The suite
measures a sample as a *ratio* against a reference fBm timed in the same process,
so a slow CI machine cannot fail it and an added octave still can.

### Agreement with physics

The physics heightfield callback is `rg_planet_height`, which is exactly
`rg_planet_sample_at(...).height`. Chunk meshes are the same function evaluated at
their vertices, so a mesh is the height field sampled on a grid and linearly
interpolated. Two consequences, both tested:

- The player's chunk is always level 0 (`player_level`), and level 0 is a 0.5 m
  grid. Measured across all six archetypes: the drawn surface departs from the
  height field by 2-25 mm on walkable ground, and by up to 0.30 m worst case
  anywhere (terrace edges and canyon walls, where a 5 m bench cannot be drawn on a
  0.5 m grid). On grid vertices the two are bit-identical.
- `rg_planet_mesh_height` reproduces the *drawn* surface exactly: the triangle
  interpolation of the same samples, on the same (0,0)-(1,1) diagonal the mesher
  uses. Anything that must sit on what the player sees — feet, rover wheels,
  decals — uses that, and the mesher test proves the drawn triangles agree with
  it to 1.5e-5 m.

There is deliberately no band-limiting by LOD: band-limiting would make the
physics surface and the drawn surface two different functions, and §11.1's
guarantee is that the ground the player walks on is the ground that is drawn. Far
chunks therefore alias slightly; the mitigation is in shading (detail normals fade
with distance) rather than in geometry.

## Biomes

Climate, not tags: temperature drops with altitude, moisture rises near water and
with a low-frequency field, and each of the eight biomes is a soft envelope over
(temperature, moisture). Weights are normalised, so a boundary is a genuine blend
and never a seam. The biome mix decides ground colour, roughness, vegetation
density, and which growths are planted. A planet's definition decides which
envelopes are populated, so a glacial planet simply never gets fungal ground.

## Streaming

A **quadtree** of chunks over the anchor, levels 0–7, sizes 32 m to 4 km. A node
subdivides when its distance is under `split_factor × size`, so leaves are at most
twice as wide as they are far. Chunk vertex counts are identical at every level,
which is what keeps the cost flat while coverage grows 4× per level.

- Builds run on the job system, uploads on the main thread in `_pump`, at most
  `max_uploads_per_frame` per frame so a band shift amortises instead of hitching.
- A subdivided node keeps drawing its own mesh until all four children are ready,
  so there is never a hole where the tree is refining.
- Memory is preallocated: a bounded node pool, a fixed set of generation slots,
  and an uploaded-byte budget the sink reports. Eviction is furthest-node-first and
  only for nodes the current view no longer wants. No frame in the streaming path
  allocates.
- Seams between levels are hidden by a downward skirt whose depth exceeds the
  maximum relief disagreement across a seam, which the tests measure rather than
  assume.

## Water, vegetation, weather

- **Water** is a spherical sheet at `sea_level`, one curved grid per wet chunk,
  drawn with the same node payload, at `rg_planet_water_height` with the sphere's
  normal. Depth drives colour and a foam band at the shoreline. A dry planet reports
  -inf for the sheet, so "is there water here" has one honest answer.
- **Vegetation** is instanced per chunk: deterministic candidate points from a
  chunk-keyed hash, kept where slope, altitude, water depth and biome weight allow,
  batched by growth kind. Density and height come from the planet definition, so a
  sterile planet really has nothing growing on it.
- **Weather** is a first-class system, not a shader flourish. Eight kinds - clear,
  haze, dust, electrical storm, rain, ash, snow, fog bank - chosen by a state
  machine whose weights come from the planet's seed, its archetype and *the biome
  under the player*: ash belongs to a volcanic world, snow to an icy one, dust to a
  dust flat, rain and fog to a moss world. The same state is worth less where the
  ground cannot support it, which is what `rg_planet_weather_local` computes.
  - *It ramps, it does not snap.* A state draws its duration once, when it begins,
    scaled to the planet's day (so a day has a handful of storms, not hundreds of
    four-minute flicks), and intensity eases in over the first fifth and out over
    the last eighth. The regression test asserts no frame-to-frame jump above 0.03
    and that both rises and falls happen.
  - *It is deterministic* in (seed, position, tick) for a fixed `dt` sequence, so a
    mission's weather is reproducible and a headless test can drive it.
  - *Wind reaches the machines.* `rg_planet_wind_at` returns a velocity in m/s with
    vertical shear, gust turbulence and shelter in a hollow: that is the vector the
    drone and rover flight models take, and it is what drives the dust.
  - *It reaches the picture.* Visibility shortens, fog density and colour follow,
    the sun dims, the sky loses its colour to ash or snow, cloud coverage and drift
    rise, exposure opens up, and ground wetness integrates from rain.
  - *It reaches the audio.* `rg_planet_weather_audio_state` gives the mixer wind,
    rain, thunder, rumble, grit and gust levels; the planet never synthesises, and
    `rg_planet_sky_thunder_chance` is the one shared answer to "is there a strike
    this frame".
  The sky itself is the analytic Rayleigh/Mie model the renderer already draws, with
  per-planet coefficients so an alien atmosphere scatters the right colour and a
  per-weather tint over the top.

## Integration points the renderer thread needs

1. `rg_planet_mesh_sink` — bind to the asset layer (or straight to the terrain
   material) and hand back a handle. The vertex layout is already `rg_vertex`.
2. A second vertex stream, `rg_planet_surface_vertex` (8 bytes), so the terrain
   shader can splat four biomes and show stratum bands. Without it the terrain can
   only draw one material per chunk, which loses the blending; it is additive and
   costs one vertex input.

## Open questions for Trent

- Should the player be able to leave the mission's cap (a second landing site on the
  same planet), or is one cap per mission enough? The doubling tree supports both;
  only the world-origin bookkeeping differs.
- Cave and overhang geometry is deliberately out of scope: a heightfield cannot
  represent it and §11.1 gives physics a heightfield. Worth a separate system later
  if the aliens need nests underground.
