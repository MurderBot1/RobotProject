# RobotGame engine architecture

This document is the contract every other build thread in this project works
against. It records **decisions, not options**: where a choice was open it has
been made, with the reason attached, so the planet, robot, drone, rover and alien
threads can build in parallel without renegotiating it.

Nothing here is aspirational. Every mechanism described exists in the tree at
`src/` and is exercised by `bin/Release/rgtests.exe` or by the demo scene, unless a
section explicitly says a mechanism is a stub provided for a thread to fill in.

---

## 0. Two rules that override everything else

1. **No third-party code.** No libraries, no vendored source, no single-header
   bundles, no asset files. The engine talks to Windows through Win32, Direct3D 11,
   DXGI, D3DCompiler, WASAPI, XInput and WinHTTP, and to nothing else. Maths,
   containers, job scheduling, audio synthesis, image encoding, mesh and texture
   generation are all written here.
2. **A dependency is a design decision, not a convenience.** If a thread believes
   it needs one, it must argue the case in its own PR: what it saves, why the
   Win32 path cannot do it, why the code cannot be written here in a reasonable
   size, and what it costs in binary size, audit surface and build complexity. The
   only pre-approved exception is a header-only file under 500 lines whose
   functionality genuinely does not exist in the Windows API. There is no such
   example in this codebase today, and the default answer is no.

Performance is the second non-negotiable: no per-frame allocation, no per-entity
allocation, contiguous iteration, and a measurable slowdown is a bug.

---

## 1. Module layout and conventions

```
src/
  core/            headless, platform-light building blocks (static lib `rgcore`)
    math/          vectors, matrices, quaternions, transforms, geometry, noise
    mem/           arenas, scratch stacks, counted heap, generational handles
    job/           work-stealing thread pool
    png/           PNG encode/decode (screenshots, tests)
    asset/         procedural asset registry, generators, terrain height field
    version.c      version parsing/comparison
    timestep.c     fixed-timestep accumulator
    update_logic.c update decision (version + asset selection)
    release_json.c GitHub release payload scanning
  scene/           entity/component store           (rgcore)
  input/           input snapshot                   (rgcore)
  view/            cameras, viewports, view stack   (rgcore)
  phys/            bodies, broadphase, characters   (rgcore)
  gfx/             D3D11 renderer                   (static lib `rgplatform`)
    rg_gfx_math.c  renderer maths that must be testable (built into rgcore)
  audio/           WASAPI device, mixer, synth      (rgplatform)
  win32/           window, message loop, updater    (the executable)
  game/            the demo scene                   (the executable)
tests/             console-only tests, links rgcore only
```

Three static libraries keep device code out of the tests by construction:

| Target | Contains | Links |
| --- | --- | --- |
| `rgcore` | everything headless, including renderer *maths* | libc only |
| `rgplatform` | D3D11 renderer, WASAPI audio, diagnostics | `rgcore`, `d3d11`, `dxgi`, `d3dcompiler`, `ole32`, `uuid` |
| `RobotGame` | Win32 shell, demo game, updater, resource script | `rgplatform`, `rgcore`, `user32`, `gdi32`, `shell32`, `winhttp`, `xinput` |
| `rgtests` | tests | `rgcore` only |

`rgtests` cannot link a device symbol because it never links `rgplatform`. That is
the mechanism that keeps CI running on a machine with no GPU and no desktop.

### Conventions

- **C11**, no compiler extensions beyond what GCC provides on Windows.
- `tabs` for indentation; **snake_case** everywhere; public symbols are prefixed
  `rg_`, file-scope helpers are `static` and unprefixed; types are
  `rg_something_t`-less but always `rg_`-prefixed (`rg_vec3`, `rg_gfx_view`).
- One module = one `.h` + one or more `.c`, header guard `RG_<AREA>_<NAME>_H`.
- Public headers carry a block comment stating the module's contract, its
  threading rules and its allocation rules. If a header has no such comment it is
  not finished.
- No `assert`, no `abort`, no exceptions of any kind: functions that can fail
  return `bool` and log through `rg_diag_log` (device side) or return `NULL`.
- Fixed-width integers (`uint32_t`, `int64_t`), `size_t` for byte counts, `float`
  for world-space maths, `double` for time only.
- Every `.c` compiles clean under `-Wall -Wextra -Wshadow`; CI fails on a warning.
- No per-frame `printf`/formatting in hot paths; the FPS overlay is the only text
  produced per frame and it goes through a fixed 160-byte stack buffer.

---

## 2. Memory model

Three kinds of allocation exist. Nothing else is allowed.

| Kind | Lifetime | API | Use |
| --- | --- | --- | --- |
| Arena | subsystem lifetime | `rg_arena_init/alloc`, never freed | everything a subsystem owns: component stores, asset cache, physics grid, mesh data |
| Scratch | one frame or one job | `rg_scratch_*` with save/restore marks, per thread | temporaries: sort keys, culling lists, generation scratch |
| Counted heap | until freed | `rg_malloc/calloc/realloc/free` | start-up allocations only; the counters are asserted in tests and printed in the frame summary |

- Arenas are bump allocators with 16-byte alignment. Overflow is checked: an
  allocation that does not fit returns `NULL` and leaves the arena untouched.
- Grows (`rg_array`) abandon the old block inside the arena; the arena reclaims it
  on reset. A frame loop never grows a per-frame array — capacity is reserved at
  load.
- Object identity across the engine uses **generational handles**
  (`rg_handle`, `rg_entity`, `rg_mesh`, `rg_texture`, `rg_material`,
  `rg_body`): `index | generation << 32`, so a stale copy fails every lookup
  instead of aliasing a new object.
- **Forbidden in hot paths** (per frame, per entity, per pixel, per audio sample):
  `malloc`/`free` and every wrapper of it, `realloc`, scratch allocations that are
  not restored, string formatting into heap memory, `std::`-style growable
  containers, and `printf`.
- Leaks are visible: `rg_heap_bytes_live()`/`rg_heap_blocks_live()` are checked by
  the memory tests and logged at shutdown.

---

## 3. Job system and threading

`rg_job_system` is a pool of `hardware_concurrency - 1` workers plus whoever calls
into it, with per-worker work-stealing deques (Chase-Lev) and Win32
`WaitOnAddress`/`WakeByAddressSingle` for parking. Jobs can be submitted from
inside jobs, and `rg_job_counter_wait` runs jobs on the waiting thread instead of
idling, so nesting cannot deadlock.

What may run where:

| Work | Thread |
| --- | --- |
| Win32 window, message loop | main |
| D3D11 device, swapchain, all resource creation, all frame submission | main |
| WASAPI device control | main; the render callback runs on the audio thread |
| Mixer DSP | audio thread (guarded voice table, no allocation) |
| Fixed-step gameplay simulation | main, in `rg_clock_advance` |
| Procedural asset generation (meshes, textures, terrain chunks) | any worker |
| Pathfinding, behaviour ticks, LOD selection, physics islands | workers (available, feature threads opt in) |

Rules the feature threads must keep:

- A job may not touch a device, a window, or the scene's component stores. It
  gets a `void *` copy of what it needs and returns data through the job's own
  memory.
- A job may not allocate from the heap. `rg_scratch_thread()` gives it a scratch
  arena; it must restore the mark before returning.
- Anything that must happen on the main thread is queued and drained in one place
  (`rg_assets_pump` for assets, `rg_gfx_frame_begin` for uploads).

---

## 4. Renderer

### 4.1 API: Direct3D 11, feature level 11_1. Decided.

*Why:* D3D11 gives us the whole pipeline we need — compute shaders for the light
cull and SSAO, structured buffers, MSAA, cubemap and mip generation, timestamp
queries — behind a driver model that costs us ~1-3 µs of CPU per draw call and
needs no descriptor-heap, fence, or command-list management of our own. D3D12
would buy us explicit control we do not need at our draw-call count (a few
hundred per frame) and would cost us a resource-state tracker, a descriptor
allocator and a pipeline cache that have to be correct before the first triangle
appears. On this hardware the D3D11 driver overhead is not the bottleneck;
fill rate, shading cost and geometry are. The decision is also the
lower-dependency one: `d3d11.dll` + `dxgi.dll` + `d3dcompiler_47.dll`, all present
in Windows 10/11, all shipped in MinGW-w64 as import libraries.

The demo scene was verified on the target machine (Radeon RX 7700 XT, feature
level 11_1) at 2560×1440.

### 4.2 Device and swapchain

- `D3D11CreateDevice` with `11_1` then `11_0`, hardware driver, BGRA support;
  `D3D11_CREATE_DEVICE_DEBUG` only when `--debug-gfx`/config asks for it, with a
  graceful fallback when the SDK layers are not installed.
- `IDXGIFactory6` → `IDXGISwapChain3` with `DXGI_SWAP_EFFECT_FLIP_DISCARD`, two
  buffers, `DXGI_FORMAT_R8G8B8A8_UNORM` (the tonemap pass writes display-ready
  values, so a plain UNORM view is correct and cheaper than an sRGB one),
  `DXGI_SCALING_STRETCH`.
- VSync on by default (`Present(1, 0)`); `ALLOW_TEARING` is enabled only when the
  adapter reports it **and** vsync is off.
- Resolution defaults to **2560×1440** client area (`--size=WxH` overrides, F11
  toggles borderless).
- Device-lost is treated as recoverable: `rg_gfx_device_ok` is checked each frame,
  and a lost device tears the renderer down and rebuilds it rather than crashing.

### 4.3 Frame structure and the pass graph

One frame, in `rg_gfx_frame_begin` → `rg_gfx_frame_end`:

```
1  shadow cascades    depth-only, 4 cascades, culled per cascade
2  depth prepass      MSAA depth, no colour
3  light cull         compute: cluster the point lights into a 16×9×24 grid
4  SSAO               half-res, from MSAA depth sample 0, then bilateral blur
5  opaque forward     PBR, depth EQUAL when the prepass ran, clustered lights, IBL
6  sky                analytic atmosphere + sun disc + clouds, depth == 1
7  transparent        sorted back-to-front, blended
8  MSAA resolve       HDR single-sample
9  bloom              threshold, 5-mip down/up chain
10 tonemap + grade    ACES, exposure, contrast, saturation, vignette, dither → LDR
11 UI                 alpha-blended font and rectangles
12 present
```

`RG_GFX_PASS_*` bits in `rg_gfx_frame.pass_mask` turn each pass on or off per
frame, which is how the perf budget is measured (the demo toggles them with
`--bench`). Views are rectangles: `rg_gfx_view` carries a pixel viewport and
scissor, so the first-person view and the squad map inset render in one frame to
one target.

**Quality targets at 2560×1440, on the RX 7700 XT, in the demo scene:**

| Budget | Target | Measured (see the PR report) |
| --- | --- | --- |
| Frame time, vsync | 13.9 ms (60 fps locked with headroom) | |
| CPU frame | ≤ 4 ms | |
| GPU frame | ≤ 9 ms | |
| Draw calls | ≤ 600 | |
| Triangles | ≤ 3 M | |
| VRAM | ≤ 4 GB including 2048² terrain layers and IBL | |

The bar is *60+ fps at 1440p with headroom*, not "runs". A pass that cannot hold
its budget at that resolution ships off by default and is tracked as a bug.

### 4.4 Shading model

- **HDR**: `R16G16B16A16_FLOAT` MSAA colour target; the LDR swapchain is written
  only by the tonemap pass. Exposure is applied in the tonemap so bloom and IBL
  keep physical headroom.
- **Materials**: metallic-roughness PBR. Vertex format is a single 48-byte
  `rg_vertex` (position, normal, uv, tangent with handedness). Textures: albedo
  (sRGB), normal, ORM pack (R = AO, G = roughness, B = metallic). The shader does
  GGX NDF, Smith-Schlick visibility, Lambert diffuse, and energy compensation at
  high roughness.
- **IBL**: baked at start-up from the *same* sky shader the player sees — a
  procedural cubemap, SH9 irradiance for diffuse, and a GGX-prefiltered mip chain
  for specular. No environment file exists; the environment is the atmosphere.
- **Shadows**: 4-cascade practical split (λ = 0.88) fitted to the camera frustum
  with texel snapping, 2048² per cascade at `D32_FLOAT`, slope-scaled depth bias
  plus a normal offset, 3×3 PCF with a blend band between cascades.
- **SSAO**: half-resolution, depth-only, 12-tap hemisphere kernel with a
  bilateral blur. Multiplied into indirect light only — never into direct sun.
- **Anti-aliasing**: **MSAA 4×** is the shipped default. It is the right trade at
  1440p for hard-edged geometry (terrain silhouettes, rock silhouettes, thin
  structures) and it costs no history buffer. TAA is deliberately not in the
  foundation: it needs motion vectors from every geometry path the robot, drone
  and rover threads own, and jitter-history management that would have to be
  re-tuned once those threads animate at speed. The switch to TAA is a documented
  follow-up that the renderer is already shaped for (jitter hook in
  `rg_camera`, HDR history target).
- **Post chain**: bloom → ACES tonemap → contrast/saturation → vignette → dither.
  Bloom threshold is in HDR radiance; the dither kills 8-bit banding in the sky
  gradient.
- **Atmosphere**: analytic Rayleigh/Mie sky with a sun disc and drifting clouds,
  plus exponential height fog tinted by the atmosphere colour so distance reads as
  distance.

---

## 5. Audio

- **Device**: WASAPI shared mode, event-driven, float32, 48 kHz stereo, on its own
  thread marked as Pro Audio. It never mixes; it pulls.
- **Graph**: voices → bus (SFX / AMBIENT / MUSIC / UI) → master gain → soft-knee
  limiter → device. Buses exist so a thread can duck music under dialogue or drop
  ambient when entering a pressurised base without touching every voice.
- **3D**: voices carry a world position; the mixer computes distance attenuation
  (inverse-square with a near-field clamp), equal-power pan against the listener's
  right/forward basis, and doppler from radial velocity. The listener is fed from
  the **active view's** camera once per frame, so switching into a drone moves the
  ears with the drone.
- **Synthesis**: every sound is generated. Oscillators (sine, saw, square,
  triangle, noise) with PolyBLEP edges, ADSR, one-pole filter, glide, vibrato and
  two-operator FM; presets are patch structs built by code
  (`rg_synth_patch_tone/wind/thruster`). No sample, no wav, no decoder.
- **Thread safety**: `rg_mixer_render` is real-time safe — no allocation, no
  logging, a spinlock only long enough to snapshot the active voice list.
- **Headless**: the mixer and synth are pure DSP in `rgcore` and tested without a
  device. `rg_audio_running` is false with no endpoint and the game carries on
  silently.

---

## 6. Input

- One `rg_input` snapshot per frame, fed by the window procedure
  (keyboard/mouse/wheel/text) and by XInput polled on the main thread (loaded
  dynamically — a machine without XInput still runs).
- Gameplay reads the snapshot; it never sees a Win32 message. That split is what
  keeps input mapping testable.
- Mouse look is accumulated in pixels and converted to degrees at the use site
  (`rg_input_look_delta`), so sensitivity is a per-viewport number.
- Sticks use a radial dead zone with rescaling (`rg_input_deadzone`), so small
  deflections do not jitter and full deflection still reaches 1.0.

---

## 7. Scene, entities and the fixed timestep

- **ECS**: sparse-set component stores. Each store is a dense entity array, a dense
  value array and a sparse index, all preallocated from one arena. Iteration is
  contiguous; add/remove is O(1) with no archetype churn. Archetypes were
  considered and rejected: they pay for themselves when systems iterate many
  components at once, and this game's systems iterate one or two.
- Spawning and destroying during iteration is forbidden; use
  `rg_scene_destroy_deferred` and `rg_scene_flush_destroys`.
- Built-in components: `transform` (local + resolved world + parent), `camera`,
  `light`, `renderable`, `motion`, `collider`, `body`, `identity`.
  `rg_scene_update_hierarchy` resolves world transforms once per tick.
- **Timestep integration**: `rg_clock` (unchanged from the bootstrap) accumulates
  wall-clock time, clamps a long stall to 0.25 s, and calls the tick in whole
  1/60 s steps. Simulation (movement, physics, view controllers) runs in the tick;
  presentation runs once per frame and interpolates between the previous and
  current tick state using `rg_clock_alpha`. Two consequences the feature threads
  must respect:
  1. Simulation code may assume a **constant** `dt` of 1/60 s.
  2. Anything that renders must be interpolation-safe: store previous and current
     transforms (the `rg_body_component` already does this) and lerp/slerp.
- Rendering never mutates simulation state.

---

## 8. Physics and collision foundation

- **Shapes**: sphere, capsule (Y-aligned segment with radius), box (OBB). Static,
  kinematic and dynamic bodies. Mass 0 means static.
- **Broadphase**: uniform grid hashed over XZ (power-of-two hash table, rebuilt
  each step into preallocated arrays), plus a terrain callback so the terrain
  thread can supply any heightfield, including a planet-scale one with streaming.
- **Integration**: semi-implicit Euler with automatic sub-steps (a body never moves
  more than half its radius per step, capped at 8), positional correction with
  restitution above a small impact speed, deterministic iteration order.
- **Queries**: raycast, sphere overlap, ground probe — all allocation-free.
- **Hooks the feature threads consume**:
  - `rg_phys_character_*` — capsule controller with iterative slide, step-up,
    slope limit and ground snapping. Robot and scientists use this.
  - `rg_phys_suspension_force` + `rg_phys_wheel_probe` — rover suspension.
  - `rg_phys_thrust_force` + `rg_phys_drag_force` — drone flight.
  - `rg_phys_apply_force_at` — torque-free forces at a point for the aliens'
    ragdoll-lite and knockback.
- Determinism on one machine is a requirement: the tests assert exact
  positions after a fixed number of fixed steps.

---

## 9. Procedural asset layer

Everything visible or audible is generated. The layer makes that practical.

```
request(descriptor) ──► hash key ──► cache hit? ──► handle
                            │                          ▲
                            └► job generates CPU data ─┘ pump() uploads on main
```

- **Keys**: FNV-1a over the descriptor bytes. The same descriptor is the same
  asset, so requesting the same rock mesh a hundred times generates it once.
- **Non-blocking**: a request returns immediately in `PENDING`; generation runs on
  the job system; `rg_assets_pump` (main thread, once per frame) uploads whatever
  finished and flips it to `READY`. A frame never waits for an asset.
- **Budgets**: a CPU-side byte budget with LRU eviction and reference counting.
  Eviction releases the GPU handle through the sink. The planet thread can stream
  chunks through this without leaking.
- **Terrain**: `rg_terrain_height`/`rg_terrain_normal` are the single source of
  truth, shared by mesh generation and physics, so the ground the player walks on
  is exactly the ground that is drawn. Chunks are square patches with LOD levels
  that halve the resolution.
- **Textures**: 2048² albedo/normal/ORM generated from the noise library, with mip
  chains; sRGB storage for colour, linear for data.
- **Device-free**: the layer talks to an `rg_asset_sink`, so `rgcore` owns it,
  tests can drive it with a fake sink, and only the app knows what a `rg_mesh` is.
- **No files**: there is no loader, no format parser, no import step. Adding an
  asset file is a review failure by rule 0.1.

---

## 10. View and camera system

Views are first-class objects; the game never owns a camera.

| Kind | Camera | Purpose |
| --- | --- | --- |
| `RG_VIEW_FIRST_PERSON` | perspective, follows the robot head with yaw/pitch/roll | robot thread's primary view |
| `RG_VIEW_MAP` | orthographic, top-down, zoom by world height | squad map, an inset viewport |
| `RG_VIEW_DRONE` | perspective, position + full orientation | one of a drone's four cameras |
| `RG_VIEW_ROVER` | perspective, position + full orientation | driver or mast camera |
| `RG_VIEW_FREE` | perspective, debug fly | development |

- Every view has a **normalized rectangle** of the render target, a control mode,
  a primary flag and an enabled flag. The renderer renders each enabled view's
  rectangle into the same HDR target in one pass, so a map inset costs a second
  set of draws, not a second frame.
- **Switching control into a drone or rover is a view switch**: set the target
  view active, set its control mode, and the audio listener, input routing and
  HUD follow it. This is the interface the robot thread builds on — it stubs
  nothing; `rg_views_set_active` already does the work.
- Camera maths (view, projection, ortho for the map, NDC unprojection to rays,
  world-to-screen for markers) is pure and tested headless.

---

## 11. Integration contracts

Each thread below owns its own module and consumes the foundation exactly as
listed. What the foundation **guarantees**: the signatures and behaviour in the
headers, fixed-step timing, thread affinity, no allocation in the frame loop, and
that a device-less CI run builds and tests the logic.

### 11.1 Alien planet generator

- **Consumes**: `rg_terrain_height`/`rg_terrain_normal` (replace the demo's
  parameters with a planet definition), `rg_assets_request_terrain` +
  `rg_assets_pump`, `rg_gfx_material_create` with `RG_SHADER_TERRAIN`, the
  atmosphere fields in `rg_gfx_frame_params`, `rg_phys_set_terrain` for collision.
- **Owns**: the planet's actual surface function, biome selection, chunk LOD
  rings and streaming policy, the sky/atmosphere parameter set per biome.
- **Interface to add**: whatever chunk scheduler replaces `demo.c`'s fixed 5×5
  grid. The asset layer already supports more entries than the budget can hold.
- **Guaranteed**: chunk meshes are generated off-thread and uploaded on the main
  thread; the physics heightfield and the rendered surface agree because both come
  from one function; the fog and atmosphere are driven by frame params the planet
  thread sets.
- **Deferred to it**: water, vegetation, weather, biomes, planet curvature.

### 11.2 Humanoid robot (first person + map + viewport switching)

- **Consumes**: `rg_views_*` (add its first-person view and its map inset),
  `rg_phys_character_*` for movement, `rg_gfx_draw` for its own meshes,
  `rg_asset_*` for procedural robot geometry, `rg_mixer_play` for weapon and
  servo sounds.
- **Owns**: the robot's skeleton/rig and mesh generation, weapon models and fire
  logic, HUD, the map view's content (drone/rover icons).
- **Guaranteed**: view switching, viewport rectangles, the audio listener
  following the active view, MSAA and shadows working on whatever it draws.
- **Deferred to it**: animation, IK, weapon behaviour, input bindings.

### 11.3 Drones

- **Consumes**: `rg_phys_*` (dynamic body + `rg_phys_thrust_force` +
  `rg_phys_drag_force`), `rg_views_add` with `RG_VIEW_DRONE` for each of its four
  cameras, `rg_assets_*` for the procedurally generated body and modules,
  `rg_mixer_play` with `rg_synth_patch_thruster`.
- **Owns**: flight model, four-camera state, scanner/turret module states
  (both / each / neither), the drone AI.
- **Guaranteed**: any number of views up to `RG_GFX_MAX_VIEWS` per frame, physics
  at a fixed step, camera matrices from a position + quaternion it fully controls.

### 11.4 Rovers

- **Consumes**: `rg_phys_*` (body, `rg_phys_wheel_probe`,
  `rg_phys_suspension_force`), `rg_views_add` with `RG_VIEW_ROVER`,
  `rg_assets_*` for chassis geometry, `rg_mixer_play` for motor and gravel sounds.
- **Owns**: suspension geometry, wheel friction curves, chassis model, rover AI.
- **Guaranteed**: raycast ground probes at a fixed step, contact points in world
  space, terrain collision through the same heightfield the renderer draws.
- **Rigid body**: because §8 exposes `rg_phys_apply_force_at` as a linear force with
  no rotational integration, the rover integrates its own body and resolves its own
  wheel contact behind a single raycast seam, and binds that seam to `rg_phys` when
  the physics layer lands so its queries and collisions come from the one world.

### 11.5 Aliens

- **Consumes**: `rg_scene_*` for its creatures (components + deferred spawn),
  `rg_phys_*` for bodies and knockback, `rg_job_*` for behaviour ticks,
  `rg_assets_*` for creature geometry, `rg_mixer_play` for vocals.
- **Owns**: creature models, animation, behaviour, spawning and migration on the
  planet surface.
- **Guaranteed**: spawning thousands of entities is preallocated (the scene
  capacity is set at create), jobs can run behaviour in parallel, and physics
  bodies are pooled with no allocation at runtime.

---

## 12. What this foundation deliberately does not do

Named here so no thread assumes it exists:

- No TAA, no motion vectors. MSAA 4× is the AA strategy (see 4.4).
- No water, vegetation, terrain LOD stitching, or planet curvature — the planet
  thread owns those.
- No animation system, skinning or IK — the robot, drone and alien threads own
  that; the renderer already takes a vertex buffer, so a skinning pass is a
  renderer addition those threads will make together.
- No networking, no save/load, no scripting.
- No GPU occlusion culling; frustum culling is per view and per cascade.
- No mip streaming from disk — assets are generated, so "streaming" means
  generation and eviction budgets, not I/O.

---

## 13. Measuring performance

- `rg_gfx_frame_stats` reports CPU frame time, GPU frame time (timestamp queries),
  draw calls, triangles, passes, visible instances and resource counts.
- The demo prints a live readout (FPS, frame time, draws, triangles, asset
  residency) and logs a summary at exit.
- `--capture=<dir>` renders a deterministic sequence of showcase frames at
  whatever resolution the window is, which is how the screenshots in the PR were
  produced, and is the regression harness for "is it still beautiful at 1440p".
