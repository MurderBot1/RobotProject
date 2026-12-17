# Building, testing and releasing RobotGame

RobotGame is a native Windows program: C11, Win32 API, built with MinGW GCC
through premake5-generated makefiles. There is no third-party runtime
dependency — the executable links the C runtime and GCC support code statically,
so the release artifact is a single standalone `.exe`.

## Prerequisites

| Tool | Version | Notes |
| --- | --- | --- |
| MSYS2 (MinGW-w64 GCC) | GCC 16.2 or newer | `C:\msys64\ucrt64\bin\gcc.exe` (CI) or `C:\msys64\mingw64\bin\gcc.exe` (this machine) |
| GNU make | 4.x | `C:\msys64\usr\bin\make.exe` |
| premake5 | 5.0.0-beta8 (pinned) | `C:\build-tools\premake5.exe`, or see below |

Install the toolchain packages from an MSYS2 shell. This is the UCRT64
environment CI uses; `mingw-w64-x86_64-gcc` from the MINGW64 environment
behaves the same and is what this machine has installed:

```bash
pacman -S --needed mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-binutils make
```

premake5 is downloaded from the premake-core GitHub releases and is pinned by
version *and* SHA-256 in `.github/actions/setup-premake/action.yml`, which CI
uses. Locally, any 5.0.0-beta8 binary works; put it on `PATH` or call it by its
full path.

Use the **MSYS2 shell** (`C:\msys64\usr\bin\bash -l`) for building. Git Bash has
a POSIX `/tmp` that the native compiler cannot resolve, which shows up as
`Cannot create temporary file in C:\Windows\: Permission denied`; if you want to
build from another shell, point `TEMP` and `TMP` at a writable Windows path
first.

## Build

From the repository root:

```bash
premake5 gmake2              # writes Makefile, *.make and build/generated/
make -j"$(nproc)" config=release_x64
make -j"$(nproc)" config=debug_x64
```

`make` on its own builds the `debug_x64` configuration. Output:

| Path | What |
| --- | --- |
| `bin/Debug/RobotGame.exe` | debug executable |
| `bin/Release/RobotGame.exe` | release executable (the release artifact) |
| `bin/Debug/rgtests.exe`, `bin/Release/rgtests.exe` | test runner |
| `build/obj/` | object files |
| `build/generated/rg_build_version.h` | version header written by premake5 |

`premake5` must be re-run after changing `premake5.lua` or the version; the
generated files are git-ignored.

The generated makefiles and the test registry both come from the tree, so
`premake5 gmake2` is the first command after pulling a branch that adds or moves
a file — `make` alone will not see it.

### Sources are discovered, not listed

`premake5.lua` globs the tree and classifies every `.c` file by rule, so adding a
module never edits it and never conflicts with another branch doing the same:

| Source | Target |
| --- | --- |
| `src/win32/**` and `src/**/*.rc` | the `RobotGame` executable |
| `src/gfx/**` except `rg_gfx_math.*` | `rgplatform` (device library) |
| `src/**/device/**`, `src/**/*_device.c`, `src/audio/rg_device.c` | `rgplatform` (device library) |
| everything else under `src/` | `rgcore` (headless, what the tests link) |

Every directory under `src/` is on the include path, so there is no include list
to extend either. `rgplatform` exists only while the tree has device sources.
A device call in headless code fails the `rgtests` link, which is deliberate:
CI runners have no GPU and no interactive desktop.

Device code is named for its device, not for its subject: `rg_device_state.c`
under `src/core` is headless and builds into `rgcore`, while
`src/audio/rg_device.c` is the WASAPI endpoint and builds into `rgplatform`. If
a module needs a device API, give the file the suffix or the directory.

Run the game with `bin/Release/RobotGame.exe`. Escape closes the window.

## Test

```bash
./bin/Release/rgtests.exe    # exits 0 when everything passes
```

The harness is `tests/harness.h`, a dependency-free set of check macros. Every
test is console-only and headless — no test may create a window, because CI
runners have no interactive desktop. Tests print one line per case and a final
`tests: N checks, M failures` summary that CI greps for; the runner exits
non-zero when any check fails.

### Test cases register themselves

`tests/main.c` walks a table of cases, and `premake5.lua` writes that table to
`tests/generated/registry.c` from the test files themselves. A case is any
function a `tests/test_*.c` file defines as `RG_TEST(name)` or as a non-`static`
`void test_name(void)` / `void test_name()`. Adding a test file needs no edit to
any list — there are no lists to edit — and `tests/generated/` is a git-ignored
build artefact. Run `premake5 gmake2` after adding a test file; `make` alone
does not regenerate the registry.

Three guards keep that from hiding a coverage loss:

- `premake5 gmake2` fails when a globbed `tests/test_*.c` contributes no case;
- `premake5 gmake2` fails when a file defines something that looks like a case
  (a `test_`-prefixed `void` function) but in a form the registry cannot
  register, `static` being the common one;
- the runner refuses to report a green suite when the per-file case counts in
  its table do not add up to the number of registered cases.

Tests cover the parts of the program that decide what to do rather than touch the
screen: version parsing and comparison, the fixed-timestep accumulator, the
update decision, asset selection, and the release-payload scanner.

## Versioning

The version is a plain `MAJOR.MINOR.PATCH` string, released as the git tag
`vMAJOR.MINOR.PATCH`. `PATCH` increments on every release; `MINOR` and `MAJOR`
change when someone deliberately starts a release line by tagging it.

At build time `premake5.lua` reads `ROBOTGAME_VERSION` (default `0.1.0-dev`) and
uses it three ways:

- `-DAPP_VERSION="…"` plus numeric `APP_VERSION_MAJOR/MINOR/PATCH` defines,
  passed to every C file;
- `build/generated/rg_build_version.h`, which the Windows resource script reads
  (`windres` cannot expand a quoted `-D` value), giving the executable's file
  properties the same version;
- the string the self-updater compares against the latest release tag.

So `ROBOTGAME_VERSION=0.4.2 premake5 gmake2 && make config=release_x64` produces
a binary that reports `0.4.2` and updates itself to any newer release. A local
build with no `ROBOTGAME_VERSION` reports `0.1.0-dev` and treats every published
release as newer, which is what you want while testing the updater.

## Continuous integration

`.github/workflows/ci.yml` runs the same gate on three events:

| Event | What it is for |
| --- | --- |
| `pull_request` | builds and tests the pull request, then queues it when green |
| `merge_group` | the queue re-runs the gate on the queued commits merged into current `main` |
| `push` to `main` | the commit that actually landed |

1. **build-test** (`Build and test (MinGW GCC)`, the required status check on
   `main`) — installs the pinned premake5 and MSYS2 GCC, generates the makefiles,
   builds Debug and Release, checks that the version string is really in the
   executable, then runs the test runner in both configurations and requires the
   `0 failures` summary.
2. **enqueue** — runs only when `build-test` succeeded, then re-reads the pull
   request and continues only if it is still open, not a draft, and based on
   `main`. It enables auto-merge (`gh pr merge <n> --auto --merge`), which merges
   the pull request with a merge commit once the required checks pass; it merges
   nothing itself. A stacked pull request (base = another branch) is skipped on
   purpose; its owner retargets it to `main` once the parent lands.
3. **enqueue, second step** — waits for that merge, then dispatches
   `release.yml` for `main`'s head. A merge made by the auto-merge service starts
   no `push` workflow, which is why the release is started here.

Both jobs use `GITHUB_TOKEN` with `contents: write`, `pull-requests: write` and
`actions: write`. No personal access tokens and no repository secrets are
involved.

### Branch protection

`main` is protected by a ruleset (`main landing pipeline`) that requires the
`Build and test (MinGW GCC)` check and forbids deleting or force-pushing the
branch. Consequences worth knowing:

- `main` takes **merge commits only**. Squash and rebase merging are disabled at
  the repository level, because a squash rewrites `main`'s tree and orphans every
  branch based on the squashed commit — the branch has to be `rebase --onto`'d by
  hand. A merge commit keeps every base reachable, so `git pull` is enough.
- A pull request with a red or missing `Build and test (MinGW GCC)` cannot land.
- `strict_required_status_checks_policy` is off, so a pull request does not have
  to be updated before it merges.

**The merge queue is not enabled, and cannot be on this repository.** GitHub
rejects a `merge_queue` ruleset rule for a repository owned by a personal
account (`422 Invalid rule 'merge_queue'`, verified 2026-12-17); it needs an
organization on a plan that includes merge queues. `ci.yml` already handles the
`merge_group` event, so enabling the queue after moving the repository into an
organization is a repository setting, not a workflow change.

See [pipeline.md](pipeline.md) for the day-to-day workflow.

## Release pipeline

`.github/workflows/release.yml` runs on pushes to `main` and on
`workflow_dispatch` (manual re-release, with an optional `ref_sha` input). It:

1. computes the next version from `releases/latest` (falling back to the newest
   `v*` tag) as `PATCH + 1`, and refuses to proceed if the result would not be
   newer;
2. builds the Release configuration with `ROBOTGAME_VERSION` set to that version;
3. runs the tests against the exact binary being shipped;
4. creates a GitHub Release tagged `vX.Y.Z`, marked `--latest` so
   `https://api.github.com/repos/MurderBot1/RobotProject/releases/latest`
   resolves to it, attaching the executable as **`RobotGame.exe`** — a stable
   asset name the updater depends on.

**One release per merge, and none when nothing changed.** Three triggers, one
outcome:

| Trigger | Why |
| --- | --- |
| `workflow_dispatch` from `ci.yml` | a merge made by the auto-merge service fires no `push`; the run that watched the merge starts the release |
| `push` to `main` | a merge made by a person with their own token does fire `push` |
| every 15 minutes (`schedule`) | publishes `main`'s head if it still carries no `vX.Y.Z` tag, so a cancelled or missing run cannot leave a landing with no release |

Duplicates are impossible rather than unlikely: the first step skips a checkout
that is not on `main` or already carries its tag, the concurrency group
(`release`) is never cancelled, and the "must be newer than `releases/latest`"
check refuses a version that is not an increment. Only the commit `main` points
at is marked `--latest`; an older commit still publishes, so no merge goes
without a build, but it cannot displace the newest one in the updater's view.

## Self-update

On launch, `RobotGame.exe` asks
`https://api.github.com/repos/MurderBot1/RobotProject/releases/latest` (WinHTTP,
no external runtime), compares the tag with its baked version, and when the
release is newer, downloads the `RobotGame.exe` asset and replaces itself:

1. the download lands next to the executable as `RobotGame.exe.new-download`, is
   checked for a `MZ` header, and is rejected unless the bytes contain the
   version the release advertises (a truncated or mislabelled asset never
   replaces a working install);
2. the running binary is renamed to `RobotGame.exe.old<pid>` — Windows permits
   renaming a running image even though it cannot delete one;
3. the download is moved into the original name, and the new binary is launched
   with `--updated-from=<old path>` while the current process exits;
4. the next launch deletes any `RobotGame.exe.old*` leftovers.

Every run appends to `RobotGame.log` next to the executable, which is how an
update that happened silently can be audited afterwards.

Command-line flags, useful for testing the updater without a window:

| Flag | Effect |
| --- | --- |
| `--update-only` | run the update check and exit without creating a window (exit codes: `0` nothing to do, `10` update applied, `11` check failed) |
| `--no-update` | never check for updates |

The check also runs on a background thread in normal windowed mode, so a slow
network never stalls the game loop.

## Rendering a frame without taking the screen

Every visual check goes through the offscreen capture mode. It renders real
frames through the full pipeline - same passes, MSAA, shadows, tonemapping -
into a window that is created hidden (`WS_POPUP | WS_EX_NOACTIVATE |
WS_EX_TOOLWINDOW`), is never shown, has no taskbar entry and never takes focus,
then writes a PNG and exits.

```
bin/Release/RobotGame.exe --capture <path.png> [--size 2560x1440] [--frames N] [--scene <name>]
```

- `--capture <path.png>` writes one frame to that exact file. A path that is a
  directory instead writes the whole showcase set as `<dir>/scene-NN-name.png`.
- `--size WxH` defaults to 960x540 for the interactive window and to 2560x1440
  for the showcase set; pass it explicitly for anything you intend to judge.
- `--frames N` is how many frames the scene settles for before the shot is taken
  (minimum 8, default 40). Raise it if a scene needs longer to finish generating.
- `--scene <name>` picks one of the showcase scenes by name; an unknown name logs
  and falls back to the first. Run with `--capture <dir>` to write them all.

Useful with it: `--no-sound`, `--no-update`, and `--passes=<bitmask>` to isolate
a pass (bit 0 shadows, 1 depth prepass, 2 light cull, 3 SSAO, 4 opaque, 5 sky,
6 transparent, 7 bloom, 8 tonemap, 9 UI; 1023 is everything).

Never run the interactive window to grab a screenshot: it takes the screen from
whoever is using the machine.
