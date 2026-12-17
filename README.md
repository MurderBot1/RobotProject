# RobotGame

A 3D game written in C, built with premake and GCC on Windows.

## Current state

This project is at its foundation, not its features. Right now it is:

- a minimal window that opens and runs, and
- a build, test, and CI skeleton around it.

There is no genre, gameplay, or design here yet; the project owner will specify what to build next. Treat this repository as the base the game grows on, not a description of a finished game.

## Building and testing

See [docs/BUILDING.md](docs/BUILDING.md) for prerequisites, build commands, how to run the game, and how to run the tests.

## Ground rules

Two rules from the project owner apply to every change. They are requirements, not aspirations.

### 1. Everything is programmed through code

> "everything should be programmed through code including 3d models, sound and other assets"

- **No external asset files.** The repository must not contain model files, textures, audio, or fonts, and must not fetch them from the network at build time or run time.
- **Assets are generated in C**, procedurally, at build time or at runtime: geometry, textures, and sound all come from code.
- **A change that adds an asset file fails review**, even if it is small, temporary, or a placeholder.

### 2. Everything is high performance

> "everything should be high performance"

- **Performance is a first-class requirement**, on par with correctness.
- **Hot paths stay allocation-free and data-oriented**: no per-frame heap allocation, iteration over contiguous data, no hidden copying.
- **A measurable slowdown is a bug**, tracked and fixed like any other defect, not deferred to a follow-up.

## Contributing

- Branch off `main` and open a pull request; never push to `main` directly.
- Keep each change focused and reviewable.
- Build and run the tests as described in [docs/BUILDING.md](docs/BUILDING.md) before pushing.
- Every change is judged against the ground rules above.
