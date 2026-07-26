# Meridian

**Spacecraft dynamics, maneuver exploration, and reachability analysis in C++ and Qt.**

Meridian is an interactive orbital simulation environment for exploring how a spacecraft can maneuver through multi-body systems when targets move, propulsion is limited, and several valid route families may exist. It combines a shared-universe sandbox with an adaptive reachability engine and a trajectory archive for comparison and replay.

## What Meridian does

- Simulates multi-body orbital dynamics with configurable numerical integrators.
- Supports impulsive maneuvers and continuous thrust with finite maneuver budgets.
- Explores maneuver timing, direction, and magnitude across spacecraft state space.
- Uses event-aware proposal logic around apsides, encounters, gravity-field transitions, and moving-target opportunities.
- Preserves alternative route families with adaptive spawning and configurable pruning policies.
- Evaluates moving-body targets using center-relative or surface-relative constraints.
- Provides inertial, body-relative, following, and co-rotating views.
- Stores discovered routes in a sortable trajectory archive for synchronized replay.
- Keeps Sandbox, Reachability, and Trajectory Viewer modes inside one shared universe and global timeline.

## Why it exists

Trajectory design becomes difficult quickly when gravity sources interact, destinations continue moving, fuel and time are constrained, and each maneuver changes the decisions available later. Meridian is intended to make that design space visible: users can test assumptions, compare maneuver strategies, inspect tradeoffs, and study both conventional and unconventional routes rather than receiving only one predetermined answer.

The project also serves as a practical environment for studying orbital mechanics, propulsion, numerical integration, reference frames, vector and linear algebra, Hamiltonian and symplectic ideas, probabilistic search, optimization, controls, simulation architecture, and verification.

## Main workspaces

### Sandbox

Build or load a system, add bodies and spacecraft, apply maneuvers, change integration settings, inspect orbital behavior, and move the universe to an editable global epoch.

### Reachability

Choose a source state or distribute tracers along a valid osculating orbit, define propulsion and target constraints, configure guidance and pruning behavior, then calculate or visualize the reachable maneuver space.

### Trajectory Viewer

Load one or more archived routes into the same universe, replay them from their saved starting epoch, compare them in different reference frames, and inspect maneuver histories.

## Download for Windows

Windows users do not need CMake, Qt, or a compiler. Download and run the single installer:

- **`Meridian-Windows-x64.exe`**

The installer includes Meridian and all required Qt runtime files. Release packaging instructions are in [`docs/WINDOWS_RELEASE.md`](docs/WINDOWS_RELEASE.md).

## Build

### Requirements

- CMake 3.16 or newer
- A C++17 compiler
- Qt 6 Widgets for the desktop application

### Configure and compile

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Run the application:

```bash
./build/meridian
```

If Qt 6 Widgets is unavailable, CMake still builds the core library and regression tests.

## Tests

Run all registered tests:

```bash
ctest --test-dir build --output-on-failure
```

Or run them directly:

```bash
./build/meridian_regression
./build/meridian_reachability_regression
```

The regression suite covers propagation, tracer initialization, no-pruning behavior, target crossing, maneuver-budget accounting, orbital-event probability behavior, continuous-thrust direction handling, and safe near-body initialization.

## Repository layout

```text
app/qt/                 Qt desktop application
include/meridian/       Public C++ headers
src/                    Dynamics and simulation implementation
src/reachability/       Reachability and maneuver-search engine
tests/                  Regression tests
docs/                   Design and implementation notes
scripts/                Plotting and analysis utilities
```

## Current direction

Planned development includes 3D and 6-DOF dynamics, stronger optimization and pruning, uncertainty-aware trajectory evaluation, navigation and state estimation, closed-loop guidance and control, higher-fidelity propulsion models, and broader validation against established astrodynamics tools.

## Trajectory Viewer timing

Archived trajectory samples use the same absolute global-time axis as the shared universe. Playback validates route epochs, preserves instantaneous pre/post-burn samples, disables collision mutation during observational replay, and restores the prior universe state when the viewer is closed.
