# Astrodyn Sim

Astrodyn Sim is an interactive 2D astrodynamics sandbox for building, visualizing, and experimenting with orbital systems. The current Phase 1 version focuses on a clean object-oriented simulation framework, live visualization, editable objects, preset orbital systems, and basic spacecraft/test-particle maneuver controls.

The long-term goal is to grow this into a trajectory-design and orbital maneuvering tool with finite-burn planning, intercept/repositioning simulations, reachability/probability tracing, Monte Carlo studies, and eventually GNC-style modules.

## Current Features

* Interactive 2D simulation viewport using SFML
* Dear ImGui interface for buttons, fields, object editing, and simulation controls
* Mouse-based navigation

  * Scroll wheel zoom
  * Right-click drag pan
  * Left-click object/label selection
* Starfield background for visual navigation
* Barycenter origin marker
* Labels that remain visible even when objects are too small to see at true scale
* True-size rendering option for physical body radii
* Editable object properties through GUI fields
* Preset loading

  * Blank sandbox
  * Earth-Moon system
  * Solar System preset
* Object creation from GUI
* Circular orbit initialization when creating new objects near a selected body
* Gravity source toggle per object
* Affected-by-gravity toggle per object
* Dynamic/fixed-body toggle
* Trail rendering
* Basic collision handling

  * Small objects can merge/stick into much larger bodies
  * Comparable objects use a simple elastic collision response
* Universe-level propagation methods

  * Symplectic Euler
  * Velocity Verlet
  * RK4
* Relative kinematics display

  * Velocity relative to barycenter
  * Velocity relative to strongest gravity source
  * Tangential velocity vector and tangential speed
  * Spacecraft velocity relative to origin and target bodies
* Basic maneuver controls for spacecraft and test particles

  * Impulsive prograde/retrograde burns
  * Continuous prograde burn toggle
  * Editable burn acceleration

## Object Model

Every object in the simulation inherits from the abstract `SpaceObject` base class.

Current object hierarchy:

```text
SpaceObject
├── LargeBody
├── SmallBody
├── SpaceCraft
└── TestParticle
```

### SpaceObject

Base properties include:

* Position vector
* Velocity vector
* Momentum vector
* Spin angular momentum placeholder
* Orbital angular momentum calculation
* Gravity enabled toggle
* Affected-by-gravity toggle
* Dynamic/fixed toggle
* Collision toggle
* Trail toggle
* Origin body index
* Target body index
* Continuous burn settings

### LargeBody

Used for planets, stars, and moons.

Additional properties:

* Mass
* Radius
* Atmosphere radius
* Atmosphere density
* Average temperature

### SmallBody

Used for asteroids, comets, and small natural bodies.

Additional properties:

* Mass
* Density
* Ice content
* Average temperature

### SpaceCraft

Used for spacecraft and controlled vehicles.

Additional properties:

* Mass
* Battery/charge fraction
* Fuel
* Engine impulse
* Thrust
* Drag coefficient
* Sun vector placeholder
* Earth vector placeholder
* Star vector placeholder
* Origin body
* Target body

### TestParticle

Used for future Monte Carlo and statistical tracing workflows.

Additional properties:

* Particle area
* Area density
* Shape ID
* Monte Carlo / Statistical Tracing mode toggle

## Presets

### Blank Sandbox

Starts with an empty universe.

### Earth-Moon System

Loads:

* Earth
* Moon
* A spacecraft in low Earth orbit

The Earth is fixed at the initial origin, and the Moon is initialized at an approximate real Earth-Moon orbital distance.

### Solar System

Loads:

* Sun
* Mercury
* Venus
* Earth
* Moon
* Mars
* Phobos
* Deimos
* Ceres
* Jupiter
* Saturn
* Uranus
* Neptune

The Solar System preset uses approximate real masses, radii, semi-major axes, and eccentricities. Angular positions are not date-accurate yet. This is a simplified 2D orbital sandbox, not a full ephemeris model.

## Controls

Most controls are available through the Dear ImGui interface.

Mouse controls:

```text
Left click        Select object or label
Right click drag  Pan camera
Scroll wheel      Zoom around cursor
```

Keyboard controls currently kept for maneuver testing:

```text
Space  Pause/play
B      Prograde impulsive burn on selected spacecraft/test particle
N      Retrograde impulsive burn on selected spacecraft/test particle
T      Toggle continuous burn on selected spacecraft/test particle
```

## Build Instructions

### Dependencies

Install required build tools and SFML:

```bash
sudo apt update
sudo apt install -y build-essential cmake libsfml-dev
```

Dear ImGui and ImGui-SFML are vendored in:

```text
external/imgui
external/imgui-sfml
```

Recommended compatible versions:

```text
imgui      v1.89.9
imgui-sfml v2.6
SFML       2.6.1
```

#
## Phase 3 reachability update

The reachability engine now follows the Brain-Truffle-style compromise more closely: non-stop fuel-limited tracers, raw random/mixed firing, offspring/resampling, and sparse 4D phase-space density pruning. The active 4D grid is `(x, y, vx, vy)` by default; time/fuel bins are optional but disabled in the raw mode so the engine is not just a position-only ray visualizer. See `docs/brain_truffle_style_reachability.md`.

## Build

```bash
rm -rf build
cmake -S . -B build
cmake --build build -j4
./build/astrodyn_app
```

## Current Limitations

This is a Phase 1 simulation framework, not a high-fidelity mission analysis tool yet.

Current limitations:

* 2D only
* Presets are approximate, not date-matched ephemerides
* No SPICE/JPL Horizons integration yet
* No atmosphere drag model yet
* No thrust direction control beyond simple prograde/retrograde behavior
* No fuel depletion model yet
* No spacecraft attitude dynamics yet
* No Monte Carlo or statistical tracing implementation yet
* No finite-burn trajectory planner yet
* No GNC, EKF, PID, or LQR modules yet

## Planned Next Steps

Future development goals include:

* Real ephemeris import using SPICE or JPL Horizons
* 3D vectors and quaternions
* Finite-burn maneuver simulation
* Propellant usage and delta-v accounting
* Intercept/repositioning guidance
* Monte Carlo uncertainty propagation
* Statistical tracing and reachability visualization
* Spacecraft attitude dynamics
* Sensor models
* EKF/state estimation
* PID/LQR control
* Trajectory tracking
* Public demo plots and writeup

## Project Direction

Astrodyn Sim is intended to become a practical orbital maneuvering and trajectory sandbox, especially for rapid repositioning, finite-burn vehicle behavior, and propulsion-aware orbital operations. Phase 1 establishes the object model, visual interface, editable simulation state, and basic propagation engine needed for those later features.

## Phase 3 merge: sandbox + reachability + Qt/OpenGL UI

This branch keeps the original Phase 1 SFML/Dear ImGui sandbox and adds the Phase 3 reachability engine plus an optional Qt/OpenGL GUI.

### Build core/examples

```bash
cmake -S . -B build
cmake --build build
./build/phase3_regression
./build/phase3_low_energy_demo
./build/phase3_reachability_demo
```

### Run the original Phase 1 app

If SFML/OpenGL and the vendored ImGui files are available, CMake builds:

```bash
./build/astrodyn_app
```

### Run the new Qt/OpenGL app

Install Qt6 development packages first:

```bash
sudo apt install -y qt6-base-dev libqt6opengl6-dev
cmake -S . -B build
cmake --build build
./build/astrodyn_qt
```

The Qt app restores the Phase 1 controls in a tabbed dark-mode UI and adds reachability search, live/pruned tracer overlays, ranked route visualization/playback, CR3BP effective-potential overlays, Lagrange points, gateway seed curves, and WSB sampling.

See `docs/phase3_merge_notes.md` for details.

## Reachability engine controls

The reachability engine now supports four control modes:

- `CoastOnly`: passive propagation/debugging.
- `ImpulsiveSpray`: random/biased impulse kicks with a delta-v budget.
- `ContinuousThrust`: low-thrust tracer spacecraft with fuel/delta-v limits.
- `MixedImpulseAndContinuous`: default Brain-Truffle-style route-discovery mode.

For visible GUI behavior, use `Mixed impulse + continuous` with a nonzero continuous acceleration such as `0.02 m/s^2`. For more realistic electric propulsion, reduce the acceleration and increase the time horizon.

If the GUI is slow, reduce initial tracers, lower max live/pruned points drawn, increase GUI update stride, disable pruned tracer display, or disable orbit trails.


### Reachability filters, seeds, and route refinement

The Qt reachability UI now separates:

- **Search/filter mode**: broad discovery, flyby-only, ballistic/weak-capture-only, gateway/manifold-seeded-only, Lambert-like seeded, and explore-nearby-selected-route.
- **Seed/guide toggles**: Oberth, flyby aimpoint, gateway, weak-capture, and Lambert-like route seeding.
- **Ranking priorities**: ordered modular criteria such as miss distance, arrival speed, delta-v/fuel, time, burn count, flyby count, close approaches, temporary capture count, and gateway count.

The Oberth seed now uses gravitational potential-well depth plus near-periapsis/closest-approach logic, rather than only rough distance. Target arrival velocity can also be entered relative to a selected reference body. After a search, ranked routes can be played back individually or together, and a selected route can be used as the seed for a narrower “explore nearby” search.


## Phase 3 reachability reset

The reachability engine now defaults to a cleaner raw spray model: fuel-limited tracer spacecraft, random impulsive kicks, continuous thrust arcs, offspring/resampling, and sparse phase-space grid pruning. The GUI hides the older Lambert/flyby/gateway/WSB seed modes for now; the only exposed optimization toggle is **Oberth-aware firing**, which concentrates stronger velocity-aligned firings near high-speed potential-well bottoms.

The Qt reachability menu is divided into Starting set, Target/constraints, Raw grid/spray propulsion, Optimization, Route ranking, and Live visualization/performance. Use **sample along selected source orbit** for LEO searches so large tracer counts are distributed around the orbit instead of being pruned as duplicate phase-space points.

See `docs/reachability_raw_spray_reset.md` for details.

## Phase-space diagnostics update

The Qt UI now includes a Phase / Diagnostics view and a dockable Diagnostics Controls panel. After running a reachability search, select a ranked route or live tracer preview to view potential/specific energy over time, x-vx phase-space slice, r-vr radial phase slice, and velocity-vs-radius plots. Live sparse 4D grid cells are shown as 2D projections in the phase plots.

## Phase-space diagnostics update

The Qt UI now includes a Phase / Diagnostics view plus dockable Reachability Controls and Diagnostics Controls panels. After running a reachability search, select a ranked route or live tracer preview to view potential/specific energy over time, x-vx phase-space slice, r-vr radial phase slice, and velocity-vs-radius plots. Live sparse 4D grid cells are shown as 2D projections in the phase plots.

## Phase 3 update: reachability pruning modes

The reachability engine now separates tracer propulsion, while-running pruning, and final route ranking.

New pruning modes:

- **Raw 4D density limiter**: default Brain-Truffle-style sparse phase-space pruning over `x,y,vx,vy`.
- **Resource dominance**: same 4D cell keeps tracers with more remaining maneuver authority.
- **Continuous boundary tracing**: sparse approximation of the continuous-thrust fastest-time boundary experiment.
- **Mission-score pruning**: old target-oriented pruning behavior.

See `docs/reachability_pruning_modes.md` for the distinction between continuous boundary tracing, random non-continuous spray, and final route ranking.


## Phase 3 modular reachability update

The reachability engine now separates tracer control, while-running pruning, and final route ranking. Continuous thrust can be configured as random finite arcs, long finite arcs, full continuous thrust, or pulse trains, so the same raw spray engine can produce impulse-like, finite-burn-like, and continuous-burn-like route families. Pruning can also run in inertial, body-relative, or body-pair rotating phase-grid frames. See `docs/reachability_modular_pruning_and_frames.md`.

## Current trajectory-search refactor

The former Phase 3 demo/test layer and disconnected low-energy tab have been removed. The reachability implementation now publishes a solver-agnostic `TrajectorySearchSummary2D`: feasible trajectory solutions, explicit constraint margins, objective values, provenance, Pareto status, and grouped trajectory families. The existing tracer/grid code is retained as a temporary internal generator while it is migrated toward event-driven children, multiple search augmenters, and high-fidelity refinement.

See `docs/trajectory_search_refactor.md`.
