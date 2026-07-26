# Event-aware reachability refactor

This revision removes scalar trajectory scores, fixed per-cell survivor capacities, and the global live-tracer budget.

## Discrete search

Each decision is separated into:

1. whether to propose a burn,
2. which direction to propose,
3. which allowed delta-v magnitude to use.

The base burn probability is user-configurable and is multiplied near detected periapsis, apoapsis, close encounters, and moving-target windows. With adaptive children enabled, the parent remains as the coast/wait branch while children carry burn alternatives. Magnitudes are restricted to integer multiples of the configured delta-v step, up to remaining delta-v. An optional mode creates a branch at every available magnitude step.

Periapsis and apoapsis are detected from sign changes in radial velocity relative to the selected tracer reference body.

## Density-triggered pruning

A phase-space cell does not have a survivor capacity. Once its density threshold is reached, trajectories are evaluated for:

- local Pareto usefulness in miss distance, relative speed, delta-v and time,
- nearest-neighbor novelty,
- gap-filling child provenance,
- a short maturity grace period,
- a recent-burn grace period,
- energy-lock infeasibility after delta-v exhaustion,
- genuinely redundant nearby states.

## Moving targets and frames

Target constraints can be inertial, relative to a selected reference body, or relative to a moving target body. Position and velocity tolerances are evaluated against the propagated body state at every search step.

## Continuous mode

Continuous acceleration and boundary direction controls are isolated to continuous mode. The search expands a fixed-acceleration direction fan and retains the projected reachable boundary rather than using discrete burn settings.

## Sandbox reconciliation

- Reachability rendering uses reachability time and propagated reachability body states.
- The existing sandbox body instances are synchronized by name during live reachability playback.
- Left-click object selection, barycenter marker, object-size rendering, spawn radius controls, and all object spawn buttons are restored.
- Earth-Moon and full-Solar-System presets are barycentric and dynamic rather than pinning Earth or the Sun.
- Full-system preset loading automatically fits all bodies in view.
