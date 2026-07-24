# Trajectory Search Refactor

This checkpoint removes the disconnected Phase 3 examples, Phase 3 regression executable, and the nonfunctional low-energy/weak-stability GUI tab.

## Salvaged

- Core two-dimensional dynamics and body ephemerides
- Controlled velocity-Verlet propagation with internal substepping
- Sparse phase-space occupancy grid
- Live tracer rendering and checkpoint playback
- Target, time, delta-v, altitude, and arrival-velocity constraints
- Physics-biased burn proposal machinery
- Adaptive nearby-route replay

## Replaced public result model

The old UI-facing result was centered on raw tracer paths, event lists, maneuver lists, free-form classifications, and diagnostics. Those structures remain internal to the current tracer implementation while the engine is transitioned, but downstream code now receives a solver-agnostic `TrajectorySearchSummary2D` containing:

- `TrajectorySolution2D`
  - normalized trajectory points
  - normalized actions
  - explicit constraint evaluations and margins
  - objective values
  - search/refinement provenance
  - feasibility and Pareto status
- `TrajectoryFamily2D`
  - grouped solution indices
  - representative solution
  - distinguishing features
- search-level warnings and counts

This allows future search generators—Lambert seeds, parameter sweeps, manifold/WSB calculations, architecture graph search, CEM/CMA-ES, shooting, continuation, and collocation—to return the same final representation.

## Intended next step

Replace timestep-random control generation with an event-driven proposal/child system:

1. propagate candidates to decision events;
2. request proposals from enabled physics/search policies;
3. spawn local, biased, novelty, and unrestricted children;
4. prune by hard constraints and sparse state-time-resource dominance;
5. preserve Pareto and novel survivors;
6. refine feasible witnesses and group them into trajectory families.

The low-energy calculations should return later as real search augmenters, not as a separate visualization tab.
