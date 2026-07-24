# Reachability Ray-Tracer Reset

This pass strips the Reachability Controls panel back to the basics so the ray behavior is easy to reason about before adding pruning, child spawning, manifolds, Lambert solvers, or route-family refinement.

## What a ray is now

A ray is a cloned spacecraft state:

- position starts near the selected spacecraft position
- velocity starts near the selected spacecraft velocity
- small deterministic fan variation prevents thousands of identical clones
- optional Gaussian position/velocity spread adds Monte-Carlo variation
- every later trajectory change comes from propagation and optional modeled thrust

The default no longer spawns rays around the entire orbit. The default no longer gives radial launch directions.

## Propulsion modes

The GUI exposes only relevant controls for the selected mode:

- No thrust / ballistic rays: only gravity propagation
- Random impulse kicks: instantaneous delta-v packets with a per-step probability
- Random finite thrust arcs: acceleration integrated over time for held directions
- Mixed impulse + finite thrust: both kinds of modeled burns

Oberth-aware firing is the only exposed optimization toggle. It affects firing probability and along-track burn direction near high-speed close-approach/potential-well-bottom conditions. It does not activate flyby, Lambert, manifold, or WSB seeding.

## Internal grid/accounting

The simplified UI does not expose pruning modes. The engine still computes sparse 4D cells for diagnostics and future pruning work, but normal rays are not killed just because they share a coarse cell. With child spawning disabled, the live ray count stays bounded by the initial ray count.

The cell key is position and velocity in the selected coordinate frame:

- x
- y
- vx
- vy

Child/offspring spawning is disabled in this reset. Boundary tracing and mission-score pruning are intentionally out of the main ray-tracing workflow until the ray spawning and thrust behavior are correct. Final route ranking is kept on the Ranked Routes tab rather than mixed into the search controls.

## Coordinate frames

The coordinate-frame selector controls the phase-grid frame used for internal duplicate/density pruning:

- Inertial
- Target
- any body in the universe

`Target` always resolves to the currently selected target body in the background code, while still displaying as `Target` in the GUI.

## Search control

- Stop Search requests cooperative cancellation.
- Clear Search stops first if a search is running, then clears the current live/result display.
- The search uses its own `search dt s` and `search max time days`; these are not the sandbox simulation time.
- While a search is running, the sandbox is paused and the UI stays on the Reachability tab. When the search completes or is stopped, the sandbox pause state is restored.
- Mouse wheel changes combo boxes/spin boxes only after the widget has focus, preventing accidental hover-scroll edits.
