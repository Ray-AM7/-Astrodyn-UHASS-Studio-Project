# Brain-Truffle-style reachability implementation notes

This branch turns the reachability engine into the version described in the video instead of a set of named-route modes.

## What the video does conceptually

The transcript works through these steps:

1. A position-only probability grid is not enough because multiple spacecraft can occupy the same position with different velocities.
2. The state must be represented in phase space: `x, y, vx, vy` for the 2D sandbox.
3. A dense 4D grid is too expensive and interpolation creates numerical diffusion.
4. The practical compromise is non-stop tracers with random firing, limited fuel, offspring/resampling to fill gaps, and a grid that limits density in phase space.
5. For quick inspiration, the blob can be slightly over-expanded, then promising paths are refined later.

## What this branch implements

Implemented now:

- Sparse 4D phase-space density grid using `(x, y, vx, vy)` by default.
- Optional time/fuel dimensions can be re-enabled, but default pruning is strict 4D.
- Tracers are spacecraft-like: they can use impulsive delta-v packets and/or continuous low-thrust acceleration.
- Every burn consumes delta-v/propellant budget.
- Offspring/resampling clones the same state and diversifies future controls. It does not create free velocity jumps.
- Under-filled phase cells spawn descendants to fill gaps.
- Over-filled phase cells prune excess tracers.
- Initial launch sets include:
  - current-state cloud
  - orbit everywhere
  - orbit everywhere plus velocity spread
  - delta-v rings from the current state
- Oberth-aware optimization is the only active optimization knob for now.
- Diagnostics show projected phase-space slices, velocity-radius plots, and energy/potential histories.

## What is intentionally not implemented

Still not implemented:

- Dense 4D probability PDE transport.
- Interpolated probability-grid advection.
- Exact boundary tracing for continuous-thrust fastest-time problems.
- Adaptive local/interplanetary region subdivision from the later video section.
- Full route-family clustering.
- True Lambert/B-plane/manifold/WSB targeters.

This matches the practical compromise from the transcript: tracers explore while the sparse phase-space grid regulates density and computational cost.

## Important GUI defaults

For obvious LEO departure behavior:

- initial set: `Orbit everywhere` or `Delta-v rings from current state`
- tracer control: `Mixed: impulse + continuous` or `Impulsive spray`
- max total delta-v: `3200 m/s` or higher
- max impulse kick: `450-900 m/s`
- max time: `2-5 days`
- strict sparse 4D phase grid: on
- spawn offspring in under-filled phase cells: on
- show live tracers: on
- show pruned tracers: off unless debugging

The best ranked route may still stay near LEO if the target is near LEO and the ranking is miss-distance-first. Check `swarm_max_radius_km` in the CLI demo or use the live/pruned overlays to see the whole search cloud, not only the best target-hit path.
