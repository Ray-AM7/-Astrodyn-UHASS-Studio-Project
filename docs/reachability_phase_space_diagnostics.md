# Reachability Tracer + Phase-Space Diagnostics Pass

This pass keeps the reachability engine in raw Brain-Truffle-style spray mode and adds visuals/diagnostics that make the hidden 4D state-space behavior visible.

## What Brain Truffle describes

The video first explains why position-only probability grids fail: spacecraft can occupy the same physical point with different velocities, so the distribution really lives in position+velocity phase space. A dense 4D grid is too expensive, and grid interpolation introduces artificial diffusion. The compromise is non-stop tracers/rays with a statistical mindset: randomly firing, limited-fuel spacecraft, offspring to fill gaps, and a grid that limits density in phase space.

## What Astrodyn now does

Astrodyn uses a sparse phase-space occupancy grid over:

- `x`
- `y`
- `vx`
- `vy`
- time bin
- remaining delta-v/fuel bin

The grid is not a dense probability-PDE solver. It is a sparse pruning and visualization structure. The live GUI frame now exposes sampled grid-cell centers so the 4D state space can be viewed through 2D slices.

## Initial tracer spawning

The default start mode samples tracers around the selected spacecraft's source orbit. For a circular LEO spacecraft, this looks like spacecraft all around the orbit at once instead of many exact clones stacked at the current true anomaly. You can still disable this with `sample along selected source orbit` to start all tracers near the selected current state.

This differs slightly from the video's examples, where Brain Truffle sometimes visualizes whole rings/orbit families with millions of samples colored by firing strength. Astrodyn's current version is the computationally smaller version: sample the orbit, then use random/mixed propulsion and offspring to spread.

## New diagnostics

The core exposes:

- `compute_reach_diagnostic_point`
- `compute_reach_diagnostics`
- `total_specific_potential`
- `local_specific_orbital_energy_at_time`

The Qt diagnostics view shows:

1. potential energy and specific orbital/total energy vs time
2. phase-space slice: `x` vs `vx`
3. radial phase slice: `r` vs `vr`
4. velocity vs radius

The phase-space panels can overlay:

- selected ranked route
- live tracer preview paths
- current live tracer cloud
- sparse phase-grid cell centers

## GUI/layout changes

The main toolbar is fixed at the top. The Reachability Controls and Diagnostics Controls panels are Qt dock widgets, so they can be moved, floated, nested, or resized. The central visualization widgets use world-to-screen scale based on meters per pixel, so resizing the window expands field of view instead of stretching the world geometry.

## Still not implemented

This is still not a full dense 4D probability transport solver. It also does not yet implement full boundary tracing, adaptive shadow-region resampling, or exact route-family refinement. Those would be future reachability/optimization passes.
