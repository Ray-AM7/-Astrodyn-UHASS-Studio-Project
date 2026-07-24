# Reachability ray tracer cleanup: defaults, target frames, gravity, diagnostics

This pass keeps the reachability page focused on ray spawning and ray tracing before re-introducing advanced pruning/search features.

## Defaults

The GUI defaults are now Artemis/Orion-style enough to make lunar-transfer-scale behavior visible:

- target body defaults to Moon in the Earth-Moon preset
- coordinate frame defaults to `Target`, so target x/y shows `0, 0` for the selected target body
- arrival velocity frame defaults to `Target`, so target velocity shows `0, 0` relative to the target
- position tolerance defaults to 50,000 km so lunar encounter rays populate the route table while debugging
- velocity tolerance defaults to 1,500 m/s, but the require-velocity checkbox still controls whether this is enforced
- max search time defaults to 5.5 days
- max tracer delta-v defaults to 3,250 m/s for TLI-scale exploration from LEO
- impulse packet default is 3,250 m/s with low burn probability
- finite-thrust acceleration default is 0.95 m/s^2, roughly Orion-main-engine-class for a ~26 t spacecraft
- search dt defaults to 90 s to remain fast but still resolve lunar encounters better than huge time steps

## Target/frame semantics

The target coordinate frame now affects target x/y interpretation, not just the 4D pruning grid.

- `Inertial`: target x/y are absolute inertial km
- `Target`: target x/y are relative to the current target body, so the target body itself is `0, 0`
- body name: target x/y are relative to that body

The search still propagates internally in inertial coordinates. The relative target is translated to inertial at each search time using the selected reference body ephemeris.

## Ray spawning

The initial set is simplified to two modes:

- `Current spacecraft`: rays start near the selected spacecraft state
- `Full current orbit`: rays are sampled around the current orbit around the strongest/central body

Position perturbations are radial/along-track. Velocity perturbations can be turned on/off. In ballistic mode, the backend forces at least some initial spread so the rays are not identical duplicates.

## Gravity / moving bodies

Reachability searches now precompute a moving-body ephemeris for gravity sources over the search horizon. This means the Moon's gravity is applied at the Moon's propagated location rather than at a stale linearized/visual mismatch location.

## Live thrust colors

Live ray points now carry thrust-status flags:

- normal coast: teal
- impulse fired this step: yellow
- finite/continuous thrust currently active: blinking orange/yellow

## Diagnostics

The diagnostics tab remains available for:

- potential energy over time
- specific orbital / total energy over time
- x-vx phase-space slice
- r-vr phase-space slice
- velocity vs radius

The source can be a ranked route, live ray preview, or the selected sandbox object.
