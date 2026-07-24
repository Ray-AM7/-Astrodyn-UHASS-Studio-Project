# Reachability checkpoint, route playback, and orbital-energy burns

This pass fixes the main UX/physics mismatch in the ray-search view.

## Search checkpoint and moving bodies

When a reachability search starts, the engine captures the current sandbox state as a checkpoint. The search propagates from that checkpoint using its own search clock. The sandbox clock is not consumed by the search.

The reachability view now draws massive bodies from the same precomputed ephemeris that the ray integrator uses for gravity. This means the rendered Moon/Earth/etc. move to their `t + search_time` locations while the search or route playback is being viewed. Routes should no longer visually aim at the Moon's future location while the drawn Moon remains frozen at the sandbox location.

Sandbox behavior stays separate: the user's sandbox world resumes after the search and remains the world they can keep running from. Ranked-route playback uses the saved checkpoint ephemeris, not the live sandbox state.

## Gravity model for rays

The Moon's gravity is not a visual trick. Each ray integrates acceleration from every enabled massive body at every timestep:

```text
a_ray = sum(mu_body * (r_body(t) - r_ray) / |r_body(t) - r_ray|^3) + thrust_accel
```

`r_body(t)` comes from the checkpoint ephemeris. The GUI now draws those same `r_body(t)` locations in the reachability view.

## Search timestep safety

Large search dt values are still allowed for quick visual searches, but the ray integrator internally substeps gravity/finite-burn propagation at a maximum internal step of 180 seconds. This prevents the old behavior where `dt > ~1200 s` made rays appear to blast off in one direction or step through lunar/terrestrial gravity wells.

The exposed `search dt s` should be treated as search/display cadence. Smaller values are still better for close approaches.

## Impact / atmosphere guard

The default minimum-altitude guard is now 120 km. Any ray that intersects a body or falls below the guard altitude is stopped and rejected from ranked successful routes. This removes paths that pass through Earth/Moon or skim unrealistically through atmosphere.

## Ranked route table

The ranked route table now includes arrival and safety metrics:

- target-hit time
- closest target distance
- arrival relative speed at closest approach
- final miss distance
- final relative speed
- delta-v used
- propellant used
- time of flight
- burn count
- minimum body altitude
- event summary

Routes continue for a short post-arrival analysis window before being ranked, so a route that merely clips the edge of a wide lunar tolerance zone and then crashes is rejected instead of being shown as a clean success.

## High-impulse burns are finite now

The old impulse spray applied instantaneous velocity jumps. It now starts random high-thrust finite-burn arcs:

- random start time
- random duration
- limited max delta-v per burn arc
- limited total delta-v budget
- acceleration applied during propagation instead of teleporting velocity

## Orbital-energy burn timing

The GUI wording now avoids overloading “Oberth.” The control is called orbital-energy burn timing and has three modes:

- None: random timing
- Orbital-energy biased: burns are more likely near periapsis/deep wells and useful apoapsis windows
- Orbital-energy only: burns are only allowed near periapsis/deep wells or apoapsis-like windows

This applies to all burn modes. It covers both classic periapsis/deep-well prograde/retrograde energy changes and apoapsis burns that change periapsis, recircularize, or reshape the ellipse.

## Prograde / retrograde-only default

Prograde/retrograde-only burn directions are enabled by default. This keeps the first useful ray families closer to real orbital maneuvers. If this is disabled, directions become random-ish; a useful prograde/retrograde route may simply not be sampled in a given run.
