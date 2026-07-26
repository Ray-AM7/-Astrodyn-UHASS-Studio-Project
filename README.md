# Astrodyn — Adaptive Reachability Sandbox

Astrodyn is a Qt/C++ orbital sandbox with a redesigned reachability engine for coarse route-family discovery followed by selective refinement.

## Current architecture

- **Sandbox mode** preserves the interactive body, propagation, burn, and playback controls.
- **Reachability mode** uses the same visualization and switches only the control panel.
- **Discrete-burn search** adaptively spawns children at decision/encounter opportunities, applies configurable exploration biases, and prunes locally redundant or dominated states.
- **Continuous-thrust boundary mode** is separated from discrete firing and supports an aggressively sparse front approximation.
- **Regional resolution** provides different timestep, phase-cell, and control resolution in global, local-body, and encounter regions.
- **Persistent Trajectory Archive table** supports sorting, multiselect replay, nearby-result lookup, and higher-resolution resampling/refinement. Results remain until explicitly cleared.
- **Start epoch propagation** advances all reachability bodies and the reference spacecraft to the requested sandbox time before tracers are spawned.
- **Precompute mode** runs the search first and renders after completion; live visualization is optional.

## Build

```bash
cmake -S . -B build
cmake --build build -j
./build/astrodyn_qt
```

Qt 6 Widgets is required for the GUI. The core regression target builds without Qt:

```bash
./build/phase3_regression
```

## Removed legacy content

The inactive low-energy UI/module, SFML application target, bundled SFML/ImGui dependencies, and standalone example executables were removed from this refactor.

## Reconciled stabilized sandbox fixes

This version supersedes `checkpoint_playback_stabilized(7)` while retaining its valid sandbox stability fixes: safe spawn anchoring, internal substepping for large GUI timesteps, bounded trail history, and per-run replay snapshots for archived reachability routes. See `docs/reconciliation_checkpoint_v7.md`.

## Visual and UI follow-up

- Reachability controls are inside a vertically scrollable panel.
- The canvas uses a QWidget/QPainter implementation rather than an OpenGL widget, avoiding the previous maximize/fullscreen instability.
- A checkable Follow selected body control continuously centers the camera on the selected object in sandbox and reachability playback.
- The Earth-Moon preset now includes the Sun and uses heliocentric Earth motion, lunar relative motion, an Earth parking spacecraft, and whole-system barycentric recentering.
- Continuous-thrust mode exposes continuous acceleration and boundary-direction fields while hiding discrete action-resolution fields.
- Body, trail, barycenter, tracer, and trajectory styling follows checkpoint playback stabilized v8; no older engine behavior was restored.

## Shared universe modes

The UI now uses one `Universe` instance for Sandbox, Reachability, and Trajectory Viewer modes. See `docs/single_shared_universe.md`.

## Latest reachability corrections

See `docs/corotating_and_seeding_bugfix.md` for the selectable co-rotating view, corrected full-orbit and selected-state tracer initialization, strict no-child population behavior, complete terminal-route retention, and the unified calculate-first/live setting.

## Global controls and population-policy refactor

The latest build adds the shared bottom control hub, one authoritative global epoch across all modes, independent toggles for every pruning/termination mechanism, event-initiated continuous thrust, direction/acceleration policy controls, minimum discrete burn magnitude rounding, and separate pruned-versus-terminated run counts. See `docs/global_time_and_controls_refactor.md`.
- **Trajectory Archive UI fixes** use true numeric sorting, viewer-only selected tracer labels, body-relative colored replay paths, and a compact fixed-height bottom control hub.


## Calculate-first and target-success fix

Calculate-first runs keep the shared universe visually frozen and do not display live tracer frames. Moving-body target success is detected across each propagation step before later collision events. For a target-body-relative target with zero offset, position tolerance is interpreted as distance above the target body's surface; nonzero offsets remain point-target tolerances.

## Delta-v guidance and gravity influence

Tracer colors now encode remaining delta-v, continuous prograde/retrograde commands track the local orbital tangent dynamically, seed-cloud variation is configurable, and event-aware proposal timing preserves a non-event fuel reserve without excluding non-Hohmann route families. Gravity from every enabled body remains in the dynamics; configurable acceleration-ratio thresholds only control when local-field-dependent policies activate. See `docs/delta_v_guidance_and_gravity_thresholds.md`.

### Smooth event-approach burn probability and Δv-only colors

Burn timing no longer jumps from the base random probability to a binary event probability. The engine computes continuous 0..1 opportunity measures for periapsis, apoapsis, significant gravity-well encounters, and predicted moving-target windows. The event contribution is converted to a timestep-normalized hazard over the configured event-window duration, so proposal likelihood rises smoothly as the event approaches, peaks at the event, and falls afterward without becoming dependent on the integrator step size.

Tracer and archived-trajectory colors now encode only remaining maneuver budget: white, yellow, orange, red, pink, then purple as remaining Δv decreases. Impulsive flashes, burn rings, and continuous-thrust cyan overlays are intentionally omitted.


## Additive smooth event probability and compact Reachability UI

The burn-proposal process now uses an additive continuous-time hazard. The user-selected base random chance per local orbit is always active. Periapsis, apoapsis, encounter, and moving-target ramps can only add a non-negative event hazard above that floor; moving away from an event returns the proposal rate to the base setting rather than to zero. The step probability is calculated as `1 - exp(-(lambda_base + lambda_event) * dt)`, which keeps the behavior stable when the propagation timestep changes.

The Guidance tab exposes the normal event boost directly. An expandable **Advanced smooth-ramp options** panel provides ramp width, sharpness, approach-side width, post-event width, and per-event weights. The strict apsis window remains separate because it controls when event maneuvers may spend through the non-event fuel reserve; it is not the probability ramp itself.

The Reachability controls are split into Setup, Propulsion, Guidance, Pruning, and Run tabs. Conditional controls are hidden when they do not apply: selected-state versus full-orbit variations, target/reference object selectors, velocity tolerance, discrete versus continuous propulsion fields, acceleration choices, child options, direction choices, event-family settings, density threshold, and continuous-boundary pruning.


## Final tracer safety, target-origin, and viewer polish

- Initial selected-state and full-orbit dispersions are pulled back only when
  their osculating conic would intersect the selected central body. Safe
  high-energy and escaping initial states remain allowed.
- The first impulsive or continuous-thrust action is rejected when it would
  immediately create a body-intersecting osculating conic from a safe bound
  starting orbit; the coast continuation remains available.
- Live and replay tracer colors use only the fraction of maneuver delta-v
  remaining: white, yellow, orange, red, pink, then purple as fuel is spent.
  Live-frame callbacks now include the total run budget, fixing the prior
  all-purple display.
- Tracer markers are rendered as small translucent spray particles rather than
  large radial-gradient bubbles.
- Target-body-relative constraints explicitly choose distance from the target
  center of gravity or distance above its physical surface.
- Trajectory Archive includes Remove selected from archive, which also unloads
  deleted replay objects and removes their saved start snapshots.
- Object-menu rebuilds and replay-object lifecycle operations preserve camera
  center and meters-per-pixel instead of resetting the view toward the Sun.
