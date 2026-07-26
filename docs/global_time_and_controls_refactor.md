# Shared controls, global epoch, and reachability policy refactor

## One shared universe and one global epoch

Sandbox, Reachability, and Trajectory Viewer now operate on the same `Universe` object. The editable global time in the bottom hub is the authoritative epoch for the state currently shown.

- Sandbox time seeking restores the t=0 structural baseline, reapplies recorded manual impulses, and propagates to the requested epoch.
- Reachability snapshots the current shared universe, runs from that absolute epoch, synchronizes live body states into the same universe for rendering, and restores the pre-run snapshot when finished or stopped.
- Trajectory Viewer snapshots the current universe, restores the selected trajectory's saved start-body states and epoch, and restores the prior universe when leaving the viewer.
- Adding or removing a body first returns the sandbox to t=0, modifies the shared universe, and captures a new t=0 baseline.

## Shared bottom hub

The bottom hub is visible in all three modes and owns:

- global t
- play/pause
- dt
- local reachability dt
- steps per frame
- integrator
- zoom scale
- labels, trails, stars, barycenter, and true-size toggles
- center selected
- follow selected
- co-rotating frame origin and axis
- trail reference body
- fit view

Trajectory playback uses the same dt and steps/frame instead of a separate speed control.

## Independent pruning and termination toggles

The pruning panel independently controls:

- density-triggered evaluation
- duplicate/redundancy removal
- out-of-delta-v energy-lock removal
- continuous-boundary interior removal
- impact/altitude termination
- target-success termination

The cell density value is an evaluation trigger, not a survivor cap. There is no global live-tracer budget.

## Continuous propulsion

The continuous mode does not begin thrust immediately. The base event-aware burn proposal probability is evaluated only while a tracer is coasting. Once thrust begins, it remains active until its delta-v budget is depleted.

Direction choices can be:

- prograde/retrograde only
- a user-selected number of directions around 360 degrees

Direction evolution can be:

- locked at ignition
- changed only when entering a different dominant gravity field
- unrestricted

Acceleration choices can be:

- one common locked acceleration
- values from minimum to maximum in the selected acceleration step

## Central gravity body for the source orbit

This is not the tracer source. It is the gravity-producing body used to calculate the selected source object's osculating orbit for full-orbit spawning. A normal spacecraft is therefore not listed unless its gravity is explicitly enabled and it has a nonzero gravitational parameter.
