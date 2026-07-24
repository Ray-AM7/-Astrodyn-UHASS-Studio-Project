# Reachability: modular propulsion, priority-aware pruning, and phase-grid frames

This pass keeps one general Brain-Truffle-style spray/reachability engine instead
of splitting the app into many named route engines.

## Control model

The search still uses fuel-limited spacecraft tracers, but the control packets can
now behave more like impulses, finite burns, or almost-continuous thrust:

- `ImpulsiveSpray`: instantaneous delta-v packets.
- `ContinuousThrust`: acceleration integrated through the dynamics step.
- `MixedImpulseAndContinuous`: uses both packet types.

Continuous thrust has an additional arc style:

- `RandomFiniteArcs`: short/random thrust arcs.
- `LongFiniteArcs`: long arcs that can look like low-thrust spirals or long transfer burns.
- `FullContinuous`: thrust is on for the whole search, with periodic direction retargeting.
- `PulseTrain`: short repeated pulses.

This means the non-continuous/random tracer engine can still discover paths that
look like long finite burns or full continuous burns without needing a separate
route solver.

## Engine profile scaffold

`ReachEngineProfile2D` is a lightweight placeholder for future propulsion/GNC
work. It can hold a named engine, equivalent continuous acceleration, impulse
packet size, Isp, duty cycle, and burn duration limits. Today the GUI still uses
simple acceleration and delta-v controls by default, but the engine now has a
place to attach imported thrust profiles later.

Future expansion should let the user define engines like:

- main chemical stage
- correction thrusters
- electric propulsion
- RCS jets
- imported thrust-curve engines

and then choose which engines are allowed during each mission leg.

## Pruning vs final ranking

Final ranking is non-destructive. It sorts successful routes after the search.

While-running pruning is destructive. It decides which tracers survive while the
search is still unfolding.

The engine now supports:

- `RawDensity`: sparse 4D phase-grid occupancy limiter.
- `ResourceDominance`: same phase cell keeps tracers with more future maneuver authority.
- `ContinuousBoundary`: sparse approximation of Brain Truffle's fastest-time continuous boundary tracing.
- `PriorityAwareAuto`: chooses pruning from the user's top final-ranking priority.
- `MissionScore`: old target-score pruning, useful but no longer the default.

`PriorityAwareAuto` currently does this:

- if the top priority is `TimeOfFlight` and continuous thrust is available, use `ContinuousBoundary`.
- if the top priority is delta-v/propellant, use `ResourceDominance`.
- otherwise use `RawDensity`.

This avoids changing engine behavior when final ranking alone is enough.

## Phase-grid coordinate frames

The sparse grid no longer has to bin inertial `x,y,vx,vy` only. The user can set
the frame used for pruning cells:

- `Inertial`
- `BodyRelativeInertial`
- `BodyPairRotating`

This changes the underlying pruning behavior, not just the visualization.

Examples:

- For LEO/Earth-centered search, use Earth-relative cells.
- For lunar capture, use Moon-relative cells.
- For Earth-Moon low-energy work, use Earth-Moon rotating cells.

The config also includes `leg_phase_frames`, so future work can use one pruning
frame for the Earth-departure leg, another for the lunar flyby/capture leg, and
another for the final target leg.
