# Delta-v guidance, tracer colors, and gravity-influence thresholds

## Tracer color meaning

Tracer color now represents the fraction of the original delta-v budget that remains, rather than the number of burns completed.

- Gold: most of the budget remains.
- Orange/pink: an intermediate fraction remains.
- Violet: little or no delta-v remains.
- Cyan outline/underlay: continuous thrust is active during the current step.
- White flash/ring: a discrete impulse occurred at that sample.

The same remaining-budget mapping is used for live tracers and Trajectory Viewer path segments. Every recorded sample stores its remaining delta-v, so a saved path keeps the correct color history.

## Initial tracer variations

Selected-source-state initialization supports independent maximum position and velocity variations. Full-reference-orbit initialization samples the selected source's bound osculating orbit and applies only the configured velocity variation at each anomaly.

These values define bounded seed clouds; they are not extra maneuvers and do not consume the tracer's delta-v budget.

## Gravity is always modeled

Every gravity-enabled body continues to contribute to the acceleration calculation. Influence thresholds do not remove the Sun, Moon, planets, or other bodies from the dynamics.

The thresholds only decide when a body is important enough to activate categorical policies such as:

- selecting the active local gravity field;
- reducing local or encounter timesteps and burn resolution;
- classifying an energy lock;
- recognizing a gravity-well transition;
- enabling encounter-related proposal logic.

A body's influence is measured using acceleration magnitude:

    a_i = mu_i / r_i^2

A body is significant when its acceleration is at least the configured fraction of the strongest local acceleration. For example, a significance fraction of 0.40 admits bodies contributing at least 40% as much acceleration as the strongest body.

The active gravity field uses hysteresis. With a switch ratio of 1.25, a challenger must be at least 1.25 times stronger than the current field before the categorical field changes. This avoids rapid switching near an approximately balanced boundary while still recognizing transitions before one influence becomes overwhelmingly dominant.

## Prograde and retrograde continuous thrust

Prograde and retrograde are stored as orbital steering laws, not as fixed inertial vectors. At every propagation step, the thrust direction is recomputed from velocity relative to the active gravity body:

    u_prograde = unit(v_tracer - v_body)
    u_retrograde = -u_prograde

Consequently, a locked prograde burn remains tangential as the tracer moves around a curved orbit. Arbitrary-direction commands can still be inertially locked when that direction policy is selected.

## Burn timing and delta-v preservation

The engine separates three decisions:

1. Should a burn proposal be made now?
2. Which direction should the proposal use?
3. Which allowed magnitude should it use?

The base random proposal chance is interpreted per local reference orbit and converted to the current timestep. This prevents a smaller numerical timestep from causing much faster fuel expenditure.

Outside recognized event windows, two controls preserve future maneuver authority:

- non-event delta-v reserve fraction;
- non-event maximum burn fraction.

A random exploratory burn cannot spend below the reserve and cannot consume more than the configured fraction of the original budget in one maneuver. Recognized event windows may override those restrictions.

A burn cooldown also prevents repeated proposals in adjacent integration steps.

## Orbital-event guidance

Periapsis and apoapsis are recognized using radial-velocity sign crossings relative to the active gravity body. For a valid bound osculating orbit, configurable windows around the predicted apsides allow proposals shortly before or after the exact crossing.

Event guidance changes proposal probability and the guided portion of direction choices. It does not force every path into a prograde periapsis burn.

The direction population retains:

- a coast parent when child branching is enabled;
- a configurable random-exploration share;
- prograde and retrograde proposals when enabled;
- radial inward/outward proposals;
- target-directed proposals where appropriate;
- multiple discrete magnitude branches.

This is intentionally a soft sampling bias rather than a rule that prunes non-Oberth trajectories. Ballistic capture, weak-stability, bi-elliptic, encounter-assisted, and other non-Hohmann families therefore remain searchable.

## Encounter and moving-target guidance

Encounter guidance is activated by a significant secondary-body influence or a gravity-field transition, subject to the configured encounter distance. It is not continuously active merely because another body has a tiny nonzero gravitational effect.

Moving-target guidance predicts the closest linear relative approach over a configurable look-ahead horizon. A target window becomes relevant when the predicted miss falls within a configurable multiple of the target tolerance. This affects when proposals are sampled; it does not require thrust directly toward the target.

The Trajectory Archive records maneuver reasons so event behavior can be inspected:

- P: periapsis/Oberth opportunity
- A: apoapsis/periapsis-shaping opportunity
- E: encounter opportunity
- T: moving-target opportunity
- X: random exploration
