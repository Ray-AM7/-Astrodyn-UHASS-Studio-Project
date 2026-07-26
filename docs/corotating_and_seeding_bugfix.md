# Co-rotating camera and tracer seeding bug fix

## Co-rotating view

The application still owns one shared `Universe`. The new camera transform can be locked to any selected origin object and axis object. Every rendered point is translated by the current origin and rotated so the origin-to-axis line remains fixed on screen. The setting applies in Sandbox, Reachability, and Trajectory Viewer modes without creating another dynamics environment.

## Full-reference-orbit seeding

Full-orbit spawning now constructs distinct orbital states around the selected reference body. Positions are distributed by true anomaly and velocities are tangent to the source orbit with the source orbit's direction and speed. It no longer rotates rays around the source spacecraft position.

## Selected-state seeding

Selected-state spawning creates the requested number of initial tracers around the selected source state. Velocity perturbations use a meaningful fraction of the configured action increment; position perturbations remain small relative to the current phase cell.

## Child spawning disabled

When adaptive child spawning is disabled, one input tracer produces exactly one output tracer per propagation step:

- discrete mode selects either coast or one burn continuation;
- continuous mode assigns one direction from the configured fan to each initial tracer.

The continuous direction fan only branches when adaptive child spawning is enabled.

## Result retention

Terminal success and near-miss collections are no longer truncated by the previous default result limits. Every surviving terminal child route can therefore appear in Trajectory Archive.

## Display policy

The two opposing live/precompute checkboxes were replaced by one option:

- checked: calculate first, then display;
- unchecked: stream live propagation.
