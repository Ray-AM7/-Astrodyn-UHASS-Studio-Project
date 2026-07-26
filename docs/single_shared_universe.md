# Single shared Universe architecture

The Qt application owns exactly one `AppState::universe` instance. Sandbox propagation, preset loading, manual object creation, live reachability visualization, and archived trajectory playback all operate on that same instance.

- **Sandbox mode** propagates the shared Universe normally.
- **Reachability mode** pauses sandbox stepping and synchronizes the shared bodies to the reachability propagation frames. The reachability solver uses compact numerical state arrays internally, not a second GUI/sandbox Universe.
- **Trajectory Viewer mode** restores the shared Universe to the archived route start epoch, creates replay tracer objects in that same Universe, propagates the shared bodies forward, and interpolates selected route histories onto those replay objects. It supports play/pause, restart, stepping, looping, speed control, multiple selected trajectories, and follow-selected-body.
- Loading a preset clears and repopulates the same Universe rather than swapping world instances.

Continuous-thrust live tracers and replay trajectories use a bright cyan thrust color. Discrete trajectories retain the burn-phase color changes.
