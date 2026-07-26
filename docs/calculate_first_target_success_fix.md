# Calculate-first and moving-target success correction

- Calculate-first progress callbacks no longer install live tracer frames into the renderer or synchronize propagated reachability bodies into the shared universe.
- The source spacecraft remains visible while an offline calculation is running.
- Target success is evaluated continuously over each propagation interval rather than only at the endpoint.
- Moving target positions and velocities are interpolated over the same interval as the tracer.
- Target and impact entry times are compared; whichever enabled terminal condition happens first determines the terminal state.
- Target-object-relative mode with zero offset interprets position tolerance as clearance from the target body's surface. A nonzero offset remains a point target relative to the body.
- Target-object-relative mode is now the default, and target selections survive object-list rebuilds.
- Paths that reach a target while immediate target termination is disabled are still classified into the successful archive at the end of the run.
