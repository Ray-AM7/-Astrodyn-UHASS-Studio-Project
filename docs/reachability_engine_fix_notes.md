# Reachability Engine Fix Notes

This update fixes two early Phase 3 issues:

1. **Tracer swarm looked passive.**
   - The previous reachability implementation mostly behaved like lightly perturbed test particles with rare impulse kicks.
   - The engine now defaults to `MixedImpulseAndContinuous`, so tracers act like fuel-limited spacecraft.
   - Available control modes:
     - `CoastOnly`: passive/debug mode only.
     - `ImpulsiveSpray`: random/biased discrete firings.
     - `ContinuousThrust`: Brain-Truffle-style continuously firing tracers.
     - `MixedImpulseAndContinuous`: default route-discovery mode.
   - Continuous thrust is acceleration-based so a large swarm can be simulated without instantiating a full spacecraft object per tracer.
   - All trajectory changes must come from modeled thrust or impulse. Offspring/resampling no longer gives a free velocity kick.

2. **GUI frame rate was too low.**
   - Live tracer callbacks are throttled with `live_callback_stride_steps`.
   - Live/pruned tracer rendering is capped with `max_live_states_per_frame` and `max_pruned_states_per_frame`.
   - The Qt starfield default was reduced from 9000 to 2400 stars.
   - Orbit trails are capped at 4000 points and decimated while drawing.
   - Route polylines are decimated while drawing.
   - The default Qt reachability search now caps live tracers lower so the UI stays usable.

## Practical interpretation

If tracers stay in the same orbit, first check the reachability tab:

- Control mode should be `Mixed impulse + continuous` or `Continuous thrust spray`.
- Continuous acceleration should be nonzero, e.g. `0.02 m/s^2` for visible toy-model behavior.
- Max delta-v should be large enough for the horizon.
- The position tolerance should not already contain the starting position, or the best route may legitimately be a coast-only route.
- Live tracer display can be expensive; reduce initial tracers, max live points drawn, or increase GUI update stride.

For physically realistic electric propulsion, reduce continuous acceleration. For visualization/debugging, intentionally exaggerated acceleration is acceptable.
