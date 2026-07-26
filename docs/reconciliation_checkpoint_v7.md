# Reconciliation with checkpoint_playback_stabilized(7)

This tree uses the adaptive reachability refactor as the authoritative implementation. The stabilized checkpoint package was reviewed as a source of sandbox and playback fixes, not as the reachability backend.

Retained from the stabilized version:

- Spawn anchoring now rejects selected spacecraft/test particles as circular-orbit gravity anchors.
- Large visible sandbox timesteps are internally substepped to a maximum of 120 s, preventing common ejection/planet-crossing failures while preserving the requested playback speed.
- Sandbox trails are capped at 4,000 points to bound GUI memory and rendering cost.
- Archived reachability trajectories retain the exact body/start-state snapshot and problem definition from their own run. Replaying or refining older results no longer depends on the most recently executed search.

Superseded and intentionally not restored:

- The former low-energy tab, diagnostics, field plots, and low-energy source module.
- The previous raw-spray/fixed-density reachability configuration and checkpoint-specific search UI.
- SFML, ImGui-SFML, and standalone example executables.

The current reachability implementation remains split into discrete-burn adaptive exploration and continuous-thrust boundary tracing, with regional resolution, adaptive spawning, pruning, biases, persistent results, clustering, replay, nearby-route lookup, and refinement.
