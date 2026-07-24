# Reachability filter / seed / ranking cleanup

This branch separates three ideas that were previously blended together:

1. **Search/filter mode** — hard selection of what the search is trying to return.
   - Broad discovery
   - Flyby-required only
   - Ballistic / weak-capture only
   - Gateway / manifold-seeded only
   - Lambert-like seeded
   - Explore nearby selected route

2. **Seed / guide toggles** — ways to steer the tracer spray without guaranteeing that only those paths survive.
   - Oberth seed: encourages firing near the bottom of a local gravitational potential well / periapsis-like region.
   - Flyby seed: points some controls toward a selected flyby body.
   - Gateway seed: points some controls toward an approximate CR3BP gateway region.
   - Weak-capture seed: creates transverse/inward target-body-relative approaches.
   - Lambert-like seed: points some controls toward the target state as a cheap Lambert placeholder.

3. **Ranking priorities** — modular ordered metrics for comparing successful paths.
   - Miss distance
   - Arrival relative speed
   - Delta-v used
   - Propellant used
   - Time of flight
   - Burn count
   - Flyby count
   - Close approach count
   - Temporary capture count
   - Gateway region count

The old code treated flyby/gateway/WSB mostly as soft biases plus score bonuses. The new code can use them as strict filters through `ReachSearchFocus2D`, while still keeping the seed toggles available for broad discovery.

## Oberth behavior

The Oberth logic no longer only checks rough distance/speed. It now evaluates local gravitational well depth through the specific potential

```text
phi = -sum(mu_i / r_i)
```

and increases firing probability near the local potential floor, especially when the radial velocity relative to the strongest body is small. This approximates “fire near periapsis / closest approach,” where the same delta-v produces a larger energy change.

## Target velocity reference frame

The target velocity input can now be interpreted relative to a selected reference body. This is separate from the target body itself. For example, the target can be a point in inertial space while the arrival velocity window is Moon-relative.

## Explore nearby selected route

After a broad search finishes, select a ranked route and click **Explore Nearby Selected Route**. The engine creates a narrower reachability run from perturbed initial states and a perturbed copy of the selected route’s maneuver schedule. Successful variants are ranked again, which shows how flexible or fragile the route is.
