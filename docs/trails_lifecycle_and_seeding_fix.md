# Trail, trajectory lifecycle, and reachability seeding corrections

This revision keeps one shared `Universe` while separating transient reachability states from archived trajectory histories.

## Trail rendering

- Trails can be rendered inertially or relative to any selected object.
- Relative trails subtract the reference object's historical position and re-anchor to its current position, so an Earth-relative Moon/spacecraft trail remains centered on Earth even in a Sun-Earth co-rotating camera.
- Trails are rendered as explicit unfilled line segments. Large discontinuous screen-space jumps are skipped to prevent long chords and translucent filled wedges when zoomed out.
- True-size body radii scale continuously with zoom; the old 45-pixel visual cap is removed.

## Reachability lifecycle

- Live reachability states exist only during the active run.
- At run completion, successful, time-limit, impact, and density-pruned routes are archived as lightweight histories, then the live population is cleared.
- Archived routes are rendered and instantiated as replay objects only in Trajectory Viewer.
- Leaving Trajectory Viewer unloads replay objects. Returning reloads the preserved route selection.
- Clearing Trajectory Archive also unloads any replay objects and deletes the archived histories. The viewer's unload button only unloads/unselects routes and does not delete the archive.

## Initial tracer spawning

- Full-reference-orbit mode samples the selected source object's actual bound osculating ellipse around the selected gravity body.
- The source/reference pair must have negative two-body specific energy, nonzero angular momentum, eccentricity below one, and a safe periapsis. Otherwise the run reports an invalid bound-orbit error.
- Selected-source-state mode uses the exact source position and a deterministic initial velocity cloud around its current velocity.
- Only gravity-enabled objects are copied into the reachability body's gravity model. Spacecraft with nonzero mass but disabled gravity are no longer duplicated as collision bodies.

## Numerical propagation and pruning

- Bodies and tracers are advanced over the same timestep interval using body states at both ends of the interval. This removes the artificial energy injection caused by propagating tracers against already-advanced body positions.
- `No pruning` bypasses both density pruning and boundary-interior pruning.
- Impacts are archived as terminated routes rather than incorrectly counted as pruning.
- Every surviving, successful, impact, or pruned route receives a final recorded state and can appear in Trajectory Archive.

## Regression coverage

`meridian_reachability_regression` verifies:

- selected-state seeding survives and preserves exact population with no pruning;
- full-orbit seeding follows the source's bound osculating orbit;
- a 400 m/s total burn budget cannot numerically escape Earth;
- invalid/unbound full-orbit sources are rejected.
