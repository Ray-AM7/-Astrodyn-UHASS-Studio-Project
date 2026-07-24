# Reachability checkpoint + ray playback stabilization

This pass keeps the reachability workflow simple and fixes the sandbox/reachability coupling issues that made route playback confusing.

## Sandbox stability

- New spacecraft/test particles are now only spawned into circular orbits around real gravity-source anchors. If the selected object is another spacecraft or test particle, the spawn anchor falls back to the strongest gravity source, avoiding zero-mu pseudo-orbits that fall into Earth.
- `Universe::propagate(dt)` now internally substeps large GUI timesteps with a 120 s maximum internal step. Large `dt (s)` still advances the simulation quickly, but no longer hands a huge unstable step directly to Velocity Verlet/RK4/Symplectic Euler.
- The sandbox thrust toggle button was removed from the selected-object panel. Manual sandbox control is now only explicit prograde/retrograde demonstration Δv buttons. Reachability burn arcs are configured separately.
- B/N shortcuts are registered globally in the Qt main window, so prograde/retrograde Δv works even when a widget/table has focus.

## Reachability checkpoint model

- Reachability now has an explicit “Save reachability checkpoint from current sim” button.
- If no checkpoint exists, running a ray search implicitly saves one first.
- Ray searches are built from that checkpoint state, not from a visually frozen-but-later-resumed sandbox state.
- Route playback draws bodies from the same checkpoint ephemeris used by the ray gravity integrator.
- Loading a preset or adding/removing objects clears the checkpoint because object indices may have changed.

The sandbox universe is still the source environment. The ray engine builds a test-particle problem from a checkpoint of that same universe instead of mutating the live sandbox while searching.

## Simplified thrust modes

The GUI now exposes only:

1. No thrust / ballistic rays
2. Random high-thrust finite burns
3. Full continuous thrust

Removed from the visible GUI for now:

- Mixed mode
- Random finite arcs
- Pulse train

High-thrust “impulse” burns are not instantaneous velocity teleports; they are short finite burn arcs with start chance, burn duration, acceleration, and total delta-v budget.

Full continuous thrust is always on until delta-v/fuel is exhausted. There is no thrust chance or arc style exposed for that mode.

Orbital-energy timing still applies to all burn modes and means useful prograde/retrograde burn opportunities near periapsis/deep gravity wells and apoapsis ellipse-shaping windows.

## Ranked routes / playback

- Ranked route rows select the whole row.
- Route table columns are sortable like a spreadsheet, with numeric-aware sorting.
- Multiple rows can be selected.
- Observe/play selected routes animates those selected saved trajectories from the checkpoint ephemeris. This is a visual replay of precomputed samples, not a second physics integration.
- Route markers change color near recorded maneuver times.
- Explore nearby selected route now appends successful variants to the existing ranked routes instead of erasing them; only a fresh ray search replaces the table.

## Search speed vs viewing speed

The ray output dt controls recorded samples and callback cadence. Physics still substeps internally for stability. An offline checkbox can compute first and display/play saved results afterward, which is usually faster than drawing every live callback when using many rays.
