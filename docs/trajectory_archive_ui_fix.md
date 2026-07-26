# Trajectory Archive and viewer UI correction

- Renamed the saved-results surface to **Trajectory Archive**.
- Numeric archive columns use numeric sort keys rather than lexicographic text sorting.
- In Trajectory Viewer, replay tracer names are hidden unless that replay tracer is selected. A single opened archive trajectory is selected automatically.
- Removed the replay particle's ordinary gold universe trail from viewer rendering. The colored maneuver-phase trajectory is now transformed directly against the selected trail-reference body's historical position.
- The shared bottom hub is fixed-height, compact, horizontally scrollable when necessary, and uses visible checked/unchecked indicators.
