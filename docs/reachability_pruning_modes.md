# Reachability pruning modes

This build separates three ideas that were previously mixed together:

1. **Control / propulsion mode** decides how tracers move.
2. **While-running pruning mode** decides which live tracers survive in crowded regions.
3. **Final route ranking** sorts successful paths after the run.

## Why this matters

Brain Truffle discusses two different methods:

- a **continuous-thrust boundary tracing** experiment for fastest-time reachability, where interior tracers can be deleted because the fastest reachable front lives on the expanding boundary;
- a more general **spray-tracer method**, where random/fuel-limited tracers explore, offspring fill gaps, and a sparse phase-space grid limits density.

These are now separate in the engine.

## Pruning modes

### Raw 4D density limiter

Default for general spray/reachability.

The cell key is the sparse 4D phase-space bucket:

```text
x, y, vx, vy
```

The engine keeps up to `max_tracers_per_cell` in each cell and prunes additional tracers. This avoids target-score bias while the swarm is still exploring.

### Resource dominance

If two tracers occupy approximately the same 4D phase-space cell, the one with more remaining maneuver authority dominates. The score is local and cheap:

```text
lower pruning score = more remaining Δv, then lower elapsed time, then fewer burns
```

This is useful when two tracers are dynamically similar but one still has more future options.

### Continuous boundary tracing

This approximates Brain Truffle's continuous-firing fastest-time boundary experiment.

It keeps the expanding frontier of the reachable blob in coarse angular/velocity sectors and prunes interior samples. It is meant for `ContinuousThrust` or `MixedImpulseAndContinuous`, not for pure impulsive spray.

Important limitation: this is a sparse online boundary approximation. It is not a dense 4D probability PDE solver.

### Mission-score pruning

This is the old behavior. While the search is still running, the engine prefers cells with lower mission score:

```text
miss distance -> arrival relative speed -> Δv -> time -> burn count
```

This can find target hits faster, but it can also kill strange paths early, so it is not the default raw Brain-Truffle-style mode.

## Continuous vs impulsive firing

Cranking up continuous acceleration can mimic some effects of stronger non-continuous firing, but it is not exactly the same. Continuous thrust changes velocity gradually over a long arc, changing the path while thrust is still being applied. Impulsive firing changes velocity almost instantly at a particular state, so timing and local speed become much more important.

That is why the Oberth optimization belongs most naturally to non-continuous/impulsive firing. For continuous thrust, the fastest-time boundary rule often already pushes on the reachable-set edge; a separate Oberth gate is less central.

## During-run pruning vs final ranking

During-run pruning is destructive. If a tracer is pruned at hour 1, it cannot become a good path at hour 10.

Final ranking is non-destructive. It only sorts paths that already survived and reached the target.

Use raw/resource/boundary pruning for exploration. Use final ranking for mission preferences.
