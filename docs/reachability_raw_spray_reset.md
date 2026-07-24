# Reachability raw spray reset

This patch resets the reachability tab around the first-principles Brain-Truffle-style idea:

- fuel-limited tracer spacecraft
- random impulsive kicks
- random continuous thrust arcs
- optional mixed impulsive + continuous mode
- sparse phase-space grid pruning
- offspring/resampling to maintain spread
- route ranking after target hits

The older named route filters/seeds (Lambert-like, flyby aimpoint, gateway/manifold, weak-capture) are intentionally hidden/disabled in the main reachability UI for now. Those ideas should return later as separate targeted search modules after the raw spray engine is trustworthy.

## Important GUI sections

1. **Starting set**
   - Selects the source spacecraft/tracer.
   - By default, samples along the selected source orbit, so thousands of tracers are not stacked at one identical phase-space point.

2. **Target and mission constraints**
   - Target position.
   - Optional target velocity window.
   - Arrival velocity frame can be relative to a selected body.
   - Max time, max total delta-v, min altitude, and optional required flyby.

3. **Raw grid/spray propulsion**
   - Coast-only debug mode.
   - Impulsive spray.
   - Continuous thrust spray.
   - Mixed impulse + continuous.
   - Default mixed mode uses upper-stage-like delta-v packets plus low-thrust acceleration arcs.

4. **Optimization**
   - Only Oberth-aware firing is exposed.
   - It increases firing probability and impulse size near potential-well bottoms/high-speed close approaches.
   - It mostly aligns kicks with the local velocity vector, with both prograde and retrograde retained for energy gain/loss.

5. **Route ranking**
   - Keeps modular ranking priorities, because those are not search biases. They only sort successful routes after propagation.

## Why the earlier version looked wrong

The previous UI allowed many named biases/seeds at once, which made it unclear whether the tracer engine itself worked. Also, thousands of tracers could be stacked at the exact same initial state and then immediately pruned by the phase-space grid before they had time to separate. This patch fixes that by sampling the source orbit by default and by using much stronger transfer-scale delta-v defaults.

