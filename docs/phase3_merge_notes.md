# Phase 3 Merge Notes: Keep Phase 1 Sandbox + Add Reachability UI

This branch intentionally keeps the original Phase 1 SFML/Dear ImGui sandbox intact as `astrodyn_app` when SFML is installed, and adds a new optional Qt/OpenGL application called `astrodyn_qt`.

## Restored/preserved from Phase 1

- Play/pause simulation controls
- Step once
- Adjustable timestep and steps/frame
- Integrator selection
- Full Solar System preset
- Earth-Moon + spacecraft preset
- Blank preset
- Add LargeBody / SmallBody / SpaceCraft / TestParticle
- Remove selected object
- Object list and click selection
- Selected-object diagnostics
- Gravity source / affected-by-gravity / dynamic-object behavior remains in the core Universe model
- Prograde/retrograde impulse hotkeys: `B` and `N`
- Continuous thrust toggle: `T`
- Spacebar play/pause
- Scroll-wheel zoom
- Right-drag pan
- Orbit trails
- Starry background

## Added in Phase 3

- Generic reachability/search engine
- Spray tracers with phase-space grid pruning
- Route recording and ranking
- Live tracer frame callback for UI visualization
- Pruned tracer visualization
- Ranked route visualization
- Route table and playback pointer
- Target position and velocity constraints
- Max time / max delta-v / min altitude constraints
- Required flyby constraint
- Search biases:
  - random burn spray
  - Oberth-biased burns
  - flyby aimpoint bias
  - CR3BP gateway bias
  - weak-capture bias
  - Lambert-like target bias
- Low-energy overlays:
  - CR3BP effective potential/net field map
  - L1-L5 points
  - gateway/manifold seed curves
  - weak stability boundary samples

## Important caveat

The manifold overlay is still a gateway/manifold-seed visualization, not a full stable/unstable manifold solver. A full manifold solver still requires periodic-orbit shooting, state-transition-matrix propagation, monodromy matrix calculation, eigenvectors, and forward/backward tube propagation.

The WSB sampler is more directly functional: it samples states near a target body, propagates them, counts revolutions, checks escape/impact behavior, and marks temporary-capture-like cases.

## Build

Core and examples:

```bash
cmake -S . -B build
cmake --build build
./build/phase3_regression
```

Original Phase 1 SFML/ImGui app, if SFML/OpenGL and the vendored ImGui files are available:

```bash
./build/astrodyn_app
```

New Qt/OpenGL app, if Qt6 Widgets/OpenGLWidgets are installed:

```bash
sudo apt install -y qt6-base-dev libqt6opengl6-dev
cmake -S . -B build
cmake --build build
./build/astrodyn_qt
```
