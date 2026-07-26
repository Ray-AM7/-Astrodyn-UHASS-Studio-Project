# Trajectory Viewer repair

The viewer failure was traced to mixed time conventions in archived routes. `ReachPath2D::time_s` is elapsed search time, while `ReachSample2D::time_s` is an absolute global epoch. The final route sample was previously appended using elapsed time. For a search starting after global `t=0`, the sample sequence could therefore jump backward at the end and invalidate interpolation.

The repair:

- writes every final sample at `search_epoch + elapsed_time`;
- validates and stably orders archived samples before playback while preserving equal-time pre/post impulse samples;
- verifies that jointly opened routes come from compatible start epochs;
- restores physical-object visibility before switching replay selections;
- identifies the hidden template spacecraft by saved name rather than a potentially stale universe index;
- disables physical collision resolution during observational replay and restores it when leaving the viewer;
- keeps the existing camera and zoom, centering once only when the loaded tracer is completely off-screen;
- emits a clear viewer log entry with the loaded route count and playback interval.

A regression now starts a search at a nonzero global epoch and verifies that all samples are monotonic and that the final sample is stored at the correct absolute time.
