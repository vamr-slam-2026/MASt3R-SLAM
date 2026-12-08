# Changes vs upstream
Base: rmurai0610/MASt3R-SLAM @ e6f4e3d474fad0e11f561482012be864ba8c3f17 (main, 2026-11-19)

| Commit | Source | Type | Why |
|---|---|---|---|
| _hash_1_ | ours | instrumentation | `FrameTracker`: `vamr` flag (default `False`: nothing recorded). When a runner sets it, `track()` fills `vamr_info` (reference keyframe id, `match_frac`, mean confidence C and Q of the valid matches, `kf_overlap = min(match_frac_k, unique_frac_f)`, `T_CkCf`, Gauss-Newton iterations and final cost, skipped / Cholesky-failed flags) and the two pose optimisers record their iteration count and last cost. Return values, thresholds and control flow unchanged |
