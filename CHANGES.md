# Changes vs upstream
Base: rmurai0610/MASt3R-SLAM @ e6f4e3d474fad0e11f561482012be864ba8c3f17 (main, 2026-11-19)

| Commit | Source | Type | Why |
|---|---|---|---|
| _hash_1_ | ours | instrumentation | `FrameTracker`: `vamr` flag (default `False`: nothing recorded). When a runner sets it, `track()` fills `vamr_info` (reference keyframe id, `match_frac`, mean confidence C and Q of the valid matches, `kf_overlap = min(match_frac_k, unique_frac_f)`, `T_CkCf`, Gauss-Newton iterations and final cost, skipped / Cholesky-failed flags) and the two pose optimisers record their iteration count and last cost. Return values, thresholds and control flow unchanged |
| _hash_2_ | ours | instrumentation | `main.py --vamr-log DIR` (default off: no change): `mast3r_slam/vamr_log.py` writes one raw JSON line per frame (mode before/after, `try_reloc`, `new_kf`, online `T_WC` as Sim(3), tracker `vamr_info`, tracking time without the single-thread backend wait, the wait, keyframe count and new keyframe pose) and the final keyframes (dataset index, Sim(3) `T_WC`). Sets `config['vamr_log_dir']` for the backend; no setting of the algorithm is read or changed |
| _hash_3_ | ours | instrumentation | `run_backend` (only with `--vamr-log`): one record per relocalisation (frame, success) and per keyframe optimisation (keyframe, retrieval result, loop-closure candidates = retrieved non-neighbour keyframes, the candidates that got an edge in the factor graph, edge count). Read after `solve_GN_*`; retrieval, factors and solve unchanged |
