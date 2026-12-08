"""vamr instrumentation: raw per-frame and backend records of one run (read-only).

Enabled by `main.py --vamr-log DIR`; otherwise never imported. Writes JSON lines:
    DIR/vamr_frames.jsonl    one line per processed frame (main process)
    DIR/vamr_backend.jsonl   one line per backend step: keyframe optimisation, relocalisation
    DIR/vamr_keyframes.jsonl final keyframes (dataset index, Sim(3) T_WC data) at the end
Poses are lietorch Sim3 data (tx ty tz qx qy qz qw s) as stored by MASt3R-SLAM; conversion
to the benchmark format (as_SE3, frame indices, timestamps) is done by the benchmark runner.
"""
import json
import time
from pathlib import Path

import torch


def _sim3(T):
    return [float(x) for x in T.data.detach().cpu().reshape(-1).tolist()]


def _append(path, rec):
    with open(path, "a") as f:
        f.write(json.dumps(rec) + "\n")


class FrameLog:
    def __init__(self, out_dir):
        self.dir = Path(out_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        for name in ("vamr_frames.jsonl", "vamr_backend.jsonl", "vamr_keyframes.jsonl"):
            (self.dir / name).unlink(missing_ok=True)
        self.path = self.dir / "vamr_frames.jsonl"

    def begin(self, i, mode, keyframes):
        torch.cuda.synchronize()
        self.i, self.mode, self.n_kf = i, mode.name, len(keyframes)
        self.t0 = time.perf_counter()
        self.t1 = None

    def tracked(self):
        """End of the tracking work of this frame (before single-thread waits for the backend)."""
        torch.cuda.synchronize()
        self.t1 = time.perf_counter()

    def end(self, frame, tracker, try_reloc, add_new_kf, keyframes, states):
        torch.cuda.synchronize()
        t2 = time.perf_counter()
        t1 = self.t1 if self.t1 is not None else t2
        n_kf = len(keyframes)
        rec = {
            "i": self.i,
            "frame_id": int(frame.frame_id),
            "mode": self.mode,
            "mode_after": states.get_mode().name,
            "try_reloc": bool(try_reloc) if self.mode == "TRACKING" else False,
            "new_kf": bool(add_new_kf) if self.mode in ("TRACKING", "INIT") else False,
            "n_kf_before": self.n_kf,
            "n_kf_after": n_kf,
            "T_WC": _sim3(frame.T_WC),
            "track": tracker.vamr_info if self.mode == "TRACKING" else None,
            "track_ms": (t1 - self.t0) * 1e3,
            "backend_wait_ms": (t2 - t1) * 1e3,
            "new_kf_T_WC": None,
        }
        if n_kf > self.n_kf:
            with keyframes.lock:
                rec["new_kf_T_WC"] = _sim3(keyframes.T_WC[n_kf - 1])
        _append(self.path, rec)

    def keyframes(self, keyframes):
        with keyframes.lock:
            for k in range(len(keyframes)):
                _append(self.dir / "vamr_keyframes.jsonl",
                        {"kf": k, "frame_id": int(keyframes.dataset_idx[k]), "T_WC": _sim3(keyframes.T_WC[k])})


def backend(rec):
    """Called in the backend process; no-op unless config['vamr_log_dir'] is set."""
    from mast3r_slam.config import config
    d = config.get("vamr_log_dir")
    if d:
        rec["t_wall"] = time.time()
        _append(Path(d) / "vamr_backend.jsonl", rec)
