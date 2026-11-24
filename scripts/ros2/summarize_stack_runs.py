"""Metrics of runs of ``run_with_unicorn_stack.sh`` (one output folder per run), as a table and json.

Plain Python (no simulator, no ROS). For each folder it reads what the run script leaves there:

- ``sim_summary.json`` / ``sim.log`` (``ros2_sim.py``): real-time factor overall and the lowest value of the
  5 s status lines, late steps, wall contacts (rising edges of the body coming within one map cell of a wall),
  the 2D lidar settings in use;
- ``scenario.json`` (``run_scenario.py``): complete laps (s wraps), mean / max lateral distance to the raceline
  after the start command, the stack's own lap events and the safety-filter events;
- with ``SLAM=1``: ``live.json`` / ``live_err.csv`` (``slam_live_monitor.py``, ``/slam/odom`` against the true
  pose) and ``launch.log`` (``slam_node`` lines). The monitor's numbers cover the whole run, including the
  standing start; ``driving`` repeats them from the first moment the true speed exceeds 0.5 m/s on.

    python scripts/ros2/summarize_stack_runs.py <out_dir>... [--json all.json] [--labels a,b,...]
        [--plot err.png --map <stack>/maps/f/f.yaml]      # true path coloured by the SLAM position error (matplotlib)
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re


def pct(v: list[float], q: float) -> float:
    """Percentile as slam_live_monitor.py computes it (nearest rank)."""
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))] if v else float("nan")


def load(path: str):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def driving_errors(path: str, v_start: float = 0.5, window: float = 0.2) -> dict | None:
    """Position / heading error from the first moment the true speed exceeds ``v_start`` on."""
    try:
        with open(path) as f:
            rows = [(float(r["t"]), float(r["true_x"]), float(r["true_y"]), float(r["pos_err_m"]), float(r["yaw_err_deg"]))
                    for r in csv.DictReader(f)]
    except (OSError, ValueError, KeyError):
        return None
    if not rows:
        return None
    start, j = None, 0
    for i, (t, x, y, *_) in enumerate(rows):
        while j < i and t - rows[j][0] > window:
            j += 1
        dt = t - rows[j][0]
        if dt >= 0.5 * window and math.hypot(x - rows[j][1], y - rows[j][2]) / dt > v_start:
            start = j
            break
    if start is None:
        return {"moved": False}
    e = [r[3] for r in rows[start:]]
    y = [r[4] for r in rows[start:]]
    return {"moved": True, "t_first_motion_s": round(rows[start][0] - rows[0][0], 2), "n": len(e),
            "pos_err_mean_m": sum(e) / len(e), "pos_err_p95_m": pct(e, 0.95), "pos_err_max_m": max(e),
            "yaw_err_p95_deg": pct(y, 0.95), "frac_err_gt_0_5m": sum(v > 0.5 for v in e) / len(e)}


def slam_log(path: str) -> dict | None:
    try:
        with open(path) as f:
            lines = [ln for ln in f if "slam_node" in ln]
    except OSError:
        return None
    text = "".join(lines)
    reloc = re.findall(r"relocalization: (\w+) in", text)
    bad = [ln.strip()[:300] for ln in lines
           if re.search(r"\[(ERROR|WARN|FATAL)\]|panicked|error|died|exit code", ln, re.IGNORECASE)
           and "process has finished cleanly" not in ln]
    scale = re.findall(r"odometry scale ([0-9.]+)", text)
    return {"lines": len(lines), "error_or_warning_lines": bad[:20], "n_error_or_warning": len(bad),
            "relocalization": {k: reloc.count(k) for k in sorted(set(reloc))},
            "applied_corrections": text.count("-> applied"), "last_odometry_scale": float(scale[-1]) if scale else None,
            "localizer_ready": "localizer ready" in text, "finished_cleanly": "process has finished cleanly" in text}


def summarize(folder: str) -> dict:
    out: dict = {"run": os.path.basename(os.path.normpath(folder))}
    sim = load(os.path.join(folder, "sim_summary.json"))
    if sim:
        out["sim"] = {k: sim.get(k) for k in ("rtf", "late_steps", "wall_contacts", "wall_contact_times", "sim_seconds",
                                               "distance_m", "v_max", "scan_config")}
    try:
        with open(os.path.join(folder, "sim.log")) as f:
            rtfs = [float(m) for m in re.findall(r"\] t=\s*[0-9.]+s rtf=([0-9.]+)", f.read())]
        out.setdefault("sim", {})["rtf_status_lines"] = {"min": min(rtfs), "max": max(rtfs), "n": len(rtfs)} if rtfs else None
    except OSError:
        pass
    sc = load(os.path.join(folder, "scenario.json"))
    if sc:
        ev = [e[1] for e in sc.get("events", [])]
        out["scenario"] = {
            "lap_times_s": sc.get("lap_times_s"), "s_wraps": sc.get("s_wraps"), "mean_abs_d_m": sc.get("mean_abs_d"),
            "max_abs_d_m": sc.get("max_abs_d"), "distance_m": sc.get("distance_m"), "top_speed": sc.get("top_speed"),
            "stack_lap_events_s": [float(m) for e in ev for m in re.findall(r"lap \d+ completed: ([0-9.]+)s", e)],
            "wall_collision_events": sum("WALL collision" in e for e in ev),
            "safety_filter_events": sum("safety filter" in e for e in ev),
            "seconds_to_first_behavior_msg": sc.get("seconds_to_first_behavior_msg"), "stopped_s": sc.get("stopped_s"),
        }
    live = load(os.path.join(folder, "live.json"))
    if live:
        out["slam_whole_run"] = {k: live.get(k) for k in ("n_matched", "pos_err_mean_m", "pos_err_p95_m", "pos_err_max_m",
                                                         "yaw_err_mean_deg", "yaw_err_p95_deg", "frac_err_gt_0_5m",
                                                         "latency_mean_ms", "latency_p99_ms")}
        out["slam_driving"] = driving_errors(os.path.join(folder, "live_err.csv"))
        out["slam_node_log"] = slam_log(os.path.join(folder, "launch.log"))
    return out


def fmt(v, nd=3):
    return "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{nd}f}"


def table(rows: list[dict], labels: list[str]) -> str:
    head = ("| run | laps [s] | mean lat. err [m] | wall contacts | rtf (min of 5 s) | late steps | SLAM err mean / p95 / max [m] "
            "| heading p95 [deg] | driving: mean / p95 / max [m] | driving heading p95 [deg] | slam_node warn/err |")
    lines = [head, "|" + "|".join(["---"] * (head.count("|") - 1)) + "|"]
    for r, lab in zip(rows, labels):
        sim, sc = r.get("sim", {}), r.get("scenario", {})
        w, d, lg = r.get("slam_whole_run"), r.get("slam_driving") or {}, r.get("slam_node_log") or {}
        laps = ", ".join(f"{v:.2f}" for v in sc.get("lap_times_s") or []) or "-"
        rtfm = (sim.get("rtf_status_lines") or {}).get("min")
        slam = f"{fmt(w['pos_err_mean_m'])} / {fmt(w['pos_err_p95_m'])} / {fmt(w['pos_err_max_m'])}" if w else "-"
        drv = f"{fmt(d.get('pos_err_mean_m'))} / {fmt(d.get('pos_err_p95_m'))} / {fmt(d.get('pos_err_max_m'))}" if d.get("moved") else "-"
        lines.append(f"| {lab} | {laps} | {fmt(sc.get('mean_abs_d_m'), 4)} | {sim.get('wall_contacts', '-')} | "
                     f"{fmt(sim.get('rtf'))} ({fmt(rtfm, 2)}) | {sim.get('late_steps', '-')} | {slam} | "
                     f"{fmt(w['yaw_err_p95_deg'], 2) if w else '-'} | {drv} | {fmt(d.get('yaw_err_p95_deg'), 2)} | "
                     f"{lg.get('n_error_or_warning', '-') if lg else '-'} |")
    return "\n".join(lines)


def plot(folders: list[str], labels: list[str], map_yaml: str, png: str) -> None:
    """One panel per SLAM run: the map and the true path from live_err.csv coloured by the position error."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    import yaml
    from PIL import Image

    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    img = np.asarray(Image.open(os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])).convert("L"))
    res, (ox, oy) = float(meta["resolution"]), meta["origin"][:2]
    extent = (ox, ox + img.shape[1] * res, oy, oy + img.shape[0] * res)
    runs = [(f, lab) for f, lab in zip(folders, labels) if os.path.isfile(os.path.join(f, "live_err.csv"))]
    if not runs:
        return
    cols = min(3, len(runs))
    rows_n = (len(runs) + cols - 1) // cols
    fig, axes = plt.subplots(rows_n, cols, figsize=(5.2 * cols, 5.0 * rows_n), squeeze=False)
    sc = None
    for ax, (f, lab) in zip(axes.ravel(), runs):
        d = np.genfromtxt(os.path.join(f, "live_err.csv"), delimiter=",", names=True)
        ax.imshow(img, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255)
        order = np.argsort(d["pos_err_m"])
        sc = ax.scatter(d["true_x"][order], d["true_y"][order], c=d["pos_err_m"][order], s=2, cmap="viridis", vmin=0.0, vmax=1.0)
        w = summarize(f).get("slam_driving") or {}
        ax.set_title(f"{lab}\ndriving p95 {w.get('pos_err_p95_m', float('nan')):.2f} m, max {w.get('pos_err_max_m', float('nan')):.2f} m",
                     fontsize=9)
        xs, ys = d["true_x"], d["true_y"]
        ax.set_xlim(xs.min() - 2, xs.max() + 2)
        ax.set_ylim(ys.min() - 2, ys.max() + 2)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
    for ax in axes.ravel()[len(runs):]:
        ax.axis("off")
    fig.colorbar(sc, ax=axes.ravel().tolist(), shrink=0.8, label="SLAM position error [m] (clipped at 1)")
    fig.savefig(png, dpi=110)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="+")
    ap.add_argument("--json", default="", help="write every run's metrics here")
    ap.add_argument("--labels", default="", help="comma list of row labels (default: folder names)")
    ap.add_argument("--plot", default="", help="png: true path of each SLAM run coloured by the position error")
    ap.add_argument("--map", default="", help="map_server yaml for --plot")
    a = ap.parse_args()
    rows = [summarize(f) for f in a.folders]
    labels = a.labels.split(",") if a.labels else [r["run"] for r in rows]
    print(table(rows, labels))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1)
    if a.plot:
        plot(a.folders, labels, a.map, a.plot)


if __name__ == "__main__":
    main()
