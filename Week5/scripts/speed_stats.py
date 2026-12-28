#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务2：从实测 /odom 统计静止/低速/移动时段与速度分布，给出阈值依据。

用法（在 Week5/ 目录下，先跑 bag_to_csv.py）：
    python3 scripts/speed_stats.py

输出：
    results/task2_real/segments.csv             静止/移动时段
    results/task2_real/speed_quantiles.csv      静止段与移动段的速度分位数
    results/task2_real/low_speed_segments.csv   低速行驶时段（v_max < v < 0.10 m/s）
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import load_thresholds, read_csv_rows, write_csv, NS  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def quantile(vals, q):
    if not vals:
        return ""
    s = sorted(vals)
    k = (len(s) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return round(s[lo] + (s[hi] - s[lo]) * (k - lo), 4)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务2：速度分布与时段")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    th = load_thresholds(root)
    od = sorted(read_csv_rows(root / "results" / "extract" / "odom.csv"),
                key=lambda r: int(r["stamp_ns"]))
    tf = read_csv_rows(root / "results" / "extract" / "tf.csv")
    amcl = read_csv_rows(root / "results" / "extract" / "amcl.csv")
    img = read_csv_rows(root / "results" / "extract" / "image.csv")
    mo_rows = [r for r in tf if r["parent"] == "map" and r["child"] == "odom"]
    # 与 real_replay.py 相同的“派发时刻” = 四路数据共同区间起点
    t0 = max(min(int(r["stamp_ns"]) for r in od), min(int(r["stamp_ns"]) for r in img),
             min(int(r["stamp_ns"]) for r in amcl),
             min(int(r["stamp_ns"]) for r in mo_rows))
    rows = []
    for r in od:
        t = (int(r["stamp_ns"]) - t0) / NS
        rows.append({"t": t, "stamp": int(r["stamp_ns"]),
                     "v": math.hypot(float(r["vx"]), float(r["vy"])),
                     "w": abs(float(r["wz"]))})

    # 静止 / 移动分段（v ≤ v_max 且 w ≤ w_max 视为静止）
    segs = []
    cur = None
    for r in rows:
        is_stop = r["v"] <= th["v_max"] and r["w"] <= th["w_max"]
        if cur is None or cur["kind"] != ("stop" if is_stop else "move"):
            if cur is not None:
                segs.append(cur)
            cur = {"kind": "stop" if is_stop else "move", "t0": r["t"], "t1": r["t"],
                   "v": [], "w": []}
        cur["t1"] = r["t"]
        cur["v"].append(r["v"])
        cur["w"].append(r["w"])
    if cur is not None:
        segs.append(cur)

    out = []
    for s in segs:
        out.append({"kind": s["kind"], "t_start_s": round(s["t0"], 3), "t_end_s": round(s["t1"], 3),
                    "duration_s": round(s["t1"] - s["t0"], 3), "n": len(s["v"]),
                    "v_mean": round(sum(s["v"]) / len(s["v"]), 4),
                    "v_max": round(max(s["v"]), 4), "w_max": round(max(s["w"]), 4)})
    write_csv(root / "results" / "task2_real" / "segments.csv", out,
              ["kind", "t_start_s", "t_end_s", "duration_s", "n", "v_mean", "v_max", "w_max"])

    stop_v = [r["v"] for r in rows if r["v"] <= th["v_max"] and r["w"] <= th["w_max"]]
    stop_w = [r["w"] for r in rows if r["v"] <= th["v_max"] and r["w"] <= th["w_max"]]
    move_v = [r["v"] for r in rows if r["v"] > th["v_max"]]
    move_w = [r["w"] for r in rows if r["w"] > th["w_max"]]
    q = []
    for name, vals in [("stop_v", stop_v), ("stop_w", stop_w), ("move_v", move_v), ("move_w", move_w)]:
        for p in (0.0, 0.5, 0.95, 0.99, 1.0):
            q.append({"series": name, "p": p, "value": quantile(vals, p)})
    write_csv(root / "results" / "task2_real" / "speed_quantiles.csv", q,
              ["series", "p", "value"])

    # 低速行驶段（阈值以上、明显低于正常速度）
    low = []
    cur = None
    for r in rows:
        is_low = th["v_max"] < r["v"] < 0.10
        if is_low:
            if cur is None:
                cur = {"t0": r["t"], "t1": r["t"], "v": [], "w": []}
            cur["t1"] = r["t"]
            cur["v"].append(r["v"])
            cur["w"].append(r["w"])
        else:
            if cur is not None:
                if cur["t1"] - cur["t0"] >= 0.2:
                    low.append(cur)
                cur = None
    if cur is not None and cur["t1"] - cur["t0"] >= 0.2:
        low.append(cur)
    low_rows = [{"t_start_s": round(s["t0"], 3), "t_end_s": round(s["t1"], 3),
                 "duration_s": round(s["t1"] - s["t0"], 3), "n": len(s["v"]),
                 "v_mean": round(sum(s["v"]) / len(s["v"]), 4),
                 "v_max": round(max(s["v"]), 4), "w_max": round(max(s["w"]), 4)} for s in low]
    write_csv(root / "results" / "task2_real" / "low_speed_segments.csv", low_rows,
              ["t_start_s", "t_end_s", "duration_s", "n", "v_mean", "v_max", "w_max"])

    print("静止段：", [s for s in out if s["kind"] == "stop"])
    print("移动段：", [s for s in out if s["kind"] == "move"])
    print("低速段：", low_rows)
    print("静止段 v max=%.4f w max=%.4f" % (max(stop_v) if stop_v else 0, max(stop_w) if stop_w else 0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
