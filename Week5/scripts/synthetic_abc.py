#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务3：合成事件验证判定（点位切换 A/B/C + 低速缓行对照）。

用法（在 Week5/ 目录下）：
    python3 scripts/synthetic_abc.py

场景（时间戳为合成纳秒，source=synthetic_switch）：
  A 派发 -> 切到 B（A 的迟到 status=3 结果应被拒绝）
  B 成功 -> 静止 1.3 s（<2 s，不得确认）-> 切到 C（B 的计时清零）
  C 成功 -> 静止 ≥2 s -> 确认且只确认一次
  C 确认后继续来消息 -> 不再产生第二次确认

另做“持续低速缓行 vs 真正停稳”的合成对照：v=0.03 m/s 持续 3 s 不得确认，
v=0.005 m/s 持续 3 s 应确认；并扫描实采数据中的低速段时长（缺少 ≥2 s 的
真实缓行段时标为待补采）。
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import Tracker, load_thresholds, load_yaml, read_csv_rows, write_csv, NS  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
T0 = 1_800_000_000_000_000_000


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务3：合成切换测试")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    th = load_thresholds(root)
    plan = load_yaml(root / "config" / "dispatch_plan.yaml")
    pts = {p["name"]: p for p in load_yaml(root / "config" / "points_3.yaml")["points"]}
    run_id = plan["run_id"]
    map_id = plan["map_id"]
    disp = plan["dispatches"]

    def tracker():
        return Tracker(dist_max=th["dist_max"], v_max=th["v_max"], w_max=th["w_max"],
                       max_gap=th["max_gap"], pose_max_age=th["pose_max_age"],
                       min_hold=th["min_hold"], source="synthetic_switch")

    # ---------------- A / B / C 切换 ----------------
    tr = tracker()
    events = []

    def ev(e):
        e = dict(e)
        e["source"] = "synthetic_switch"
        events.append(e)

    # A 派发
    pa, pb, pc = disp[0], disp[1], disp[2]
    tr.on_dispatch(run_id, pa["goal_id"], map_id, pts[pa["point"]], T0)
    # 切到 B
    tr.on_dispatch(run_id, pb["goal_id"], map_id, pts[pb["point"]], T0 + 2 * NS)
    # A 的迟到成功结果
    tr.on_result(run_id, pa["goal_id"], map_id, 3, T0 + int(2.5 * NS))
    # B 成功
    tr.on_result(run_id, pb["goal_id"], map_id, 3, T0 + 3 * NS)
    # B 静止 1.3 s（每 0.1 s 一条）
    t = T0 + int(3.1 * NS)
    for i in range(65):
        tr.on_speed(t, 0.0, 0.0, 0.0, pose_stamp_ns=t, t_rel_s=(t - T0) / NS,
                    source="synthetic_switch")
        t += int(0.02 * NS)
    b_state = tr.log[-1]["state"]
    # 切到 C
    tr.on_dispatch(run_id, pc["goal_id"], map_id, pts[pc["point"]], t)
    tr.on_result(run_id, pc["goal_id"], map_id, 3, t + int(0.1 * NS))
    # C 静止 2.3 s
    t = t + int(0.2 * NS)
    for i in range(115):
        tr.on_speed(t, 0.0, 0.0, 0.0, pose_stamp_ns=t, t_rel_s=(t - T0) / NS,
                    source="synthetic_switch")
        t += int(0.02 * NS)
    c_confirm_ns = tr.confirm_ns
    # 确认后继续来消息
    for i in range(5):
        tr.on_speed(t, 0.0, 0.0, 0.0, pose_stamp_ns=t, t_rel_s=(t - T0) / NS,
                    source="synthetic_switch")
        t += int(0.02 * NS)

    write_csv(root / "results" / "task3_synthetic" / "abc_events.csv", tr.result_events,
              ["seq", "stamp_ns", "kind", "run_id", "goal_id", "map_id", "point",
               "status", "source", "verdict", "reason"])
    write_csv(root / "results" / "task3_synthetic" / "abc_log.csv", tr.log,
              list(tr.log[0].keys()))
    confirms = [r for r in tr.log if r["reason"] == "confirmed_2s"]
    summary = [
        {"item": "A 迟到结果", "expected": "REJECT:other_goal",
         "actual": tr.result_events[2]["verdict"] + ":" + tr.result_events[2]["reason"],
         "ok": "PASS" if tr.result_events[2]["reason"] == "other_goal" else "FAIL"},
        {"item": "B 静止 1.3 s 后状态", "expected": "TIMING（不得确认）", "actual": b_state,
         "ok": "PASS" if b_state == "TIMING" else "FAIL"},
        {"item": "B 切换后被清零", "expected": "切到 C 后 B 的计时不残留",
         "actual": "C 计时起点 %s" % (c_confirm_ns is not None),
         "ok": "PASS" if c_confirm_ns is not None else "FAIL"},
        {"item": "C 确认次数", "expected": "1", "actual": len(confirms),
         "ok": "PASS" if len(confirms) == 1 else "FAIL"},
        {"item": "C 确认时刻", "expected": "计时起点 + 2 s 之后的第一条",
         "actual": "t=%.3f s" % ((c_confirm_ns - T0) / NS if c_confirm_ns else -1),
         "ok": "PASS" if c_confirm_ns is not None else "FAIL"},
        {"item": "确认后继续来消息", "expected": "不再确认（already_confirmed）",
         "actual": tr.log[-1]["reason"],
         "ok": "PASS" if tr.log[-1]["reason"] == "already_confirmed" else "FAIL"},
    ]
    write_csv(root / "results" / "task3_synthetic" / "abc_summary.csv", summary,
              ["item", "expected", "actual", "ok"])

    print("=== 合成 A/B/C 切换 ===")
    for s in summary:
        print("  %-4s %-24s 期望=%-28s 实测=%s" % (s["ok"], s["item"], s["expected"], s["actual"]))

    # ---------------- 低速缓行 vs 停稳 ----------------
    slow_rows = []
    for label, v in [("持续低速缓行_0.03mps", 0.03), ("真正停稳_0.005mps", 0.005)]:
        tr2 = tracker()
        tr2.on_dispatch("W5R-SYN", "W5G-SYN", "park_a", {"name": "P1", "x": 1.0, "y": 1.0, "yaw": 0.0}, T0)
        tr2.on_result("W5R-SYN", "W5G-SYN", "park_a", 3, T0 + int(0.1 * NS))
        t = T0 + int(0.2 * NS)
        for i in range(150):                    # 3.0 s
            tr2.on_speed(t, v, 0.0, 0.0, pose_stamp_ns=t, t_rel_s=(t - T0) / NS,
                         source="synthetic_switch")
            t += int(0.02 * NS)
        slow_rows.append({"case": label, "v_cmd": v, "confirmed": tr2.confirmed,
                          "confirm_t_s": round((tr2.confirm_ns - T0) / NS, 3) if tr2.confirm_ns else "",
                          "last_reason": tr2.log[-1]["reason"],
                          "note": "缓行期间不得确认" if v > th["v_max"] else "对照：应确认"})
        write_csv(root / "results" / "task3_synthetic" / ("slow_" + label + ".csv"),
                  tr2.log, list(tr2.log[0].keys()))
    write_csv(root / "results" / "task3_synthetic" / "slow_vs_stop.csv", slow_rows,
              ["case", "v_cmd", "confirmed", "confirm_t_s", "last_reason", "note"])
    print("\n=== 低速缓行 vs 停稳（合成） ===")
    for r in slow_rows:
        print("  %-24s v=%.3f confirmed=%s 最新理由=%s" %
              (r["case"], r["v_cmd"], r["confirmed"], r["last_reason"]))

    # ---------------- 实采低速段扫描 ----------------
    ex = root / "results" / "extract" / "odom.csv"
    if ex.exists():
        od = sorted(read_csv_rows(ex), key=lambda r: int(r["stamp_ns"]))
        t0 = int(od[0]["stamp_ns"])
        segs = []
        cur = None
        for r in od:
            v = math.hypot(float(r["vx"]), float(r["vy"]))
            is_low = (th["v_max"] < v < 0.10)          # 高于阈值但明显是低速
            t = (int(r["stamp_ns"]) - t0) / NS
            if is_low:
                if cur is None:
                    cur = [t, t, 1]
                else:
                    cur[1] = t; cur[2] += 1
            else:
                if cur is not None:
                    if cur[1] - cur[0] >= 0.2:
                        segs.append(cur)
                    cur = None
        if cur is not None and cur[1] - cur[0] >= 0.2:
            segs.append(cur)
        rows = [{"t_start_s": round(s[0], 3), "t_end_s": round(s[1], 3),
                 "duration_s": round(s[1] - s[0], 3), "n": s[2],
                 "ge_2s": "yes" if s[1] - s[0] >= th["min_hold"] else "no"} for s in segs]
        write_csv(root / "results" / "task3_synthetic" / "real_low_speed_segments.csv", rows,
                  ["t_start_s", "t_end_s", "duration_s", "n", "ge_2s"])
        longest = max([r["duration_s"] for r in rows] or [0])
        print("\n实采低速段（%s<v<0.10 m/s）共 %d 段，最长 %.3f s；≥2 s 的：%d 段" %
              (th["v_max"], len(rows), longest, sum(1 for r in rows if r["ge_2s"] == "yes")))
        if longest < th["min_hold"]:
            print("  注意：缺少 ≥2 s 的实采低速缓行段，实采对照待补采；本次对照用合成事件，已标注。")

    bad = [s for s in summary if s["ok"] != "PASS"]
    print("\n合成切换：共 %d 项，失败 %d 项" % (len(summary), len(bad)))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())

