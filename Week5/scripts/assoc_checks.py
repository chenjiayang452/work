#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务1：目标关联与边界检查（带时刻的离线检查）。

每个用例用独立 Tracker，事件时间戳为合成时间（Ns 级），目的是逐条验证：
  - 结果事件是否属于“当前运行 / 当前目标 / 同地图”，以及 status=3；
  - 位置误差恰好 0.35 m 与略超 0.35 m 的差别；
  - 缺定位、位姿过期、未来位姿、重复/乱序时间戳、采样断档的拒绝理由；
  - 上一轮的成功结果不能串入本轮（切换点位后旧 flag 已清空）。
所有事件均标记 source=synthetic_offline，不是车辆导航的真实结果。
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import Tracker, write_csv, load_thresholds   # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
NS = 1_000_000_000
T0 = 1_700_000_000_000_000_000          # 合成时间基准
POINT = {"name": "P1", "x": 1.0, "y": 1.0, "yaw": 38.6598}
RUN, GOAL, MAP = "W5R-001", "W5G-101", "park_a"


def acc_err(px, py):
    return math.hypot(px - POINT["x"], py - POINT["y"])


def new_tracker(th):
    return Tracker(dist_max=th["dist_max"], v_max=th["v_max"], w_max=th["w_max"],
                   max_gap=th["max_gap"], pose_max_age=th["pose_max_age"],
                   min_hold=th["min_hold"], source="synthetic_offline")


def setup(tr, t0, goal=GOAL):
    tr.on_dispatch(RUN, goal, MAP, POINT, t0)
    tr.on_result(RUN, goal, MAP, 3, t0 + 1 * NS)      # 正常成功
    return t0 + 2 * NS                                 # 第一条速度采样时刻


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务1：目标关联与边界检查")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    th = load_thresholds(root)

    checks = []     # (case, expected_verdict, actual_verdict, detail)
    events = []     # 所有事件（带 case）

    def add_event(case, e):
        e = dict(e)
        e["case"] = case
        e["source"] = "synthetic_offline"
        events.append(e)

    def verdict(tr, kind, res):
        return res

    # ---------- C1~C4：结果事件的过滤 ----------
    for case, mk, exp in [
        ("C1_旧运行", lambda: ("W5R-000", GOAL, MAP, 3), "old_run"),
        ("C2_其他目标", lambda: (RUN, "W5G-999", MAP, 3), "other_goal"),
        ("C3_未成功", lambda: (RUN, GOAL, MAP, 2), "not_success"),
        ("C4_场地不符", lambda: (RUN, GOAL, "p3_map", 3), "map_mismatch"),
    ]:
        tr = new_tracker(th)
        t = T0
        tr.on_dispatch(RUN, GOAL, MAP, POINT, t)
        r, g, m, s = mk()
        tr.on_result(r, g, m, s, t + 1 * NS)
        ev = tr.result_events[-1]
        checks.append({"case": case, "expected": "REJECT:" + exp,
                       "actual": ev["verdict"] + ":" + ev["reason"],
                       "ok": "PASS" if (ev["verdict"] == "REJECT" and ev["reason"] == exp) else "FAIL",
                       "detail": "status=%s run=%s goal=%s map=%s" % (s, r, g, m)})
        for e in tr.result_events:
            add_event(case, e)

    # ---------- C5：正确成功 ----------
    tr = new_tracker(th)
    tr.on_dispatch(RUN, GOAL, MAP, POINT, T0)
    tr.on_result(RUN, GOAL, MAP, 3, T0 + 1 * NS)
    ev = tr.result_events[-1]
    checks.append({"case": "C5_正确成功", "expected": "ACCEPT:success_status_3",
                   "actual": ev["verdict"] + ":" + ev["reason"],
                   "ok": "PASS" if ev["verdict"] == "ACCEPT" else "FAIL",
                   "detail": "success_ns=%s" % tr.success_ns})
    for e in tr.result_events:
        add_event("C5_正确成功", e)

    # ---------- C6/C7：位置边界（恰好 0.35 与 0.3501） ----------
    for case, px, py, exp_state, exp_reason in [
        ("C6_位置恰好0.35", 1.35, 1.0, "TIMING", "accumulating"),
        ("C7_位置略超0.3501", 1.3501, 1.0, "ARMED", "position_over"),
    ]:
        tr = new_tracker(th)
        s = setup(tr, T0)
        err = acc_err(px, py)
        rec = tr.on_speed(s, 0.0, 0.0, err, pose_stamp_ns=s, source="synthetic_offline")
        checks.append({"case": case, "expected": "%s:%s" % (exp_state, exp_reason),
                       "actual": "%s:%s" % (rec["state"], rec["reason"]),
                       "ok": "PASS" if rec["state"] == exp_state and rec["reason"] == exp_reason else "FAIL",
                       "detail": "pos=(%.4f, %.4f) err=%.10f (%.10f vs 0.35)" % (px, py, err, err - 0.35)})
        add_event(case, rec)

    # ---------- C8~C13：位姿/时间戳异常 ----------
    cases = [
        ("C8_缺定位", "pose_missing", dict(pos=None)),
        ("C9_位姿过期", "pose_stale", dict(pos=0.0, pose_dt=-1.0)),
        ("C10_未来位姿", "pose_future", dict(pos=0.0, pose_dt=+1.0)),
    ]
    for case, exp_reason, kw in cases:
        tr = new_tracker(th)
        s = setup(tr, T0)
        if kw["pos"] is None:
            rec = tr.on_speed(s, 0.0, 0.0, None, pose_stamp_ns=s, source="synthetic_offline")
        else:
            rec = tr.on_speed(s, 0.0, 0.0, kw["pos"],
                              pose_stamp_ns=s + int(kw["pose_dt"] * NS),
                              source="synthetic_offline")
        checks.append({"case": case, "expected": "ARMED:" + exp_reason,
                       "actual": "%s:%s" % (rec["state"], rec["reason"]),
                       "ok": "PASS" if rec["reason"] == exp_reason else "FAIL",
                       "detail": "pose_stamp offset=%s s" % kw.get("pose_dt", "missing")})
        add_event(case, rec)

    # 重复 / 乱序 / 断档
    tr = new_tracker(th)
    s = setup(tr, T0)
    r1 = tr.on_speed(s, 0.0, 0.0, 0.0, pose_stamp_ns=s, source="synthetic_offline")
    r2 = tr.on_speed(s, 0.0, 0.0, 0.0, pose_stamp_ns=s, source="synthetic_offline")
    checks.append({"case": "C11_重复时间戳", "expected": "ARMED:duplicate_stamp",
                   "actual": "%s:%s" % (r2["state"], r2["reason"]),
                   "ok": "PASS" if r2["reason"] == "duplicate_stamp" else "FAIL",
                   "detail": "first=%s second=%s" % (r1["reason"], r2["reason"])})
    add_event("C11_重复时间戳", r1); add_event("C11_重复时间戳", r2)

    tr = new_tracker(th)
    s = setup(tr, T0)
    r1 = tr.on_speed(s, 0.0, 0.0, 0.0, pose_stamp_ns=s, source="synthetic_offline")
    r2 = tr.on_speed(s - 10 * 1_000_000, 0.0, 0.0, 0.0, pose_stamp_ns=s - 10 * 1_000_000,
                     source="synthetic_offline")
    checks.append({"case": "C12_乱序时间戳", "expected": "ARMED:out_of_order",
                   "actual": "%s:%s" % (r2["state"], r2["reason"]),
                   "ok": "PASS" if r2["reason"] == "out_of_order" else "FAIL",
                   "detail": "second stamp 比第一条早 10 ms"})
    add_event("C12_乱序时间戳", r1); add_event("C12_乱序时间戳", r2)

    tr = new_tracker(th)
    s = setup(tr, T0)
    r1 = tr.on_speed(s, 0.0, 0.0, 0.0, pose_stamp_ns=s, source="synthetic_offline")
    r2 = tr.on_speed(s + int(0.2 * NS), 0.0, 0.0, 0.0, pose_stamp_ns=s + int(0.2 * NS),
                     source="synthetic_offline")
    checks.append({"case": "C13_采样断档", "expected": "ARMED:speed_gap",
                   "actual": "%s:%s" % (r2["state"], r2["reason"]),
                   "ok": "PASS" if r2["reason"] == "speed_gap" else "FAIL",
                   "detail": "间隔 0.2 s > 阈值 %.2f s" % th["max_gap"]})
    add_event("C13_采样断档", r1); add_event("C13_采样断档", r2)

    # ---------- C14：上一轮成功不串入本轮 ----------
    tr = new_tracker(th)
    s = setup(tr, T0)
    t = s
    for i in range(0, 41):                       # 2.0 s 连续静止 -> 确认
        t = s + int(i * 0.05 * NS)
        tr.on_speed(t, 0.0, 0.0, 0.0, pose_stamp_ns=t, source="synthetic_offline")
    first_confirm = tr.confirm_event is not None
    # 切换点位：新一轮派发
    tr.on_dispatch(RUN, "W5G-102", MAP, {"name": "P2", "x": 3.0, "y": 1.0, "yaw": 53.1301},
                   t + 1 * NS)
    # 旧目标的结果（status=3）迟到
    tr.on_result(RUN, GOAL, MAP, 3, t + 2 * NS)
    ev = tr.result_events[-1]
    # 新目标尚未成功时来速度采样
    rec = tr.on_speed(t + 3 * NS, 0.0, 0.0, 0.0, pose_stamp_ns=t + 3 * NS,
                      source="synthetic_offline")
    ok = (first_confirm and ev["verdict"] == "REJECT" and ev["reason"] == "other_goal"
          and rec["reason"] == "not_success")
    checks.append({"case": "C14_上一轮成功不串入本轮",
                   "expected": "旧goal结果REJECT:other_goal + 新goal速度ARMED:not_success",
                   "actual": "old_goal=%s:%s new_speed=%s:%s" % (ev["verdict"], ev["reason"],
                                                                 rec["state"], rec["reason"]),
                   "ok": "PASS" if ok else "FAIL",
                   "detail": "first_confirm=%s" % first_confirm})
    for e in tr.result_events:
        add_event("C14_上一轮成功不串入本轮", e)
    add_event("C14_上一轮成功不串入本轮", rec)

    # ---------- 写结果 ----------
    write_csv(root / "results" / "task1" / "assoc_checks.csv", checks,
              ["case", "expected", "actual", "ok", "detail"])
    write_csv(root / "results" / "task1" / "assoc_events.csv", events,
              ["case", "seq", "stamp_ns", "kind", "run_id", "goal_id", "map_id",
               "point", "status", "source", "verdict", "reason"])

    # 事件字段表
    fields = [
        ("seq", "事件序号（同一用例内递增）", "—"),
        ("stamp_ns", "事件时间，纳秒（ROS 消息头/派发时刻）", "ns，整数"),
        ("kind", "事件类型：dispatch / goal_result / speed", "—"),
        ("run_id", "一次运行编号，运行内不变", "W5R-001"),
        ("goal_id", "一次派发的目标号，每次派发新开", "W5G-101"),
        ("map_id", "地图标识（同地图才能比较位置）", "park_a / p3_map"),
        ("point", "点位名称（与 goal_id 不同层次）", "P1"),
        ("status", "导航结果状态，3=SUCCEEDED", "actionlib_msgs/GoalStatus"),
        ("source", "事件来源：synthetic_offline / offline_manual_basis / replay", "—"),
        ("verdict", "事件是否被接受：ACCEPT / REJECT", "—"),
        ("reason", "接受或拒绝的具体理由", "old_run、other_goal、position_over…"),
    ]
    write_csv(root / "results" / "task1" / "event_fields.csv",
              [{"field": f, "meaning": m, "example": e} for f, m, e in fields],
              ["field", "meaning", "example"])

    print("=== 目标关联与边界检查 ===")
    for c in checks:
        print("  %-4s %-26s 期望=%-34s 实测=%s" % (c["ok"], c["case"], c["expected"], c["actual"]))
    bad = [c for c in checks if c["ok"] != "PASS"]
    print("共 %d 项，通过 %d 项，失败 %d 项" % (len(checks), len(checks) - len(bad), len(bad)))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
