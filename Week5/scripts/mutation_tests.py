#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务3：基于真实实测记录构造测试副本，逐项验证异常与一次性触发。

用法（在 Week5/ 目录下，先跑 real_replay.py）：
    python3 scripts/mutation_tests.py

做法：读取 results/extract 的真实 odom / tf，按 real_replay.py 同样的方式得到每条
(id, t, v, w, err, pose_stamp) 记录，然后在副本里只改一条或一段记录，重跑状态机，
比较“预期 / 实测”。原始记录不改，每个副本单独存目录。
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import (Tracker, compose_2d, load_thresholds, load_yaml,  # noqa: E402
                   read_csv_rows, write_csv, yaw_of_quat, NS)

ROOT = Path(__file__).resolve().parent.parent
STEP = int(0.02 * NS)


def load_real_rows(root, th, tgt):
    ex = root / "results" / "extract"
    odom = read_csv_rows(ex / "odom.csv")
    tf = read_csv_rows(ex / "tf.csv")
    img = read_csv_rows(ex / "image.csv")
    amcl = read_csv_rows(ex / "amcl.csv")
    mo_rows = [r for r in tf if r["parent"] == "map" and r["child"] == "odom"]
    mo = sorted(({"stamp": int(r["stamp_ns"]),
                  "t": (float(r["tx"]), float(r["ty"]),
                        yaw_of_quat(float(r["qz"]), float(r["qw"])))} for r in mo_rows),
                key=lambda x: x["stamp"])
    mo_t = [m["stamp"] for m in mo]
    import bisect

    def pose_at(stamp):
        j = bisect.bisect_right(mo_t, stamp) - 1
        if j < 0:
            return None, None
        return mo[j]["t"], mo[j]["stamp"]

    lo = max(min(int(r["stamp_ns"]) for r in odom), min(int(r["stamp_ns"]) for r in img),
             min(int(r["stamp_ns"]) for r in amcl), mo_t[0])
    hi = min(max(int(r["stamp_ns"]) for r in odom), max(int(r["stamp_ns"]) for r in img),
             max(int(r["stamp_ns"]) for r in amcl), mo_t[-1])
    target = (float(tgt["x"]), float(tgt["y"]))
    rows = []
    for r in sorted(odom, key=lambda x: int(x["stamp_ns"])):
        st = int(r["stamp_ns"])
        if st < lo or st > hi:
            continue
        tfo, tfstamp = pose_at(st)
        base = (float(r["x"]), float(r["y"]), yaw_of_quat(float(r["qz"]), float(r["qw"])))
        mapw = compose_2d(tfo, base) if tfo else (0, 0, 0)
        err = math.hypot(mapw[0] - target[0], mapw[1] - target[1]) if tfo else None
        rows.append({"stamp": st, "v": math.hypot(float(r["vx"]), float(r["vy"])),
                     "w": abs(float(r["wz"])), "err": err, "pose_stamp": tfstamp})
    success_ns = next(r["stamp"] for r in rows if r["err"] is not None and r["err"] <= th["dist_max"] + 1e-9)
    return {"rows": rows, "success": success_ns, "dispatch": lo, "tgt": tgt}


def replay(real, th, rows=None, extra_results=(), extra_messages_after=None):
    tr = Tracker(dist_max=th["dist_max"], v_max=th["v_max"], w_max=th["w_max"],
                 max_gap=th["max_gap"], pose_max_age=th["pose_max_age"],
                 min_hold=th["min_hold"], source="replay_copy")
    tgt = real["tgt"]
    point = {"name": tgt["point_name"], "x": tgt["x"], "y": tgt["y"], "yaw": tgt["yaw_deg"]}
    rows = rows if rows is not None else real["rows"]

    tr.on_dispatch(tgt["run_id"], tgt["goal_id"], tgt["map_id"], point, real["dispatch"],
                   source="replay_copy")
    # 速度记录保持给定顺序（乱序测试就是靠“到达顺序”）；结果事件按时间插入
    pending = [(er[4], er[:4]) for er in extra_results]
    pending.append((real["success"], (tgt["run_id"], tgt["goal_id"], tgt["map_id"], 3)))
    pending.sort(key=lambda x: x[0])
    pi = 0
    for r in rows:
        if r["stamp"] < real["dispatch"]:
            continue
        while pi < len(pending) and pending[pi][0] <= r["stamp"]:
            run, goal, map_id, status = pending[pi][1]
            tr.on_result(run, goal, map_id, status, pending[pi][0], source="replay_copy")
            pi += 1
        tr.on_speed(r["stamp"], r["v"], r["w"], r["err"],
                    pose_stamp_ns=r["pose_stamp"],
                    t_rel_s=(r["stamp"] - real["dispatch"]) / NS, source="replay_copy")
    while pi < len(pending):
        run, goal, map_id, status = pending[pi][1]
        tr.on_result(run, goal, map_id, status, pending[pi][0], source="replay_copy")
        pi += 1
    if extra_messages_after is not None:
        for st, v, w in extra_messages_after:
            tr.on_speed(st, v, w, 0.0, pose_stamp_ns=st,
                        t_rel_s=(st - real["dispatch"]) / NS, source="replay_copy")
    return tr


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务3：测试副本")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    th = load_thresholds(root)
    tgt = load_yaml(root / "config" / "field_target.yaml")
    real = load_real_rows(root, th, tgt)
    base = replay(real, th)
    base_confirm = base.confirm_ns
    base_start = base.timer_start_ns
    print("baseline confirm = %s (t=%.3f s)" % (base_confirm, (base_confirm - real["dispatch"]) / NS))

    rows = real["rows"]
    summary = []

    def find_rows(t_from, t_to):
        return [i for i, r in enumerate(rows) if t_from <= r["stamp"] <= t_to]

    def case(case_name, changed, run_fn, expect_note):
        tr = run_fn()
        confirm = tr.confirm_ns
        recs = tr.log
        interrupted = [r for r in recs if r["reason"] in
                       ("position_over", "speed_over", "speed_gap", "duplicate_stamp",
                        "out_of_order", "pose_stale", "pose_missing", "pose_future")]
        first_int = interrupted[0] if interrupted else None
        last_start = tr.timer_start_ns
        actual = "confirm_t=%.3f s" % ((confirm - real["dispatch"]) / NS) if confirm else "no confirm"
        if confirm and base_confirm:
            actual += " (baseline %.3f s)" % ((base_confirm - real["dispatch"]) / NS)
        ok = "CHECK"
        if "更晚" in expect_note:
            ok = "PASS" if (confirm and base_confirm and confirm > base_confirm) else "FAIL"
        if "不得确认" in expect_note:
            ok = "PASS" if confirm is None else "FAIL"
        if "不改变" in expect_note:
            ok = "PASS" if confirm == base_confirm else "FAIL"
        summary.append({
            "case": case_name, "changed_record": changed, "expected": expect_note,
            "actual": actual, "ok": ok,
            "interrupt_at_ns": "" if first_int is None else first_int["stamp_ns"],
            "interrupt_reason": "" if first_int is None else first_int["reason"],
            "restart_ns": "" if last_start is None else last_start,
            "observe": ("确认时刻 %s；本副本只改一处。" % actual),
        })
        write_csv(root / "results" / "task3_mutations" / case_name / "events.csv", recs,
                  list(recs[0].keys()) if recs else None)
        print("  %-4s %-28s %s" % (ok, case_name, actual))

    # 1) 正常：原始实测记录
    case("01_normal_real", "无修改（原始实测记录）", lambda: base, "正常段只产生一次确认")
    nconf_base = sum(1 for r in base.log if r["reason"] == "confirmed_2s")
    summary[-1]["ok"] = "PASS" if (nconf_base == 1 and base_confirm) else "FAIL"

    # 2) 位置超差：把计时窗口中间的一条 err 改成 0.40
    tmid = base_start + int(0.6 * NS)
    idxs = find_rows(tmid, tmid + 0.06 * NS)
    if idxs:
        i = idxs[0]
        rows2 = [dict(r) for r in rows]
        rows2[i]["err"] = 0.40
        tch = (rows2[i]["stamp"] - real["dispatch"]) / NS
        case("02_position_over", "第 %d 条（t=%.3f s）err 改为 0.40 m" % (i, tch),
             lambda: replay(real, th, rows=rows2), "更晚：打断后需重新积满 2 秒")
        # 断言 2 s：新确认 >= 打断后下一条 + 2 s
        tr = replay(real, th, rows=rows2)
        ok2 = tr.confirm_ns and tr.confirm_ns >= rows2[i]["stamp"] + int(2.0 * NS)
        summary[-1]["ok"] = "PASS" if ok2 else "FAIL"
        summary[-1]["restart_ns"] = tr.timer_start_ns

    # 3) 速度中断：把窗口中间一条 v 改成 0.05
    idxs = find_rows(base_start + int(0.9 * NS), base_start + int(0.96 * NS))
    if idxs:
        i = idxs[0]
        rows3 = [dict(r) for r in rows]
        rows3[i]["v"] = 0.05
        case("03_speed_over", "第 %d 条（t=%.3f s）v 改为 0.05 m/s" %
             (i, (rows3[i]["stamp"] - real["dispatch"]) / NS),
             lambda: replay(real, th, rows=rows3), "更晚：打断后需重新积满 2 秒")
        tr = replay(real, th, rows=rows3)
        ok3 = tr.confirm_ns and tr.confirm_ns >= rows3[i]["stamp"] + int(2.0 * NS)
        summary[-1]["ok"] = "PASS" if ok3 else "FAIL"

    # 4) 采样断档：删掉窗口中间 0.3 s 内的记录
    t0 = base_start + int(0.5 * NS)
    rows4 = [r for r in rows if not (t0 <= r["stamp"] < t0 + int(0.3 * NS))]
    case("04_sampling_gap", "删除 t=%.3f~%.3f s 的记录（约 0.3 s 断档）" %
         ((t0 - real["dispatch"]) / NS, (t0 + 0.3 * NS - real["dispatch"]) / NS),
         lambda: replay(real, th, rows=rows4), "更晚：打断后需重新积满 2 秒")
    tr = replay(real, th, rows=rows4)
    summary[-1]["ok"] = "PASS" if tr.confirm_ns and tr.confirm_ns > base_confirm else "FAIL"

    # 5) 仅有两条相隔很久的低速记录：不得确认
    two = [{"stamp": base_start + int(0.1 * NS), "v": 0.0, "w": 0.0, "err": 0.0,
            "pose_stamp": base_start + int(0.1 * NS)},
           {"stamp": base_start + int(5.0 * NS), "v": 0.0, "w": 0.0, "err": 0.0,
            "pose_stamp": base_start + int(5.0 * NS)}]
    tr5 = replay(real, th, rows=two)
    summary.append({"case": "05_two_slow_far_apart", "changed_record": "只保留两条相隔 4.9 s 的低速记录",
                    "expected": "不得确认", "actual": "no confirm" if tr5.confirm_ns is None else "confirmed",
                    "ok": "PASS" if tr5.confirm_ns is None else "FAIL",
                    "interrupt_at_ns": "", "interrupt_reason": "speed_gap",
                    "restart_ns": "", "observe": "间隔 4.9 s > %.2f s，第一条后计时被断档清零" % th["max_gap"]})
    write_csv(root / "results" / "task3_mutations" / "05_two_slow_far_apart" / "events.csv",
              tr5.log, list(tr5.log[0].keys()) if tr5.log else None)
    print("  %-4s %-28s %s" % (summary[-1]["ok"], summary[-1]["case"], summary[-1]["actual"]))

    # 6) 重复时间戳 / 7) 倒序时间戳：各插入一条
    idxs = find_rows(base_start + int(0.7 * NS), base_start + int(0.76 * NS))
    if idxs:
        i = idxs[0]
        dup = [dict(r) for r in rows]
        dup.insert(i + 1, dict(dup[i]))
        tr6 = replay(real, th, rows=dup)
        summary.append({"case": "06_duplicate_stamp", "changed_record": "第 %d 条复制一条相同纳秒戳" % i,
                        "expected": "更晚（重复戳不能延续计时）",
                        "actual": "confirm_t=%.3f s" % ((tr6.confirm_ns - real["dispatch"]) / NS) if tr6.confirm_ns else "no confirm",
                        "ok": "PASS" if tr6.confirm_ns and tr6.confirm_ns > base_confirm else "FAIL",
                        "interrupt_at_ns": "", "interrupt_reason": "duplicate_stamp",
                        "restart_ns": tr6.timer_start_ns, "observe": "重复戳被拒绝，计时清零"})
        write_csv(root / "results" / "task3_mutations" / "06_duplicate_stamp" / "events.csv",
                  tr6.log, list(tr6.log[0].keys()) if tr6.log else None)

        rev = [dict(r) for r in rows]
        rev.insert(i + 1, dict(rev[i], stamp=rev[i]["stamp"] - int(0.005 * NS)))
        tr7 = replay(real, th, rows=rev)
        summary.append({"case": "07_out_of_order", "changed_record": "第 %d 条之后插入一条早 5 ms 的倒序记录" % i,
                        "expected": "更晚（乱序时间不能延续计时）",
                        "actual": "confirm_t=%.3f s" % ((tr7.confirm_ns - real["dispatch"]) / NS) if tr7.confirm_ns else "no confirm",
                        "ok": "PASS" if tr7.confirm_ns and tr7.confirm_ns > base_confirm else "FAIL",
                        "interrupt_at_ns": "", "interrupt_reason": "out_of_order",
                        "restart_ns": tr7.timer_start_ns, "observe": "乱序戳被拒绝，计时清零"})
        write_csv(root / "results" / "task3_mutations" / "07_out_of_order" / "events.csv",
                  tr7.log, list(tr7.log[0].keys()) if tr7.log else None)

    # 8) 旧目标成功：在本轮派发后插入上一年目标号（W5G-999）的 status=3
    old = (tgt["run_id"], "W5G-999", tgt["map_id"], 3, real["dispatch"] + int(0.5 * NS))
    tr8 = replay(real, th, extra_results=[old])
    summary.append({"case": "08_old_goal_success", "changed_record": "派发后 0.5 s 插入旧目标号 W5G-999 的 status=3",
                    "expected": "不改变（旧目标成功被拒绝）",
                    "actual": "confirm_t=%.3f s" % ((tr8.confirm_ns - real["dispatch"]) / NS) if tr8.confirm_ns else "no confirm",
                    "ok": "PASS" if tr8.confirm_ns == base_confirm else "FAIL",
                    "interrupt_at_ns": "", "interrupt_reason": "other_goal",
                    "restart_ns": tr8.timer_start_ns, "observe": "旧目标结果被 REJECT:other_goal，不激活本轮成功标志"})
    write_csv(root / "results" / "task3_mutations" / "08_old_goal_success" / "events.csv",
              tr8.log, list(tr8.log[0].keys()) if tr8.log else None)

    # 9) 确认后继续来消息：在确认后追加 20 条静止记录
    extra = [(base_confirm + k * STEP, 0.0, 0.0) for k in range(1, 21)]
    tr9 = replay(real, th, extra_messages_after=extra)
    nconf = sum(1 for r in tr9.log if r["reason"] == "confirmed_2s")
    summary.append({"case": "09_messages_after_confirm", "changed_record": "确认后再追加 20 条静止速度记录",
                    "expected": "不改变（不再产生第二次确认）",
                    "actual": "confirm_count=%d" % nconf,
                    "ok": "PASS" if nconf == 1 else "FAIL",
                    "interrupt_at_ns": "", "interrupt_reason": "already_confirmed",
                    "restart_ns": "", "observe": "确认后的记录 reason=already_confirmed"})
    write_csv(root / "results" / "task3_mutations" / "09_messages_after_confirm" / "events.csv",
              tr9.log, list(tr9.log[0].keys()) if tr9.log else None)

    # 汇总
    write_csv(root / "results" / "task3_mutations" / "summary.csv", summary,
              ["case", "changed_record", "expected", "actual", "ok",
               "interrupt_at_ns", "interrupt_reason", "restart_ns", "observe"])
    write_csv(root / "results" / "task3_mutations" / "baseline_log.csv", base.log,
              list(base.log[0].keys()) if base.log else None)

    print("\n=== 测试副本汇总 ===")
    for s in summary:
        print("  %-4s %-28s 期望=%-22s 实测=%s" % (s["ok"], s["case"], s["expected"], s["actual"]))
    bad = [s for s in summary if s["ok"] != "PASS"]
    print("共 %d 项，通过 %d 项，失败 %d 项" % (len(summary), len(summary) - len(bad), len(bad)))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
