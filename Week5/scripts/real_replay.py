#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务2/3：用 week5_stop.bag 的实测数据跑“连续停稳”判定（离线回放）。

用法（在 Week5/ 目录下，先跑 bag_to_csv.py 生成 results/extract/*.csv）：
    python3 scripts/real_replay.py

流程：
  1. 读 results/extract 的 odom / tf / amcl / image，核对三路采集戳范围、坐标系与共同区间；
  2. 用 map->odom（定位，10 Hz）∘ odom->base_link（里程计，≈95 Hz）复合出 map 位姿，
     作为“同地图同参考系、不晚于当前、足够新”的定位来源；
  3. 取现场目标 p3_map / week5_stop_01（-5.322054696, 12.450762265, 89.353505°）；
  4. 录包为手动驾驶、无导航动作结果：按“复合位姿平面误差首次 ≤ 0.35 m”离线标注
     成功事件（source=offline_manual_basis，依据写入结果）；
  5. 逐条喂给 Tracker，输出逐条日志、确认事件和手算对照。
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import (Tracker, compose_2d, load_thresholds, load_yaml,  # noqa: E402
                   read_csv_rows, write_csv, yaw_of_quat, NS)

ROOT = Path(__file__).resolve().parent.parent


def f(x):
    return float(x)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务2：真实录包回放")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    ex = root / "results" / "extract"
    th = load_thresholds(root)
    tgt = load_yaml(root / "config" / "field_target.yaml")

    odom = read_csv_rows(ex / "odom.csv")
    tf = read_csv_rows(ex / "tf.csv")
    amcl = read_csv_rows(ex / "amcl.csv")
    img = read_csv_rows(ex / "image.csv")
    print("odom=%d tf=%d amcl=%d image=%d" % (len(odom), len(tf), len(amcl), len(img)))

    # ---- 1. 采集戳范围 / 坐标系 / 共同区间 ----
    def span(rows, key="stamp_ns"):
        ts = [int(r[key]) for r in rows]
        return min(ts), max(ts)

    o_min, o_max = span(odom)
    i_min, i_max = span(img)
    a_min, a_max = span(amcl)
    mo_rows = [r for r in tf if r["parent"] == "map" and r["child"] == "odom"]
    mo_min, mo_max = span(mo_rows)
    common = (max(o_min, i_min, a_min, mo_min), min(o_max, i_max, a_max, mo_max))
    dispatch_ns = common[0]

    # /amcl_pose 的间隔（用于说明不能作为“足够新”的位置来源）
    amcl_ts = sorted(int(r["stamp_ns"]) for r in amcl)
    amcl_gaps = [b - a for a, b in zip(amcl_ts, amcl_ts[1:])]
    amcl_gap_max = max(amcl_gaps) if amcl_gaps else 0
    # map->odom 间隔
    mo_ts = sorted(int(r["stamp_ns"]) for r in mo_rows)
    mo_gap_max = max([b - a for a, b in zip(mo_ts, mo_ts[1:])] or [0])
    od_ts = sorted(int(r["stamp_ns"]) for r in odom)
    od_gap_max = max([b - a for a, b in zip(od_ts, od_ts[1:])] or [0])

    stream_rows = [
        {"stream": "/odom", "topic": "nav_msgs/Odometry", "frames": "odom -> base_link",
         "count": len(odom), "unit": "m/s, rad/s", "t_start_s": (o_min - dispatch_ns) / NS,
         "t_end_s": (o_max - dispatch_ns) / NS, "max_gap_s": od_gap_max / NS},
        {"stream": "/tf map->odom", "topic": "tf2_msgs/TFMessage", "frames": "map -> odom",
         "count": len(mo_rows), "unit": "m, m, rad", "t_start_s": (mo_min - dispatch_ns) / NS,
         "t_end_s": (mo_max - dispatch_ns) / NS, "max_gap_s": mo_gap_max / NS},
        {"stream": "/amcl_pose", "topic": "geometry_msgs/PoseWithCovarianceStamped", "frames": "map",
         "count": len(amcl), "unit": "m", "t_start_s": (a_min - dispatch_ns) / NS,
         "t_end_s": (a_max - dispatch_ns) / NS, "max_gap_s": amcl_gap_max / NS},
        {"stream": "camera image0", "topic": "sensor_msgs/Image", "frames": "color0",
         "count": len(img), "unit": "px", "t_start_s": (i_min - dispatch_ns) / NS,
         "t_end_s": (i_max - dispatch_ns) / NS,
         "max_gap_s": max([b - a for a, b in zip(sorted(int(r['stamp_ns']) for r in img),
                                                  sorted(int(r['stamp_ns']) for r in img)[1:])] or [0]) / NS},
        {"stream": "common interval", "topic": "all four", "frames": "—", "count": "—",
         "unit": "—", "t_start_s": (common[0] - dispatch_ns) / NS,
         "t_end_s": (common[1] - dispatch_ns) / NS, "max_gap_s": "—"},
    ]
    write_csv(root / "results" / "task2_real" / "stream_summary.csv", stream_rows,
              ["stream", "topic", "frames", "count", "unit", "t_start_s", "t_end_s", "max_gap_s"])
    print("common interval: %.3f .. %.3f s (len %.3f s)" %
          ((common[0] - dispatch_ns) / NS, (common[1] - dispatch_ns) / NS,
           (common[1] - common[0]) / NS))
    print("amcl_pose max gap = %.3f s ; map->odom max gap = %.3f s ; odom max gap = %.3f s" %
          (amcl_gap_max / NS, mo_gap_max / NS, od_gap_max / NS))

    # ---- 2. 复合位姿：map->odom ∘ odom->base_link ----
    mo = [{"stamp": int(r["stamp_ns"]), "t": (f(r["tx"]), f(r["ty"]), yaw_of_quat(f(r["qz"]), f(r["qw"])))}
          for r in mo_rows]
    mo.sort(key=lambda x: x["stamp"])
    mo_t = [m["stamp"] for m in mo]

    import bisect
    def pose_at(stamp):
        """返回 (map 位姿, map->odom 时间戳)；无可用定位时返回 (None, None)。"""
        j = bisect.bisect_right(mo_t, stamp) - 1
        if j < 0:
            return None, None
        m = mo[j]
        return m["t"], m["stamp"]

    odom_rows = sorted(odom, key=lambda r: int(r["stamp_ns"]))
    target = (float(tgt["x"]), float(tgt["y"]))
    def map_pos(o):
        tfo, tfstamp = pose_at(int(o["stamp_ns"]))
        if tfo is None:
            return None, None, None
        base = (f(o["x"]), f(o["y"]), yaw_of_quat(f(o["qz"]), f(o["qw"])))
        mapw = compose_2d(tfo, base)
        err = math.hypot(mapw[0] - target[0], mapw[1] - target[1])
        return (mapw[0], mapw[1]), tfstamp, err

    # ---- 3. 离线成功事件：复合位姿误差首次 ≤ 0.35 m ----
    success_ns = None
    success_err = None
    for o in odom_rows:
        st = int(o["stamp_ns"])
        if st < dispatch_ns or st > common[1]:
            continue
        _p, _ts, err = map_pos(o)
        if err is not None and err <= th["dist_max"] + 1e-9:
            success_ns, success_err = st, err
            break
    if success_ns is None:
        print("未找到离线成功事件（位置误差从未 ≤ 0.35 m）")
        return 1

    # ---- 4. 回放 ----
    tr = Tracker(dist_max=th["dist_max"], v_max=th["v_max"], w_max=th["w_max"],
                 max_gap=th["max_gap"], pose_max_age=th["pose_max_age"],
                 min_hold=th["min_hold"], source="offline_manual_replay")
    point = {"name": tgt["point_name"], "x": target[0], "y": target[1], "yaw": tgt["yaw_deg"]}
    tr.on_dispatch(tgt["run_id"], tgt["goal_id"], tgt["map_id"], point, dispatch_ns,
                   source="offline_manual_replay")

    result_applied = False
    for o in odom_rows:
        st = int(o["stamp_ns"])
        if st < dispatch_ns or st > common[1]:
            continue
        if not result_applied and st >= success_ns:
            tr.on_result(tgt["run_id"], tgt["goal_id"], tgt["map_id"], 3, success_ns,
                         source="offline_manual_basis")
            result_applied = True
        v = math.hypot(f(o["vx"]), f(o["vy"]))
        w = abs(f(o["wz"]))
        _p, tfstamp, err = map_pos(o)
        tr.on_speed(st, v, w, err, pose_stamp_ns=tfstamp,
                    t_rel_s=(st - dispatch_ns) / NS, source="offline_manual_replay")
    if not result_applied:
        tr.on_result(tgt["run_id"], tgt["goal_id"], tgt["map_id"], 3, success_ns,
                     source="offline_manual_basis")

    # ---- 5. 输出 ----
    rows = tr.log
    write_csv(root / "results" / "task2_real" / "per_record_log.csv", rows,
              list(rows[0].keys()) if rows else None)
    summary = {
        "run_id": tgt["run_id"], "goal_id": tgt["goal_id"], "map_id": tgt["map_id"],
        "target": {"x": target[0], "y": target[1], "yaw_deg": tgt["yaw_deg"]},
        "dispatch_ns": dispatch_ns, "success_ns": success_ns, "success_err_m": round(success_err, 4),
        "success_source": "offline_manual_basis",
        "success_basis": "录包为手动驾驶，无导航动作结果；复合位姿(map->odom ∘ odom->base_link)"
                         "到目标的平面误差首次 ≤ %.2f m 的时刻标注为离线成功事件" % th["dist_max"],
        "timer_start_ns": tr.timer_start_ns,
        "confirm_ns": tr.confirm_ns, "confirmed": tr.confirmed,
        "confirm_source": "offline_manual_replay",
        "thresholds": th,
        "records_processed": len(rows),
    }
    if tr.confirm_ns:
        summary["confirm_t_rel_s"] = round((tr.confirm_ns - dispatch_ns) / NS, 4)
        summary["hold_elapsed_s"] = round((tr.confirm_ns - tr.timer_start_ns) / NS, 4)
    (root / "results" / "task2_real" / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    # 手算对照：计时起点 + 2 s，落在前一条与当前记录之间
    if tr.confirm_event:
        ready_ns = tr.timer_start_ns + int(tr.min_hold * NS)
        prev = None
        for r in rows:
            if int(r["stamp_ns"]) == tr.confirm_ns:
                break
            prev = r
        hand = [
            "计时起点 timer_start_ns = %d (t=%.6f s)" % (tr.timer_start_ns, (tr.timer_start_ns - dispatch_ns) / NS),
            "首次满足 2 s 的理论时刻 = timer_start + 2 s = %d (t=%.6f s)" % (ready_ns, (ready_ns - dispatch_ns) / NS),
            "前一条记录 stamp_ns=%s elapsed_s=%s" % (prev["stamp_ns"] if prev else "-", prev["elapsed_s"] if prev else "-"),
            "当前记录   stamp_ns=%d elapsed_s=%.4f  state=%s reason=%s" % (
                tr.confirm_ns, float(tr.confirm_event["elapsed_s"]),
                tr.confirm_event["state"], tr.confirm_event["reason"]),
            "结论：前一条 elapsed < 2.0 s（不能确认），当前记录 elapsed = %.4f s ≥ 2.0 s，首次确认；" % float(tr.confirm_event["elapsed_s"]),
            "      理论时刻落在 (前一条, 当前条] 区间内，与消息时间差计时的定义一致。",
        ]
        (root / "results" / "task2_real" / "handcalc.txt").write_text("\n".join(hand) + "\n", encoding="utf-8")
        print("\n".join(hand))

    # 确认时刻之后的前两张原图（供 Week6 用）
    if tr.confirm_ns:
        later = [r for r in sorted(img, key=lambda r: int(r["stamp_ns"]))
                 if int(r["stamp_ns"]) > tr.confirm_ns]
        write_csv(root / "results" / "task2_real" / "images_after_confirm.csv",
                  later[:20], ["stamp_ns", "frame_id", "seq", "width", "height", "encoding"])
        print("确认后原图: 共 %d 张，前两张 stamp=%s" %
              (len(later), [r["stamp_ns"] for r in later[:2]]))

    print("dispatch_ns=%d success_ns=%d (t=%.4f s) err=%.4f m" %
          (dispatch_ns, success_ns, (success_ns - dispatch_ns) / NS, success_err))
    print("timer_start=%s confirm=%s" % (tr.timer_start_ns, tr.confirm_ns))
    print("confirmed=%s" % tr.confirmed)
    return 0


if __name__ == "__main__":
    sys.exit(main())
