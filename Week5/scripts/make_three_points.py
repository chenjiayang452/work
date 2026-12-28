#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 任务1：读取 Week4 的 site.yaml / waypoints.yaml / goal_preview.json，
核对课堂目标；在副本里增加两个有效点，生成三点配置并校验。

用法（在 Week5/ 目录下）：
    python3 scripts/make_three_points.py

输出：
    config/points_3.yaml      三点配置（P1 为 Week4 原件，新增 P2、P3）
    config/dispatch_plan.yaml 三次派发：点位名 -> 每次派发的新目标号
    results/task1/readback_table.csv   课堂目标核对表
    results/task1/validate_table.csv   三点配置逐项校验
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from w5lib import load_yaml, yaw_of_quat, wrap_deg, write_csv   # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def yaw_to_deg(x, y, dx, dy):
    return math.degrees(math.atan2(dy - y, dx - x))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 任务1：三点配置与目标关联")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)

    site = load_yaml(root / "inputs" / "week4" / "site.yaml")
    wp = load_yaml(root / "inputs" / "week4" / "waypoints.yaml")
    goal = json.loads((root / "inputs" / "week4" / "goal_preview.json").read_text(encoding="utf-8"))
    pt = wp["points"][0]
    dev = site["device"]
    b = site["bounds"]

    # ---------- 1. 核对 Week4 课堂目标（site / point / frame / 坐标 / 朝向） ----------
    checks = []

    def chk(name, ok, detail):
        checks.append({"item": name, "ok": "PASS" if ok else "FAIL", "detail": detail})
        return ok

    chk("map_id（场地标识）", site["map_id"] == "park_a", "site.map_id=%r" % site["map_id"])
    chk("目标名称", goal["name"] == pt["name"] == "P1",
        "waypoints.name=%r goal.name=%r" % (pt["name"], goal["name"]))
    chk("参考系", wp["frame"] == "map" and goal["frame_id"] == "map",
        "waypoints.frame=%r goal.frame_id=%r" % (wp["frame"], goal["frame_id"]))
    chk("点位坐标 = goal.position",
        abs(goal["position"]["x"] - pt["x"]) < 1e-9 and abs(goal["position"]["y"] - pt["y"]) < 1e-9,
        "point=(%s, %s)  goal=(%s, %s)" % (pt["x"], pt["y"], goal["position"]["x"], goal["position"]["y"]))
    q = goal["orientation"]
    yaw_goal = wrap_deg(math.degrees(yaw_of_quat(q["z"], q["w"])))
    chk("朝向 = yaw（四元数反算一致）", abs(wrap_deg(yaw_goal - pt["yaw"])) < 1e-3,
        "yaw_waypoints=%.4f  quat_back=%.4f" % (pt["yaw"], yaw_goal))
    yaw_dev = yaw_to_deg(pt["x"], pt["y"], dev["x"], dev["y"])
    chk("朝向 = 停车点->设备方向", abs(wrap_deg(yaw_dev - pt["yaw"])) < 1e-3,
        "atan2=%.4f  yaw=%.4f" % (yaw_dev, pt["yaw"]))
    chk("z 坐标为 0", abs(goal["position"]["z"]) < 1e-12, "z=%s" % goal["position"]["z"])

    # ---------- 2. 三点配置：保留原 P1，新增 P2、P3 ----------
    new_pts = []
    for name, x, y in [("P2", 3.0, 1.0), ("P3", 2.0, 2.5)]:
        yaw = round(yaw_to_deg(x, y, dev["x"], dev["y"]), 4)
        new_pts.append({"name": name, "x": x, "y": y, "yaw": yaw})
    pts = [{"name": pt["name"], "x": pt["x"], "y": pt["y"], "yaw": pt["yaw"]}] + new_pts

    # ---------- 3. 校验：点名唯一 / 坐标 / 朝向 / 顺序 ----------
    vchecks = []

    def vchk(name, ok, detail):
        vchecks.append({"item": name, "ok": "PASS" if ok else "FAIL", "detail": detail})
        return ok

    names = [p["name"] for p in pts]
    vchk("点名唯一", len(set(names)) == len(names), "names=%s" % names)
    vchk("名单非空", all(isinstance(p["name"], str) and p["name"].strip() for p in pts),
         "names=%s" % names)
    inb = all(b["xmin"] <= p["x"] <= b["xmax"] and b["ymin"] <= p["y"] <= b["ymax"] for p in pts)
    vchk("坐标在停车区闭区间内", inb,
         "bounds x[%s,%s] y[%s,%s]  points=%s" % (b["xmin"], b["xmax"], b["ymin"], b["ymax"],
                                                  [(p["name"], p["x"], p["y"]) for p in pts]))
    yaws_ok = all(abs(wrap_deg(yaw_to_deg(p["x"], p["y"], dev["x"], dev["y"]) - p["yaw"])) < 1e-2
                  for p in pts)
    vchk("朝向 = atan2(设备-停车点)", yaws_ok,
         [(p["name"], round(yaw_to_deg(p["x"], p["y"], dev["x"], dev["y"]), 4), p["yaw"]) for p in pts])
    vchk("顺序 = 名单升序", names == sorted(names), "names=%s" % names)
    vchk("点位互不相同", len({(p["x"], p["y"]) for p in pts}) == len(pts), "coords=%s" % [(p["x"], p["y"]) for p in pts])

    # ---------- 4. 写出配置 ----------
    cfg_dir = root / "config"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    lines = ["# Week5 三点配置：保留 Week4 的 P1，新增 P2/P3（两个有效点）",
             "# 校验：点名唯一 / 坐标落在 site.bounds 闭区间内 / 朝向=atan2(设备-停车点) / 名单升序",
             "frame: map", "map_id: park_a", "points:"]
    for p in pts:
        lines.append("  - name: %s" % p["name"])
        lines.append("    x: %s" % p["x"])
        lines.append("    y: %s" % p["y"])
        lines.append("    yaw: %s" % p["yaw"])
    (cfg_dir / "points_3.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")

    dispatch = ["# 三次派发：同一次运行内切换点位，每次派发使用新的目标号",
                "run_id: W5R-001", "map_id: park_a", "dispatches:"]
    goal_ids = ["W5G-101", "W5G-102", "W5G-103"]
    for i, (p, gid) in enumerate(zip(pts, goal_ids), 1):
        dispatch.append("  - seq: %d" % i)
        dispatch.append("    point: %s" % p["name"])
        dispatch.append("    goal_id: %s" % gid)
    (cfg_dir / "dispatch_plan.yaml").write_text("\n".join(dispatch) + "\n", encoding="utf-8")

    # ---------- 5. 输出 ----------
    write_csv(root / "results" / "task1" / "readback_table.csv", checks,
              ["item", "ok", "detail"])
    write_csv(root / "results" / "task1" / "validate_table.csv", vchecks,
              ["item", "ok", "detail"])
    print("=== 课堂目标（Week4 单点原件）核对 ===")
    for c in checks:
        print("  %-4s %-26s %s" % (c["ok"], c["item"], c["detail"]))
    print("=== 三点配置校验 ===")
    for c in vchecks:
        print("  %-4s %-26s %s" % (c["ok"], c["item"], c["detail"]))
    print("写出:", cfg_dir / "points_3.yaml")
    print("写出:", cfg_dir / "dispatch_plan.yaml")
    bad = [c for c in checks + vchecks if c["ok"] != "PASS"]
    print("结论:", "全部通过" if not bad else "存在 %d 项失败" % len(bad))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
