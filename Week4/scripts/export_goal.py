#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week4 任务3：对通过校验的点导出 goal_preview.json，并读回复核朝向。

用法（在 Week4/ 目录下）：
    python3 scripts/export_goal.py sites/park_a --out results/goal_preview.json
    python3 scripts/export_goal.py tests/error_wrong_yaw/park_a --out /tmp/wrong.json --tol-deg 2

做三件事：
    1. 复用任务2 的校验，校验不通过的点不导出；
    2. 把 yaw 写成纯偏航四元数 (x,y,z,w) = (0, 0, sin(θ/2), cos(θ/2))，z 取 0；
    3. 从 JSON 读回位置与四元数，用 2*atan2(z, w) 还原偏航（弧度）→ 度，
       再与「停车点→设备」的方向角按整圈折算求角差。

退出码：0 通过；1 校验失败；2 朝向与设备方向偏差超过容差。
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_config import is_finite_number, validate_site, wrap_deg   # noqa: E402


def normalize_angle(deg):
    return wrap_deg(deg)


def main(argv=None):
    p = argparse.ArgumentParser(description="Week4 任务3：导出并读回目标位姿")
    p.add_argument("site_dir", help="场地目录（例如 sites/park_a）")
    p.add_argument("--out", default="results/goal_preview.json")
    p.add_argument("--tol-deg", type=float, default=1.0,
                   help="允许的朝向偏差（度），默认 1.0")
    a = p.parse_args(argv)

    # ---------- 1. 先校验 ----------
    rep, site, wp, ok = validate_site(a.site_dir)
    if not ok:
        print(rep.text("校验目录：%s" % Path(a.site_dir)))
        print("校验未通过，拒绝导出 goal_preview.json。")
        return 1

    pt = wp["points"][0]
    device = site["device"]

    # ---------- 2. 生成目标位姿 ----------
    theta_deg = float(pt["yaw"])
    theta_rad = math.radians(theta_deg)
    goal = {
        "name": pt["name"],
        "frame_id": wp["frame"],
        "position": {
            "x": float(pt["x"]),
            "y": float(pt["y"]),
            "z": 0.0,
        },
        "orientation": {
            "x": 0.0,
            "y": 0.0,
            "z": math.sin(theta_rad / 2.0),
            "w": math.cos(theta_rad / 2.0),
        },
    }
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8") as fh:
        json.dump(goal, fh, ensure_ascii=False, indent=2)
        fh.write("\n")

    # ---------- 3. 读回 ----------
    back = json.loads(out.read_text(encoding="utf-8"))
    ox, oy, oz, ow = (back["orientation"][k] for k in ("x", "y", "z", "w"))
    yaw_back_rad = 2.0 * math.atan2(oz, ow)
    yaw_back_deg = normalize_angle(math.degrees(yaw_back_rad))

    # ---------- 4. 与设备方向对照 ----------
    dx = device["x"] - back["position"]["x"]
    dy = device["y"] - back["position"]["y"]
    if abs(dx) < 1e-12 and abs(dy) < 1e-12:
        print("设备与停车点重合，无法计算方向。")
        return 2
    device_deg = math.degrees(math.atan2(dy, dx))
    diff = normalize_angle(yaw_back_deg - device_deg)
    if abs(diff) < 5e-5:      # 显示精度 0.0001°，避免打印出 -0.0000
        diff = 0.0

    print("目标位姿已导出：%s" % out)
    print("=" * 66)
    print("name         : %s" % back["name"])
    print("frame_id     : %s" % back["frame_id"])
    print("position     : (%.4f, %.4f, %.4f)"
          % (back["position"]["x"], back["position"]["y"], back["position"]["z"]))
    print("orientation  : (%.6f, %.6f, %.6f, %.6f)" % (ox, oy, oz, ow))
    print("-" * 66)
    print("配置里的 yaw                 : %.4f deg" % theta_deg)
    print("读回 2*atan2(z, w) 得到 yaw  : %.4f deg" % yaw_back_deg)
    print("设备方向 atan2(dy, dx)       : %.4f deg" % device_deg)
    print("角差（按整圈折算）           : %+.4f deg" % diff)
    print("-" * 66)
    verdict = abs(diff) <= a.tol_deg
    print("朝向复核（容差 %.1f°）：%s"
          % (a.tol_deg, "通过" if verdict else "偏差超出容差，需修正 yaw"))
    return 0 if verdict else 2


if __name__ == "__main__":
    sys.exit(main())
