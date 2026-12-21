#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week4 任务1：由停车点与设备坐标计算车头朝向，并写出 site.yaml / waypoints.yaml。

用法（在 Week4/ 目录下）：
    python3 scripts/make_config.py
    python3 scripts/make_config.py --point-x 1 --point-y 1 --device-x 6 --device-y 5
    python3 scripts/make_config.py --device-x 4 --device-y 4      # 会被下面的约束拦下

计算依据（任务书）：
    1. map 平面内 0° 指向 +x，逆时针为正（REP 103）；
    2. 相机朝车头安装，所以“拍设备要朝哪边”就是车头的朝向；
    3. 方向向量 = 设备坐标 - 停车点坐标，即 (dx, dy) = (xd - xp, yd - yp)；
    4. theta = atan2(dy, dx)，写成度填入 waypoints.yaml 的 yaw。
"""
import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def fnum(v):
    """把数值写成便于阅读的定点形式：1.0、4.0、38.6598。"""
    s = f"{float(v):.4f}".rstrip("0")
    if s.endswith("."):
        s += "0"
    return s


def build_parser():
    p = argparse.ArgumentParser(
        description="Week4 任务1：计算朝向并生成 site.yaml / waypoints.yaml")
    p.add_argument("--site-dir", default=str(ROOT / "sites" / "park_a"),
                   help="输出目录（同时是 map_id 的校验依据）")
    p.add_argument("--map-id", default="park_a")
    p.add_argument("--point-name", default="P1")
    p.add_argument("--point-x", type=float, default=1.0)
    p.add_argument("--point-y", type=float, default=1.0)
    p.add_argument("--device-x", type=float, default=6.0)
    p.add_argument("--device-y", type=float, default=5.0)
    p.add_argument("--xmin", type=float, default=0.0)
    p.add_argument("--xmax", type=float, default=4.0)
    p.add_argument("--ymin", type=float, default=0.0)
    p.add_argument("--ymax", type=float, default=3.0)
    return p


def main(argv=None):
    a = build_parser().parse_args(argv)

    # ---------- 1. 方向向量 ----------
    dx = a.device_x - a.point_x
    dy = a.device_y - a.point_y

    # ---------- 2. 任务书对“选点”的硬性约束 ----------
    if abs(dx) < 1e-12 or abs(dy) < 1e-12:
        sys.exit("选点不合要求：dx=%g, dy=%g —— 两个分量都必须非零，"
                 "否则方向落在坐标轴上，角度检查会退化。" % (dx, dy))
    if abs(abs(dx) - abs(dy)) < 1e-12:
        sys.exit("选点不合要求：dx=%g, dy=%g —— 两个分量绝对值相等，"
                 "会得到 45°/135° 这类特殊角，任务书要求不相等。" % (dx, dy))
    if not (a.xmin < a.xmax and a.ymin < a.ymax):
        sys.exit("边界顺序错误：需要 xmin < xmax 且 ymin < ymax。")
    if not (a.xmin <= a.point_x <= a.xmax and a.ymin <= a.point_y <= a.ymax):
        sys.exit("停车点 (%.3f, %.3f) 不在停车区闭区间内。" % (a.point_x, a.point_y))

    # ---------- 3. 朝向 ----------
    theta_rad = math.atan2(dy, dx)
    theta_deg = math.degrees(theta_rad)          # atan2 的值域就是 (-180, 180]
    qz = math.sin(theta_rad / 2.0)
    qw = math.cos(theta_rad / 2.0)

    # ---------- 4. 写 site.yaml ----------
    site_dir = Path(a.site_dir)
    site_dir.mkdir(parents=True, exist_ok=True)
    site_text = f"""\
# Week4 场地配置（任务1）
# map_id 必须与所在目录名一致
map_id: {a.map_id}

# 矩形停车区边界（闭区间），单位：米
bounds:
  xmin: {fnum(a.xmin)}
  xmax: {fnum(a.xmax)}
  ymin: {fnum(a.ymin)}
  ymax: {fnum(a.ymax)}

# 被拍摄设备的位置，单位：米
device:
  x: {fnum(a.device_x)}
  y: {fnum(a.device_y)}
"""
    (site_dir / "site.yaml").write_text(site_text, encoding="utf-8")

    # ---------- 5. 写 waypoints.yaml ----------
    wp_text = f"""\
# Week4 巡检点位配置（任务1）：只含一个点
frame: map
points:
  - name: {a.point_name}
    x: {fnum(a.point_x)}
    y: {fnum(a.point_y)}
    # yaw：车头方向，单位度；0° 指向 +x，逆时针为正
    yaw: {fnum(theta_deg)}
"""
    (site_dir / "waypoints.yaml").write_text(wp_text, encoding="utf-8")

    # ---------- 6. 打印计算过程 ----------
    print("=== Week4 任务1：朝向计算 ===")
    print("map_id            : %s" % a.map_id)
    print("停车点 %-4s        : (%.4f, %.4f)" % (a.point_name, a.point_x, a.point_y))
    print("设备              : (%.4f, %.4f)" % (a.device_x, a.device_y))
    print("dx = xd - xp      : %.4f - %.4f = %.4f" % (a.device_x, a.point_x, dx))
    print("dy = yd - yp      : %.4f - %.4f = %.4f" % (a.device_y, a.point_y, dy))
    print("|dx| != |dy|      : %.4f != %.4f  OK" % (abs(dx), abs(dy)))
    print("theta = atan2(dy, dx) = %.9f rad" % theta_rad)
    print("theta = %.9f deg  ->  记录为 yaw = %s" % (theta_deg, fnum(theta_deg)))
    print("四元数 (x,y,z,w)  : (0.000000, 0.000000, %.6f, %.6f)" % (qz, qw))
    print("已写出：%s" % (site_dir / "site.yaml"))
    print("已写出：%s" % (site_dir / "waypoints.yaml"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
