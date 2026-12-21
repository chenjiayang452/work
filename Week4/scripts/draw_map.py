#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week4 绘图脚本：生成任务1 的带标注俯视图、任务3 的方向对照图。

用法（在 Week4/ 目录下）：
    python3 scripts/draw_map.py
    python3 scripts/draw_map.py --site-dir sites/park_a \
        --wrong-site tests/error_wrong_yaw/park_a --out-dir imgs

图里的中文标注在找不到中文字体时自动回退为英文，避免出现方块乱码。
"""
import argparse
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")                       # 无显示环境也能出图
import matplotlib.pyplot as plt              # noqa: E402
from matplotlib.lines import Line2D          # noqa: E402
from matplotlib.patches import Arc, Rectangle  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_config import validate_site       # noqa: E402

import yaml                                  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


# ------------------------------------------------------------- 字体与语言
def setup_font():
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC",
                 "WenQuanYi Zen Hei", "Source Han Sans SC", "DengXian"):
        if cand in names:
            plt.rcParams["font.sans-serif"] = [cand, "DejaVu Sans"]
            plt.rcParams["axes.unicode_minus"] = False
            return True
    return False


CJK = setup_font()


def L(zh, en):
    return zh if CJK else en


# ------------------------------------------------------------------- 工具
def load(site_dir):
    site = yaml.safe_load((Path(site_dir) / "site.yaml").read_text(encoding="utf-8"))
    wp = yaml.safe_load((Path(site_dir) / "waypoints.yaml").read_text(encoding="utf-8"))
    return site, wp


def arrow(ax, x, y, ang_deg, length, **kw):
    """从 (x, y) 出发、沿 ang_deg 方向画箭头，返回终点。"""
    a = math.radians(ang_deg)
    ex, ey = x + length * math.cos(a), y + length * math.sin(a)
    ax.annotate("", xy=(ex, ey), xytext=(x, y),
                arrowprops=dict(arrowstyle="-|>", lw=2, **kw))
    return ex, ey


def base_map(ax, site, title):
    b = site["bounds"]
    px, py = b["xmin"], b["ymin"]
    w, h = b["xmax"] - b["xmin"], b["ymax"] - b["ymin"]

    ax.add_patch(Rectangle((px, py), w, h, facecolor="#dce9ff",
                           edgecolor="#2255aa", lw=2, ls="--", zorder=1))

    # 原点与 +x / +y
    ax.plot([0], [0], "ko", ms=7, zorder=6)
    ax.annotate(L("原点 O(0,0)", "origin O(0,0)"), xy=(0, 0),
                xytext=(-0.15, -0.42), fontsize=9, zorder=6)
    arrow(ax, 0, 0, 0, 0.9, color="#333333")
    arrow(ax, 0, 0, 90, 0.9, color="#333333")
    ax.text(1.02, -0.32, "+x", fontsize=11, fontweight="bold", zorder=6)
    ax.text(-0.34, 1.02, "+y", fontsize=11, fontweight="bold", zorder=6)

    # 尺寸标注
    ax.annotate("", xy=(b["xmax"], py - 0.45), xytext=(b["xmin"], py - 0.45),
                arrowprops=dict(arrowstyle="<->", color="#555555", lw=1.2))
    ax.text((b["xmin"] + b["xmax"]) / 2, py - 0.62,
            "%s m" % (b["xmax"] - b["xmin"]), ha="center", fontsize=10)
    ax.annotate("", xy=(px - 0.45, b["ymax"]), xytext=(px - 0.45, b["ymin"]),
                arrowprops=dict(arrowstyle="<->", color="#555555", lw=1.2))
    ax.text(px - 0.58, (b["ymin"] + b["ymax"]) / 2, "%s m" % (b["ymax"] - b["ymin"]),
            ha="right", va="center", rotation=90, fontsize=10)

    ax.set_title(title, fontsize=13)
    ax.set_xlabel(L("x / m", "x / m"))
    ax.set_ylabel(L("y / m", "y / m"))
    ax.set_aspect("equal")
    ax.grid(True, ls=":", color="#cccccc", zorder=0)
    ax.set_xlim(-1.2, max(b["xmax"], site["device"]["x"]) + 2.0)
    ax.set_ylim(-1.2, max(b["ymax"], site["device"]["y"]) + 1.4)


def legend_items():
    return [
        Line2D([], [], marker="o", ls="", color="#d9480f", ms=8,
               label=L("停车点", "parking point")),
        Line2D([], [], marker="s", ls="", color="#c92a2a", ms=8,
               label=L("设备", "device")),
        Line2D([], [], color="#2b8a3e", lw=2,
               label=L("车头方向（指向设备）", "heading (towards device)")),
    ]


# ------------------------------------------------- 图1：带标注的俯视图
def draw_annotated(site, wp, out_path):
    pt = wp["points"][0]
    dev = site["device"]
    dx, dy = dev["x"] - pt["x"], dev["y"] - pt["y"]
    theta = math.degrees(math.atan2(dy, dx))

    fig, ax = plt.subplots(figsize=(11.5, 8.2), dpi=150)
    b = site["bounds"]
    base_map(ax, site,
             L("map_id = %s  ·  巡检点位与车头朝向（单位：米）\n停车区 bounds：x∈[%s, %s]，y∈[%s, %s]"
               % (site["map_id"], b["xmin"], b["xmax"], b["ymin"], b["ymax"]),
               "map_id = %s  -  waypoint and heading (metres)\nparking bounds: x in [%s, %s], y in [%s, %s]"
               % (site["map_id"], b["xmin"], b["xmax"], b["ymin"], b["ymax"])))

    # 停车点与设备
    ax.plot([pt["x"]], [pt["y"]], "o", color="#d9480f", ms=10, zorder=7)
    ax.annotate(L("%s (%.2f, %.2f)\nyaw = %.2f°" % (pt["name"], pt["x"], pt["y"], pt["yaw"]),
                  "%s (%.2f, %.2f)\nyaw = %.2f deg" % (pt["name"], pt["x"], pt["y"], pt["yaw"])),
                xy=(pt["x"], pt["y"]), xytext=(pt["x"] - 0.15, pt["y"] - 0.55),
                fontsize=10, color="#d9480f", zorder=8)
    ax.plot([dev["x"]], [dev["y"]], "s", color="#c92a2a", ms=11, zorder=7)
    ax.annotate(L("设备 (%.2f, %.2f)" % (dev["x"], dev["y"]),
                  "device (%.2f, %.2f)" % (dev["x"], dev["y"])),
                xy=(dev["x"], dev["y"]), xytext=(dev["x"] + 0.15, dev["y"] + 0.1),
                fontsize=10, color="#c92a2a", zorder=8)

    # 从停车点到设备的方向箭头
    arrow(ax, pt["x"], pt["y"], theta, math.hypot(dx, dy), color="#2b8a3e")
    ax.text(0.05, 4.35,
            L("Δx = %.2f, Δy = %.2f\nθ = atan2(Δy, Δx) = %.2f°"
              % (dx, dy, theta),
              "dx = %.2f, dy = %.2f\ntheta = atan2(dy, dx) = %.2f deg" % (dx, dy, theta)),
            fontsize=11, color="#2b8a3e", va="bottom",
            bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#2b8a3e", alpha=0.95),
            zorder=9)

    # 角度弧：从 +x 方向量到车头方向
    r = 0.85
    ax.add_patch(Arc((pt["x"], pt["y"]), 2 * r, 2 * r, theta1=0, theta2=theta,
                     color="#2b8a3e", lw=1.5, zorder=5))
    mid = math.radians(theta / 2.0)
    ax.text(pt["x"] + (r + 0.18) * math.cos(mid), pt["y"] + (r + 0.18) * math.sin(mid),
            "θ", fontsize=13, color="#2b8a3e", zorder=6)

    ax.legend(handles=legend_items(), loc="upper left", bbox_to_anchor=(1.01, 1.0),
              fontsize=9, framealpha=0.95)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    print("已生成：%s" % out_path)


# --------------------------------------------- 图3：车头方向与设备方向对照
def read_goal(goal_json):
    """从 goal_preview.json 读回位置与四元数，还原纯偏航角（度）。"""
    g = json.loads(Path(goal_json).read_text(encoding="utf-8"))
    o = g["orientation"]
    yaw = 2.0 * math.atan2(o["z"], o["w"])          # 纯偏航：θ = 2·atan2(z, w)
    yaw_deg = (math.degrees(yaw) + 180.0) % 360.0 - 180.0
    return g, yaw_deg


def draw_direction(site, wp, wrong_wp, out_path, tol_deg, goal_json=None):
    pt = wp["points"][0]
    dev = site["device"]

    # 目标朝向 / 位置：优先用 goal_preview.json 的“读回值”，没有文件才退回配置值
    from_file = False
    if goal_json and Path(goal_json).is_file():
        goal, theta_goal = read_goal(goal_json)
        px, py = goal["position"]["x"], goal["position"]["y"]
        from_file = True
    else:
        theta_goal = float(pt["yaw"])
        px, py = float(pt["x"]), float(pt["y"])

    dx, dy = dev["x"] - px, dev["y"] - py
    theta_dev = math.degrees(math.atan2(dy, dx))
    theta_wrong = float(wrong_wp["points"][0]["yaw"]) if wrong_wp else None
    diff = (theta_goal - theta_dev + 180.0) % 360.0 - 180.0
    if abs(diff) < 5e-5:          # 显示精度 0.0001°，避免出现 -0.0000
        diff = 0.0

    fig, ax = plt.subplots(figsize=(11.5, 8.2), dpi=150)
    b = site["bounds"]
    base_map(ax, site,
             L("任务3：读回目标的朝向复核（蓝=从 JSON 读回的 yaw，绿=设备方向，红=错误副本）\n停车区 bounds：x∈[%s, %s]，y∈[%s, %s]"
               % (b["xmin"], b["xmax"], b["ymin"], b["ymax"]),
               "Task 3: read-back heading check (blue=yaw read from JSON, green=device, red=wrong copy)\nparking bounds: x in [%s, %s], y in [%s, %s]"
               % (b["xmin"], b["xmax"], b["ymin"], b["ymax"])))

    ax.plot([px], [py], "o", color="#d9480f", ms=10, zorder=7)
    ax.annotate(L("%s (%.2f, %.2f)" % (pt["name"], px, py),
                  "%s (%.2f, %.2f)" % (pt["name"], px, py)),
                xy=(px, py), xytext=(px - 0.2, py - 0.6),
                fontsize=10, color="#d9480f", zorder=8)
    ax.plot([dev["x"]], [dev["y"]], "s", color="#c92a2a", ms=11, zorder=7)
    ax.annotate(L("设备 (%.2f, %.2f)" % (dev["x"], dev["y"]),
                  "device (%.2f, %.2f)" % (dev["x"], dev["y"])),
                xy=(dev["x"], dev["y"]), xytext=(dev["x"] + 0.15, dev["y"] + 0.1),
                fontsize=10, color="#c92a2a", zorder=8)

    arrow(ax, px, py, theta_dev, math.hypot(dx, dy), color="#2b8a3e")
    arrow(ax, px, py, theta_goal, 3.0, color="#1864ab")
    if theta_wrong is not None:
        arrow(ax, px, py, theta_wrong, 3.0, color="#c92a2a", ls="--")

    # 角度弧：设备方向 vs 目标方向 vs 错误方向
    r = 1.15
    ax.add_patch(Arc((px, py), 2 * r, 2 * r, theta1=0, theta2=theta_goal,
                     color="#1864ab", lw=1.4, ls=":", zorder=5))
    if theta_wrong is not None:
        ax.add_patch(Arc((px, py), 2 * r + 0.25, 2 * r + 0.25,
                         theta1=theta_goal, theta2=theta_wrong,
                         color="#c92a2a", lw=1.4, zorder=5))

    lines = [
        L("设备方向  atan2(Δy,Δx) = %.4f°" % theta_dev,
          "device direction = %.4f deg" % theta_dev),
        L("%s 2·atan2(z,w) = %.4f°"
          % ("读回 yaw " if from_file else "配置 yaw ", theta_goal),
          "%s 2*atan2(z,w) = %.4f deg"
          % ("read-back yaw" if from_file else "config yaw", theta_goal)),
        L("角差（整圈折算） = %+.4f°  → 容差 ±%.1f° %s"
          % (diff, tol_deg, "通过" if abs(diff) <= tol_deg else "不通过"),
          "difference = %+.4f deg  -> tol %.1f deg %s"
          % (diff, tol_deg, "PASS" if abs(diff) <= tol_deg else "FAIL")),
    ]
    if theta_wrong is not None:
        d2 = (theta_wrong - theta_dev + 180.0) % 360.0 - 180.0
        lines.append(L("错误副本 yaw = %.2f°（偏差 %+.2f°）→ 复核可发现"
                       % (theta_wrong, d2),
                       "wrong copy yaw = %.2f deg (diff %+.2f) -> detected"
                       % (theta_wrong, d2)))
    ax.text(0.015, 0.985, "\n".join(lines), transform=ax.transAxes,
            va="top", ha="left", fontsize=9.5,
            bbox=dict(boxstyle="round,pad=0.4", fc="white", ec="#888888", alpha=0.92),
            zorder=10)

    handles = legend_items() + [
        Line2D([], [], color="#1864ab", lw=2,
               label=L("读回的目标朝向", "read-back goal heading")),
        Line2D([], [], color="#c92a2a", lw=2, ls="--",
               label=L("错误副本（位置合法、朝向错）", "wrong copy (valid position, bad yaw)")),
    ]
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0),
              fontsize=9, framealpha=0.95)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    print("已生成：%s" % out_path)


def main(argv=None):
    p = argparse.ArgumentParser(description="Week4 绘图")
    p.add_argument("--site-dir", default=str(ROOT / "sites" / "park_a"))
    p.add_argument("--wrong-site", default=str(ROOT / "tests" / "error_wrong_yaw" / "park_a"))
    p.add_argument("--out-dir", default=str(ROOT / "imgs"))
    p.add_argument("--goal-json", default=str(ROOT / "results" / "goal_preview.json"),
                   help="任务3 的读回来源；文件不存在时退回用配置里的 yaw")
    p.add_argument("--tol-deg", type=float, default=1.0)
    a = p.parse_args(argv)

    site, wp = load(a.site_dir)
    wrong_site, wrong_wp = load(a.wrong_site) if Path(a.wrong_site).is_dir() else (None, None)

    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    draw_annotated(site, wp, out / "01-map-annotated.png")
    draw_direction(site, wp, wrong_wp, out / "03-goal-direction.png", a.tol_deg,
                   goal_json=a.goal_json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
