#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week4 任务2：校验同一场地的 site.yaml 与 waypoints.yaml。

用法（在 Week4/ 目录下）：
    python3 scripts/check_config.py sites/park_a
    python3 scripts/check_config.py tests/error_missing_field/park_a
    python3 scripts/check_config.py sites/park_a --out results/check_record.txt

退出码：0 = 全部通过；1 = 存在不合格项。
读取用 yaml.safe_load（任务书要求）；PyYAML 在装了 ROS Noetic 的机器上随
python3-yaml 一起装好，若缺失：sudo apt install -y python3-yaml
"""
import argparse
import math
import sys
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover
    sys.exit("缺少 PyYAML：请先执行  sudo apt install -y python3-yaml")

BOUND_KEYS = ("xmin", "xmax", "ymin", "ymax")
POINT_KEYS = ("name", "x", "y", "yaw")


# ---------------------------------------------------------------- 基础判断
def is_number(v):
    """注意 bool 是 int 的子类，必须排除，否则 True 会被当成 1。"""
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def is_finite_number(v):
    return is_number(v) and math.isfinite(v)


def wrap_deg(deg):
    """把角度折算到 (-180, 180]。"""
    deg = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if deg == -180.0 else deg


# ---------------------------------------------------------------- 检查记录
class Report(object):
    """按顺序记录每一项检查的结论，最后统一打印。

    ok = True / False 分别是 PASS / FAIL；ok = None 表示 SKIP（前置字段缺失，
    本项无从判断），SKIP 不计入未通过项，避免“一个缺字段报三条错”。
    """

    def __init__(self):
        self.rows = []

    def add(self, ok, item, detail_ok="", detail_bad="", detail_skip=""):
        if ok is None:
            detail = detail_skip or detail_bad or detail_ok
            status = None
        elif ok:
            detail, status = detail_ok, True
        else:
            detail, status = detail_bad, False
        self.rows.append((status, item, detail))
        return status is True

    @property
    def failed(self):
        return sum(1 for ok, _i, _d in self.rows if ok is False)

    @property
    def skipped(self):
        return sum(1 for ok, _i, _d in self.rows if ok is None)

    def text(self, title):
        lines = [title, "=" * 74]
        for i, (ok, item, detail) in enumerate(self.rows, 1):
            mark = "PASS" if ok is True else ("FAIL" if ok is False else "SKIP")
            lines.append("[%02d] %-4s %s" % (i, mark, item))
            if detail:
                lines.append("       -> %s" % detail)
        lines.append("-" * 74)
        lines.append("共 %d 项：通过 %d 项，未通过 %d 项，跳过 %d 项"
                     % (len(self.rows), len(self.rows) - self.failed - self.skipped,
                        self.failed, self.skipped))
        return "\n".join(lines)


def load_yaml(path, rep, label):
    """读一个 YAML 文件；要求存在且顶层是映射（mapping）。"""
    if not rep.add(path.is_file(), "%s 文件存在" % label,
                   str(path.name), "找不到文件 %s" % path):
        return None
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except Exception as exc:                                  # noqa: BLE001
        rep.add(False, "%s 可被 yaml.safe_load 解析" % label, "", str(exc))
        return None
    rep.add(True, "%s 可被 yaml.safe_load 解析" % label, "解析成功")
    if not rep.add(isinstance(data, dict), "%s 顶层为映射" % label,
                   "类型 dict", "顶层类型为 %s，应为映射" % type(data).__name__):
        return None
    return data


# ---------------------------------------------------------------- 主校验
def validate_site(site_dir):
    """返回 (Report, site, waypoints, ok)。site/waypoints 供后续任务复用。"""
    site_dir = Path(site_dir)
    rep = Report()

    site = load_yaml(site_dir / "site.yaml", rep, "site.yaml")
    wp = load_yaml(site_dir / "waypoints.yaml", rep, "waypoints.yaml")
    site = site or {}
    wp = wp or {}

    # ---- site.yaml：map_id ----
    map_id = site.get("map_id")
    rep.add(isinstance(map_id, str) and map_id.strip() != "",
            "map_id 存在且为非空字符串", "map_id=%r" % (map_id,),
            "map_id 缺失或不是非空字符串（实际 %r）" % (map_id,))
    rep.add(isinstance(map_id, str) and map_id == site_dir.name,
            "map_id 与所在目录名一致",
            "目录名=%s" % site_dir.name,
            "目录名 %r 与 map_id %r 不一致" % (site_dir.name, map_id))

    # ---- site.yaml：bounds ----
    bounds = site.get("bounds")
    bounds_ok = isinstance(bounds, dict)
    rep.add(bounds_ok, "bounds 存在且为映射，含 %s" % "/".join(BOUND_KEYS),
            "键=%s" % ",".join(k for k in BOUND_KEYS if isinstance(bounds, dict) and k in bounds),
            "bounds 缺失或不是映射，或缺少键（实际 %r）" % (bounds,))
    bounds = bounds if bounds_ok else {}
    nums_ok = all(is_finite_number(bounds.get(k)) for k in BOUND_KEYS)
    rep.add(nums_ok, "bounds 的四个值均为有限数值", "均为有限数值",
            "存在非数值或非有限值：%r" % ({k: bounds.get(k) for k in BOUND_KEYS},))
    if nums_ok:
        order_ok = bounds["xmin"] < bounds["xmax"] and bounds["ymin"] < bounds["ymax"]
        rep.add(order_ok, "边界顺序 xmin<xmax 且 ymin<ymax",
                "x:[%s, %s] y:[%s, %s]" % (bounds["xmin"], bounds["xmax"],
                                           bounds["ymin"], bounds["ymax"]),
                "顺序错误：xmin=%s xmax=%s ymin=%s ymax=%s"
                % (bounds["xmin"], bounds["xmax"], bounds["ymin"], bounds["ymax"]))
    else:
        rep.add(False, "边界顺序 xmin<xmax 且 ymin<ymax", "",
                "上一步 bounds 数值不合法，无法判断顺序")

    # ---- site.yaml：device ----
    device = site.get("device")
    dev_ok = isinstance(device, dict) and all(
        is_finite_number(device.get(k)) for k in ("x", "y"))
    rep.add(dev_ok, "device 存在且 x/y 为有限数值", "device=%r" % (device,),
            "device 缺失、不是映射，或 x/y 非有限数值（实际 %r）" % (device,))

    # ---- waypoints.yaml：frame ----
    frame = wp.get("frame")
    rep.add(frame == "map", "frame 字段存在且等于 'map'", "frame=map",
            "frame=%r，应为 'map'" % (frame,))

    # ---- waypoints.yaml：points 结构 ----
    points = wp.get("points")
    rep.add(isinstance(points, list) and len(points) == 1,
            "points 为只含一个点的列表", "len(points)=1",
            "points=%r，应为长度为 1 的列表" % (points,))
    pt = points[0] if isinstance(points, list) and points else None
    pt_is_map = isinstance(pt, dict)
    rep.add(pt_is_map, "points[0] 为映射", "type=dict",
            "points[0]=%r 不是映射" % (pt,))
    pt = pt if pt_is_map else {}

    missing = [k for k in POINT_KEYS if k not in pt]
    rep.add(not missing, "必填字段（name/x/y/yaw）齐全",
            "四个字段都在", "缺少必填字段：%s" % ", ".join(missing))

    name = pt.get("name")
    rep.add(isinstance(name, str) and name.strip() != "",
            "name 为非空字符串", "name=%r" % (name,),
            "name 缺失或为空（实际 %r）" % (name,))

    present = [k for k in ("x", "y", "yaw") if k in pt]
    bad_num = [k for k in present if not is_finite_number(pt[k])]
    if bad_num:
        rep.add(False, "x/y/yaw 均为有限数值", "",
                "存在非数值 / 非有限值：%s"
                % {k: pt[k] for k in bad_num})
    elif missing:
        rep.add(None, "x/y/yaw 均为有限数值",
                detail_skip="缺字段 %s；已检查到位字段 %s 均为有限数值"
                            % (", ".join(missing), ",".join(present) or "无"))
    else:
        rep.add(True, "x/y/yaw 均为有限数值",
                "x=%r y=%r yaw=%r" % (pt["x"], pt["y"], pt["yaw"]))

    # ---- 点位是否在停车区闭区间内（范围从配置读取） ----
    if nums_ok and all(is_finite_number(pt.get(k)) for k in ("x", "y")):
        inside = (bounds["xmin"] <= pt["x"] <= bounds["xmax"]
                  and bounds["ymin"] <= pt["y"] <= bounds["ymax"])
        rep.add(inside, "点位在停车区闭区间内",
                "(%s, %s) in x[%s,%s] and y[%s,%s]"
                % (pt["x"], pt["y"], bounds["xmin"], bounds["xmax"],
                   bounds["ymin"], bounds["ymax"]),
                "点位 (%s, %s) 越界：x 允许 [%s, %s]，y 允许 [%s, %s]"
                % (pt["x"], pt["y"], bounds["xmin"], bounds["xmax"],
                   bounds["ymin"], bounds["ymax"]))
    else:
        rep.add(False, "点位在停车区闭区间内", "",
                "bounds 或点位坐标不合法，无法判断是否越界")

    # ---- yaw 的规范化约定（自定，便于人工核对） ----
    if is_finite_number(pt.get("yaw")):
        yaw = float(pt["yaw"])
        rep.add(-180.0 < yaw <= 180.0, "yaw 已折算在 (-180, 180] 内（人工核对约定）",
                "yaw=%s" % yaw, "yaw=%s 超出 (-180, 180]，建议先折算再写入" % yaw)
    elif "yaw" not in pt:
        rep.add(None, "yaw 已折算在 (-180, 180] 内（人工核对约定）",
                detail_skip="缺字段 yaw，无法判断")
    else:
        rep.add(False, "yaw 已折算在 (-180, 180] 内（人工核对约定）", "",
                "yaw=%r 不是有限数值" % (pt.get("yaw"),))

    return rep, site, wp, rep.failed == 0


def main(argv=None):
    p = argparse.ArgumentParser(description="Week4 任务2：校验场地与点位配置")
    p.add_argument("site_dir", help="场地目录（例如 sites/park_a）")
    p.add_argument("--out", default=None, help="把逐项检查记录写入文本文件")
    a = p.parse_args(argv)

    rep, _site, _wp, ok = validate_site(a.site_dir)
    text = rep.text("校验目录：%s" % Path(a.site_dir))
    print(text)
    print("结论：%s" % ("全部通过，可供任务3 使用" if ok else "存在不合格项，需修正后重跑"))
    if a.out:
        Path(a.out).write_text(text + "\n", encoding="utf-8")
        print("逐项检查记录已写入：%s" % a.out)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
