#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week4 任务2/3：从合法配置生成三份“错误副本”，用于对比原文件与副本的校验结论。

生成：
    tests/error_missing_field/park_a/   删掉 waypoints 里的必填字段 yaw
    tests/error_out_of_bounds/park_a/   把点位 x 改成越界值（xmax + 5）
    tests/error_wrong_yaw/park_a/       位置合法、只把 yaw 加 25°（任务3 用）

用法（在 Week4/ 目录下）：
    python3 scripts/make_bad_copies.py
"""
import argparse
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def read(p):
    return Path(p).read_text(encoding="utf-8")


def write(p, text):
    Path(p).parent.mkdir(parents=True, exist_ok=True)
    Path(p).write_text(text, encoding="utf-8")


def main(argv=None):
    p = argparse.ArgumentParser(description="生成错误副本")
    p.add_argument("--site-dir", default=str(ROOT / "sites" / "park_a"))
    p.add_argument("--tests-dir", default=str(ROOT / "tests"))
    a = p.parse_args(argv)

    src = Path(a.site_dir)
    site_text = read(src / "site.yaml")
    wp_text = read(src / "waypoints.yaml")
    tests = Path(a.tests_dir)

    # 目录名保持 park_a：避免 map_id 与目录名不一致这个“无关错误”混进副本
    def out_dir(name):
        d = tests / name / "park_a"
        d.mkdir(parents=True, exist_ok=True)
        write(d / "site.yaml", site_text)          # 场地配置保持不变
        return d

    # ① 必填字段缺失：删掉 yaw 那一行
    d = out_dir("error_missing_field")
    new = re.sub(r"(?m)^[ \t]*yaw:[^\n]*\n", "", wp_text, count=1)
    if new == wp_text:
        sys.exit("未能定位 yaw 行，副本生成失败")
    write(d / "waypoints.yaml", new)
    print("已生成：%s" % (d / "waypoints.yaml"))

    # ② 坐标越界：把点位 x 改成 xmax + 5
    d = out_dir("error_out_of_bounds")
    b = re.search(r"(?m)^[ \t]*xmax:[ \t]*([-0-9.]+)", site_text)
    if not b:
        sys.exit("未能从 site.yaml 读出 xmax，副本生成失败")
    xmax = float(b.group(1))
    bad_x = xmax + 5.0
    new = re.sub(r"(?m)^([ \t]*x:)[ \t]*[^\n]+$",
                 lambda m: "%s %s" % (m.group(1), bad_x), wp_text, count=1)
    if new == wp_text:
        sys.exit("未能定位点位 x 行，副本生成失败")
    write(d / "waypoints.yaml", new)
    print("已生成：%s（x 改为 %s，超出 xmax=%s）" % (d / "waypoints.yaml", bad_x, xmax))

    # ③ 朝向错误：位置合法，yaw 加 25°
    d = out_dir("error_wrong_yaw")
    m = re.search(r"(?m)^([ \t]*yaw:)[ \t]*([-0-9.]+)", wp_text)
    if not m:
        sys.exit("未能定位 yaw 数值，副本生成失败")
    yaw = float(m.group(2)) + 25.0
    new = re.sub(r"(?m)^([ \t]*yaw:)[ \t]*[^\n]+$",
                 lambda mm: "%s %.4f" % (mm.group(1), yaw), wp_text, count=1)
    if new == wp_text:
        sys.exit("未能改写 yaw，副本生成失败")
    write(d / "waypoints.yaml", new)
    print("已生成：%s（yaw 改为 %.4f，位置不变）" % (d / "waypoints.yaml", yaw))

    return 0


if __name__ == "__main__":
    sys.exit(main())
