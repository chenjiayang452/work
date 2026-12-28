#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 单变量复测：只改“速度最大间隔”一个阈值，比较前后结果。

理由：max_speed_gap_s=0.05 s 是实测 /odom 间隔（中位 10.5 ms、最大 14.1 ms）的约 5 倍；
把它收紧到 0.01 s（接近实测中位间隔），若阈值低于正常采样间隔，正常数据会被判成“断档”，
从而验证该阈值不能再小。其余全部阈值保持不变。
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mutation_tests import load_real_rows, replay   # noqa: E402
from w5lib import load_thresholds, load_yaml, write_csv, NS  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 单变量复测：max_speed_gap_s")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    th = load_thresholds(root)
    tgt = load_yaml(root / "config" / "field_target.yaml")
    real = load_real_rows(root, th, tgt)

    rows = []
    for label, gap in (("before", th["max_gap"]), ("after", 0.01)):
        th2 = dict(th)
        th2["max_gap"] = gap
        tr = replay(real, th2)
        n_conf = sum(1 for r in tr.log if r["reason"] == "confirmed_2s")
        rows.append({
            "stage": label, "max_speed_gap_s": gap,
            "confirmed": tr.confirmed,
            "confirm_t_s": round((tr.confirm_ns - real["dispatch"]) / NS, 4) if tr.confirm_ns else "",
            "confirm_count": n_conf,
            "records": len(tr.log),
        })
        outdir = root / "results" / "retest" / label
        outdir.mkdir(parents=True, exist_ok=True)
        write_csv(outdir / "per_record_log.csv", tr.log, list(tr.log[0].keys()) if tr.log else None)

    write_csv(root / "results" / "retest" / "comparison.csv", rows,
              ["stage", "max_speed_gap_s", "confirmed", "confirm_t_s", "confirm_count", "records"])
    print("单变量复测（只改 max_speed_gap_s）：")
    for r in rows:
        print("  %-6s gap=%.2f s -> confirmed=%s confirm_t=%s" %
              (r["stage"], r["max_speed_gap_s"], r["confirmed"], r["confirm_t_s"]))
    return 0 if rows[0]["confirmed"] and not rows[1]["confirmed"] else 1


if __name__ == "__main__":
    sys.exit(main())
