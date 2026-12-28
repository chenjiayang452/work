#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 绘图：真实回放时间轴、确认时刻放大、合成 A/B/C 状态时间轴。

用法（在 Week5/ 目录下）：
    python3 scripts/make_figures.py
"""
import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt          # noqa: E402
import pandas as pd                      # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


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


def main(argv=None):
    ap = argparse.ArgumentParser(description="Week5 绘图")
    ap.add_argument("--root", default=str(ROOT))
    a = ap.parse_args(argv)
    root = Path(a.root)
    imgs = root / "imgs"
    imgs.mkdir(parents=True, exist_ok=True)

    log = pd.read_csv(root / "results" / "task2_real" / "per_record_log.csv")
    log = log.dropna(subset=["t_rel_s"])
    log["t_rel_s"] = log["t_rel_s"].astype(float)
    log["v_lin_mps"] = pd.to_numeric(log["v_lin_mps"], errors="coerce")
    log["w_ang_rps"] = pd.to_numeric(log["w_ang_rps"], errors="coerce")
    log["pos_err_m"] = pd.to_numeric(log["pos_err_m"], errors="coerce")
    import json
    summ = json.loads((root / "results" / "task2_real" / "summary.json").read_text(encoding="utf-8"))
    dispatch = int(summ["dispatch_ns"])
    tsucc = (int(summ["success_ns"]) - dispatch) / 1e9
    tstart = (int(summ["timer_start_ns"]) - dispatch) / 1e9
    tconf = (int(summ["confirm_ns"]) - dispatch) / 1e9

    # ---- 图1：全时段速度与位置误差 ----
    fig, ax = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    ax[0].plot(log.t_rel_s, log.v_lin_mps, lw=0.8, color="#1864ab", label=L("线速度 hypot(vx,vy)", "linear speed"))
    ax[0].plot(log.t_rel_s, log.w_ang_rps, lw=0.8, color="#c92a2a", label=L("角速度 |wz|", "|wz|"))
    ax[0].axhline(0.02, ls="--", color="#2b8a3e", lw=1, label=L("阈值 0.02", "threshold 0.02"))
    ax[0].set_ylabel(L("速度 m/s, rad/s", "speed"))
    ax[0].legend(loc="upper right", fontsize=8)
    ax[0].set_title(L("week5_stop.bag 实测回放：速度与位置误差（离线成功事件 %.3f s，确认 %.3f s）" % (tsucc, tconf),
                      "week5_stop.bag replay: speed and position error (success %.3f s, confirm %.3f s)" % (tsucc, tconf)))
    ax[1].plot(log.t_rel_s, log.pos_err_m, lw=0.8, color="#d9480f")
    ax[1].axhline(0.35, ls="--", color="#2b8a3e", lw=1, label=L("0.35 m 上限", "0.35 m limit"))
    ax[1].set_ylabel(L("位置误差 m", "position error / m"))
    ax[1].set_xlabel(L("时间（相对派发时刻）/ s", "time since dispatch / s"))
    ax[1].legend(loc="upper right", fontsize=8)
    for axis in ax:
        axis.axvline(tsucc, color="#555555", ls=":", lw=1.2)
        axis.axvline(tstart, color="#1864ab", ls=":", lw=1.2)
        axis.axvline(tconf, color="#2b8a3e", lw=1.6, alpha=0.7)
    ax[0].text(tsucc, ax[0].get_ylim()[1] * 0.9, L("成功" , "success"), fontsize=8, color="#555555")
    ax[0].text(tstart, ax[0].get_ylim()[1] * 0.8, L("计时起点", "timer start"), fontsize=8, color="#1864ab")
    ax[0].text(tconf, ax[0].get_ylim()[1] * 0.7, L("确认", "confirm"), fontsize=8, color="#2b8a3e")
    fig.tight_layout()
    fig.savefig(imgs / "01-real-timeline.png", dpi=150)
    plt.close(fig)

    # ---- 图2：确认时刻附近放大 ----
    zoom = log[(log.t_rel_s >= tstart - 5) & (log.t_rel_s <= tconf + 3)]
    fig, ax = plt.subplots(figsize=(12, 5))
    ax.plot(zoom.t_rel_s, zoom.v_lin_mps, lw=1.0, color="#1864ab", label=L("线速度", "linear speed"))
    ax.plot(zoom.t_rel_s, zoom.w_ang_rps, lw=1.0, color="#c92a2a", label=L("|wz|", "|wz|"))
    ax.axhline(0.02, ls="--", color="#2b8a3e", lw=1)
    ax.axvline(tstart, color="#1864ab", ls=":", lw=1.2)
    ax.axvline(tconf, color="#2b8a3e", lw=1.8, alpha=0.7)
    ax.set_xlabel(L("时间（相对派发时刻）/ s", "time since dispatch / s"))
    ax.set_ylabel(L("速度 m/s, rad/s", "speed"))
    ax.set_title(L("确认时刻放大：计时起点 %.3f s → 确认 %.3f s（累计 2.006 s）" % (tstart, tconf),
                   "zoom: timer start %.3f s -> confirm %.3f s (%.3f s held)" % (tstart, tconf, tconf - tstart)))
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(imgs / "02-confirm-zoom.png", dpi=150)
    plt.close(fig)

    # ---- 图3：合成 A/B/C 状态时间轴 ----
    abc = pd.read_csv(root / "results" / "task3_synthetic" / "abc_log.csv")
    abc["t_rel_s"] = pd.to_numeric(abc["t_rel_s"], errors="coerce")
    abc = abc.dropna(subset=["t_rel_s"]).sort_values("t_rel_s")
    state_map = {"IDLE": 0, "ARMED": 1, "TIMING": 2, "CONFIRMED": 3}
    y = [state_map.get(s, 0) for s in abc["state"]]
    fig, ax = plt.subplots(figsize=(11, 3.6))
    ax.step(abc.t_rel_s, y, where="post", color="#1864ab")
    ax.set_yticks([0, 1, 2, 3])
    ax.set_yticklabels(["IDLE", "ARMED", "TIMING", "CONFIRMED"])
    ax.set_xlabel(L("时间（合成）/ s", "time / s"))
    ax.set_title(L("合成 A/B/C 点位切换：状态时间轴（确认只出现一次）",
                   "synthetic A/B/C switching: state timeline (one confirmation only)"))
    ax.grid(True, ls=":", alpha=0.6)
    fig.tight_layout()
    fig.savefig(imgs / "03-abc-state.png", dpi=150)
    plt.close(fig)
    print("figures written to", imgs)
    return 0


if __name__ == "__main__":
    sys.exit(main())
