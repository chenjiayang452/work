#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5 公共库：配置读取、位姿复合、目标关联与“连续停稳”判定。

状态机（对应任务书三项要求）：
  IDLE --dispatch--> ARMED --result(status=3) + 位置/速度连续满足 2 s --> CONFIRMED
  任何一条不满足（超速 / 超差 / 位姿过期或缺失 / 采样断档 / 重复或乱序时间戳）
  都会把计时起点清空，必须重新连续积满 2 秒；确认后不再产生第二次确认。
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

NS = 1_000_000_000


# ----------------------------------------------------------------- 基础数学
def wrap_deg(deg):
    """角度折算到 (-180, 180]。"""
    d = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def yaw_of_quat(qz, qw):
    """纯偏航四元数 -> 偏航角（弧度），θ = 2·atan2(z, w)。"""
    return 2.0 * math.atan2(qz, qw)


def compose_2d(t1, t2):
    """平面位姿复合 (x, y, yaw) ∘ (x, y, yaw)。"""
    x1, y1, a1 = t1
    x2, y2, a2 = t2
    c, s = math.cos(a1), math.sin(a1)
    return (x1 + c * x2 - s * y2, y1 + s * x2 + c * y2, a1 + a2)


# ----------------------------------------------------------------- 配置读取
def load_yaml(path):
    if yaml is None:
        raise RuntimeError("缺少 PyYAML：请先 sudo apt install -y python3-yaml")
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh.read())


def load_thresholds(root):
    t = load_yaml(Path(root) / "config" / "thresholds.yaml")
    return {
        "dist_max": float(t["distance_max_m"]),
        "v_max": float(t["speed_linear_max_mps"]),
        "w_max": float(t["speed_angular_max_rps"]),
        "max_gap": float(t["max_speed_gap_s"]),
        "pose_max_age": float(t["pose_max_age_s"]),
        "min_hold": float(t["min_hold_s"]),
    }


# ----------------------------------------------------------------- 数据表
LOG_FIELDS = [
    "seq", "stamp_ns", "t_rel_s", "run_id", "goal_id", "map_id", "source",
    "pose_stamp_ns", "pose_age_s", "pos_err_m", "v_lin_mps", "w_ang_rps",
    "state", "reason", "timer_start_ns", "elapsed_s", "confirm_ns",
]


def write_csv(path, rows, fields=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = fields or (list(rows[0].keys()) if rows else [])
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


# ----------------------------------------------------------------- 状态机
class Tracker(object):
    """一次运行 / 一个目标 的连续停稳判定器（任务 1~3 共用）。

    每次派发（on_dispatch）都会清空：成功标志、计时起点、确认锁。
    """

    def __init__(self, dist_max=0.35, v_max=0.02, w_max=0.02,
                 max_gap=0.05, pose_max_age=0.5, min_hold=2.0, source="offline"):
        self.dist_max = dist_max
        self.v_max = v_max
        self.w_max = w_max
        self.max_gap = max_gap
        self.pose_max_age = pose_max_age
        self.min_hold = min_hold
        self.source = source
        # 当前派发
        self.run_id = None
        self.goal_id = None
        self.map_id = None
        self.point = None
        self.dispatch_ns = None
        # 状态
        self.success = False
        self.success_ns = None
        self.timer_start_ns = None
        self.last_stamp_ns = None
        self.confirmed = False
        self.confirm_ns = None
        # 输出
        self.log = []
        self.result_events = []
        self.confirm_event = None
        self.seq = 0

    # ---- 事件：派发 ----
    def on_dispatch(self, run_id, goal_id, map_id, point, stamp_ns, source=None):
        self.run_id = run_id
        self.goal_id = goal_id
        self.map_id = map_id
        self.point = dict(point)
        self.dispatch_ns = int(stamp_ns)
        self.source = source or self.source
        # 切换点位：成功标志、计时起点、触发锁全部清空
        self.success = False
        self.success_ns = None
        self.timer_start_ns = None
        self.confirmed = False
        self.confirm_ns = None
        self.last_stamp_ns = None
        self.seq += 1
        self.result_events.append({
            "seq": self.seq, "stamp_ns": int(stamp_ns), "kind": "dispatch",
            "run_id": run_id, "goal_id": goal_id, "map_id": map_id,
            "point": point.get("name"), "status": "", "source": self.source,
            "verdict": "ACCEPT", "reason": "new_dispatch_clears_state",
        })

    # ---- 事件：导航结果（status=3 才是成功） ----
    def on_result(self, run_id, goal_id, map_id, status, stamp_ns, source=None):
        if self.run_id is None:
            verdict, reason = "REJECT", "no_current_goal"
        elif run_id != self.run_id:
            verdict, reason = "REJECT", "old_run"
        elif goal_id != self.goal_id:
            verdict, reason = "REJECT", "other_goal"
        elif map_id != self.map_id:
            verdict, reason = "REJECT", "map_mismatch"
        elif status != 3:
            verdict, reason = "REJECT", "not_success"
        else:
            verdict, reason = "ACCEPT", "success_status_3"
            self.success = True
            self.success_ns = int(stamp_ns)
            self.timer_start_ns = None
        self.seq += 1
        self.result_events.append({
            "seq": self.seq, "stamp_ns": int(stamp_ns), "kind": "goal_result",
            "run_id": run_id, "goal_id": goal_id, "map_id": map_id,
            "point": "", "status": status, "source": source or self.source,
            "verdict": verdict, "reason": reason,
        })
        return verdict == "ACCEPT"

    # ---- 事件：速度采样（带同刻定位位姿与误差） ----
    def on_speed(self, stamp_ns, v_lin, w_ang, pos_err_m,
                 pose_stamp_ns=None, t_rel_s=None, source=None):
        """处理一条有效的速度采样，返回该条的判定记录。

        pos_err_m 为“当前位姿到目标点的平面距离”（由调用方用同刻定位算出）；
        位姿过期/缺失时传 None，并给出对应 reason（pos_err_m=None 且
        pose_age_s 超限 => stale；pose_stamp_ns=None => missing）。
        """
        stamp_ns = int(stamp_ns)
        rec = {
            "seq": self.seq, "stamp_ns": stamp_ns,
            "t_rel_s": "" if t_rel_s is None else round(t_rel_s, 6),
            "run_id": self.run_id or "", "goal_id": self.goal_id or "",
            "map_id": self.map_id or "", "source": source or self.source,
            "pose_stamp_ns": "" if pose_stamp_ns is None else int(pose_stamp_ns),
            "pose_age_s": "", "pos_err_m": "", "v_lin_mps": "",
            "w_ang_rps": "", "state": "", "reason": "",
            "timer_start_ns": "", "elapsed_s": "", "confirm_ns": "",
        }
        # 1) 没有派发
        if self.run_id is None:
            rec["state"], rec["reason"] = "IDLE", "no_current_goal"
            self.log.append(rec); self.seq += 1
            return rec
        # 2) 已确认：锁住，不再产生第二次确认
        if self.confirmed:
            rec["state"], rec["reason"] = "CONFIRMED", "already_confirmed"
            rec["pos_err_m"] = "" if pos_err_m is None else round(pos_err_m, 4)
            rec["confirm_ns"] = self.confirm_ns
            self.log.append(rec); self.seq += 1
            return rec
        # 3) 还没有成功结果
        if not self.success:
            rec["state"], rec["reason"] = "ARMED", "not_success"
            self.log.append(rec); self.seq += 1
            return rec
        # 4) 时间戳重复 / 乱序
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            rec["state"] = "ARMED"
            rec["reason"] = "duplicate_stamp" if stamp_ns == self.last_stamp_ns else "out_of_order"
            rec["pos_err_m"] = "" if pos_err_m is None else round(pos_err_m, 4)
            self.timer_start_ns = None       # 不延续旧计时
            self.log.append(rec); self.seq += 1
            return rec
        # 5) 采样断档
        gap = None if self.last_stamp_ns is None else (stamp_ns - self.last_stamp_ns) / NS
        self.last_stamp_ns = stamp_ns
        if gap is not None and gap > self.max_gap:
            self.timer_start_ns = None
            rec.update(state="ARMED", reason="speed_gap", v_lin_mps=round(v_lin, 4),
                       w_ang_rps=round(w_ang, 4), pos_err_m="" if pos_err_m is None else round(pos_err_m, 4))
            self.log.append(rec); self.seq += 1
            return rec
        # 6) 位姿有效性
        if pos_err_m is None:
            self.timer_start_ns = None
            rec.update(state="ARMED", reason="pose_missing", v_lin_mps=round(v_lin, 4),
                       w_ang_rps=round(w_ang, 4))
            self.log.append(rec); self.seq += 1
            return rec
        if pose_stamp_ns is not None:
            if pose_stamp_ns > stamp_ns:            # 未来位姿
                self.timer_start_ns = None
                rec.update(state="ARMED", reason="pose_future")
                self.log.append(rec); self.seq += 1
                return rec
            age = (stamp_ns - pose_stamp_ns) / NS
            rec["pose_age_s"] = round(age, 4)
            if age > self.pose_max_age:
                self.timer_start_ns = None
                rec.update(state="ARMED", reason="pose_stale")
                self.log.append(rec); self.seq += 1
                return rec
        # 7) 位置超差
        if pos_err_m > self.dist_max + 1e-9:
            self.timer_start_ns = None
            rec.update(state="ARMED", reason="position_over",
                       pos_err_m=round(pos_err_m, 4), v_lin_mps=round(v_lin, 4),
                       w_ang_rps=round(w_ang, 4))
            self.log.append(rec); self.seq += 1
            return rec
        # 8) 速度超限
        if v_lin > self.v_max or w_ang > self.w_max:
            self.timer_start_ns = None
            rec.update(state="ARMED", reason="speed_over",
                       pos_err_m=round(pos_err_m, 4), v_lin_mps=round(v_lin, 4),
                       w_ang_rps=round(w_ang, 4))
            self.log.append(rec); self.seq += 1
            return rec
        # 9) 全部满足：开始 / 继续累计
        if self.timer_start_ns is None:
            self.timer_start_ns = stamp_ns
        elapsed = (stamp_ns - self.timer_start_ns) / NS
        rec.update(pos_err_m=round(pos_err_m, 4), v_lin_mps=round(v_lin, 4),
                   w_ang_rps=round(w_ang, 4),
                   timer_start_ns=self.timer_start_ns, elapsed_s=round(elapsed, 4))
        if elapsed >= self.min_hold:
            self.confirmed = True
            self.confirm_ns = stamp_ns
            rec.update(state="CONFIRMED", reason="confirmed_2s", confirm_ns=stamp_ns)
            self.confirm_event = dict(rec)
        else:
            rec.update(state="TIMING", reason="accumulating")
        self.log.append(rec)
        self.seq += 1
        return rec

    def summary(self):
        return {
            "run_id": self.run_id, "goal_id": self.goal_id, "map_id": self.map_id,
            "dispatch_ns": self.dispatch_ns, "success_ns": self.success_ns,
            "timer_start_ns": self.timer_start_ns,
            "confirm_ns": self.confirm_ns, "confirmed": self.confirmed,
            "source": self.source,
        }


# ----------------------------------------------------------------- 读取 CSV
def read_csv_rows(path):
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))
