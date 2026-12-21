# Week4 · 巡检点位与导航目标预览

项目4 · 基于小车的定点巡检与拍照

## 目录结构

```
Week4/
├── doc/                             报告（team_陈嘉洋_week4_draft.md）
├── imgs/                            报告用图（相对路径 ../imgs/xxx.png）
├── sites/park_a/
│   ├── site.yaml                    场地：map_id / bounds / device
│   └── waypoints.yaml               点位：frame / points(name,x,y,yaw)
├── scripts/
│   ├── make_config.py               任务1：算朝向 + 写两份 YAML
│   ├── check_config.py              任务2：20 项逐项校验（PASS/FAIL/SKIP）
│   ├── make_bad_copies.py           生成三份错误副本
│   ├── export_goal.py               任务3：导出 goal_preview.json + 读回复核
│   └── draw_map.py                  生成 imgs/ 下两张图
├── tests/
│   ├── error_missing_field/park_a   ① 缺必填字段 yaw
│   ├── error_out_of_bounds/park_a   ② 点位 x 越界（9.0 > xmax）
│   └── error_wrong_yaw/park_a       ③ 位置合法、朝向错（+25°）
└── results/
    ├── goal_preview.json            正确目标（下周使用）
    ├── goal_preview_wrong_yaw.json  错误朝向副本的导出
    └── check_record_*.txt           4 份逐项检查记录
```

## 运行方法

依赖：Python 3、PyYAML、matplotlib。

```bash
sudo apt install -y python3-yaml python3-matplotlib   # 已有 ROS 的话 PyYAML 通常已装

cd Week4

python3 scripts/make_config.py                       # 任务1：写 sites/park_a/*.yaml
python3 scripts/check_config.py sites/park_a         # 任务2：合法原件，应 20/20 通过
python3 scripts/make_bad_copies.py                   # 生成三份错误副本
python3 scripts/check_config.py tests/error_missing_field/park_a
python3 scripts/check_config.py tests/error_out_of_bounds/park_a
python3 scripts/export_goal.py sites/park_a --out results/goal_preview.json
python3 scripts/export_goal.py tests/error_wrong_yaw/park_a \
        --out results/goal_preview_wrong_yaw.json     # 退出码 2：朝向偏差 25°
python3 scripts/draw_map.py                          # 重新生成两张图
```

退出码约定：

| 脚本 | 0 | 1 | 2 |
| --- | --- | --- | --- |
| `check_config.py` | 全部通过 | 有不合格项 | — |
| `export_goal.py` | 校验通过且朝向在容差内 | 校验未通过，拒绝导出 | 校验通过但朝向偏差超容差 |
| `make_config.py` | 正常写出 | 选点不合要求（Δx/Δy 为 0 或绝对值相等） | — |

## 本方案的关键数值

| 项目 | 值 |
| --- | --- |
| map_id | park_a |
| 停车区 | x∈[0, 4.0]，y∈[0, 3.0] |
| 停车点 | (1.0, 1.0) |
| 设备 | (6.0, 5.0) |
| Δx, Δy | 5.0, 4.0 |
| yaw = atan2(Δy, Δx) | 38.659808254° → 记录 38.6598 |
| 四元数 (x,y,z,w) | (0, 0, 0.3310069, 0.9436283) |

## 说明

- `yaw` 以**度**记录，`goal_preview.json` 里的四元数是纯偏航 `(0,0,sin(θ/2),cos(θ/2))`。
- 校验范围一律**从 site.yaml 读**，不写死，换场地只需换目录（目录名 = map_id）。
- 错误副本都放在名为 `park_a` 的子目录下，避免"目录名与 map_id 不一致"这个无关错误混进结论。
- 连 `yaw` 缺失时，依赖它的检查项记 SKIP 而不是 FAIL，保证"一个根因只报一个未通过项"。
