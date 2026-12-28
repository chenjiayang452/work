# Week5 · 判断到达与连续停稳

项目4 · 基于小车的定点巡检与拍照

本周为**离线处理**：不发送导航目标、不控制底盘、不导出照片。

## 目录结构

```
Week5/
├── README.md
├── doc/team_陈嘉洋_week5_draft.md          报告（含图表）
├── imgs/                                   报告用图（相对路径 ../imgs/xxx.png）
├── inputs/week4/                           Week4 三件套原件（site/waypoints/goal_preview）
├── config/
│   ├── field_target.yaml                   现场单点目标（p3_map / week5_stop_01）
│   ├── points_3.yaml                       三点配置（P1 原件 + P2/P3）
│   ├── dispatch_plan.yaml                  三次派发：点位 -> 新目标号
│   └── thresholds.yaml                     判定阈值与取值依据
├── scripts/
│   ├── bag_to_csv.py                       解 week5_stop.bag（纯标准库 LZ4 解码）
│   ├── w5lib.py                            公共库：Tracker 状态机/复合位姿/读写
│   ├── make_three_points.py                任务1：三点配置 + 课堂目标核对
│   ├── assoc_checks.py                     任务1：14 项目标关联与边界检查
│   ├── speed_stats.py                      任务2：静止/低速/移动时段与分布
│   ├── real_replay.py                      任务2/3：真实回放 -> 逐条日志 + 确认事件
│   ├── synthetic_abc.py                    任务3：A/B/C 切换 + 低速缓行对照
│   ├── mutation_tests.py                   任务3：9 个异常测试副本
│   ├── retest.py                           单变量复测（max_speed_gap 0.05 -> 0.01）
│   └── make_figures.py                     生成 imgs/ 下三张图
└── results/                                配置核对、提取 CSV、日志、汇总
```

## 原始录包

- 文件名：`week5_stop.bag`（417 MB，ROS1 bag v2.0，LZ4 压缩）
- 位置：**组内共享位置**（体积大，不放进仓库）
- 本地放置：放到 `Week5/data/week5_stop.bag`（`data/` 不提交）
- 使用时段：以录包内 `/amcl_pose` 首条为零点，约 0 – 93 s；四路数据共同区间 68.16 s
- 话题：`/odom` 7667 条、`/tf` 10479 条、`/tf_static` 3 条、`/amcl_pose` 30 条、
  `/ascamera_hp60c_ln_1/rgb/image0` 798 条

## 运行方法

依赖：Python 3、PyYAML、matplotlib、pandas。

```bash
sudo apt install -y python3-yaml python3-matplotlib python3-pandas

cd Week5
python3 scripts/bag_to_csv.py data/week5_stop.bag     # -> results/extract/*.csv
python3 scripts/make_three_points.py                   # 任务1 配置 + 核对
python3 scripts/assoc_checks.py                        # 任务1 14 项检查
python3 scripts/speed_stats.py                         # 任务2 阈值依据
python3 scripts/real_replay.py                         # 任务2 真实回放/确认
python3 scripts/synthetic_abc.py                       # 任务3 A/B/C + 缓行对照
python3 scripts/mutation_tests.py                      # 任务3 测试副本
python3 scripts/retest.py                              # 单变量复测
python3 scripts/make_figures.py                        # 绘图
```

（真实回放、合成、测试副本、复测依赖 `results/extract/*.csv`，先跑 `bag_to_csv.py`。）

## 关键结果

| 项目 | 值 |
| --- | --- |
| 现场目标 | `p3_map` / `week5_stop_01` / (−5.322054696, 12.450762265) / 89.353505° |
| 派发时刻 | 1797392857583182703 ns |
| 离线成功事件 | 1797392891506135282 ns（误差 0.3491 m，`offline_manual_basis`）|
| 计时起点 | 1797392896765564240 ns（t = 39.182382 s）|
| 确认时刻 | 1797392898771371397 ns（t = 41.188189 s，连续 2.0058 s）|
| 阈值 | 0.35 m / 0.02 m/s / 0.02 rad/s / 0.05 s / 0.5 s / 2.0 s |

## 说明

- 目标关联检查（任务1）14/14 通过；测试副本（任务3）9/9 通过；单变量复测复测前确认、复测后不确认。
- 录包是手动驾驶，**没有导航动作结果**；成功事件为离线标注 `offline_manual_basis`，并附依据字符串。
- `/amcl_pose` 在停车段有 24.784 s 断档，故位置复核用 `map→odom`∘`odom→base_link` 复合位姿
  （`map→odom` 10 Hz，位姿有效期 0.5 s）；`/amcl_pose` 仅作交叉核对。
- 实采缺少 ≥2 s 的连续低速缓行段（最长 0.756 s），该对照用合成事件完成并标注，实采部分标为待补采。
