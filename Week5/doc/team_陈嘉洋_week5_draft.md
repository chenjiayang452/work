# 第5周实习报告

| 项目 | 内容 |
| --- | --- |
| 姓名 | 陈嘉洋 |
| 组号 | 组4 |
| 学号 | 2025020019 |
| 周次 | 第5周 |
| 提交日期 | 2026-12-28 |
| 项目 | 项目4 · 基于小车的定点巡检与拍照 |
| 本周性质 | 离线处理：不发导航目标、不控制底盘、不导出照片 |
| 输入 | ① 本人 Week4 的 `site.yaml` / `waypoints.yaml` / `goal_preview.json`；② 随附录包的 `week5_stop.bag`（现场单点，手动驾驶）|
| 环境 | Ubuntu 20.04、Python 3.8（PyYAML、matplotlib、pandas） |
| 代码仓库 | https://github.com/chenjiayang452/work（`Week5/` 目录） |

---

## 1. 本周任务

本周要回答一个很具体的问题：**同一目标什么时候才算“真的停下”，而且只能确认一次**。

- **任务1｜三点配置与目标关联**：读取 Week4 的三个文件核对课堂目标；在副本中增加两个有效点，校验点名唯一、坐标、朝向与顺序；每次派发使用新目标号；切换点位清空旧成功标志、计时起点和触发锁；用合成事件验证 A 的迟到结果、B 未满两秒、C 正常停稳；构造带时刻的离线检查覆盖旧运行、其他目标、未成功与位置边界。
- **任务2｜用实测速度连续计时**：从 `week5_stop.bag` 的实测数据统计静止与低速段的 `hypot(vx, vy)` 和 `|wz|`，给出阈值依据；核对定位、`/odom`、原图的采集戳范围、坐标系与共同区间；从每条有效速度出发复核位置，两项速度同时达标且**连续至少 2 秒**才确认；超速、超差、过期、重复或乱序时间戳、过大间隔都不能延续旧计时。
- **任务3｜自建事件验证判定**：提交运行号、目标号、派发时刻、计时起点、确认时刻与拒绝原因；单独标出合成切换测试；增加持续低速缓行与真正停稳的对照；保留原始回放，另做测试副本逐项验证正常到达、位置超差、速度中断、采样断档、两条相隔很久的低速记录、重复/倒序时间戳、旧目标成功、确认后继续来消息。

本周全部为离线处理，没有发导航目标、没有控制底盘、没有导出照片。

---

## 2. 实现过程

### 2.1 输入与录包解包

**（1）Week4 课堂目标三件套**

读入 `inputs/week4/` 下的 `site.yaml`、`waypoints.yaml`、`goal_preview.json`，逐项核对：

| 检查项 | 结果 |
| --- | --- |
| 场地标识 `map_id` | `park_a`，与所在目录名一致 |
| 目标名称 | `P1`（waypoints 与 goal 两份一致） |
| 参考系 | `map`（waypoints.frame 与 goal.frame_id 一致） |
| 坐标 | (1.0, 1.0)；goal.position 与 waypoints 相同，z = 0 |
| 朝向 | `yaw = 38.6598°`；四元数反算 38.6598°，与 `atan2(设备−停车点)` 一致 |

**（2）现场单点目标（来自任务书）**

`config/field_target.yaml`：`run_id=W5R-001`、`goal_id=week5_stop_01`、`map_id=p3_map`、`frame_id=map`、
`x = −5.322054696 m`、`y = 12.450762265 m`、`yaw = 89.353505°`。

**（3）`week5_stop.bag` 的解包**

录包是 ROS1 bag v2.0，chunk 用 **LZ4 帧压缩**，本机没有 ROS/rosbag，因此 `scripts/bag_to_csv.py` 用**纯标准库**实现了 LZ4 块解码 + bag 记录解析，解出 4 张 CSV：

| 话题 | 类型 | 条数 | 坐标系 / 单位 | 相对派发时刻的时间范围 | 最大间隔 |
| --- | --- | --- | --- | --- | --- |
| `/odom` | `nav_msgs/Odometry` | 7667 | `odom → base_link`；m/s、rad/s | −0.912 … 79.575 s | 14.1 ms |
| `/tf`（map→odom） | `tf2_msgs/TFMessage` | 806 | `map → odom`；m、rad | 0.000 … 80.451 s | 0.101 s |
| `/amcl_pose` | `PoseWithCovarianceStamped` | 30 | `map`；m | −13.192 … 68.159 s | **24.784 s** |
| 相机 `/ascamera_hp60c_ln_1/rgb/image0` | `sensor_msgs/Image` | 798 | `color0`；640×480 bgr8 | −0.829 … 79.525 s | 0.125 s |

四路数据的**共同区间是 [0, 68.159] s**（派发时刻定义为四路数据都开始的时刻）。另有两路只作核对：
`/tf` 共 10479 条、`/tf_static` 3 条。

> ⚠️ 注意 `/amcl_pose` 的最大间隔是 24.784 s——它只在 AMCL 更新时发布，车停着不动就不更新。
> 这一点直接决定了“定位来源”的选择，见 2.4。

**（4）事件字段表**（`results/task1/event_fields.csv`）

| 字段 | 含义 | 示例 |
| --- | --- | --- |
| `seq` | 事件序号（同一用例内递增） | 3925 |
| `stamp_ns` | 事件时间，纳秒（ROS 消息头或派发时刻） | 1797392898771371397 |
| `kind` | 事件类型：`dispatch` / `goal_result` / `speed` | speed |
| `run_id` | 一次运行编号，运行内不变 | W5R-001 |
| `goal_id` | 一次派发的目标号，每次派发新开 | week5_stop_01 |
| `map_id` | 地图标识（同地图才能比较位置） | p3_map |
| `point` | 点位名称（与 goal_id 不同层次） | P1 |
| `status` | 导航结果状态，3 = SUCCEEDED | 3 |
| `source` | 事件来源 | `offline_manual_basis` / `synthetic_offline` / `offline_manual_replay` |
| `verdict` | 事件是否被接受 | ACCEPT / REJECT |
| `reason` | 接受或拒绝的具体理由 | old_run、other_goal、position_over… |

---

### 2.2 任务1：三点配置与目标关联

**（1）三点配置**（`config/points_3.yaml`）

保留了 Week4 的 `P1` 原件，在副本中新增 `P2`、`P3` 两个有效点：

| 点名 | x / m | y / m | yaw / ° | 说明 |
| --- | --- | --- | --- | --- |
| P1 | 1.0 | 1.0 | 38.6598 | Week4 原件，保留 |
| P2 | 3.0 | 1.0 | 53.1301 | 新增；yaw = atan2(5−1, 6−3) = atan2(4, 3) |
| P3 | 2.0 | 2.5 | 32.0054 | 新增；yaw = atan2(5−2.5, 6−2) = atan2(2.5, 4) |

校验（`results/task1/validate_table.csv`，全部 PASS）：点名唯一且非空；三点都在停车区闭区间
x∈[0,4]、y∈[0,3] 内；朝向均等于 `atan2(设备−停车点)`；列表按点名升序；点位互不相同。
三点均沿用 Week4 场地 `park_a` 的停车区与设备坐标，因此“朝向 = 停车点→设备”这条关系对三个点都成立。

**（2）派发与目标号**（`config/dispatch_plan.yaml`）

区分两个层次：**点位名称**（P1/P2/P3，描述“停哪儿”）与**一次派发的目标号**
（W5G-101/W5G-102/W5G-103，描述“这一次派发”）。同一次运行 `W5R-001` 内切换点位时，每次派发新开一个目标号。
`Tracker.on_dispatch()` 在每次派发时清空：成功标志、成功时间、计时起点、确认锁。

**（3）目标关联规则**（状态机的核心逻辑，`scripts/w5lib.py` 的 `on_result`）

| 条件 | 判决 | reason |
| --- | --- | --- |
| 运行号 ≠ 当前运行 | REJECT | `old_run` |
| 目标号 ≠ 当前目标号 | REJECT | `other_goal` |
| 地图 ≠ 当前地图 | REJECT | `map_mismatch` |
| `status ≠ 3` | REJECT | `not_success` |
| 当前运行、当前目标、同地图且 `status=3` | ACCEPT，置成功标志 | `success_status_3` |

位置检查（`on_speed` 内）：只有在成功标志成立后，才用**同一地图、同一参考系、时间不晚于当前、
足够新**的定位计算平面距离；误差 `≤ 0.35 m` 才允许进入速度检查。定位来自
`map→odom`（定位，10 Hz）∘ `odom→base_link`（里程计，约 95 Hz）的复合位姿，其新鲜度用
`map→odom` 的时间戳：超过 `0.5 s` 记为过期；缺定位、未来位姿分别给出 `pose_missing`、`pose_future`。

**（4）带时刻的离线检查**（`scripts/assoc_checks.py`，14 项全部 PASS，`results/task1/assoc_checks.csv`）

| 用例 | 期望 | 实测结论 |
| --- | --- | --- |
| C1 旧运行的结果 | REJECT `old_run` | PASS |
| C2 其他目标的结果 | REJECT `other_goal` | PASS |
| C3 status=2（未成功） | REJECT `not_success` | PASS |
| C4 地图不符 | REJECT `map_mismatch` | PASS |
| C5 正确成功（status=3） | ACCEPT | PASS |
| C6 位置误差**恰好 0.35 m** | 接受，进入计时 `TIMING` | PASS |
| C7 位置误差 **0.3501 m** | REJECT `position_over` | PASS |
| C8 缺定位 | REJECT `pose_missing` | PASS |
| C9 位姿过期（−1.0 s） | REJECT `pose_stale` | PASS |
| C10 未来位姿（+1.0 s） | REJECT `pose_future` | PASS |
| C11 重复时间戳 | REJECT `duplicate_stamp`，计时清零 | PASS |
| C12 乱序时间戳（早 10 ms） | REJECT `out_of_order`，计时清零 | PASS |
| C13 采样断档（0.2 s） | REJECT `speed_gap`，计时清零 | PASS |
| C14 上一轮成功不串入本轮 | 旧 goal 的 status=3 被拒；新 goal 速度记录仍是 `ARMED:not_success` | PASS |

**边界说明**：位置误差用 `math.hypot` 计算，`(1.35, 1.0)` 到 `(1.0, 1.0)` 的 double 结果为
0.35000000000000009，比 0.35 多 1 个 ulp；判定时允许 `1e-9` 的数值容差，因此“恰好 0.35 m”算通过，
而 0.3501 m 会被拒。这一对用例就是任务书要求的“检查恰好 0.35 米与略超界的差别”。

**离线标记的来源**：本录包为手动驾驶，没有 `actionlib_msgs/GoalStatus` 的真实结果。因此
`source=offline_manual_basis` 的事件是**离线标注**，不能写成车辆导航已成功；其依据见 2.4。

---

### 2.3 任务2：实测速度与连续计时

**（1）时段与阈值依据**（`scripts/speed_stats.py` → `results/task2_real/segments.csv`、`low_speed_segments.csv`）

先按“`v ≤ 0.02 m/s` 且 `|wz| ≤ 0.02 rad/s`”分出静止/移动段，再找出其中的低速段。实测结果：

| 类别 | 段数 | 时长 | v 均值 (m/s) | v 最大 (m/s) | \|wz\| 最大 (rad/s) |
| --- | --- | --- | --- | --- | --- |
| 静止（三段长停） | 3 | 7.2 / 19.9 / 10.3 s | ≈0.000 | 0.009 | 0.0099 |
| 低速行驶（0.02 < v < 0.10） | 7 | 0.21 … **0.756 s** | 0.055 … 0.096 | 0.099 | 0.17 |
| 正常行驶 | 2 | 30.8 / 10.1 s | 0.184 / 0.189 | 0.25 | 0.38 |

**阈值取值与误判风险**：

- **线速度上限 0.02 m/s**：静止段最大噪声 0.009 m/s，取约 2 倍；低速段均值 0.055–0.096 m/s，
  阈值放在两者之间可以把“噪声”和“缓行”分开。**风险**：若阈值取到 0.05 以上，低速段会被误判为静止。
- **角速度上限 0.02 rad/s**：静止段最大 0.0099 rad/s，同为约 2 倍；原地转向时 v≈0 但 `|wz|` 可达 0.19 rad/s，
  所以两项必须同时达标。
- **速度最大间隔 0.05 s**：`/odom` 实测间隔中位数 10.49 ms、最大 14.09 ms，故取约 5 倍；超过即按断档处理。
- **位姿有效期 0.5 s**：`map→odom` 实测最大间隔 0.101 s（10 Hz），取 5 个周期；超龄即判过期。
- **连续时长 2.0 s**：任务书要求。

**（2）定位来源的选择**

`/amcl_pose` 只有 30 条，且在停车段有 **24.784 s 的断档**；如果只用它做位置复核，
停稳期间定位会“过期”，永远无法确认。因此位置复核改用持续发布的 `map→odom`（806 条，0.101 s 最大间隔）
与 `/odom` 复合得到的 `map→base_link` 位姿；`/amcl_pose` 仅用于交叉核对（与复合位姿差 ≤ 0.06 m）。
这一点也对应任务书“明确处理缺定位、过期、乱序和未来记录”的要求。

**（3）状态判定函数**

`Tracker.on_speed()` 每收到一条有效速度记录，按下面的顺序判断（`scripts/w5lib.py`）：

```
1 没有当前目标            -> no_current_goal，忽略
2 已经确认                -> already_confirmed，不再确认
3 还没有 status=3         -> not_success
4 时间戳重复/乱序         -> duplicate_stamp / out_of_order，计时清零
5 距上一条超过 max_gap    -> speed_gap，计时清零
6 定位缺失/未来/过期      -> pose_missing / pose_future / pose_stale，计时清零
7 位置误差 > 0.35 m       -> position_over，计时清零
8 v>0.02 或 |wz|>0.02     -> speed_over，计时清零
9 全部满足                -> 第一条规定计时起点；后续按消息时间差累计；≥2 s 即确认
```

**（4）真实数据回放**（`scripts/real_replay.py` → `results/task2_real/`）

派发时刻取四路数据的共同区间起点（`dispatch_ns = 1797392857583182703`）；
录包为手动驾驶，因此按“复合位姿到目标的平面误差首次 ≤ 0.35 m”**离线标注成功事件**，
`source = offline_manual_basis`，并保留依据字符串。

| 事件 | 时刻（相对派发） | 绝对纳秒戳 |
| --- | --- | --- |
| 派发（离线标注） | 0.000 s | 1797392857583182703 |
| 成功事件（离线标注，误差 0.3491 m） | 33.923 s | 1797392891506135282 |
| 计时起点 | 39.182382 s | 1797392896765564240 |
| 确认 | 41.188189 s | 1797392898771371397 |

**手算对照**（`results/task2_real/handcalc.txt`）：

```
计时起点 = 39.182382 s
首次满足 2 s 的理论时刻 = 计时起点 + 2 s = 41.182382 s
前一条记录：stamp=1797392898760357466  elapsed=1.9948 s  -> 还不能确认
当前记录  ：stamp=1797392898771371397  elapsed=2.0058 s  -> 首次确认
```

确认时刻 41.188189 s 落在前一条（41.177175 s）与当前条之间；**前一条记录之所以还不能确认，是因为
累计只有 1.9948 s，不足 2 s**——这正是任务书要解释的那一点。确认时长 2.0058 s，只确认一次；
其后的记录全部是 `already_confirmed`。

![实测回放：速度与位置误差时间轴](../imgs/01-real-timeline.png)

![确认时刻放大：计时起点与确认之间](../imgs/02-confirm-zoom.png)

**（5）逐条日志字段**（`results/task2_real/per_record_log.csv`，6492 条）

`seq, stamp_ns, t_rel_s, run_id, goal_id, map_id, source, pose_stamp_ns, pose_age_s, pos_err_m,
v_lin_mps, w_ang_rps, state, reason, timer_start_ns, elapsed_s, confirm_ns`

覆盖任务书要求的全部字段：运行号、目标号、地图、事件来源、纳秒戳、误差、两种速度、计时起点、
累计时间、状态及原因。确认时刻之后的记录状态保持 `CONFIRMED`、原因 `already_confirmed`。

**确认后的原图**（供 Week6 使用）：确认时刻之后共有 381 张 `color0` 原图，前两张的时间戳为
`1797392898804455831`、`1797392898892304390`（均严格晚于 `confirm_ns`），见
`results/task2_real/images_after_confirm.csv`。

---

### 2.4 任务3：合成与测试副本

**（1）A/B/C 切换测试**（`scripts/synthetic_abc.py`，全部 PASS，`results/task3_synthetic/abc_summary.csv`）

| 场景 | 期望 | 实测 |
| --- | --- | --- |
| A 的迟到 status=3（切到 B 之后） | REJECT `other_goal` | PASS |
| B 静止 1.3 s 后状态 | `TIMING`（不得确认） | PASS |
| 切到 C 后 B 的计时 | 清零，C 重新计时 | PASS |
| C 正常停稳 | 确认 1 次，t = 6.600 s | PASS |
| C 确认后继续来消息 | `already_confirmed`，不再确认 | PASS |

![合成 A/B/C 切换的状态时间轴](../imgs/03-abc-state.png)

**（2）低速缓行 vs 真正停稳**（合成对照，`results/task3_synthetic/slow_vs_stop.csv`）

| 场景 | 速度 | 3 s 内是否确认 | 最新理由 |
| --- | --- | --- | --- |
| 持续低速缓行 | v = 0.03 m/s（> 0.02） | **否** | `speed_over` |
| 真正停稳 | v = 0.005 m/s（≤ 0.02） | **是**（2 s 后） | `confirmed_2s` |

实采方面：7 段低速片段中最长 0.756 s，**没有 ≥ 2 s 的连续缓行段**，因此“实采缓行段”标记为
**待补采**；本对照用合成事件完成，来源已单独标注（与实采结果分列）。

**（3）测试副本**（`scripts/mutation_tests.py`，9 项全部 PASS，`results/task3_mutations/summary.csv`）

基于同一目标（`week5_stop_01`）的真实记录逐项改一处，再重跑状态机：

| 副本 | 改了哪条记录 | 预期 | 实测确认时刻 | 打断原因 | 打断后重新计时起点 |
| --- | --- | --- | --- | --- | --- |
| 01 正常（原始） | 无 | 只确认一次 | 41.188 s | — | — |
| 02 位置超差 | 计时窗口中间一条 err 改为 0.40 m | 更晚，需重新积满 2 s | 41.807 s | `position_over` | 该条之后的下一条 |
| 03 速度中断 | 窗口中间一条 v 改为 0.05 m/s | 更晚，需重新积满 2 s | 42.101 s | `speed_over` | 同上 |
| 04 采样断档 | 删除约 0.3 s 的记录 | 更晚 | 42.007 s | `speed_gap` | 断档之后第一条 |
| 05 两条低速相隔很久 | 只保留相隔 4.9 s 的两条静止记录 | **不得确认** | 无确认 | `speed_gap` | 无 |
| 06 重复时间戳 | 复制一条相同纳秒戳 | 更晚 | 41.902 s | `duplicate_stamp` | 重复条之后 |
| 07 倒序时间戳 | 插入一条早 5 ms 的记录 | 更晚 | 41.902 s | `out_of_order` | 同上 |
| 08 旧目标成功 | 派发后插入旧目标号 `W5G-999` 的 status=3 | 不改变 | 41.188 s（与基准同） | `other_goal` | — |
| 09 确认后继续来消息 | 确认后再追加 20 条静止记录 | 不再确认 | 确认计数 = 1 | `already_confirmed` | — |

每个副本的逐条日志在 `results/task3_mutations/<case>/events.csv`，原始回放保留在
`results/task2_real/` 与 `results/task3_mutations/01_normal_real/`。

**（4）单变量复测**（`scripts/retest.py`，`results/retest/comparison.csv`）

- **改哪个变量**：只把 `max_speed_gap_s` 从 `0.05 s` 改成 `0.01 s`，其余阈值与数据完全不变。
- **理由**：0.05 s 是实测 `/odom` 间隔（中位 10.49 ms、最大 14.09 ms）的约 5 倍；把它收紧到接近实测中位间隔，
  若阈值低于正常采样间隔，正常数据会被判成断档，从而验证“最大间隔阈值不能设得比采样间隔还小”。
- **复测前后结果**（前后分目录：`results/retest/before/`、`results/retest/after/`）：

| 阶段 | max_speed_gap_s | 是否确认 | 确认时刻 |
| --- | --- | --- | --- |
| 复测前（before） | 0.05 s | 是 | 41.1882 s |
| 复测后（after） | 0.01 s | **否** | — |

---

## 3. 结果展示

### 3.1 关键数值

| 项目 | 数值 |
| --- | --- |
| 现场目标 | `p3_map` / `week5_stop_01` / (−5.322054696, 12.450762265) / yaw 89.353505° |
| 派发时刻 | 1797392857583182703 ns（四路数据共同区间起点） |
| 离线成功事件 | 1797392891506135282 ns（误差 0.3491 m，source=offline_manual_basis） |
| 计时起点 | 1797392896765564240 ns（t = 39.182382 s） |
| 确认时刻 | 1797392898771371397 ns（t = 41.188189 s，连续 2.0058 s） |
| 确认次数 | 1 次 |
| 两路速度最大值（确认段） | v = 0.0 m/s，\|wz\| = 0.0 rad/s |
| 确认前一条 / 当前条 | elapsed 1.9948 s / 2.0058 s |

### 3.2 与预期的对照

| 检查 | 预期 | 实测 | 结论 |
| --- | --- | --- | --- |
| 任务1 关联检查 | 14 项全通过 | 14/14 | PASS |
| 任务1 边界 | 0.35 接受、0.3501 拒绝 | 一致 | PASS |
| 任务2 阈值 | 静止噪声 < 阈值 < 低速段 | 0.009 < 0.02 < 0.055 | PASS |
| 任务2 连续计时 | 首次满足 2 s 时确认一次 | 41.188189 s，1 次 | PASS |
| 任务3 合成 A/B/C | A 拒、B 不确认、C 确认一次 | 一致 | PASS |
| 任务3 测试副本 | 9 项全部按预期 | 9/9 | PASS |
| 单变量复测 | 收紧间隔阈值后不确认 | 复测前确认、复测后不确认 | PASS |

---

## 4. 遇到的问题与解决方案

### 问题 1：本机没有 ROS/rosbag，录包又是 LZ4 压缩

- **现象**：`week5_stop.bag` 是 417 MB 的 ROS1 bag，chunk 全部是 LZ4 帧压缩；本机只有 Python，`import rosbag` 失败。
- **原因分析**：bag v2.0 的每条消息包在压缩 chunk 里，不解压就取不到时间戳与内容。
- **解决方案**：用标准库写了 LZ4 块解码（`scripts/bag_to_csv.py`），按 ROS1 消息序列化手工解析
  `Odometry` / `PoseWithCovarianceStamped` / `TFMessage` / `Image` 的头部。18977 条消息解出
  odom 7667 条、tf 10482 条、amcl 30 条、image 798 条，与 `rosbag info` 的话题计数一致。
- **经验**：没有 rosbag 也能读 bag——格式本身不神秘，难的主要是压缩和序列化布局。

### 问题 2：`/amcl_pose` 在停稳段断了 24.784 秒

- **现象**：`/amcl_pose` 只有 30 条，最后一次在确认前 24.8 s，停车段中间没有新消息。
- **原因分析**：AMCL 只在有更新时发布 pose；车停着不动就不更新。直接拿它做“足够新”的定位，
  停稳期间会因“过期”永远无法确认。
- **解决方案**：位置复核改用持续发布的 `map→odom`（10 Hz）与 `/odom` 复合出的 `map→base_link` 位姿；
  `/amcl_pose` 仅作交叉核对（与复合位姿最大差 0.06 m）。位姿有效期 0.5 s 对应 `map→odom` 的 5 个周期。
- **经验**：**“定位”不等于“某个 pose 话题”**。要看实际需要哪一路数据足够连续；断档本身就是要求处理的情况之一。

### 问题 3：位置边界 0.35 的浮点误差

- **现象**：`hypot(0.35, 0)` 在 double 下是 0.35000000000000009，严格 `> 0.35` 会被误拒。
- **解决方案**：判定用 `err <= 0.35 + 1e-9`，并专门做了“恰好 0.35 接受、0.3501 拒绝”两个用例（C6/C7）。
- **经验**：**边界值要用数值容差**，“恰好等于阈值”这种用例不处理浮点就会失败。

### 问题 4：合成测试的采样间隔一开始比 `max_speed_gap` 还大

- **现象**：第一版合成 A/B/C 里速度记录每 0.1 s 一条，而 `max_speed_gap=0.05 s`，结果每条都被判成
  `speed_gap`，B、C 都得不到确认。
- **原因分析**：合成数据的采样间隔超过了阈值——不是阈值错，是**造的测试数据不符合真实采样率**。
- **解决方案**：合成记录改为每 0.02 s 一条（与真实 10 ms 量级一致），复测后全部通过。
- **经验**：**合成数据也必须满足输入约束**，否则测的是自己造出来的断档。

### 问题 5：事件流顺序——成功事件要按时间插入

- **现象**：第一版回放里先喂 `on_result(success)` 再循环全部速度记录，导致成功之前的速度记录也被判成
  `position_over`。
- **原因分析**：事件没有按时间顺序回放：成功事件在 33.9 s，而速度记录从 0 s 开始。
- **解决方案**：改成按时间插入结果事件（先用 `<= stamp` 挂起、遇到对应时刻再喂），重跑后成功之前的
  记录恢复为 `not_success`。
- **经验**：**回放要按时间事件驱动**，否则“状态”会提前生效，日志会失真。

---

## 5. 感悟心得

- **“停稳”是一个带有前提条件的状态，不是一个瞬时判断**。位置误差 ≤0.35 m 只说明到了附近；
  还要速度连续 2 s 不超标，才说明停稳。而这两个条件都必须挂在一个“当前运行、当前目标、同地图”的
  成功结果之下——本周花最多时间的其实不是阈值，而是这些“什么时候可以开始判断”的前置条件。
- **阈值不是拍脑袋定的**。静止段噪声（0.009 m/s / 0.0099 rad/s）、低速段（0.055–0.096 m/s）、
  采样间隔（中位 10.49 ms）、定位间隔（0.1 s）都是实测分布给出的。阈值是“取在分布之间”，
  不是“觉得应该差不多”。
- **“足够新”这三个字背后是数据流的连续性**。`/amcl_pose` 在停车段有 24.8 s 断档，这是个很实际的坑：
  如果只把它当作“定位”，停得越久越无法确认。把定位拆成 `map→odom` + `odom→base_link` 后，
  每一路都有明确的时间戳和有效期，才是真正可判断的。
- **“不能延续旧计时”必须逐条落实**。超速、超差、过期、重复、乱序、断档 6 种情况都会清零计时起点；
  测过 2.006 s 才确认，差一条 1.9948 s 就不能确认——这种边界正是任务书要的“解释提前一条为什么还不能确认”。
- **合成测试同样要守约束**。第一次做 A/B/C 时因为采样间隔（0.1 s）大于阈值（0.05 s），
  所有记录都被判成断档；改成 0.02 s 后正常。**测试数据本身也要真实**，否则会误认为算法错了。
- **离线标注要写清来源**。这份录包是手动驾驶，`status=3` 并不是导航栈给出的，所以统一标成
  `offline_manual_basis` 并附依据，而不是写成“车辆导航已成功”。下周 Week6 要用这个确认时刻去过滤
  更晚的原图——如果来源标错了，下游会把离线事件当成真实导航事件。

---

## 附：本周交付物

| 内容 | 位置 | 说明 |
| --- | --- | --- |
| 目标读取与关联代码 | `scripts/w5lib.py`、`scripts/assoc_checks.py` | 状态机 + 14 项关联/边界检查 |
| 事件字段表 | `results/task1/event_fields.csv` | 字段含义与示例 |
| 三点配置 | `config/points_3.yaml` | P1（原件）+ P2、P3（新增） |
| 派发计划 | `config/dispatch_plan.yaml` | 点位 → 每次派发的新目标号 |
| 课堂目标核对 | `results/task1/readback_table.csv` | Week4 三件套逐项核对 |
| 三点校验 | `results/task1/validate_table.csv` | 点名/坐标/朝向/顺序 |
| 速度统计与阈值 | `scripts/speed_stats.py`、`results/task2_real/segments.csv`、`speed_quantiles.csv`、`low_speed_segments.csv` | 静止/低速/移动时段与分布 |
| 状态判定函数 | `scripts/w5lib.py`（`Tracker`） | 条件顺序与 reason |
| 真实回放日志 | `results/task2_real/per_record_log.csv` | 6492 条逐条日志 |
| 确认事件与手算 | `results/task2_real/summary.json`、`handcalc.txt` | run/goal/map/confirm_ns/来源 |
| 采集戳与共同区间 | `results/task2_real/stream_summary.csv` | 四路数据的范围/间隔/共同区间 |
| 合成 A/B/C | `scripts/synthetic_abc.py`、`results/task3_synthetic/` | 切换清状态、只确认一次 |
| 低速缓行对照 | `results/task3_synthetic/slow_vs_stop.csv` | 合成对照；实采缓行段待补采 |
| 测试副本 | `scripts/mutation_tests.py`、`results/task3_mutations/` | 9 个场景，逐条日志与汇总 |
| 单变量复测 | `scripts/retest.py`、`results/retest/before|after/` | max_speed_gap 0.05 → 0.01 |
| 报告用图 | `imgs/01-real-timeline.png`、`02-confirm-zoom.png`、`03-abc-state.png` | 由 `scripts/make_figures.py` 生成 |
| 在线仓库 | https://github.com/chenjiayang452/work | `Week5/` 目录 |

### 复现命令

```bash
cd Week5
# 0) 原始录包放在本地 data/week5_stop.bag（不在仓库里；见 README）
python3 scripts/bag_to_csv.py data/week5_stop.bag          # -> results/extract/*.csv
python3 scripts/make_three_points.py                       # 三点配置 + 课堂目标核对
python3 scripts/assoc_checks.py                            # 任务1 关联/边界检查
python3 scripts/speed_stats.py                             # 任务2 阈值依据
python3 scripts/real_replay.py                             # 任务2/3 真实回放 + 确认
python3 scripts/synthetic_abc.py                           # 任务3 A/B/C + 低缓对照
python3 scripts/mutation_tests.py                          # 任务3 测试副本
python3 scripts/retest.py                                  # 单变量复测
python3 scripts/make_figures.py                            # 绘图
```

依赖：Python 3、PyYAML、matplotlib、pandas（`python3-yaml python3-matplotlib python3-pandas`）。
