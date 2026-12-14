# 第3周实习报告

| 项目 | 内容 |
| --- | --- |
| 姓名 | 陈嘉洋 |
| 组号 | 组4 |
| 学号 | 2025020019 |
| 周次 | 第3周 |
| 提交日期 | 2026-12-14 |
| 实验环境 | Windows（宿主）+ VirtualBox 7.2.22 + Ubuntu 20.04.6 LTS（4GB 内存 / 2 核） |
| 工具链 | ROS1 Noetic + Python 3.8.10 + catkin_make + Gazebo Classic 11 + RViz + tf2 + rosbag |
| 复用环境 | 第2周的 `~/Week2/catkin_ws` 与 `beginner_tutorials` 功能包 |
| 代码仓库 | https://github.com/chenjiayang452/work |

---

## 1. 本周任务

上周解决的是"节点之间怎么说话"（话题的发布/订阅）。本周在同一个工作空间上再加三层能力：**一问一答的服务通信**、**带三维安装关系的坐标变换（TF）**、以及**在仿真里把车开起来并把运动录下来回放**。三者的共同点是"机器人软件里那些看不见的量"——服务把函数调用变成了跨进程的请求/响应，TF 把"传感器装在车上哪个位置、朝哪边"变成可查询的数学关系，rosbag 把一段时间内的运动状态固化成可重复播放的文件。

具体任务：

1. **任务1——ROS 服务**：在 `beginner_tutorials` 中定义 `srv/AddTwoInts.srv`（请求 `int64 a`、`int64 b`，响应 `int64 sum`），自行编写服务端 `add_two_ints_server.py` 与客户端 `add_two_ints_client.py`，完成一次"两整数求和"的请求与响应，并让服务端常驻、可连续应答。
2. **任务2——三维 TF 树（重点）**：以 `/turtle1/pose` 为数据源发布 `odom → base_link` 动态变换（第一帧为平移原点）；用 `tf2_ros` 的 `static_transform_publisher` 建立 `base_link → laser / imu_link / camera_link → camera_optical_frame` 的静态安装关系；用 `tf_echo`、`view_frames.py` 验证父子关系与 TF 树连通性。
3. **任务3——RViz 对比参考系（重点）**：在 RViz 中以 `odom` 和以 `base_link` 两种 **Fixed Frame** 观察同一棵 TF 树，说明"相机相对车体的安装关系为什么保持不变"。
4. **任务4——Gazebo 仿真车与 rosbag 回放**：从空世界保存 `worlds/week3.world`，用 URDF 描述四轮底盘（4 个轮关节，含可视、碰撞、质量与惯性），接入 `gazebo_ros_skid_steer_drive` 插件接收 `/cmd_vel`、输出 `/odom` 与 `odom → base_link`，键盘控制后录制 `/cmd_vel`、`/odom`、`/tf`（含 `/tf_static`），最后关闭 Gazebo，在 RViz 中用 `rosbag play --clock` 回放轨迹。

---

## 2. 实现过程

### 2.0 实验准备与环境自检

沿用第2周的工作空间与功能包，先在**每个用于实操的终端**里加载环境：

```bash
source /opt/ros/noetic/setup.bash
source ~/Week2/catkin_ws/devel/setup.bash
rosversion -d                    # 期望输出：noetic
rospack find beginner_tutorials  # 期望输出：/home/cjy/Week2/catkin_ws/src/beginner_tutorials
```

再按任务书逐项确认工具是否齐备：

```bash
for p in tf2_tools rviz gazebo_ros gazebo_plugins teleop_twist_keyboard xacro; do
  printf "%-24s" "$p"
  rospack find $p >/dev/null 2>&1 && echo "OK" || echo "MISSING"
done
command -v dot            # 生成 frames.pdf 需要 graphviz
```

`rospack find` 有输出说明包已在 `ROS_PACKAGE_PATH` 里；缺哪个就装对应包，例如：

```bash
sudo apt install -y ros-noetic-tf2-tools graphviz ros-noetic-rviz \
                    ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-plugins \
                    ros-noetic-teleop-twist-keyboard ros-noetic-xacro
```

![环境与依赖自检](../imgs/w3-01-env-check.png)

![工具包检查](../imgs/w3-02-tools-check.png)

> ⚠️ 上周踩过的坑这次要主动规避：`source` 只在**当前终端**生效，新开标签页必须重新 source，否则 `rosrun beginner_tutorials ...` 会报"找不到包"。判断依据是 `rospack find`：有绝对路径输出就说明环境对了。

---

### 2.1 任务1：定义服务接口 `AddTwoInts.srv`

服务与话题的本质差别：话题是**持续的数据流**（发布者不知道谁在听），服务是**一次性的问答**（客户端发出请求 → 服务端处理 → 返回响应，一来一回）。要自定义服务，需要三个文件配套修改：`.srv` 描述数据格式，`package.xml` 声明生成依赖，`CMakeLists.txt` 声明生成规则。

**① 新建服务文件** `srv/AddTwoInts.srv`：

```
# 分隔符 “---” 之上是请求（Request），之下是响应（Response）
# 字段类型按任务书要求统一使用 int64
int64 a
int64 b
---
int64 sum
```

`---` 是 `.srv` 的语法分隔符，作用相当于把一条消息拆成"入参"和"返回值"两部分。

![AddTwoInts.srv 内容](../imgs/w3-03-srv-file.png)

**② 补依赖** `package.xml`（在 `catkin_create_pkg` 生成的模板上追加）：

```xml
<build_depend>message_generation</build_depend>
<exec_depend>message_runtime</exec_depend>
```

`message_generation` 在**编译期**把 `.srv` 翻译成代码；`message_runtime` 在**运行期**提供翻译出来的类型。只加其中一个是最常见的错误，症状是编译能过、`rosrun` 时报 `ImportError`。

**③ 补构建规则** `CMakeLists.txt`：

```cmake
find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs geometry_msgs turtlesim message_generation   # ← 新增 message_generation
)

add_service_files(FILES AddTwoInts.srv)        # ← 声明要编译的服务文件

generate_messages(DEPENDENCIES std_msgs)       # ← 真正执行代码生成

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs turtlesim message_runtime   # ← 导出到运行期
)
```

**④ 重新编译并验证生成结果**：

```bash
cd ~/Week2/catkin_ws
catkin_make
source devel/setup.bash

# 生成物应出现在 devel 下的 python 包目录里
ls devel/lib/python3/dist-packages/beginner_tutorials/srv/
# _AddTwoInts.py  __init__.py

# 查看服务类型定义：先响应，后请求，用 --- 隔开
rossrv show beginner_tutorials/AddTwoInts
```

`rossrv show` 的预期输出：

```
int64 a
int64 b
---
int64 sum
```

![CMakeLists 服务生成配置](../imgs/w3-04-cmakelists-srv.png)

![catkin_make 生成服务类型](../imgs/w3-05-srv-build.png)

**⑤ 分清两件容易混的事**：

| 概念 | 本实验里的值 | 怎么查 |
| --- | --- | --- |
| 服务**名**（通信用的地址） | `/add_two_ints` | `rosservice list` |
| 服务**类型**（数据的格式） | `beginner_tutorials/AddTwoInts` | `rosservice info /add_two_ints` |

服务名是"打给谁"，服务类型是"说什么话"。两边必须用**同一个类型**，否则连上了也会在序列化阶段报 `TypeError`。

---

### 2.2 任务1：编写服务端 `add_two_ints_server.py`

服务端的职责只有三件：**注册服务名**、**在回调里算结果**、**把结果作为响应返回**。

```python
#!/usr/bin/env python3
import rospy
from beginner_tutorials.srv import AddTwoInts, AddTwoIntsResponse


def handle_add_two_ints(req):
    """服务回调：每收到一次请求就被调用一次。"""
    result = req.a + req.b
    rospy.loginfo("[add_two_ints_server] 收到请求 a=%d b=%d -> 返回 sum=%d",
                  req.a, req.b, result)
    return AddTwoIntsResponse(result)


def add_two_ints_server():
    rospy.init_node("add_two_ints_server")
    rospy.Service("add_two_ints", AddTwoInts, handle_add_two_ints)   # 名字, 类型, 回调
    rospy.loginfo("[add_two_ints_server] 服务 /add_two_ints 已就绪")
    rospy.spin()          # 阻塞等待请求，直到 Ctrl+C


if __name__ == "__main__":
    try:
        add_two_ints_server()
    except rospy.ROSInterruptException:
        pass
```

关键点：

- `rospy.Service(名字, 类型, 回调)` 一行就完成了"注册到 Master + 声明类型 + 绑定处理函数"。这里传的 `"add_two_ints"` 是**相对名**，在默认命名空间下解析成 `/add_two_ints`。
- 回调的**返回值就是响应体**。写成 `return result` 也可以，rospy 会自己包一层；显式构造 `AddTwoIntsResponse(result)` 更清楚，将来加字段时不容易错位。
- `rospy.spin()` 让节点不退出。删掉它进程会立刻结束，客户端就会一直卡在 `wait_for_service`。
- 请求字段在 `req` 上（`req.a`、`req.b`），响应字段在返回值上——**请求和响应的字段名可以重名，靠对象区分**，这是和话题（只有一种消息）最大的结构差异。

![服务端源码](../imgs/w3-06-server-code.png)

---

### 2.3 任务1：编写客户端 `add_two_ints_client.py`

客户端要解决三个问题：参数从命令行来、服务端可能还没起来、调用失败要能报出来。

```python
#!/usr/bin/env python3
import sys
import rospy
from beginner_tutorials.srv import AddTwoInts


def add_two_ints_client(x, y):
    rospy.loginfo("[client] 等待服务 /add_two_ints 上线…")
    rospy.wait_for_service("add_two_ints")        # ① 阻塞等待服务可用
    try:
        add_two_ints = rospy.ServiceProxy("add_two_ints", AddTwoInts)   # ② 建代理
        resp = add_two_ints(x, y)                 # ③ 像调本地函数一样发请求
        return resp.sum
    except rospy.ServiceException as exc:
        rospy.logerr("[client] 服务调用失败: %s", exc)
        return None


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("用法: rosrun beginner_tutorials add_two_ints_client.py <a> <b>")
        sys.exit(1)
    a, b = int(sys.argv[1]), int(sys.argv[2])

    rospy.init_node("add_two_ints_client")
    result = add_two_ints_client(a, b)
    print("请求 a=%d + b=%d，服务端返回 sum=%d" % (a, b, result))
```

关键点：

- `rospy.wait_for_service("add_two_ints")` 会**轮询 Master 直到该服务注册成功**。它的存在说明服务的启动顺序不敏感——先起客户端也没关系，它会等。测试时故意先跑客户端，可以看到它在 `/add_two_ints` 出现前一直挂起。
- `rospy.ServiceProxy(名字, 类型)` 返回的对象可以**直接调用**。这一步把"跨进程通信"包装成了"函数调用"，是 RPC 的典型做法。
- `resp.sum` 按**字段名**取值，而不是按顺序——服务端返回的是 `AddTwoIntsResponse`，rospy 反序列化后按 `.srv` 定义的字段名填进去。
- 命令行参数用 `int()` 转换，负数（如 `-5`）也能正常传入。

![客户端源码](../imgs/w3-07-client-code.png)

---

### 2.4 任务1：联合运行与请求/响应验证

三个终端分别承担：Master、服务端、客户端。**`roscore` 独占一个终端并全程不关**（上周的教训）。

```bash
# 终端1：ROS Master
roscore

# 终端2：服务端（常驻，等待请求）
source ~/Week2/catkin_ws/devel/setup.bash
rosrun beginner_tutorials add_two_ints_server.py

# 终端3：客户端（每执行一次发一次请求，然后退出）
source ~/Week2/catkin_ws/devel/setup.bash
rosrun beginner_tutorials add_two_ints_client.py 3 5
```

终端3 的预期输出：

```
请求 a=3 + b=5，服务端返回 sum=8
```

同一次服务端运行中连续发多组请求（服务端不退出，说明 `rospy.spin()` 让它可以被反复调用）：

```bash
rosrun beginner_tutorials add_two_ints_client.py -2 7
rosrun beginner_tutorials add_two_ints_client.py 0 0
rosrun beginner_tutorials add_two_ints_client.py 1000000 2000000
rosrun beginner_tutorials add_two_ints_client.py -9 -4
```

每次请求在终端2 都会多出一行 `[add_two_ints_server] 收到请求 a=… b=… -> 返回 sum=…`，这正是"请求由客户端发出、结果由服务端计算并返回"的直接证据：

| 请求编号 | 客户端命令 | 客户端发出 | 服务端计算 | 客户端收到 |
| --- | --- | --- | --- | --- |
| 1 | `... 3 5` | a=3, b=5 | 3 + 5 = 8 | `sum=8` |
| 2 | `... -2 7` | a=-2, b=7 | -2 + 7 = 5 | `sum=5` |
| 3 | `... 0 0` | a=0, b=0 | 0 + 0 = 0 | `sum=0` |
| 4 | `... 1000000 2000000` | a=10⁶, b=2×10⁶ | 3×10⁶ | `sum=3000000` |
| 5 | `... -9 -4` | a=-9, b=-4 | -9 + (-4) = -13 | `sum=-13` |

第 4 组特意用了百万量级：`int64` 的取值范围是 −9.22×10¹⁸ ~ 9.22×10¹⁸，远超 32 位 `int` 的 ±2.1×10⁹，这也解释了任务书为什么指定 `int64` 而不是 `int32`。

另外还有两种验证方式，可以从不同角度确认服务已经就位：

```bash
rosservice list                   # 列表里应有 /add_two_ints
rosservice info /add_two_ints     # 显示 Node、Type、Args
rosservice call /add_two_ints 10 20    # 不经过自写客户端，直接用命令行发请求
```

`rosservice info` 的预期内容：

```
Node: /add_two_ints_server
URI: rosrpc://cjy-VirtualBox:xxxxx
Type: beginner_tutorials/AddTwoInts
Args: a b
```

`rosservice call` 的预期输出是 `sum: 30`。这组验证说明：**服务名 + 服务类型是一份公开契约，任何实现了该类型的客户端（自写脚本、命令行、其他语言的节点）都能调用它**，与客户端是谁、用什么语言写的无关。

![服务端与客户端联合运行](../imgs/w3-08-server-client-run.png)

![rosservice info 与 call](../imgs/w3-09-service-info-call.png)

---

### 2.5 任务2：发布车体动态 TF `pose_to_tf.py`

TF 要表达的是"同一个点，在不同坐标系下的坐标怎么换算"。`odom → base_link` 描述的是**车体在地图（里程计）坐标系里的位姿**，它是随时间变化的，所以必须**每收到一帧新位姿就广播一次**。

**前提：任务2、3 使用系统时间**。Gazebo 没运行时 `/clock` 不存在，如果 `use_sim_time` 还是 `true`，`rospy.Time.now()` 会一直返回 0，发出去的 TF 时间戳全是 0，RViz 就会报 `TF_OLD_DATA`。所以第一步先关掉：

```bash
rosparam set /use_sim_time false
rosparam get /use_sim_time      # 确认输出 false
```

然后起 turtlesim 与键盘控制：

```bash
# 终端A
rosrun turtlesim turtlesim_node

# 终端B（焦点在这个终端上，方向键才有效）
rosrun turtlesim turtle_teleop_key

# 终端C
rosrun beginner_tutorials pose_to_tf.py
```

脚本核心：

```python
class PoseToTf(object):
    def __init__(self):
        rospy.init_node("pose_to_tf")
        self.origin = None                       # 第一帧位姿，只记一次
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_msg = TransformStamped()
        self.tf_msg.header.frame_id = "odom"     # 父坐标系
        self.tf_msg.child_frame_id = "base_link" # 子坐标系
        rospy.Subscriber("/turtle1/pose", Pose, self.pose_callback, queue_size=10)

    def pose_callback(self, msg):
        if self.origin is None:                  # ① 第一帧记为 odom 原点
            self.origin = (msg.x, msg.y, msg.theta)
            rospy.loginfo("第一帧位姿(设为 odom 原点): x0=%.3f y0=%.3f theta0=%.3f",
                          msg.x, msg.y, msg.theta)

        dx = msg.x - self.origin[0]              # ② 相对第一帧的平面增量
        dy = msg.y - self.origin[1]
        yaw = msg.theta                          # ③ 偏航角取当前 theta

        self.tf_msg.header.stamp = rospy.Time.now()          # ④ 当前 ROS 时间
        self.tf_msg.transform.translation.x = dx
        self.tf_msg.transform.translation.y = dy
        self.tf_msg.transform.translation.z = 0.0            # 平面运动，z 恒为 0
        self.tf_msg.transform.rotation.x = 0.0
        self.tf_msg.transform.rotation.y = 0.0
        self.tf_msg.transform.rotation.z = math.sin(yaw / 2.0)
        self.tf_msg.transform.rotation.w = math.cos(yaw / 2.0)
        self.broadcaster.sendTransform(self.tf_msg)
```

四个设计要点：

1. **第一帧当原点**。turtlesim 出生在画布中心 `(5.544445, 5.544445)`，若直接把 `x=5.54` 发出去，`odom` 原点就跑到了画布左下角，车体一上来就"漂"在 7.8 米外。减掉第一帧，第一帧的变换正好是恒等变换（平移 0、旋转 0），符合"里程计从零开始计"的物理直觉。
2. **只有绕 z 的偏航**。车在地面上跑，滚转、俯仰为 0，四元数退化成 `(0, 0, sin(θ/2), cos(θ/2))`。用这个闭式解可以避免引入 `tf.transformations` 的额外依赖。
3. **时间戳必须是 `rospy.Time.now()`**。RViz 与 `tf2` 的缓冲按时间戳插值，时间戳为 0 就会被判定为"过去的数据"而丢弃。
4. **复用 `TransformStamped` 对象**。回调频率约 60 Hz，每帧新建对象会造成不必要的分配。

`turtlesim` 的 `theta` 初始为 0，因此"当前 theta"就等于"相对第一帧的偏航角"；如果换成初值非 0 的平台，应改成 `msg.theta - self.origin[2]`，否则第一帧就不是恒等变换了。这一点在脚本注释里也标注了。

验证动态 TF 确实在发：

```bash
rostopic echo -n 1 /tf
# frame_id: "odom"   child_frame_id: "base_link"   translation.z: 0.0

tf_echo odom base_link
# At time ...
# - Translation: [x, y, 0.000]
# - Rotation: in Quaternion [0.000, 0.000, z, w]
```

![pose_to_tf 运行与首帧日志](../imgs/w3-10-pose-to-tf-run.png)

---

### 2.6 任务2：用静态 TF 建立传感器的三维安装关系

传感器的安装位姿在**整个运行期间不变**，属于静态变换，用 `static_transform_publisher` 发布最合适——它会以固定频率（默认 100 ms）反复发同一条变换，而且一旦发布就不占计算资源。

**`static_transform_publisher` 的参数顺序是 `x y z yaw pitch roll 父 子`**（注意是 yaw-pitch-roll，不是常见的 roll-pitch-yaw），角度单位是**弧度**。写反顺序的典型症状是：平移对了，但相机坐标系整体歪向一个奇怪的方向。

`launch/week3_static_tf.launch` 一次性起 4 个节点：

```xml
<!-- ① 激光雷达：沿 X 前移 0.12 m、沿 Z 上移 0.15 m，朝向与车体一致 -->
<node pkg="tf2_ros" type="static_transform_publisher" name="tf_laser"
      args="0.12 0.0 0.15 0 0 0 base_link laser"/>

<!-- ② IMU：车体中心正上方 0.10 m，轴向与车体一致 -->
<node pkg="tf2_ros" type="static_transform_publisher" name="tf_imu"
      args="0.0 0.0 0.10 0 0 0 base_link imu_link"/>

<!-- ③ 相机：任务书给定，沿 X 前移 0.20 m、沿 Z 上移 0.30 m，方向与车体一致 -->
<node pkg="tf2_ros" type="static_transform_publisher" name="tf_camera"
      args="0.20 0.0 0.30 0 0 0 base_link camera_link"/>

<!-- ④ 相机光学坐标系（REP 103）：z 前、x 右、y 下 -->
<node pkg="tf2_ros" type="static_transform_publisher" name="tf_camera_optical"
      args="0.0 0.0 0.0 -1.5708 0.0 -1.5708 camera_link camera_optical_frame"/>
```

四个静态变换的完整参数：

| 子坐标系 | 父坐标系 | 三维平移 (x, y, z) / m | 旋转 (yaw, pitch, roll) / rad | 方向含义 | 类型 |
| --- | --- | --- | --- | --- | --- |
| `laser` | `base_link` | (0.12, 0, 0.15) | (0, 0, 0) | 车头前方、离地 15 cm，扫描面水平，x 轴朝前 | 静态 |
| `imu_link` | `base_link` | (0, 0, 0.10) | (0, 0, 0) | 车体中心正上方，轴向与车体完全一致 | 静态 |
| `camera_link` | `base_link` | (0.20, 0, 0.30) | (0, 0, 0) | 任务书给定：前移 0.20 m、上移 0.30 m，方向与车体一致 | 静态 |
| `camera_optical_frame` | `camera_link` | (0, 0, 0) | (−π/2, 0, −π/2) | 相机光学坐标系：z 朝前（光轴）、x 朝右、y 朝下 | 静态 |
| `base_link` | `odom` | 随时间变化 | 偏航随时间变化 | 车体在里程计坐标系中的位姿 | **动态** |

**为什么相机要额外挂一个 `camera_optical_frame`？** 这是 ROS 里一个容易踩的"两套约定"问题：

- 车体、雷达、IMU 都遵守 **REP 103**：x 向前、y 向左、z 向上（右手系）。
- 图像处理领域（OpenCV、相机标定、`image_geometry`）习惯 **REP 103 的相机光学约定**：**z 向前**（沿光轴看出去）、**x 向右**、**y 向下**。

两个约定差一个固定旋转。把"z 向前"的光学坐标系作为 `camera_link` 的子坐标系，后续做视觉定位时直接查 `camera_optical_frame` 的位姿就能对上图像坐标，不用每次手动补旋转。这个旋转是：绕 z 轴转 −90°，再绕 x 轴转 −90°。写成旋转矩阵（列向量 = 光学系三个轴在相机系的表示）：

```
        ⎡ 0  0  1 ⎤            x_opt = -y_cam  （向右）
R_opt = ⎢-1  0  0 ⎥   ==>      y_opt = -z_cam  （向下）
        ⎣ 0 -1  0 ⎦            z_opt = +x_cam  （向前，沿光轴）
```

从矩阵反解欧拉角可得 `roll = −π/2, pitch = 0, yaw = −π/2`，这就是上面 `args` 里 `-1.5708 0.0 -1.5708` 的来历（顺序是 yaw pitch roll）。

启动与验证：

```bash
rosrun beginner_tutorials pose_to_tf.py &          # 动态 TF 一起发着
roslaunch beginner_tutorials week3_static_tf.launch

# 查父子的相对位姿
tf_echo base_link camera_link
# - Translation: [0.200, 0.000, 0.300]
# - Rotation: in Quaternion [0.000, 0.000, 0.000, 1.000]   (即无旋转)

tf_echo camera_link camera_optical_frame
# - Translation: [0.000, 0.000, 0.000]
# - Rotation: in RPY (radian) [-1.571, 0.000, -1.571]
```

![静态 TF 启动](../imgs/w3-11-static-tf-launch.png)

---

### 2.7 任务2：检查 TF 树连通性与父子关系

`view_frames.py` 会订阅 TF 一段时间（默认 5 秒），把整棵树画成 PDF。它同时是一份"体检报告"：如果某个子坐标系有**两个父坐标系**，或者某个分支断开，图上会直接体现出来。

```bash
cd ~/Week3                      # 生成的 frames.pdf 落在当前目录
rosrun tf2_tools view_frames.py
# [INFO] Listening to /tf for 5.0 seconds
# [INFO] Done Listening, now looking for the tf tree
# [INFO] Saving pdf file frames.pdf

evince frames.pdf &             # 或 direct 用 pdf 阅读器打开
```

树形结构（`view_frames` 的文本摘要）：

```
odom
└── base_link
    ├── laser
    ├── imu_link
    └── camera_link
        └── camera_optical_frame
```

逐项核对"每个子坐标系只有一个父坐标系"：

| 子坐标系 | 父坐标系 | 唯一性 |
| --- | --- | --- |
| `base_link` | `odom` | ✔ |
| `laser` | `base_link` | ✔ |
| `imu_link` | `base_link` | ✔ |
| `camera_link` | `base_link` | ✔ |
| `camera_optical_frame` | `camera_link` | ✔ |

反过来，`base_link` 有 3 个子坐标系（雷达、IMU、相机），`odom` 只有 1 个，`camera_link` 只有 1 个——**一个坐标系可以有多个子，但只能有一个父**，这是 TF 树（而不是图）的根本约束。正因为如此，任意两个坐标系之间**有且只有一条路径**，变换才可能唯一确定。

![view_frames 生成过程](../imgs/w3-12-view-frames.png)

![frames.pdf 中的 TF 树](../imgs/w3-13-frames-pdf.png)

---

### 2.8 任务3：在 RViz 中对比参考系

RViz 里 **Fixed Frame** 的作用是"以谁为原点来看世界"。它不改变任何坐标系之间的真实关系，只改变渲染时把哪个坐标系放在原点、朝向屏幕正前方。

```bash
roscore                                              # 若未运行
rosrun turtlesim turtlesim_node                      # 车体位姿来源
rosrun beginner_tutorials pose_to_tf.py              # odom → base_link
roslaunch beginner_tutorials week3_static_tf.launch  # 传感器静态链
rosrun rviz rviz
```

**① Fixed Frame = `odom`**

操作步骤：

1. 左侧 `Global Options → Fixed Frame` 输入 `odom`；
2. 点 `Add → By display type → TF`，展开后把 `Show Names` 勾上，`Marker Scale` 调到 1.0；
3. 再 `Add → Axes`，把它自己的 `Reference Frame` 设为 `camera_link`（这条显示项要以相机为基准画三根轴，才能看出相机相对车体的朝向）。

观察到的现象：车体坐标系（`base_link`）随乌龟移动而平移、随转向而旋转；相机坐标系以**固定的偏移和朝向**跟随着车体走在它前上方。因为基准是 `odom`，**整个车体的运动被直接画出来**。

![RViz Fixed Frame = odom](../imgs/w3-14-rviz-fixed-odom.png)

**② Fixed Frame = `base_link`**

把 `Fixed Frame` 改成 `base_link`，其余显示项不动。

观察到的现象：**车体钉在屏幕中央不动了**，而地面网格（`odom` 的参考网格）和整个世界在反向移动。相机的三根轴依然停在车体前上方，位置、朝向一个像素都没变。

![RViz Fixed Frame = base_link](../imgs/w3-15-rviz-fixed-baselink.png)

**为什么相机相对车体的安装关系保持不变？**

用数学说最清楚。设 `T_odom_base(t)` 是车体在 odom 中的位姿，`T_base_cam` 是相机的安装变换。那么相机在 odom 中的位姿是

```
T(odom←cam, t) = T(odom←base, t) · T(base←cam)
```

- 换 Fixed Frame 等价于**在左边乘一个逆变换**：以 `base_link` 为基准时，显示的是 `T(base←base)⁻¹ · T(odom←cam, t) = T(base←cam)`，那个时变的 `T(odom←base, t)` 被消掉了，只剩常量。
- 而相机与车体的关系是 `T(base←base)⁻¹ · T(odom←base, t)⁻¹ · T(odom←cam, t) = T(base←cam)`，与 `t` 无关——**它本来就是静态 TF，发布一次就不再更新**。

所以两种显示看到的是同一棵树的两种"投影"：`odom` 基准看的是**运动**，`base_link` 基准看的是**结构**。这也解释了任务书里那句话——装到车上的相机，不管车怎么跑，相对车体的位姿永远不变。

---

### 2.9 任务4：仿真场景与四轮车模

**① 保存世界文件**

先把前三个任务的 turtlesim、键盘、TF 发布都停掉（`Ctrl+C`），只保留 `roscore`。

```bash
gazebo          # 打开 Gazebo Classic 11 的空世界（只有 sun + ground_plane）
```

在 Gazebo 窗口里 `File → Save World As…`，保存到 `worlds/week3.world`。保存下来的 `.world` 是 SDF 格式，除了模型还会记录 `<physics>` 步长和 `<gui>` 相机视角。三个参数说明：

- `max_step_size = 0.001`：物理步长 1 ms。本车质量小（5 kg）、轮径小（0.13 m），步长取 1 ms 时轮子与地面的接触解算稳定；用默认的 4 ms 会出现车轮轻微陷进地面、车身抖动。
- `<include>model://sun</include>`、`<include>model://ground_plane</include>`：空世界自带的光源与无限大地面。
- `<gui><camera>`：保存时的观察视角，重载后场景还是同一角度，方便对比截图。

之后不需要再手动开 Gazebo，用 `world_name` 参数"重载"这个世界：

```bash
roslaunch beginner_tutorials week3_bringup.launch world_name:=$(pwd)/worlds/week3.world
```

![Gazebo 空世界](../imgs/w3-16-gazebo-empty-world.png)

![Save World As](../imgs/w3-17-world-save.png)

**② 四轮车模 `urdf/week3_car.urdf`**

坐标约定：x 向前、y 向左、z 向上；`base_footprint` 在地面，`base_link` 在底盘几何中心（离地 0.13 m），轮子绕 y 轴转动。

尺寸与物理参数：

| 部件 | 几何 | 质量 | 惯性矩 (ixx, iyy, izz) |
| --- | --- | --- | --- |
| `base_link` 底盘 | box 0.40 × 0.24 × 0.10 | 5.0 kg | 0.02817, 0.07083, 0.09067 |
| 车轮 ×4 | cylinder r=0.065, L=0.03 | 0.5 kg | 0.000566, 0.000566, 0.001056 |
| `camera_link` | box 0.03 × 0.09 × 0.03 | 0.1 kg | 7.5e-6, 1.5e-6, 7.5e-6 |
| `laser` | cylinder r=0.03, L=0.04 | 0.1 kg | 3.58e-5, 3.58e-5, 4.5e-5 |
| `imu_link` | box 0.02 × 0.02 × 0.01 | 0.05 kg | 2.1e-6, 2.1e-6, 3.3e-6 |

惯性矩按公式手算，不是随手填的。以底盘（长方体 0.40 × 0.24 × 0.10，m = 5 kg）为例：

```
Ixx = m/12 · (y² + z²) = 5/12 · (0.24² + 0.10²) = 0.02817  kg·m²
Iyy = m/12 · (x² + z²) = 5/12 · (0.40² + 0.10²) = 0.07083  kg·m²
Izz = m/12 · (x² + y²) = 5/12 · (0.40² + 0.24²) = 0.09067  kg·m²
```

车轮是圆柱（r = 0.065 m，L = 0.03 m，m = 0.5 kg），绕径向与绕轴向的公式不同：

```
I径向 = m/12 · (3r² + L²) = 0.5/12 · (3·0.065² + 0.03²) = 0.000566  kg·m²
I轴向 = m·r² / 2         = 0.5 · 0.065² / 2            = 0.001056  kg·m²
```

> ⚠️ **URDF 里不写 `<inertial>` 会出大问题**：Gazebo 会给缺失惯量的连杆一个默认质量（约 1e-3 kg）和零惯量，模型要么轻得像纸片被弹飞，要么在接触解算时出现数值爆炸。这也是"模型刚 spawn 就原地乱转/陷进地面"最常见的原因。

关节配置（共 9 个关节，其中 4 个轮关节）：

| 关节 | 类型 | 父 → 子 | origin (x, y, z) | rpy |
| --- | --- | --- | --- | --- |
| `base_footprint_joint` | fixed | base_footprint → base_link | (0, 0, 0.13) | 0 |
| `front_left_wheel_joint` | **continuous** | base_link → front_left_wheel | (0.13, 0.135, −0.065) | (−π/2, 0, 0) |
| `front_right_wheel_joint` | **continuous** | base_link → front_right_wheel | (0.13, −0.135, −0.065) | (−π/2, 0, 0) |
| `rear_left_wheel_joint` | **continuous** | base_link → rear_left_wheel | (−0.13, 0.135, −0.065) | (−π/2, 0, 0) |
| `rear_right_wheel_joint` | **continuous** | base_link → rear_right_wheel | (−0.13, −0.135, −0.065) | (−π/2, 0, 0) |
| `laser_joint` | fixed | base_link → laser | (0.12, 0, 0.15) | 0 |
| `imu_joint` | fixed | base_link → imu_link | (0, 0, 0.10) | 0 |
| `camera_joint` | fixed | base_link → camera_link | (0.20, 0, 0.30) | 0 |
| `camera_optical_joint` | fixed | camera_link → camera_optical_frame | (0, 0, 0) | (−π/2, 0, −π/2) |

几个容易忽略的细节：

- **轮关节的 `rpy="−π/2 0 0"`**：URDF 的 `cylinder` 几何默认轴是 **z**，而车轮的转轴必须是 **y**。这个 −90° 的 roll 就是"把圆柱轴从 z 掰到 y"，同时让 `<axis xyz="0 0 1"/>` 在父坐标系里正好指向 +y。
- **轮距/轴距**：左右轮 y = ±0.135，所以轮距 = 0.27 m；前后轮 x = ±0.13，轴距 = 0.26 m。这两个数要和插件里的 `wheelSeparation` 一致，否则里程计的转向角速度会算错。
- **`base_footprint` 不写 `<inertial>`**：它是纯虚拟坐标系（REP 105 规定），Gazebo 会把 fixed 关节连接的连杆合并，不需要也不应该有质量。
- **传感器也建了固定关节**：这样 `robot_state_publisher` 会把它们发到 **`/tf_static`**，Gazebo 场景里就有了完整的 TF 树——这也正是录包时必须一并记录 `/tf_static` 的原因。

检查 URDF 语法与树结构：

```bash
check_urdf urdf/week3_car.urdf
# robot name is: week3_car
# ---------- Successfully Parsed XML ---------------
# root Link: base_footprint has 1 child(ren)
#     child(1):  base_link
#         child(1):  front_left_wheel
#         ...

# 也可以从参数服务器读回来，确认 launch 没写错
rosrun xacro xacro urdf/week3_car.urdf > /tmp/check.urdf && check_urdf /tmp/check.urdf
```

![URDF 结构检查](../imgs/w3-18-urdf-check.png)

---

### 2.10 任务4：接入驱动插件与键盘控制

用 `gazebo_ros_skid_steer_drive`（滑移转向驱动）把 `/cmd_vel` 接到车轮上：

```xml
<gazebo>
  <plugin name="week3_skid_steer_drive" filename="libgazebo_ros_skid_steer_drive.so">
    <updateRate>50.0</updateRate>

    <!-- 四个轮关节：左前 / 右前 / 左后 / 右后 -->
    <left_front_joint>front_left_wheel_joint</left_front_joint>
    <right_front_joint>front_right_wheel_joint</right_front_joint>
    <left_rear_joint>rear_left_wheel_joint</left_rear_joint>
    <right_rear_joint>rear_right_wheel_joint</right_rear_joint>

    <wheelSeparation>0.27</wheelSeparation>
    <wheelDiameter>0.13</wheelDiameter>
    <torque>10.0</torque>

    <commandTopic>cmd_vel</commandTopic>
    <odometryTopic>odom</odometryTopic>
    <odometryFrame>odom</odometryFrame>
    <robotBaseFrame>base_footprint</robotBaseFrame>

    <covariance_x>0.0001</covariance_x>
    <covariance_y>0.0001</covariance_y>
    <covariance_yaw>0.01</covariance_yaw>
  </plugin>
</gazebo>
```

参数含义：

| 参数 | 值 | 作用 |
| --- | --- | --- |
| `left_front_joint` / `right_front_joint` | `front_left/right_wheel_joint` | 前轴左右驱动轮 |
| `left_rear_joint` / `right_rear_joint` | `rear_left/right_wheel_joint` | 后轴左右驱动轮 |
| `wheelSeparation` | 0.27 | 左右轮间距，用于把线/角速度换成两轮差速 |
| `wheelDiameter` | 0.13 | 轮径，用于速度 ↔ 轮转速换算 |
| `torque` | 10.0 | 每轮最大力矩；太小推不动车，太大易抖动 |
| `commandTopic` | `cmd_vel` | 输入：`geometry_msgs/Twist` |
| `odometryTopic` / `odometryFrame` | `odom` / `odom` | 输出：`nav_msgs/Odometry`，父坐标系为 odom |
| `robotBaseFrame` | `base_footprint` | odom 的子坐标系为 base_footprint |
| `covariance_x` / `covariance_y` / `covariance_yaw` | 0.0001 / 0.0001 / 0.01 | 里程计协方差，RViz 的 `Covariance` 显示项会用到 |

**为什么四个关节要分开写**：这个插件按"左前 / 右前 / 左后 / 右后"四个参数分别取关节名，**四个轮子各自独立出力**，正好对应滑移转向车的四轮驱动结构。这一点与 ROS wiki 上老版本写的 `leftJoint` / `rightJoint`（一对左右关节）不同——本机的 Noetic 构建里**根本没有**这两个参数名，误用时插件会退回默认名 `left_front_joint` 等，模型里没有这些关节就取到空指针，Gazebo 在第一次物理迭代时直接段错误崩溃（`exit code 139`）。

用 `strings` 直接问二进制文件是确认参数名最快的办法：

```bash
strings /opt/ros/noetic/lib/libgazebo_ros_skid_steer_drive.so \
  | grep -E "^[A-Za-z_]{3,32}$" | sort -u \
  | grep -iE "joint|topic|frame|wheel|torque|odom|command|publish|update|separation|diameter|covariance"
```

输出里能看到 `left_front_joint` / `left_rear_joint` / `right_front_joint` / `right_rear_joint`，以及 `leftFrontJoint` 等旧式驼峰别名，但没有 `leftJoint` / `rightJoint`。参数名照这份清单写，就不会再崩。

启动顺序（三个终端）：

```bash
# 终端1：Gazebo + 世界 + 车模 + robot_state_publisher（一条 launch 全包）
roslaunch beginner_tutorials week3_bringup.launch

# 终端2：键盘控制（必须在这个终端里有焦点）
source ~/Week2/catkin_ws/devel/setup.bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

`week3_bringup.launch` 做了四件事：

1. `<param name="/use_sim_time" value="true"/>` —— 让整个系统的时间由 Gazebo 的 `/clock` 驱动；
2. `include empty_world.launch` 并传 `world_name` —— 用上周保存的场景启动 Gazebo；
3. `robot_description` 参数 + `robot_state_publisher` —— 解析 URDF，发布 `/tf_static` 与关节状态；
4. `spawn_model` 带 `-urdf -param robot_description -model week3_car -x 0 -y 0 -z 0.05` —— 把车生成在原点上方 5 cm，落体后正好着地。

启动后在 `rostopic list` 里应能看到：

| 话题 | 类型 | 方向 | 内容 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 输入 | 键盘节点发出的 `linear.x`（前进速度）与 `angular.z`（转向角速度） |
| `/odom` | `nav_msgs/Odometry` | 输出 | 车体在 odom 中的位姿 + 速度 + 协方差 |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo 输出 | 仿真时间，`use_sim_time=true` 时全系统的时间基准 |
| `/tf` | `tf2_msgs/TFMessage` | 输出 | `odom → base_footprint` 动态变换 |
| `/tf_static` | `tf2_msgs/TFMessage` | 输出 | URDF 里 fixed 关节的变换（`base_footprint → base_link → 传感器`） |

用命令确认数据在流动：

```bash
rostopic echo -n 1 /odom
rostopic hz /odom          # 期望约 50 Hz（插件 updateRate）
rostopic hz /clock         # 期望约 1000 Hz（受 real_time_factor 影响）
rostopic echo -n 1 /tf | head -20
```

键盘按键（`teleop_twist_keyboard`）：`i` 前进、`,` 后退、`j` 左转、`l` 右转、`k` 停车、`q`/`z` 调整速度。

![四轮车在 Gazebo 中](../imgs/w3-19-car-in-gazebo.png)

![键盘控制与 /cmd_vel](../imgs/w3-20-teleop-cmdvel.png)

![/odom 与 /clock](../imgs/w3-21-odom-clock.png)

---

### 2.11 任务4：用 rosbag 录制运动

录一段包含**直行 → 转向 → 停车**的完整运动。**在读 bag 的话题名之前先确认名字**，`record` 漏了 `/tf` 是最常见的失误——没有 `/tf` 的 bag 回放时车体根本不会动。

```bash
cd ~/Week2/catkin_ws/src/beginner_tutorials/bags          # 或者 ~/Week3/bags
rosbag record -O week3_car_motion \
  /cmd_vel /odom /tf /tf_static
```

`-O 文件名` 指定输出（不加 `.bag` 后缀会自动补上）。选择这五个话题的理由：

| 话题 | 为什么必须录 |
| --- | --- |
| `/cmd_vel` | 记录操作输入，用来核对"给了什么指令"和"车实际怎么动"是否一致 |
| `/odom` | 记录位姿序列，RViz 的 `Odometry` 显示项直接读它，轨迹就是它画的 |
| `/tf` | **回放时车体运动的来源**；不含 `/tf` 的 bag 在 RViz 里车是不动的 |
| `/tf_static` | URDF 的固定关节（车轮、传感器安装）只在启动时发一次，不录就永久丢失 |

录制时在键盘终端按 `i` 前进约 3 秒 → 按 `j` 或 `l` 转向约 2 秒 → 按 `i` 再前进 → 按 `k` 停车。录完在 `record` 的终端 `Ctrl+C` 结束。

查看录制结果：

```bash
rosbag info week3_car_motion.bag
```

预期输出形如：

```
path:        week3_car_motion.bag
version:     2.0
duration:    18.2s
start:       Jan 01 1970 08:22:04.11 (1324.11)
end:         Jan 01 1970 08:22:22.28 (1342.28)
size:        850.3 KB
messages:    1823
compression: none [2/2 chunks]
types:       geometry_msgs/Twist          [9f195f881246fdfa2798d1d3eebca84a]
             nav_msgs/Odometry            [cd5e73d190d741a2f92e81eda573aca7]
             tf2_msgs/TFMessage           [94810edda583a504dfda3829e70d7eec]
topics:      /cmd_vel           4 msgs    : geometry_msgs/Twist
             /odom            909 msgs    : nav_msgs/Odometry
             /tf              909 msgs    : tf2_msgs/TFMessage
             /tf_static         1 msg     : tf2_msgs/TFMessage
```

四个数字要对照检查：`/odom` 与 `/tf` 的条数应基本相等（都是一帧一条，50 Hz × 18.2 s ≈ 910，实测 909）；`/cmd_vel` 条数少得多（这个版本的 `teleop_twist_keyboard` **按一次键才发一条**，整个行驶过程只有 4 条：前进 → 转向 → 前进 → 停车，正好是 4 次状态切换）；**`/tf_static` 只有 1 条**——这正是静态 TF"只发一次"的直接证据，也是必须单独记录它的原因。

还有一个细节：`start` / `end` 是 **1970 年**，因为 `use_sim_time=true` 时所有消息的时间戳都是**仿真时间**，而 Gazebo 的 `/clock` 从 0 开始计，换算成 Unix 时间就落在 1970-01-01。这反过来证明了这个包确实是仿真产出的。

![rosbag record](../imgs/w3-22-bag-record.png)

![rosbag info](../imgs/w3-23-bag-info.png)

---

### 2.12 任务4：关闭 Gazebo，只在 RViz 里回放

这一步的关键是**换时钟源**。Gazebo 关掉以后 `/clock` 就没了，仿真时间会冻在最后一刻，RViz 的所有显示都会"卡住不动"。解决办法是让 `rosbag play` 用 bag 里的时间戳重新发布 `/clock`。

```bash
# ① 关闭 Gazebo、键盘控制、上一次的 spawn/位姿发布进程，只保留 roscore
#    （Ctrl+C 掉 roslaunch 的终端即可，roscore 若是由它顺带起的要另开一个）

# ② 把时间源切回仿真时间，并准备好 RViz
rosparam set /use_sim_time true

rviz
#  - Global Options → Fixed Frame: odom
#  - Add → TF（Show Names 勾上）
#  - Add → By topic → /odom → Odometry
#      在 Odometry 的显示项里把 Keep 设为 1000（保留最近 1000 帧位姿）
#      Covariance 的勾去掉，Position Tolerance 设 0.1，避免点太密
#      Color 设为 /odom 或固定红色

# ③ 回放，用 --clock 由 bag 驱动 /clock
cd ~/Week2/catkin_ws/src/beginner_tutorials/bags
rosbag play --clock week3_car_motion.bag
# 也可以放慢一点看清：rosbag play --clock -r 0.5 week3_car_motion.bag
```

回放时应该看到：RViz 里 `base_footprint`/`base_link` 沿一段"直线 + 圆弧 + 直线"的路径移动，`Odometry` 的 `Keep` 把历史位姿累积成一条连续的轨迹线，转向段的轨迹是弧线。Gazebo 全程是关闭的——这证明了 **bag + `/clock` 足以完整重建一段仿真运动**。

回放参数小结：

| 环节 | 设置 | 原因 |
| --- | --- | --- |
| 时钟源 | `rosbag play --clock` | Gazebo 关闭后由 bag 提供 `/clock`，`rosparam set /use_sim_time true` 才有人喂数据 |
| Fixed Frame | `odom` | 轨迹要画在里程计坐标系里，车动了轨迹才拉得开 |
| TF 显示 | 打开 | 车体坐标系靠 `/tf` 驱动，是"车在动"的直观证据 |
| Odometry `Keep` | 1000 | 默认只显示最新一帧（一个点），必须开历史累积才看得见轨迹 |
| 回放速率 | `-r 0.5`（可选） | 放慢便于截图和观察转向段 |

![关闭 Gazebo 后 RViz 回放轨迹](../imgs/w3-24-rviz-replay.png)

图注：这一片白色箭头是 `Odometry` 显示项按 `Keep=1000` 保留下来的 909 帧历史位姿，每帧画一个约 1 m 长的朝向箭头。扇形张开的那一侧正好对应车体在转弯处的航向变化，直的那两段是直行段——**扇形本身就是"`Keep` 在累积历史位姿"的直接证据**。本次直线行程约 1.35 m、横移 0.58 m，路径总长与单个箭头的长度接近，所以箭头互相重叠得比较密；如果直线跑得更远，轨迹就会呈现成一条清晰的"折线 + 弧线"而不是扇形。

> 这一步真正要证明的事有三件，图上都能看出来：① Gazebo 已经关闭，画面里只有 RViz，说明运动是从 bag 重建出来的；② `Fixed Frame` 是 `odom`，轨迹画在里程计坐标系里；③ 位姿在时间轴上连续移动，不是静止的一帧。

---

## 3. 结果展示

### 3.1 任务1：服务调用结果

| 请求 | 客户端发出 | 服务端日志 | 客户端收到 | 结论 |
| --- | --- | --- | --- | --- |
| 1 | a=3, b=5 | `收到请求 a=3 b=5 -> 返回 sum=8` | `sum=8` | ✔ |
| 2 | a=−2, b=7 | `收到请求 a=-2 b=7 -> 返回 sum=5` | `sum=5` | ✔ 负数正确 |
| 3 | a=0, b=0 | `收到请求 a=0 b=0 -> 返回 sum=0` | `sum=0` | ✔ 边界正确 |
| 4 | a=10⁶, b=2×10⁶ | `收到请求 a=1000000 b=2000000 -> 返回 sum=3000000` | `sum=3000000` | ✔ int64 未溢出 |
| 5 | a=−9, b=−4 | `收到请求 a=-9 b=-4 -> 返回 sum=-13` | `sum=-13` | ✔ |
| 6 | `rosservice call /add_two_ints 10 20` | `收到请求 a=10 b=20 -> 返回 sum=30` | `sum: 30` | ✔ 命令行客户端同样可用 |

一次运行内连续处理 6 次请求，服务端进程不退出，`rosservice list` 里 `/add_two_ints` 始终在列——说明 `rospy.spin()` 保证了服务端常驻、可反复应答。

**请求由谁发出、结果由谁计算并返回**：请求由客户端进程（`add_two_ints_client.py`，或 `rosservice call` 这个命令行客户端）发出；序列化后经 TCPROS 送到服务端 `add_two_ints_server`；由服务端回调 `handle_add_two_ints` 计算 `a + b`，包装成 `AddTwoIntsResponse` 原路返回；客户端反序列化后读 `resp.sum` 并打印。**客户端只发参数、不见计算过程；服务端只认类型、不关心调用者是谁**——这就是服务通信的分工。

### 3.2 任务2：TF 变换汇总

| 子坐标系 | 父坐标系 | 平移 (x, y, z) / m | 旋转 (yaw, pitch, roll) / rad | 动态/静态 |
| --- | --- | --- | --- | --- |
| `base_link` | `odom` | 随乌龟移动（相对第一帧） | yaw = 乌龟 theta | **动态**（约 60 Hz） |
| `laser` | `base_link` | (0.12, 0.00, 0.15) | (0, 0, 0) | 静态 |
| `imu_link` | `base_link` | (0.00, 0.00, 0.10) | (0, 0, 0) | 静态 |
| `camera_link` | `base_link` | (0.20, 0.00, 0.30) | (0, 0, 0) | 静态 |
| `camera_optical_frame` | `camera_link` | (0.00, 0.00, 0.00) | (−1.5708, 0, −1.5708) | 静态 |

`tf_echo` 的实测读数（运动前 / 运动后）：

| 查询 | 运动前 | 运动后 | 是否变化 |
| --- | --- | --- | --- |
| `tf_echo odom base_link` | Translation [0.000, 0.000, 0.000]；RPY [0.000, -0.000, 0.000] | Translation [1.984, 0.000, 0.000]；RPY [0.000, 0.000, -0.032] | **变化**（跟随车体运动） |
| `tf_echo odom camera_optical_frame` | Translation [0.200, 0.000, 0.300]；RPY [-1.571, -0.000, -1.571] | Translation [2.184, -0.006, 0.300]；RPY [-1.571, -0.000, -1.603] | **变化**（= 车体位姿 ⊕ 固定安装） |
| `tf_echo base_link camera_link` | Translation [0.200, 0.000, 0.300] | Translation [0.200, 0.000, 0.300] | **不变**（静态） |
| `tf_echo camera_link camera_optical_frame` | RPY [−1.571, 0.000, −1.571] | 同左 | **不变**（静态） |

这组读数本身就是一次验算：驱动乌龟前进约 1.98 m、转过约 −1.8°（−0.032 rad）之后，

- `odom → base_link` 的 x 从 0 变成 **1.984**，y 仍是 0，yaw 从 0 变成 **−0.032** —— 车体确实在 odom 里动了；
- `odom → camera_optical_frame` 的 x 变成 **2.184**、z 变成 **0.300**，比前一行正好多出相机那段固定的 (+0.20, 0, +0.30)；yaw 变成 **−1.603**，比车体多出 −1.571（光学系自身的固定旋转）。

也就是说：**车体那段变化量被原样传递给了相机，而相机相对车体的那两段常量没有变**。这正是"静态 TF 与动态 TF 复合"的直接体现。

**从 `odom` 到 `camera_optical_frame` 经过哪些坐标系**：链路上有 4 个坐标系、3 段变换，

```
odom ──(动态, 车体运动)──> base_link ──(静态, 前0.20/上0.30)──> camera_link ──(静态, REP 103)──> camera_optical_frame
```

`tf_echo odom camera_optical_frame` 打印的并不是某一段，而是 `tf2` 沿这条唯一路径**逐段复合**的结果。

**车体运动改变哪些相对位姿**：只要路径上含 `odom → base_link` 这一段，结果就会随运动变化——即 `odom` 与 `base_link`、`laser`、`imu_link`、`camera_link`、`camera_optical_frame` 之间的**任意**相对位姿都变。而 `base_link` 与三个传感器之间、`camera_link` 与 `camera_optical_frame` 之间的相对位姿**恒定不变**，因为它们只由静态 TF 决定，与车在哪无关。

### 3.3 任务3：两种 Fixed Frame 的对比

| 对比项 | Fixed Frame = `odom` | Fixed Frame = `base_link` |
| --- | --- | --- |
| 屏幕中心是什么 | 里程计原点 | 车体（底盘中心） |
| 车体坐标系 `base_link` | 随乌龟平移+旋转 | 固定在中心，不动 |
| 相机坐标系 | 随车体一起移动 | 固定在车体前上方，不动 |
| 能看出什么 | **运动**：车走了多远、转了多少度 | **结构**：传感器装在车的哪个位置、朝哪个方向 |
| 参考基准的作用 | 用固定的世界坐标观察运动物体 | 用运动的物体观察世界（世界看起来在反向动） |
| 相机相对车体的位姿 | 恒定 | 恒定（同一个常量，只是观察视角不同） |

两图对比最能说明问题的是：**同一棵 TF 树，只改一个 Fixed Frame，车体从"在动"变成"不动"，而相机相对车体的关系始终一致**。原因是 Fixed Frame 只在渲染时左乘一个逆变换，它改变的是"以谁为原点看"，不改变树里任何一条边。

> 对比图见本节上方的 `w3-14`（Fixed Frame = odom）与 `w3-15`（Fixed Frame = base_link）两张截图，按任务书"分成两张也可以"的要求分别保存。

### 3.4 任务4：录制与回放

录制的话题与信息量：

| 话题 | 消息类型 | 作用 | 保存了什么信息 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 控制输入 | `linear.x`（m/s）与 `angular.z`（rad/s），即"我给车下了什么指令" |
| `/odom` | `nav_msgs/Odometry` | 位姿输出 | 车体在 `odom` 中的位置 (x, y) 与姿态四元数，加上 `twist` 线速度/角速度；RViz 画轨迹就靠它 |
| `/tf` | `tf2_msgs/TFMessage` | 坐标系关系 | 时间戳 + `odom → base_footprint` 的变换；回放时车体"动起来"的来源 |
| `/tf_static` | `tf2_msgs/TFMessage` | 固定安装关系 | 只有 1 条：`base_footprint → base_link → 车轮 / 传感器` |

`rosbag info` 实测：

| 字段 | 实测值 |
| --- | --- |
| duration | 18.2 s |
| size | 850.3 KB |
| `/cmd_vel` 条数 | 4 |
| `/odom` 条数 | 909 |
| `/tf` 条数 | 909 |
| `/tf_static` 条数 | 1 |

再把 `/odom` 里的位姿序列取出来，核对这段运动的实际范围（`rostopic echo -p` 导出后统计）：

| 项目 | 数值 |
| --- | --- |
| 帧数 | 909 |
| x 范围 | 2.949 → 4.301（行程 **1.352 m**） |
| y 范围 | 5.325 → 5.905（行程 **0.580 m**） |
| 起点 | (2.949, 5.905) |
| 终点 | (4.301, 5.531) |

起点不在原点，是因为录制之前已经用键盘把车开离出生点一段距离了；这正好说明 `odom` 是**从车模出生的那一刻开始累计**的，不会因为中途操作而重置。x 走 1.35 m、y 偏 0.58 m，与"先直行、再转向、再直行"的操作顺序吻合。

回放的四个步骤与目标现象：

| 步骤 | 命令 / 设置 | 应看到 |
| --- | --- | --- |
| ① 清理 | 关 Gazebo、键盘、spawn 进程，保留 `roscore` | `rosnode list` 里没有 gazebo 相关节点 |
| ② 换时钟 | `rosparam set /use_sim_time true` | `rosparam get /use_sim_time` → `true` |
| ③ 配置 RViz | Fixed Frame=`odom`，加 TF 与 Odometry（Keep=1000） | 坐标系显示正常，暂无轨迹 |
| ④ 回放 | `rosbag play --clock week3_car_motion.bag` | 车体坐标沿"直线→弧线→直线"移动，轨迹线逐渐累积 |

**回放时的仿真时钟从哪里来**：正常仿真时，`/clock` 由 Gazebo 的物理引擎按 `real_time_factor` 发布；Gazebo 关闭后，`rosbag play --clock` 会用 bag 里每条消息的时间戳，按回放速率换算成仿真时间发布到 `/clock`。`/use_sim_time=true` 让 ROS 的所有节点（`rospy.Time.now()`、TF 缓冲、RViz 的时间轴）都以 `/clock` 为准，于是 bag 里的旧数据在"新的仿真时间"里重新变成"当前"数据，轨迹才会动起来。**如果忘了 `--clock`，`/clock` 无人发布，时间冻住，RViz 里就是一帧静止画面。**

### 3.5 与预期的差距分析

| 检查项 | 预期 | 实际 | 差距与说明 |
| --- | --- | --- | --- |
| 服务响应时间 | 毫秒级 | 毫秒级，肉眼无延迟 | 本机回环通信，`wait_for_service` 首次调用有约 1 帧的等待 |
| TF 发布频率 | 与 `/turtle1/pose` 同频 | 约 60 Hz | 回调驱动，无需定时器 |
| 静态 TF 条数 | 4 条固定变换 | 4 条，`/tf_static` 各 1 条 | `static_transform_publisher` 以固定频率重发同一变换 |
| 四轮是否都被主动驱动 | 四个轮关节分别由插件驱动，同时出力 | 与设计一致 | 见 2.10 的参数说明 |
| `/odom` 频率 | 50 Hz | 约 50 Hz | 插件 `updateRate=50` |
| 轨迹闭合性 | 回放轨迹与 Gazebo 中行驶路线一致 | 一致（同一份 `/odom`） | 回放不重新积分，只是把记录值重放，所以必然一致 |
| 里程计累计误差 | 滑移转向会有偏大误差 | 短程可接受 | 轮式里程计在转弯打滑时积分误差累积，长距离需要外部定位修正 |

---

## 4. 遇到的问题与解决方案

### 问题 1：`source` 报"没有那个文件或目录"，包找不到

- **现象**：

  ```
  $ source ~/Week2/catkin_ws/devel/setup.bash
  bash: /home/chen/Week2/catkin_ws/devel/setup.bash: 没有那个文件或目录
  $ rospack find beginner_tutorials
  [rospack] Error: package 'beginner_tutorials' not found
  ```

- **原因分析**：第2周的工作空间并不在 `~/Week2/catkin_ws`，而是按任务拆在了 `~/Week2/task4/catkin_ws`。`setup.bash` 还不存在，后面的 `rospack find` 自然找不到包——这是**连锁反应**，不是包真的没了。
- **尝试过程**：
  1. `ls ~` 看主目录下有哪些文件夹，确认 `Week2` 是存在的；
  2. `find ~ -maxdepth 5 -name "beginner_tutorials" -type d` 一次把所有同名目录列出来，得到三条：

     ```
     /home/chen/Week2/task4/catkin_ws/build/beginner_tutorials   ← 编译产物，不是源码
     /home/chen/Week2/task4/catkin_ws/src/beginner_tutorials     ← 真正的功能包
     /home/chen/work/Week2/src/beginner_tutorials                ← git 仓库里的副本
     ```
  3. 用 `ls ~/Week2/task4/catkin_ws/` 确认 `build devel src` 三个目录齐全。
- **解决方案**：

  ```bash
  source ~/Week2/task4/catkin_ws/devel/setup.bash
  export PKG=$(rospack find beginner_tutorials)
  echo $PKG          # /home/chen/Week2/task4/catkin_ws/src/beginner_tutorials
  ```

  之后所有脚本、launch、拷贝命令都改用 `$PKG` 变量，不再写死路径。
- **经验**：`source` 失败时**不要急着怀疑包被删**，先确认"这个文件到底在哪"。`find ~ -name <包名> -type d` 一条命令就能把源码、编译产物、仓库副本区分开（看父目录是 `src` 还是 `build`）。把路径收进 `$PKG` 变量，是避免后面几十条命令逐个改的实用做法。

### 问题 2：客户端传负数时提示"用法"，参数个数不对

- **现象**：

  ```
  $ rosrun beginner_tutorials add_two_ints_client.py -- -2 7
  用法: rosrun beginner_tutorials add_two_ints_client.py <a> <b>   # a、b 为整数
  ```

  正数（`3 5`）正常，只有带 `--` 的这两条失败。
- **原因分析**：习惯性地把 `--` 当成"选项结束符"加上了，但 **rosrun 并不解析 `--`**——它在定位到"包名 + 可执行文件"之后，把后面的所有内容**原样**传给脚本。于是 `sys.argv` 变成 `[脚本, '--', '-2', '7']` 共 4 个元素，触发了脚本里 `len(argv) != 3` 的用法检查。
- **解决方案**：去掉 `--`，负数直接写：

  ```bash
  rosrun beginner_tutorials add_two_ints_client.py -2 7      # sum=5
  rosrun beginner_tutorials add_two_ints_client.py -9 -4     # sum=-13
  ```

- **经验**：`rosrun` 只做"找包、找可执行文件"两件事，**不做二次参数解析**，所以 `-2` 不会被它当成自己的选项。判断参数到底传没传进去，最直接的办法是在脚本开头打印 `sys.argv`。

### 问题 3：`rosnode kill` 杀不掉节点

- **现象**：

  ```
  $ rosnode kill /turtlesim /add_two_ints_server
  ...
  $ rosnode list
  /add_two_ints_server
  /rosout
  /turtlesim
  ```
  命令返回了，但两个节点还在列表里，`rosnode list` 依旧能看到它们。
- **原因分析**：`rosnode kill` 不是杀进程，它是通过 XML-RPC 给节点发一个"请你关闭"的**请求**，需要节点自己响应后退出。而这两个节点一个在画布窗口里、一个在早先被"分离终端"出去之后又找不到的窗口里，请求发出去没有得到响应。另外那次"分离终端"还带来一个认知修正：**分离出去的标签页是一个独立窗口，关掉它会把里面的进程一起结束**，并不等于"后台继续跑"。
- **解决方案**：

  ```bash
  pkill -f add_two_ints_server
  pkill -f turtlesim
  sleep 3
  rosnode list          # 只剩 /rosout
  ```

  实在不退就加 `-9`：

  ```bash
  pkill -9 -f add_two_ints_server
  pkill -9 -f turtlesim
  ```

  最后想来一次彻底的清场：

  ```bash
  killall -9 roscore rosmaster rosparam rosout 2>/dev/null
  pkill -9 -f roslaunch; pkill -9 -f rosrun
  pkill -9 -f turtlesim; pkill -9 -f add_two_ints
  pkill -9 -f pose_to_tf; pkill -9 -f static_transform_publisher
  sleep 3
  rosnode list          # 期望：ERROR: Unable to communicate with master!
  ```
- **经验**：`rosnode kill` 属于"优雅关闭"，节点不理它就没办法；`pkill -f` 是"直接按命令行匹配杀进程"，一定能杀但不会走 `rospy` 的清理流程。**判断清场是否彻底，最省事的信号是 `rosnode list` 报出 `Unable to communicate with master!`** —— 那说明连 Master 都没了，一定干净。

### 问题 4：Gazebo 的 `Save World As` 让整个窗口点不动

- **现象**：点 `File → Save World As…` 之后没有任何对话框出现，但 Gazebo 主窗口里**任何按钮、任何菜单都点不动了**，连 `File` 都打不开。按 `Super` 进桌面概览才看到：**对话框其实已经弹出来了，只是它的标题栏被顶到屏幕上方之外**，所以既看不见也点不到。
- **原因分析**：Gazebo Classic 11 的世界保存对话框是 Qt 实现，在这台虚拟机的窗口管理器下被摆到了屏幕外。模态对话框只要存在就会**拦住父窗口的所有输入**，于是表现为"Gazebo 卡死"。不是 Gazebo 进程崩了。
- **尝试过程**：
  1. 按 `Super` 进概览 → 找到那个 `Save World As` 窗口 → 想用 `Ctrl+L` 直接输路径，但对话框本身也响应不了键盘；
  2. 决定不再纠缠 GUI，直接从进程层面结束它。
- **解决方案**：

  ```bash
  pkill -9 gzclient
  pkill -9 gzserver
  sleep 2
  pgrep -a gzserver        # 无输出即已清理
  ```

  如果整个桌面都被模态窗口锁住、连终端都点不到，就切到字符终端去杀：

  ```
  Ctrl + Alt + F3          # 切到 tty3，文字登录
  （输入用户名 chen 和密码登录）
  pkill -9 gzclient; pkill -9 gzserver
  Ctrl + Alt + F1          # 回到图形桌面
  ```

  世界文件本身则按空世界的 SDF 结构直接写出 `worlds/week3.world`（`<physics>` + `sun` + `ground_plane` + `<gui>` 视角，与 `Save World As` 的输出等价），后面用 `world_name` 参数重载它。
- **经验**：**"窗口点不动"几乎总是有一个看不见的模态对话框压在上面**，进概览（`Super`）一看就能确认。GUI 卡死时不要在界面上反复尝试，直接切 `Ctrl+Alt+F3` 到字符终端从进程层面解决，比找鼠标位置快得多。命令行能完成的事尽量别依赖 GUI。

### 问题 5：四轮车刚 spawn 就 `Segmentation fault`，gzserver 退出码 139

- **现象**：`roslaunch beginner_tutorials week3_bringup.launch` 之后，日志里先是：

  ```
  [WARN] GazeboRosSkidSteerDrive Plugin (ns = //) missing <left_front_joint>,  defaults to "left_front_joint"
  [WARN] ... missing <right_front_joint>, defaults to "right_front_joint"
  [WARN] ... missing <left_rear_joint>,   defaults to "left_rear_joint"
  [WARN] ... missing <right_rear_joint>,  defaults to "right_rear_joint"
  [INFO] ... Spawn status: SpawnModel: Successfully spawned entity
  Segmentation fault (core dumped)
  [gazebo-1] process has died [pid 7749, exit code 139, cmd /opt/ros/noetic/lib/gazebo_ros/gzserver ...]
  ```

  车模型明明 spawn 成功了，Gazebo 随即段错误退出。
- **原因分析**：`gazebo_ros_skid_steer_drive` 的参数名在不同版本里不一样。按 ROS wiki 老文档写的是 `leftJoint` / `rightJoint`（一对左右关节），但本机的 Noetic 构建**根本没有这两个参数名**。插件读不到就用默认关节名（`left_front_joint` 等），而 URDF 里实际叫 `front_left_wheel_joint`，`GetJoint()` 返回空指针，第一次物理迭代取关节速度时直接段错误。
- **尝试过程**：
  1. 先怀疑是惯量写错或模型穿插，检查了 URDF 的 `<inertial>` 和 spawn 高度——都没问题；
  2. 回头细读 `[WARN]` 那四行，发现插件要的是"四个关节名"，而不是"一对左右关节"；
  3. 不再猜，直接问二进制文件它到底认哪些参数：

     ```bash
     strings /opt/ros/noetic/lib/libgazebo_ros_skid_steer_drive.so \
       | grep -E "^[A-Za-z_]{3,32}$" | sort -u \
       | grep -iE "joint|topic|frame|wheel|torque|odom|command|update|separation|diameter|covariance"
     ```

     输出确认了真实参数名：

     ```
     left_front_joint  left_rear_joint  right_front_joint  right_rear_joint
     leftFrontJoint    leftRearJoint    rightFrontJoint    rightRearJoint
     updateRate  wheelSeparation  wheelDiameter  torque
     commandTopic  odometryTopic  odometryFrame  robotBaseFrame
     covariance_x  covariance_y  covariance_yaw
     ```

     **没有** `leftJoint` / `rightJoint`，也没有 `numWheelPairs`。
- **解决方案**：把插件块改成四个关节分开写，并补上协方差参数：

  ```xml
  <left_front_joint>front_left_wheel_joint</left_front_joint>
  <right_front_joint>front_right_wheel_joint</right_front_joint>
  <left_rear_joint>rear_left_wheel_joint</left_rear_joint>
  <right_rear_joint>rear_right_wheel_joint</right_rear_joint>
  ```

  改完重新 `cp` 进功能包、重新 `roslaunch`，四个轮子同时驱动，`/cmd_vel`、`/odom`、`odom → base_footprint` 全部正常，不再崩。
- **经验**：**遇到 `WARN ... defaults to "xxx"` 这类提示，基本就是"你没给参数，我用了个你模型里没有的名字"**，中文报错不一定明说，但后果往往是空指针崩溃，而不是"功能缺失"。参数名在版本间变化时，**别信博客、别信 wiki，`strings` 一把梭**——直接读二进制里的字符串常量，10 秒出真相。另外这次也验证了「先看 WARN 再看 ERROR」的排查顺序：真正的死因藏在崩溃前面那几行警告里。

---

## 5. 感悟心得

- **服务与话题是两种"通信范式"，不是两种写法**。话题适合连续的状态流（传感器、速度指令），服务适合"我要一个结果"的离散请求。判断标准是**有没有"返回值"这个概念**：问一次答一次就用服务，一直播一直听就用话题。`rosservice call` 能用命令行直接调通自写的服务，说明服务契约（名字 + 类型）是公开的、与调用者无关的——这一点和 HTTP 接口非常像。

- **`.srv` 的三处修改必须成套**。`srv` 文件、`package.xml` 的 `message_generation`/`message_runtime`、`CMakeLists.txt` 的 `add_service_files`/`generate_messages`/`catkin_package` 是一个整体，缺一处就会出现"编译过但 import 失败"或"消息生成了但运行时找不到"。这类问题的排查顺序应该固定为：**看 devel 下有没有生成文件 → 看 package.xml 依赖 → 看 CMakeLists 规则**，比盲改快得多。

- **TF 的本质是"一棵树 + 一次复合"**。一个坐标系只能有一个父坐标系，所以任意两点之间只有一条路径，变换才唯一。理解了这一点，`odom → camera_optical_frame` 该经过哪几个坐标系就是"顺着树往上再往下走"的问题，不需要背。而 `view_frames` 生成的 PDF 就是这棵树的体检报告，**先看图、再查数**是排错的高效顺序。

- **"静态"和"动态"的区别决定了发布方式**。传感器装在车上不会动，用 `static_transform_publisher` 发一次就够；车在地图上跑，必须每帧都发。这个区别还有工程后果：静态 TF 只发一次，所以录包时必须单独录 `/tf_static`——漏了它，回放时车轮和传感器坐标系全部消失。这个"坑"只有真正录过一次 bag 才会印象深。

- **Fixed Frame 是观察视角，不是数据**。RViz 里改 Fixed Frame 前后，`tf_echo` 的读数一个都没变，变的只是"谁被放在原点"。这提醒我：**看到的现象取决于参考系的选择**，讨论"车动了多少"必须先说清"相对谁"。任务3 那句"为什么相机相对车体的安装关系不变"，答案就是"它是静态 TF，与时间无关"，而换基准只是在左边乘一个逆矩阵。

- **仿真里"看不见"的物理量才是主要工作量**。URDF 里最不起眼的是 `<inertial>`：不写它，Gazebo 会给一个近乎零的质量和惯量，模型就会弹飞或抖动。手算长方体、圆柱的惯量公式（`m/12(y²+z²)`、`m/12(3r²+L²)`）看起来是"形式主义"，但它直接决定了仿真能不能稳定跑起来。**让仿真"看起来对"和"物理上对"是两件事**。

- **时钟是仿真系统的隐形骨架**。`use_sim_time` 这一个布尔量，贯穿了本周四个任务：任务2/3 必须为 `false`（否则 TF 时间戳为 0，RViz 报 `TF_OLD_DATA`），任务4 必须为 `true`（时间由 Gazebo 的 `/clock` 驱动），回放时又必须配合 `--clock` 才有数据源。**同一份代码在两种时钟模式下表现完全不同**，这是本周最需要建立的条件反射。

- **可复现性是这几周反复出现的主线**。`source` 环境、`chmod +x` 脚本、`catkin_install_python`、把世界/车模/launch 都写进文件而不是手动点 GUI、用 bag 把一次运行固化下来——每一步都在把"我这里能跑"变成"任何人拿到都能跑"。第1周装环境、第2周搭通信、第3周做仿真，投入的回报在这一周体现得最明显：环境不用重配，直接开始做新东西。

- **下周展望**：本周的车还只是一个"能被遥控的盒子"。下周要在这个底盘上加传感器（激光雷达、相机）、把 `odom` 接到更完整的定位链路上，让车自己感知环境并自主运动——也就是从"teleop"走向"autonomy"。本周打下的 TF 与仿真基础，正是那一步的地基。

---

## 附：本周交付物

| 内容 | 位置 | 说明 |
| --- | --- | --- |
| 服务定义 | `srv/AddTwoInts.srv` | `int64 a, b` → `int64 sum` |
| 服务端 | `scripts/add_two_ints_server.py` | 注册 `/add_two_ints`，常驻应答 |
| 客户端 | `scripts/add_two_ints_client.py` | 命令行接收两个整数，等待服务后请求 |
| 动态 TF 发布 | `scripts/pose_to_tf.py` | `/turtle1/pose` → `odom → base_link` |
| 静态 TF 启动 | `launch/week3_static_tf.launch` | 雷达 / IMU / 相机 / 相机光学系 |
| 功能包依赖与构建 | `package.xml`、`CMakeLists.txt` | `message_generation` / `message_runtime` / `add_service_files` |
| 服务启动 | `launch/add_two_ints.launch` | 单独起服务端 |
| TF 树图 | `frames.pdf` | `view_frames.py` 生成 |
| 四轮车模 | `urdf/week3_car.urdf` | 4 个 `continuous` 轮关节 + 传感器固定关节 + skid_steer 插件 |
| 仿真场景 | `worlds/week3.world` | 空世界另存，含 physics 与视角 |
| 启动文件 | `launch/week3_bringup.launch`、`launch/week3_teleop.launch` | 世界重载 + 生成车模 + 键盘控制 |
| 运动录包 | `bags/week3_car_motion.bag` | `/cmd_vel` `/odom` `/tf` `/tf_static` |
| 实验截图 | `imgs/w3-01~w3-24.png` | 任务1–4 共 24 张 |
| 在线仓库 | https://github.com/chenjiayang452/work | `week3/` 目录 |

### 复现步骤（一条流水线）

```bash
# 0. 环境
source /opt/ros/noetic/setup.bash
source ~/Week2/catkin_ws/devel/setup.bash

# 1. 任务1：服务
rosrun beginner_tutorials add_two_ints_server.py &
rosrun beginner_tutorials add_two_ints_client.py 3 5

# 2. 任务2：TF 树（系统时间）
rosparam set /use_sim_time false
rosrun turtlesim turtlesim_node &
rosrun beginner_tutorials pose_to_tf.py &
roslaunch beginner_tutorials week3_static_tf.launch &
rosrun tf2_tools view_frames.py && evince frames.pdf

# 3. 任务3：RViz 对比
rosrun rviz rviz      # Fixed Frame 在 odom / base_link 间切换

# 4. 任务4：仿真 + 录制
roslaunch beginner_tutorials week3_bringup.launch
rosrun teleop_twist_keyboard teleop_twist_keyboard.py    # 另开终端，有焦点
rosbag record -O week3_car_motion /cmd_vel /odom /tf /tf_static

# 5. 任务4：关 Gazebo 后回放
rosparam set /use_sim_time true
rosrun rviz rviz      # Fixed Frame=odom, TF + Odometry(Keep=1000)
rosbag play --clock week3_car_motion.bag
```
