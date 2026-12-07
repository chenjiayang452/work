# Week2 实验报告：Linux 基础 + Python 开发环境 + ROS1 Noetic 安装与入门

| 项目 | 内容 |
|---|---|
| 组号 | 第4组 |
| 姓名 | 陈嘉洋 |
| 学号 | 2025020019 |
| 专业班级 | DT1 |
| 实验日期 | 2026-12-07 |
| GitHub 仓库 | https://github.com/chenjiayang452/work |

---

## 一、实验环境

| 项目 | 配置 |
|---|---|
| 宿主机 | Windows（VirtualBox 虚拟机） |
| 虚拟机 | Oracle VM VirtualBox，主机名 `chen-VirtualBox` |
| 操作系统 | Ubuntu 20.04 LTS（focal），内核 `5.x`，x86_64 |
| 处理器 / 内存 | 2核 / 40GB |
| 磁盘 | 29 GB，可用约 17 GB |
| Python | 3.8.10（系统自带 `python3`） |
| ROS 版本 | ROS1 Noetic（`ros-noetic-desktop-full`，共安装 234 个 ROS 包） |
| 安装源 | 清华镜像 `mirrors.tuna.tsinghua.edu.cn` |

环境确认命令与输出（可附截图）：

```bash
uname -a        # Linux chen-VirtualBox 5.x ... x86_64 GNU/Linux
lsb_release -a  # Ubuntu 20.04.x LTS
nproc && free -h && df -h
```

---

## 二、任务 1：Linux 基础命令练习

### 2.1 创建 / 移动 / 删除文件

```bash
cd ~/Week2/task1
mkdir demo && cd demo
touch a.txt b.txt
mkdir sub
echo "hello week2" > a.txt
cp a.txt copy_a.txt
mv copy_a.txt sub/      # 移动到子目录
ls -l . sub/
rm b.txt                # 删除文件
rm -r sub               # 递归删除目录
ls -l
```

**结果观察**：`mv` 后 `sub/` 中出现 `copy_a.txt`；`rm b.txt`、`rm -r sub` 后两者均消失。
`rm` 只能删文件，删目录必须加 `-r`（递归）。

![创建/移动/删除文件](task1/screenshots/01_file_ops.png)

### 2.2 `grep -rn` 搜索关键字

```bash
cd ~/Week2/task1/search_demo
grep -n "ROS" notes.txt   # -n：显示行号（单文件）
grep -r "ROS" .           # -r：递归搜索子目录
grep -rn "ROS" .          # -r + -n：递归 + 行号
```

**`-r` 与 `-n` 的作用**：

- `-n`（`--line-number`）：在每条匹配结果前显示行号，便于定位；
- `-r`（`--recursive`）：递归遍历目录下所有文件，能搜到 `deep/inner/other.txt` 这类子目录里的内容；
- `-rn` 组合：既递归又带行号，输出格式为 `文件路径:行号:内容`，最适合在大项目中定位关键字。

![grep -rn 对比](task1/screenshots/02_grep.png)

### 2.3 `apt` 安装软件并用 `dpkg -l` 验证

```bash
sudo apt update
sudo apt install -y cowsay
dpkg -l | grep cowsay
cowsay "week2 ok"
```

**验证依据**：`dpkg -l` 输出 `ii  cowsay  3.03+dfsg2-7  all  configurable talking cow`，其中 `ii` 表示已安装（installed）且配置完成。

![apt 安装与 dpkg 验证](task1/screenshots/03_apt.png)

### 2.4 `ps` 查看进程与 `kill` 终止进程

```bash
sleep 600 &
PID=$!
ps aux | grep sleep
kill $PID
sleep 1
ps aux | grep sleep
```

**结果观察**：`kill` 前 `ps` 能看到 `sleep 600` 进程；`kill` 后 shell 提示 `[1]+ 已终止 sleep 600`，再次 `ps` 只剩 `grep` 自身（最后一行是 `grep` 自己，属正常现象）。

**`kill` 与 `kill -9` 的区别**：

- `kill <PID>` 发送 SIGTERM(15)，进程可捕获并优雅退出，是首选方式；
- `kill -9 <PID>` 发送 SIGKILL(9)，不可捕获、强制终止，仅在进程无响应时使用，可能丢失未保存数据。

![ps 与 kill](task1/screenshots/04_ps_kill.png)

---

## 三、任务 2：Python 3 基础编程

环境检查：

```bash
python3 --version   # Python 3.8.10
```

### 3.1 `hello.py`

```python
print("Hello, Python!")
```

运行 `python3 hello.py`，输出 `Hello, Python!`。

![hello.py 运行](task2/screenshots/01_hello.png)

### 3.2 `sum.py`（两数求和）

```python
a = int(input("请输入第一个整数: "))
b = int(input("请输入第二个整数: "))
print(f"{a} + {b} = {a + b}")
```

运行 `python3 sum.py` 两次，记录如下：

| 次数 | 输入 1 | 输入 2 | 预期输出 | 实际输出 |
|---|---|---|---|---|
| 第 1 次 | `2` | `3` | `5` | `2 + 3 = 5` |
| 第 2 次 | `-2` | `5` | `3` | `-2 + 5 = 3` |

**说明**：`input()` 返回的是字符串，必须用 `int()` 转换后才能做算术；第 2 组使用负数输入，验证了程序对负整数同样正确。

![sum.py 两次运行](task2/screenshots/02_sum.png)

---

## 四、任务 3：ROS1 Noetic 安装与配置

### 4.1 安装步骤

```bash
# 1) 添加清华 ROS 镜像源
sudo sh -c 'echo "deb http://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu/ focal main" \
  > /etc/apt/sources.list.d/ros-latest.list'

# 2) 导入 GPG 公钥
sudo apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 \
  --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

# 3) 安装
sudo apt update && sudo apt install -y ros-noetic-desktop-full
```

安装完成后确认包数量：

```bash
dpkg -l | grep -c "ros-noetic"   # 234
```

### 4.2 环境变量配置

```bash
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc
printenv | grep ROS
```

关键变量（截图）：

```
ROS_VERSION=1
ROS_PYTHON_VERSION=3
ROS_PACKAGE_PATH=/opt/ros/noetic/share
ROS_MASTER_URI=http://localhost:11311
ROS_ROOT=/opt/ros/noetic/share/ros
ROS_DISTRO=noetic
```

![ROS 环境变量](task3/screenshots/01_env.png)

### 4.3 验证：roscore 与节点列表

终端 1：

```bash
roscore
```

输出末尾出现 `started core service [/rosout]`，表示 ROS Master 与 `/rosout` 节点启动成功。

![roscore 启动](task3/screenshots/02_roscore.png)

终端 2：

```bash
rosnode list      # /rosout
rosversion -d     # noetic
rostopic list
```

![rosnode list](task3/screenshots/03_rosnode.png)

**说明**：`roscore` 是 ROS 的主节点（Master），负责节点注册与话题匹配；所有节点启动都要向它注册，Master 不在时节点会持续重试注册并报 `Unable to register with master node`。

### 4.4 关于 rosdep

`rosdep init` / `rosdep update` 需要访问 `raw.githubusercontent.com`，本环境网络受限未能完成。本周所有实验只使用 ROS 自带的 `std_msgs`、`geometry_msgs`，不依赖 rosdep 安装外部依赖，因此不影响任务 4、5 的完成。

---

## 五、任务 4：catkin 工作空间与功能包、发布者/订阅者

### 5.1 工作空间与编译

```bash
mkdir -p ~/Week2/task4/catkin_ws/src
cd ~/Week2/task4/catkin_ws
catkin_make
```

编译成功后把工作空间加入环境：

```bash
echo "source ~/Week2/task4/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

![catkin_make 编译](task4/screenshots/01_catkin_make.png)

**工作空间结构**：

```
catkin_ws/
├── build/     # 编译中间文件（cmake 缓存）
├── devel/     # 开发空间，存放 setup.bash 与可执行入口
├── logs/      # 编译日志
└── src/       # 源码空间，功能包放这里
```

### 5.2 创建功能包

```bash
cd ~/Week2/task4/catkin_ws/src
catkin_create_pkg beginner_tutorials std_msgs rospy roscpp
cd beginner_tutorials && mkdir -p scripts && ls -l
```

生成 `CMakeLists.txt`、`package.xml`、`include/`、`src/`，并手动补建 `scripts/` 存放 Python 节点。

依赖说明：`std_msgs` 提供 `std_msgs/String` 消息类型；`rospy` 是 Python 客户端库；`roscpp` 是 C++ 客户端库。

![功能包结构](task4/screenshots/02_pkg.png)

### 5.3 HelloWorld 节点

`scripts/hello_ros.py`：

```python
#!/usr/bin/env python3
import rospy

if __name__ == '__main__':
    rospy.init_node('hello_ros')
    rospy.loginfo("Hello, ROS! 我的第一个节点已启动")
```

```bash
chmod +x scripts/hello_ros.py
rosrun beginner_tutorials hello_ros.py
```

**注意**：首行 shebang 必须是 `python3`（Noetic 只支持 Python3），否则报 `bad interpreter`；脚本必须 `chmod +x` 才能被 `rosrun` 直接执行。

![hello_ros 节点运行](task4/screenshots/03_hello_ros.png)

### 5.4 发布者 talker 与订阅者 listener

`scripts/talker.py`：

```python
#!/usr/bin/env python3
import rospy
from std_msgs.msg import String

def talker():
    pub = rospy.Publisher('chatter', String, queue_size=10)
    rospy.init_node('talker', anonymous=True)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        hello_str = "hello world %s" % rospy.get_time()
        rospy.loginfo(hello_str)
        pub.publish(hello_str)
        rate.sleep()

if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
```

`scripts/listener.py`：

```python
#!/usr/bin/env python3
import rospy
from std_msgs.msg import String

def callback(data):
    rospy.loginfo(rospy.get_caller_id() + "I heard %s", data.data)

def listener():
    rospy.init_node('listener', anonymous=True)
    rospy.Subscriber("chatter", String, callback)
    rospy.spin()

if __name__ == '__main__':
    listener()
```

`CMakeLists.txt` 末尾追加：

```cmake
catkin_install_python(PROGRAMS
  scripts/hello_ros.py
  scripts/talker.py
  scripts/listener.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
```

![CMakeLists 追加与重新编译](task4/screenshots/04_cmake_line.png)

运行（三个终端）：

```bash
roscore                                    # 终端 1
rosrun beginner_tutorials talker.py        # 终端 2
rosrun beginner_tutorials listener.py      # 终端 3
```

talker 以 10 Hz 打印 `hello world <时间戳>`，listener 打印 `I heard hello world <时间戳>`，两者时间戳对应。

![talker 与 listener 通信](task4/screenshots/05_talker_listener.png)

**关键参数理解**：

- `queue_size=10`：订阅者处理不及时，最多缓存 10 条消息，超出则丢弃最旧的；
- `rospy.Rate(10)` + `rate.sleep()`：以 10 Hz 频率循环发布；
- `rospy.spin()`：让节点保持挂起并等待回调，是订阅者"活着"的关键；
- `rospy.is_shutdown()`：与 `Ctrl+C` 联动，收到中断后循环退出。

### 5.5 rqt_graph 查看通信关系

```bash
rosrun rqt_graph rqt_graph
```

选择 `Nodes/Topics (all)`，取消 `Dead sinks`、`Leaf topics`，可见 `talker → /chatter → listener` 的拓扑关系（图中椭圆为节点、矩形为话题，`/rosout` 是日志聚合节点，所有节点都会向它发布日志）。

![rqt_graph 通信关系](task4/screenshots/06_rqt_graph.png)

### 5.6 `anonymous=True` 的作用（任务书问答）

**问题**：删掉 listener 里的 `anonymous=True` 后再开第二个 listener，观察第一个会怎样。

**作答**：删掉后两个节点名都叫 `/listener`。第二个启动时向 Master 注册同名节点，Master 用新节点覆盖旧节点，第一个 listener 立即收到关机请求并退出，日志显示：

```
[WARN] Shutdown request received.
[INFO] Reason given for shutdown: [new node registered with same name]
```

因此同一时刻只能存在一个 `/listener`。而 `anonymous=True` 会在节点名后追加随机后缀（如 `/listener_58977_1796612007847`），使多个实例可以共存并同时订阅同一话题。

---

## 六、任务 5：Turtlesim 小乌龟

### 6.1 键盘控制

```bash
roscore                                   # 终端 1
rosrun turtlesim turtlesim_node           # 终端 2，弹出仿真窗口
rosrun turtlesim turtle_teleop_key        # 终端 3
```

保持终端 3 焦点，用方向键控制乌龟移动，窗口中留下运动轨迹。

![Turtlesim 键盘控制](task5/screenshots/01_keyboard.png)

### 6.2 查看话题并从终端控制

```bash
rostopic list
```

关键话题：

| 话题 | 方向 | 作用 |
|---|---|---|
| `/turtle1/cmd_vel` | 输入 | 接收速度指令（`geometry_msgs/Twist`） |
| `/turtle1/pose` | 输出 | 发布乌龟位置 (x, y) 与朝向 theta |
| `/turtle1/color_sensor` | 输出 | 背景颜色传感器 |

![话题列表](task5/screenshots/02_topic_list.png)

```bash
rostopic info /turtle1/cmd_vel
```

输出：`Type: geometry_msgs/Twist`；`Subscribers: /turtlesim`。说明 `/turtlesim` 节点订阅该话题接收指令。

![话题详情](task5/screenshots/03_topic_info.png)

从终端发布速度指令：

```bash
rostopic pub -r 2 /turtle1/cmd_vel geometry_msgs/Twist \
  '{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

`-r 2` 表示以 2 Hz 持续发布；`linear.x = 1.0` 表示沿 x 轴前进 1 m/s。乌龟前进，按 `Ctrl+C` 停止。

![rostopic pub 控制](task5/screenshots/04_rostopic_pub.png)

**速度话题完整名称**：`/turtle1/cmd_vel`
**消息类型**：`geometry_msgs/Twist`（含 `linear` 与 `angular` 两个 `Vector3`，分别表示线速度与角速度）

### 6.3 Python 节点画圆

`scripts/draw_circle.py`：

```python
#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist

def draw_circle():
    rospy.init_node('draw_circle', anonymous=True)
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)
    vel = Twist()
    vel.linear.x = 1.0
    vel.angular.z = 1.0
    while not rospy.is_shutdown():
        pub.publish(vel)
        rate.sleep()

if __name__ == '__main__':
    try:
        draw_circle()
    except rospy.ROSInterruptException:
        pass
```

```bash
chmod +x scripts/draw_circle.py
rosservice call /reset                     # 复位并清空轨迹
rosrun beginner_tutorials draw_circle.py
```

![draw_circle 源码](task5/screenshots/05_code.png)

**原理**：同时给定线速度 v 与角速度 ω 时，乌龟做匀速圆周运动，半径 `r = v / ω`。本实验 v = ω = 1.0，故半径为 1 米；turtlesim 画布为 11×11 米，乌龟位于中心 (5.5, 5.5)，半径 1 米不会触碰边界，因此能画出完整闭合的圆。

![画圆轨迹](task5/screenshots/06_circle.png)

---

## 七、问题与解决（排障记录）

| # | 问题现象 | 原因 | 解决方法 |
|---|---|---|---|
| 1 | `sudo apt install` 一直刷 `无法获得锁 /var/lib/dpkg/lock-frontend，锁正由进程 3671 持有` | 系统自动更新 `unattended-upgrade` 正在占用 apt 锁 | `ps -p 3671 -o pid,cmd` 确认后 `sudo systemctl stop unattended-upgrades`、`sudo kill 3671`，再 `sudo dpkg --configure -a` 修复状态并重装；同时 `systemctl disable --now apt-daily*.timer` 避免复发 |
| 2 | 在终端直接敲 `hello.py` 报"未找到命令"，敲 `print("Hello")` 报"未预期的符号" | 误把 Python 代码当作 shell 命令执行 | Python 代码必须写进 `.py` 文件，再用 `python3 文件名.py` 运行 |
| 3 | `rosrun` 报 `Unable to register with master node`，随后 `ROSInitException: Failed to initialize time` | 未启动 `roscore`，或把 `roscore` 与 `rosrun` 放在同一终端且按了 `Ctrl+C` | `roscore` 必须独占一个终端并全程常驻，其他节点在别的终端运行 |
| 4 | `kill <PID>` 报"未预期的符号 newline 附近有语法错误" | `<PID>` 是占位符而不是字面量，`<` 被 bash 当作重定向 | 换成真实 PID，或用 `PID=$!` 捕获后台进程号后 `kill $PID` |
| 5 | 键盘控制时乌龟不动 | 终端失去键盘焦点 | 先用鼠标点击 `turtle_teleop_key` 所在终端再按方向键 |
| 6 | `rostopic pub` 报消息解析失败 | 中文输入法把英文单引号打成中文引号 | 切回英文输入法，重新输入 `'{...}'` |
| 7 | 画圆时乌龟乱走 | 5.2 的 `rostopic pub -r 2` 仍在后台发布，与 Python 节点抢发指令 | 运行 `draw_circle.py` 前先 `Ctrl+C` 停止旧的发布者，并用 `rostopic info` 确认 `Publishers: None` |

---

## 八、总结与心得

1. **环境准备的"坑"最耗时**：apt 锁冲突、镜像源、GPG 公钥，这些和 ROS 本身无关，但会卡住整个流程。我学会了先看进程（`ps`）再动手，而不是盲目删锁文件。
2. **terminal 的生命周期很重要**：`roscore`、发布者、订阅者必须各占一个终端，关掉终端会连带杀掉其中的进程（SIGHUP）。用标签页（`Ctrl+Shift+T`）管理比开多个窗口更安全。
3. **理解了 ROS 的通信模型**：节点不是互相直连，而是通过 Master 注册、通过话题（topic）以发布/订阅方式交换消息。`rqt_graph` 把这个抽象关系画出来，非常直观。
4. **速度指令的物理含义**：`linear.x` 与 `angular.z` 同时非零时，运动轨迹是一个半径 `r = v/ω` 的圆。这让我第一次把"代码里的数值"和"屏幕上乌龟的运动"对应起来。
5. **可复现性**：把环境变量写进 `~/.bashrc`、把脚本放进 `scripts/` 并 `chmod +x`、在 `CMakeLists.txt` 追加 `catkin_install_python`，这些"规范化"的操作让工程能在新终端里稳定复现。

---

## 附录 A：代码与截图清单

| 类别 | 文件 | 说明 |
|---|---|---|
| 代码 | `task2/hello.py` | 输出问候语 |
| 代码 | `task2/sum.py` | 两整数求和 |
| 代码 | `task4/scripts/hello_ros.py` | 第一个 ROS 节点 |
| 代码 | `task4/scripts/talker.py` | 发布者，10 Hz 发布 `/chatter` |
| 代码 | `task4/scripts/listener.py` | 订阅者，回调打印收到的消息 |
| 代码 | `task4/CMakeLists_snippet.txt` | `catkin_install_python` 追加内容 |
| 代码 | `task5/draw_circle.py` | 画圆节点 |
| 截图 | 任务 1：4 张 | 文件操作、grep、apt、ps/kill |
| 截图 | 任务 2：2 张 | hello、sum |
| 截图 | 任务 3：3 张 | 环境变量、roscore、rosnode |
| 截图 | 任务 4：6 张 | 编译、包结构、hello_ros、CMakeLists、收发、rqt_graph |
| 截图 | 任务 5：6 张 | 键盘、话题列表、话题详情、pub、源码、轨迹 |

## 附录 B：仓库目录结构

```
Week2/
├── team_姓名_week2_final.md          # 本报告
├── task1/
│   └── screenshots/                  # 01~04
├── task2/
│   ├── hello.py
│   ├── sum.py
│   └── screenshots/                  # 01~02
├── task3/
│   └── screenshots/                  # 01~03
├── task4/
│   ├── catkin_ws/src/beginner_tutorials/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── scripts/{hello_ros,talker,listener,draw_circle}.py
│   ├── CMakeLists_snippet.txt
│   └── screenshots/                  # 01~06
└── task5/
    ├── draw_circle.py
    └── screenshots/                  # 01~06
```

