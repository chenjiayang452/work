cmake_minimum_required(VERSION 3.0.2)
project(beginner_tutorials)

## 编译期依赖：本学期新增 message_generation（生成 .srv 的类型）
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  turtlesim
  message_generation
)

## ① 声明要编译的服务文件。srv/AddTwoInts.srv 会被 message_generator 处理，
##    在 devel/lib/python3/dist-packages/beginner_tutorials/srv/ 下生成
##    _AddTwoInts.py，于是脚本里可以 from beginner_tutorials.srv import AddTwoInts
add_service_files(
  FILES
  AddTwoInts.srv
)

## ② 生成消息/服务的头文件与 Python 模块；DEPENDENCIES 里写字段用到的包
generate_messages(
  DEPENDENCIES
  std_msgs
)

## ③ 运行期导出：message_runtime 必须写进 CATKIN_DEPENDS，
##    否则下游包 / 运行时找不到生成的服务类型
catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs turtlesim message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## ④ 安装 Python 脚本：让 catkin_make install 之后 rosrun 依然能找到它们
catkin_install_python(PROGRAMS
  scripts/add_two_ints_server.py
  scripts/add_two_ints_client.py
  scripts/pose_to_tf.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
