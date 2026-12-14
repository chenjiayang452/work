#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week3 任务2：把 turtlesim 的位姿转成 odom -> base_link 的动态 TF。

要点：
1. 订阅 /turtle1/pose（turtlesim/Pose），用其中的 (x, y, theta) 描述车体平面运动；
2. 以**第一帧**的 (x, y) 作为平移原点，之后的平移量都是相对该点的增量；
3. 偏航角取乌龟当前的 theta，绕 z 轴转动，z 方向平移恒为 0（车体在地面上运动）；
4. 时间戳取**当前 ROS 时间**（rospy.Time.now()），不能用 0，否则 RViz 会报
   TF_OLD_DATA / 时间戳过期，坐标系一闪一闪或干脆不显示。
"""
import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from turtlesim.msg import Pose


class PoseToTf(object):
    """把 /turtle1/pose 广播为 odom -> base_link 的 TF。"""

    def __init__(self):
        rospy.init_node("pose_to_tf")

        # 第一帧位姿：作为 odom 原点，只记录一次
        self.origin = None

        # tf2 的广播器（Noetic 推荐用 tf2_ros，不要再用老的 tf.broadcaster）
        self.broadcaster = tf2_ros.TransformBroadcaster()

        # 复用一个 TransformStamped，避免每帧都新建对象
        self.tf_msg = TransformStamped()
        self.tf_msg.header.frame_id = "odom"        # 父坐标系
        self.tf_msg.child_frame_id = "base_link"    # 子坐标系

        self.sub = rospy.Subscriber("/turtle1/pose", Pose, self.pose_callback,
                                    queue_size=10)
        rospy.loginfo("[pose_to_tf] 已订阅 /turtle1/pose，开始发布 odom -> base_link")

    def pose_callback(self, msg):
        # ① 记录第一帧，作为 odom 原点
        if self.origin is None:
            self.origin = (msg.x, msg.y, msg.theta)
            rospy.loginfo("[pose_to_tf] 第一帧位姿(设为 odom 原点): "
                          "x0=%.3f y0=%.3f theta0=%.3f",
                          msg.x, msg.y, msg.theta)

        # ② 相对第一帧的平面增量
        dx = msg.x - self.origin[0]
        dy = msg.y - self.origin[1]
        # turtlesim 初始朝向为 0，故直接用当前 theta 即“相对第一帧的偏航角”；
        # 若初值不为 0，这里应写成 msg.theta - self.origin[2]，
        # 否则第一帧不是恒等变换。
        yaw = msg.theta

        # ③ 填平移（右手系，x 前、y 左、z 上；平面运动 z 恒为 0）
        self.tf_msg.header.stamp = rospy.Time.now()
        self.tf_msg.transform.translation.x = dx
        self.tf_msg.transform.translation.y = dy
        self.tf_msg.transform.translation.z = 0.0

        # ④ 填旋转：只有绕 z 轴的偏航，四元数退化为 (0, 0, sin(yaw/2), cos(yaw/2))
        self.tf_msg.transform.rotation.x = 0.0
        self.tf_msg.transform.rotation.y = 0.0
        self.tf_msg.transform.rotation.z = math.sin(yaw / 2.0)
        self.tf_msg.transform.rotation.w = math.cos(yaw / 2.0)

        self.broadcaster.sendTransform(self.tf_msg)


if __name__ == "__main__":
    try:
        PoseToTf()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
