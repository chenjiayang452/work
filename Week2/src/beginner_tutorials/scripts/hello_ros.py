#!/usr/bin/env python3
import rospy

if __name__ == '__main__':
    rospy.init_node('hello_ros')
    rospy.loginfo("Hello, ROS! 我的第一个节点已启动")
