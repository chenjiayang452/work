#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week3 任务1：两整数求和的服务客户端。

用法：rosrun beginner_tutorials add_two_ints_client.py <a> <b>
从命令行接收两个整数，等待服务可用后发送请求，并打印返回的结果。
"""
import sys

import rospy
from beginner_tutorials.srv import AddTwoInts

USAGE = "用法: rosrun beginner_tutorials add_two_ints_client.py <a> <b>   # a、b 为整数"


def add_two_ints_client(x, y):
    """阻塞等待服务上线，然后发一次请求，返回 sum；失败返回 None。"""
    # 服务端可能比客户端启动得晚，先等它注册到 Master（超时前会一直阻塞）
    rospy.loginfo("[client] 等待服务 /add_two_ints 上线…")
    rospy.wait_for_service("add_two_ints")
    try:
        # ServiceProxy 相当于“本地函数”，调用它就等于发一次请求
        add_two_ints = rospy.ServiceProxy("add_two_ints", AddTwoInts)
        resp = add_two_ints(x, y)
        return resp.sum
    except rospy.ServiceException as exc:
        rospy.logerr("[client] 服务调用失败: %s", exc)
        return None


def parse_args(argv):
    """解析命令行参数，返回 (a, b)；不合法时返回 None。"""
    if len(argv) != 3:
        print(USAGE)
        return None
    try:
        return int(argv[1]), int(argv[2])
    except ValueError:
        print("参数必须是整数，收到: %r" % (argv[1:],))
        print(USAGE)
        return None


if __name__ == "__main__":
    args = parse_args(sys.argv)
    if args is None:
        sys.exit(1)

    a, b = args
    rospy.init_node("add_two_ints_client")
    result = add_two_ints_client(a, b)
    if result is None:
        sys.exit(1)
    print("请求 a=%d + b=%d，服务端返回 sum=%d" % (a, b, result))
