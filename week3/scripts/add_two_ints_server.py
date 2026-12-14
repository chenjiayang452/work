#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week3 任务1：两整数求和的服务端。

职责：注册 /add_two_ints 服务，收到 AddTwoInts 请求后计算 a + b，
把结果放进 AddTwoIntsResponse 返回；随后继续 spin，等待下一次请求。
"""
import rospy

# 这两个类型由 catkin 根据 srv/AddTwoInts.srv 自动生成，
# 生成目录：<workspace>/devel/lib/python3/dist-packages/beginner_tutorials/srv/
from beginner_tutorials.srv import AddTwoInts, AddTwoIntsResponse


def handle_add_two_ints(req):
    """服务回调：每收到一次请求就被调用一次。"""
    result = req.a + req.b
    rospy.loginfo("[add_two_ints_server] 收到请求 a=%d b=%d -> 返回 sum=%d",
                  req.a, req.b, result)
    # 回调的返回值即响应体。也可以写成 return [result]，rospy 会自动包装，
    # 但显式构造 AddTwoIntsResponse 更清楚，也便于以后加字段。
    return AddTwoIntsResponse(result)


def add_two_ints_server():
    rospy.init_node("add_two_ints_server")
    # 服务名用相对名 "add_two_ints"，在默认命名空间下即 /add_two_ints
    rospy.Service("add_two_ints", AddTwoInts, handle_add_two_ints)
    rospy.loginfo("[add_two_ints_server] 服务 /add_two_ints 已就绪 "
                  "(类型: beginner_tutorials/AddTwoInts)，等待请求…")
    # spin 让节点保持运行，阻塞等待请求，直到 Ctrl+C
    rospy.spin()


if __name__ == "__main__":
    try:
        add_two_ints_server()
    except rospy.ROSInterruptException:
        pass
