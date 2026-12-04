#!/usr/bin/env python3
"""以 20Hz 持续发布 /cmd_vel，避免 cmd_vel_timeout 造成意外停车。

用法：
  rosrun hero_chassis_controller pid_test_publisher.py
  # 或
  ./src/hero_chassis_controller/scripts/pid_test_publisher.py

测试阶段即使需要"停"，也要持续发布零指令；不要用一串
`timeout 4 rostopic pub ...` 拼接，命令之间的空档超过 0.5s
会触发 cmd_vel_timeout，把控制器停车。
"""
import rospy
from geometry_msgs.msg import Twist

# (vx m/s, wz rad/s, 持续秒数)
SEQUENCE = [
    (0.5, 0.0, 4.0),
    (0.0, 0.0, 2.0),   # 停车段也要持续发零
    (-0.5, 0.0, 4.0),
    (0.0, 0.0, 2.0),
    (0.0, 1.0, 4.0),
    (0.0, 0.0, 2.0),
    (0.0, -1.0, 4.0),
    (0.0, 0.0, 2.0),
    (0.3, 0.5, 4.0),
    (0.0, 0.0, 2.0),
]


def main():
    rospy.init_node("pid_test_publisher")
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(20)

    for vx, wz, duration in SEQUENCE:
        rospy.loginfo("vx=%+.2f wz=%+.2f  %.1fs", vx, wz, duration)
        end = rospy.Time.now() + rospy.Duration(duration)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            msg = Twist()
            msg.linear.x = vx
            msg.angular.z = wz
            pub.publish(msg)
            rate.sleep()

    # 结束后再持续发 2s 零，确保停车而不是靠超时
    end = rospy.Time.now() + rospy.Duration(2.0)
    while not rospy.is_shutdown() and rospy.Time.now() < end:
        pub.publish(Twist())
        rate.sleep()
    rospy.loginfo("done")


if __name__ == "__main__":
    main()
