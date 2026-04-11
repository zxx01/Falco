#!/usr/bin/env python3
"""Publish periodic Pose2D test commands for decision-to-waypoint interface.

Publishes geometry_msgs/Pose2D to /decision/move_cmd by default:
  - x: forward distance (m)
  - theta: relative yaw (rad)
"""

import rospy
from geometry_msgs.msg import Pose2D


class DecisionMoveCmdTestPublisher:
    def __init__(self):
        self.topic = rospy.get_param("~decision_move_topic", "/decision/move_cmd")
        self.rate_hz = float(rospy.get_param("~publish_rate_hz", 2.0))
        self.distance_m = float(rospy.get_param("~distance_m", 2.0))
        self.step_duration_sec = float(rospy.get_param("~step_duration_sec", 3.0))

        yaw_sequence = rospy.get_param("~yaw_sequence_rad", [0.0, 0.5, -0.5, 1.0, -1.0])
        if isinstance(yaw_sequence, str):
            yaw_sequence = [s.strip() for s in yaw_sequence.split(",") if s.strip()]
        self.yaw_sequence = [float(v) for v in yaw_sequence] if yaw_sequence else [0.0]

        self.pub = rospy.Publisher(self.topic, Pose2D, queue_size=10)
        self.start_time = rospy.Time.now().to_sec()
        self.last_index = -1

        rospy.loginfo("decision_move_cmd_test_publisher started")
        rospy.loginfo("  topic           : %s", self.topic)
        rospy.loginfo("  publish_rate_hz : %.3f", self.rate_hz)
        rospy.loginfo("  distance_m      : %.3f", self.distance_m)
        rospy.loginfo("  step_duration_s : %.3f", self.step_duration_sec)
        rospy.loginfo("  yaw_sequence    : %s", self.yaw_sequence)

    def spin(self) -> None:
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            elapsed = max(0.0, now - self.start_time)
            index = int(elapsed / self.step_duration_sec) % len(self.yaw_sequence)
            yaw = self.yaw_sequence[index]

            msg = Pose2D()
            msg.x = self.distance_m
            msg.y = 0.0
            msg.theta = yaw
            self.pub.publish(msg)

            if index != self.last_index:
                self.last_index = index
                rospy.loginfo(
                    "Publish move cmd: x=%.3f m, theta=%.3f rad (step %d/%d)",
                    msg.x,
                    msg.theta,
                    index + 1,
                    len(self.yaw_sequence),
                )

            rate.sleep()


def main() -> None:
    rospy.init_node("decision_move_cmd_test_publisher")
    node = DecisionMoveCmdTestPublisher()
    node.spin()


if __name__ == "__main__":
    main()
