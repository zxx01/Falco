#!/usr/bin/env python3
"""Bridge RViz 2D Nav Goal to local planner waypoint topic.

Subscribes:
  - geometry_msgs/PoseStamped on /move_base_simple/goal (default)
Publishes:
  - geometry_msgs/PointStamped on /way_point (default)
"""

import rospy
from geometry_msgs.msg import PoseStamped, PointStamped


class RvizGoalToWaypointBridge:
    def __init__(self):
        self.input_topic = rospy.get_param(
            "~rviz_goal_topic", "/move_base_simple/goal")
        self.output_topic = rospy.get_param("~waypoint_topic", "/way_point")
        self.use_goal_frame = rospy.get_param("~use_goal_header_frame", True)
        self.output_frame = rospy.get_param("~output_frame", "map")

        self.pub_waypoint = rospy.Publisher(
            self.output_topic, PointStamped, queue_size=10)
        self.sub_goal = rospy.Subscriber(
            self.input_topic, PoseStamped, self.goal_callback, queue_size=10)

        rospy.loginfo("rviz_goal_to_waypoint started")
        rospy.loginfo("  input : %s", self.input_topic)
        rospy.loginfo("  output: %s", self.output_topic)

    def goal_callback(self, msg: PoseStamped) -> None:
        waypoint = PointStamped()
        waypoint.header.stamp = rospy.Time.now()

        if self.use_goal_frame and msg.header.frame_id:
            waypoint.header.frame_id = msg.header.frame_id
        else:
            waypoint.header.frame_id = self.output_frame

        waypoint.point.x = msg.pose.position.x
        waypoint.point.y = msg.pose.position.y
        waypoint.point.z = msg.pose.position.z

        self.pub_waypoint.publish(waypoint)
        rospy.loginfo(
            "Published waypoint: frame=%s x=%.3f y=%.3f z=%.3f",
            waypoint.header.frame_id,
            waypoint.point.x,
            waypoint.point.y,
            waypoint.point.z,
        )


def main() -> None:
    rospy.init_node("rviz_goal_to_waypoint")
    RvizGoalToWaypointBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
