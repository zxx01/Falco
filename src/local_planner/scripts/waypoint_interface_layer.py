#!/usr/bin/env python3
"""Unified waypoint interface layer.

This node keeps compatibility with RViz 2D Nav Goal while adding a decision
input that means "move in a relative direction for a distance".

Inputs:
  - RViz goal: geometry_msgs/PoseStamped (default: /move_base_simple/goal)
  - Decision move command: geometry_msgs/Pose2D (default: /decision/move_cmd)
      * x: forward distance in meters
      * theta: relative heading in radians (relative to current vehicle yaw)
  - Optional decision yaw command: std_msgs/Float64 (default: /decision/yaw)
      * data: relative heading in radians, distance from ~decision_distance_m
  - Odometry/state estimation: nav_msgs/Odometry (default: /state_estimation)

Output:
  - geometry_msgs/PointStamped waypoint (default: /way_point)
"""

import math
import threading

import rospy
from geometry_msgs.msg import PointStamped, Pose2D, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from tf.transformations import euler_from_quaternion


class WaypointInterfaceLayer:
    def __init__(self):
        self.waypoint_topic = rospy.get_param("~waypoint_topic", "/way_point")
        self.output_frame = rospy.get_param("~output_frame", "map")

        self.enable_rviz_input = rospy.get_param("~enable_rviz_input", True)
        self.rviz_goal_topic = rospy.get_param("~rviz_goal_topic", "/move_base_simple/goal")
        self.use_goal_header_frame = rospy.get_param("~use_goal_header_frame", True)

        self.enable_decision_input = rospy.get_param("~enable_decision_input", True)
        self.decision_move_topic = rospy.get_param("~decision_move_topic", "/decision/move_cmd")
        self.enable_decision_yaw_input = rospy.get_param("~enable_decision_yaw_input", False)
        self.decision_yaw_topic = rospy.get_param("~decision_yaw_topic", "/decision/yaw")
        self.decision_distance_m = rospy.get_param("~decision_distance_m", 2.0)

        self.state_estimation_topic = rospy.get_param("~state_estimation_topic", "/state_estimation")

        self._odom_lock = threading.Lock()
        self._latest_odom = None

        self.pub_waypoint = rospy.Publisher(self.waypoint_topic, PointStamped, queue_size=10)
        self.sub_odom = rospy.Subscriber(
            self.state_estimation_topic,
            Odometry,
            self._odom_callback,
            queue_size=20,
        )

        if self.enable_rviz_input:
            self.sub_rviz_goal = rospy.Subscriber(
                self.rviz_goal_topic,
                PoseStamped,
                self._rviz_goal_callback,
                queue_size=10,
            )

        if self.enable_decision_input:
            self.sub_decision_move = rospy.Subscriber(
                self.decision_move_topic,
                Pose2D,
                self._decision_move_callback,
                queue_size=10,
            )

        if self.enable_decision_yaw_input:
            self.sub_decision_yaw = rospy.Subscriber(
                self.decision_yaw_topic,
                Float64,
                self._decision_yaw_callback,
                queue_size=10,
            )

        rospy.loginfo("waypoint_interface_layer started")
        rospy.loginfo("  waypoint output topic : %s", self.waypoint_topic)
        rospy.loginfo("  state estimation topic: %s", self.state_estimation_topic)
        rospy.loginfo("  rviz input enabled    : %s", self.enable_rviz_input)
        rospy.loginfo("  decision input enabled: %s", self.enable_decision_input)
        rospy.loginfo("  decision yaw enabled  : %s", self.enable_decision_yaw_input)

    def _odom_callback(self, msg: Odometry) -> None:
        with self._odom_lock:
            self._latest_odom = msg

    def _rviz_goal_callback(self, msg: PoseStamped) -> None:
        waypoint = PointStamped()
        waypoint.header.stamp = rospy.Time.now()

        if self.use_goal_header_frame and msg.header.frame_id:
            waypoint.header.frame_id = msg.header.frame_id
        else:
            waypoint.header.frame_id = self.output_frame

        waypoint.point.x = msg.pose.position.x
        waypoint.point.y = msg.pose.position.y
        waypoint.point.z = msg.pose.position.z

        self.pub_waypoint.publish(waypoint)
        rospy.loginfo(
            "[rviz] waypoint published: frame=%s x=%.3f y=%.3f z=%.3f",
            waypoint.header.frame_id,
            waypoint.point.x,
            waypoint.point.y,
            waypoint.point.z,
        )

    def _decision_move_callback(self, msg: Pose2D) -> None:
        self._publish_from_decision(relative_yaw_rad=msg.theta, distance_m=msg.x, source="pose2d")

    def _decision_yaw_callback(self, msg: Float64) -> None:
        self._publish_from_decision(
            relative_yaw_rad=msg.data,
            distance_m=self.decision_distance_m,
            source="yaw_only",
        )

    def _publish_from_decision(self, relative_yaw_rad: float, distance_m: float, source: str) -> None:
        with self._odom_lock:
            odom = self._latest_odom

        if odom is None:
            rospy.logwarn_throttle(2.0, "Decision command received but odom not available yet.")
            return

        q = odom.pose.pose.orientation
        _, _, vehicle_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

        target_yaw = vehicle_yaw + relative_yaw_rad
        current_x = odom.pose.pose.position.x
        current_y = odom.pose.pose.position.y
        current_z = odom.pose.pose.position.z

        waypoint = PointStamped()
        waypoint.header.stamp = rospy.Time.now()
        waypoint.header.frame_id = odom.header.frame_id if odom.header.frame_id else self.output_frame
        waypoint.point.x = current_x + distance_m * math.cos(target_yaw)
        waypoint.point.y = current_y + distance_m * math.sin(target_yaw)
        waypoint.point.z = current_z

        self.pub_waypoint.publish(waypoint)
        rospy.loginfo(
            "[decision:%s] waypoint published: frame=%s x=%.3f y=%.3f z=%.3f (distance=%.3f rel_yaw=%.3f)",
            source,
            waypoint.header.frame_id,
            waypoint.point.x,
            waypoint.point.y,
            waypoint.point.z,
            distance_m,
            relative_yaw_rad,
        )


def main() -> None:
    rospy.init_node("waypoint_interface_layer")
    WaypointInterfaceLayer()
    rospy.spin()


if __name__ == "__main__":
    main()
