#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>


struct NavGoal2D
{
  double x;
  double y;
  double yaw;
};

class NavGoalsSequentialPublisher
{
public:
  NavGoalsSequentialPublisher()
  : nh_(), nh_private_("~"), tf_listener_(tf_buffer_), has_odom_(false), current_goal_idx_(0), all_goals_done_(false),
        current_goal_sent_once_(false), goals_transformed_(false)
  {
    nh_private_.param<std::string>("nav_goals_file", nav_goals_file_, std::string(""));
    nh_private_.param<std::string>("state_estimation_topic", state_estimation_topic_, std::string("/state_estimation"));
    nh_private_.param<std::string>("waypoint_topic", waypoint_topic_, std::string("/way_point"));
    nh_private_.param<std::string>("frame_id", frame_id_, std::string("map"));

    nh_private_.param<double>("reach_xy_tolerance", reach_xy_tolerance_, 0.5);
    nh_private_.param<double>("publish_rate", publish_rate_, 5.0);

    if (nav_goals_file_.empty())
    {
      ROS_FATAL("Param ~nav_goals_file is empty. Please provide nav_goals_dili.txt path.");
      ros::shutdown();
      return;
    }

    if (!loadGoals(nav_goals_file_))
    {
      ROS_FATAL("Failed to load nav goals file: %s", nav_goals_file_.c_str());
      ros::shutdown();
      return;
    }

    sub_odom_ = nh_.subscribe(state_estimation_topic_, 20, &NavGoalsSequentialPublisher::odomCallback, this);
    pub_waypoint_ = nh_.advertise<geometry_msgs::PointStamped>(waypoint_topic_, 10);

    ROS_INFO("navGoalsSequentialPublisher started.");
    ROS_INFO("  goals file         : %s", nav_goals_file_.c_str());
    ROS_INFO("  goal count         : %zu", goals_.size());
    ROS_INFO("  state topic        : %s", state_estimation_topic_.c_str());
    ROS_INFO("  waypoint topic     : %s", waypoint_topic_.c_str());
    ROS_INFO("  reach xy tolerance : %.3f", reach_xy_tolerance_);
  }

  void spin()
  {
    ROS_INFO("Waiting 5 seconds for other nodes to initialize...");
    ros::Duration(5.0).sleep();

    ros::Rate rate(publish_rate_ > 0.0 ? publish_rate_ : 5.0);
    while (ros::ok())
    {
      ros::spinOnce();

      if (!has_odom_ || all_goals_done_)
      {
        rate.sleep();
        continue;
      }

      if (!goals_transformed_)
      {
        goals_transformed_ = transformAllGoalsToActualFrame();
        rate.sleep();
        continue;
      }

      if (!current_goal_sent_once_)
      {
        publishCurrentGoal();
        current_goal_sent_once_ = true;
      }
      
      checkAndAdvanceGoal();
      rate.sleep();
    }
  }

private:
  bool loadGoals(const std::string& file_path)
  {
    std::ifstream ifs(file_path.c_str());
    if (!ifs.is_open())
    {
      ROS_ERROR("Cannot open nav goals file: %s", file_path.c_str());
      return false;
    }

    goals_.clear();
    std::string line;
    int line_no = 0;
    while (std::getline(ifs, line))
    {
      ++line_no;
      if (line.empty() || line[0] == '#')
      {
        continue;
      }

      std::istringstream iss(line);
      NavGoal2D g;
      if (!(iss >> g.x >> g.y >> g.yaw))
      {
        ROS_ERROR("Invalid line %d in %s: expected format 'x y yaw'", line_no, file_path.c_str());
        return false;
      }
      goals_.push_back(g);
    }

    if (goals_.empty())
    {
      ROS_ERROR("No goals loaded from file: %s", file_path.c_str());
      return false;
    }

    return true;
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
  {
    curr_x_ = msg->pose.pose.position.x;
    curr_y_ = msg->pose.pose.position.y;
    has_odom_ = true;
  }

  bool transformAllGoalsToActualFrame()
  {
    for (size_t i = 0; i < goals_.size(); ++i)
    {
      NavGoal2D& g = goals_[i];
      Eigen::Vector3d goal_in_actual;
      if (!transformPointFromReferenceToActual(
            Eigen::Vector3d(g.x, g.y, 0.0), goal_in_actual))
      {
        ROS_WARN_THROTTLE(1.0,
                          "Failed to transform goal %zu/%zu from %s to %s, will retry preparing all goals.",
                          i + 1,
                          goals_.size(),
                          reference_frame_.c_str(),
                          actual_frame_.c_str());
        return false;
      }

      g.x = goal_in_actual.x();
      g.y = goal_in_actual.y();
    }

    ROS_INFO("Prepared %zu goals in actual frame '%s' from reference frame '%s'.",
             goals_.size(),
             actual_frame_.c_str(),
             reference_frame_.c_str());
    return true;
  }

  void publishCurrentGoal()
  {
    if (current_goal_idx_ >= goals_.size())
    {
      return;
    }

    const NavGoal2D& g = goals_[current_goal_idx_];

    geometry_msgs::PointStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    msg.point.x = g.x;
    msg.point.y = g.y;
    msg.point.z = 0.0;
    pub_waypoint_.publish(msg);
  }

  bool transformPointFromReferenceToActual(
    const geometry_msgs::PointStamped& point_in_reference,
    geometry_msgs::PointStamped& point_in_actual) const
  {
      if (point_in_reference.header.frame_id != reference_frame_)
      {
          ROS_WARN("[pnt_registration] transformPointFromReferenceToActual expects frame '%s', got "
                  "'%s'.",
                  reference_frame_.c_str(), point_in_reference.header.frame_id.c_str());
          return false;
      }

      try
      {
          const geometry_msgs::TransformStamped transform =
              tf_buffer_.lookupTransform(actual_frame_, reference_frame_, ros::Time(0));
          tf2::doTransform(point_in_reference, point_in_actual, transform);
          return true;
      } catch (const tf2::TransformException& ex)
      {
          ROS_WARN("[pnt_registration] Failed to transform point from %s to %s: %s",
                  reference_frame_.c_str(), actual_frame_.c_str(), ex.what());
          return false;
      }
  }

  bool transformPointFromReferenceToActual(
    const Eigen::Vector3d& point_in_reference, Eigen::Vector3d& point_in_actual) const
  {
      geometry_msgs::PointStamped point_msg_in_reference;
      point_msg_in_reference.header.frame_id = reference_frame_;
      point_msg_in_reference.header.stamp = ros::Time(0);
      point_msg_in_reference.point.x = point_in_reference.x();
      point_msg_in_reference.point.y = point_in_reference.y();
      point_msg_in_reference.point.z = point_in_reference.z();

      geometry_msgs::PointStamped point_msg_in_actual;
      if (!transformPointFromReferenceToActual(point_msg_in_reference, point_msg_in_actual))
      {
          return false;
      }

      point_in_actual.x() = point_msg_in_actual.point.x;
      point_in_actual.y() = point_msg_in_actual.point.y;
      point_in_actual.z() = point_msg_in_actual.point.z;
      return true;
  }

  void checkAndAdvanceGoal()
  {
    if (current_goal_idx_ >= goals_.size())
    {
      return;
    }

    const NavGoal2D& g = goals_[current_goal_idx_];

    const double dx = curr_x_ - g.x;
    const double dy = curr_y_ - g.y;
    const double xy_dist = std::sqrt(dx * dx + dy * dy);

    if (xy_dist > reach_xy_tolerance_)
    {
      return;
    }

    ROS_INFO("Reached goal %zu/%zu: x=%.3f y=%.3f",
             current_goal_idx_ + 1,
             goals_.size(),
             g.x,
             g.y);

    ++current_goal_idx_;
    if (current_goal_idx_ >= goals_.size())
    {
      all_goals_done_ = true;
      ROS_INFO("All %zu goals published and reached.", goals_.size());
      return;
    }

    const NavGoal2D& next = goals_[current_goal_idx_];
    ROS_INFO("Switch to next goal %zu/%zu: x=%.3f y=%.3f",
             current_goal_idx_ + 1,
             goals_.size(),
             next.x,
             next.y);

    // Enable one-shot publish for the new current goal in next loop.
    current_goal_sent_once_ = false;
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  ros::Subscriber sub_odom_;
  ros::Publisher pub_waypoint_;

  std::string nav_goals_file_;
  std::string state_estimation_topic_;
  std::string waypoint_topic_;
  std::string frame_id_;
  std::string reference_frame_ = "ref";
  std::string actual_frame_ = "map";  

  double reach_xy_tolerance_;
  double publish_rate_;

  std::vector<NavGoal2D> goals_;

  bool has_odom_;
  double curr_x_;
  double curr_y_;

  size_t current_goal_idx_;
  bool all_goals_done_;
  bool current_goal_sent_once_;
  bool goals_transformed_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "nav_goals_sequential_publisher");
  NavGoalsSequentialPublisher node;
  node.spin();
  return 0;
}
