#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "inspection_interfaces/msg/task_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

}  // namespace

class TaskStateNode : public rclcpp::Node
{
public:
  TaskStateNode()
  : Node("task_state_node")
  {
    front_half_angle_ = declare_parameter<double>("front_half_angle_deg", 35.0) * M_PI / 180.0;
    block_clearance_ = declare_parameter<double>("block_clearance", 0.65);
    block_range_ = declare_parameter<double>("block_range", 2.50);
    block_grace_ = declare_parameter<double>("block_grace", 3.0);
    stall_confirm_ = declare_parameter<double>("stall_confirm", 6.0);
    clear_clearance_ = declare_parameter<double>("clear_clearance", 1.10);
    progress_distance_ = declare_parameter<double>("progress_distance", 0.15);
    progress_window_ = declare_parameter<double>("progress_window", 4.0);
    sustained_block_time_ = declare_parameter<double>("sustained_block_time", 6.0);
    arrive_radius_ = declare_parameter<double>("arrive_radius", 0.40);
    publish_rate_ = declare_parameter<double>("publish_rate", 10.0);

    state_pub_ = create_publisher<inspection_interfaces::msg::TaskState>(
      "/inspection/task_state", 10);
    blockage_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/inspection/blockage", 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(msg);});
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {onAmcl(msg);});
    task_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/inspection/current_task", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {onTask(msg);});
    task_id_sub_ = create_subscription<std_msgs::msg::String>(
      "/inspection/current_task_id", 10,
      [this](std_msgs::msg::String::SharedPtr msg) {onTaskId(msg);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate_),
      [this]() {onTimer();});

    last_valid_time_ = now();
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_ = msg;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    odom_pose_.position.x = msg->pose.pose.position.x;
    odom_pose_.position.y = msg->pose.pose.position.y;
    odom_pose_.orientation = msg->pose.pose.orientation;
    odom_stamp_ = msg->header.stamp;
  }

  void onAmcl(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    amcl_pose_.position.x = msg->pose.pose.position.x;
    amcl_pose_.position.y = msg->pose.pose.position.y;
    amcl_pose_.orientation = msg->pose.pose.orientation;
    amcl_stamp_ = msg->header.stamp;
  }

  void onTaskId(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data != task_id_) {
      task_id_ = msg->data;
      initial_distance_ = -1.0;
      blocked_time_ = 0.0;
      stall_time_ = 0.0;
      goal_start_ = now();
      distance_history_.clear();
    }
  }

  void onTask(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_ = msg->pose;
    has_goal_ = true;
    initial_distance_ = -1.0;
    blocked_time_ = 0.0;
    stall_time_ = 0.0;
    goal_start_ = now();
    distance_history_.clear();
  }

  geometry_msgs::msg::Pose currentPose()
  {
    const auto current = now();
    const bool amcl_fresh =
      amcl_stamp_.sec != 0 &&
      (current - rclcpp::Time(amcl_stamp_)).seconds() < 2.0;
    return amcl_fresh ? amcl_pose_ : odom_pose_;
  }

  double frontClearance(const geometry_msgs::msg::Pose & pose, double * obstacle_x,
    double * obstacle_y)
  {
    if (!scan_) {
      return 10.0;
    }
    const double yaw = yawFromQuaternion(pose.orientation);
    double minimum = 10.0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;
    for (size_t i = 0; i < scan_->ranges.size(); ++i) {
      const float range = scan_->ranges[i];
      if (!std::isfinite(range) || range < scan_->range_min || range > scan_->range_max) {
        continue;
      }
      const double angle = scan_->angle_min + scan_->angle_increment * static_cast<double>(i);
      const double relative = normalizeAngle(angle);
      if (std::fabs(relative) > front_half_angle_) {
        continue;
      }
      if (range < minimum) {
        minimum = static_cast<double>(range);
      }
      if (range < block_clearance_ + 0.5) {
        const double px = pose.position.x + range * std::cos(yaw + relative);
        const double py = pose.position.y + range * std::sin(yaw + relative);
        sum_x += px;
        sum_y += py;
        ++count;
      }
    }
    if (count > 0) {
      *obstacle_x = sum_x / static_cast<double>(count);
      *obstacle_y = sum_y / static_cast<double>(count);
    }
    return minimum;
  }

  void onTimer()
  {
    inspection_interfaces::msg::TaskState state;
    state.header.stamp = now();
    state.header.frame_id = "map";
    state.task_id = task_id_;
    state.front_clearance = 10.0F;
    state.min_clearance = 10.0F;
    state.blocked_time = static_cast<float>(blocked_time_);
    state.sustained_block = false;

    if (!has_goal_) {
      state.phase = "IDLE";
      state_pub_->publish(state);
      return;
    }

    const auto pose = currentPose();
    const double yaw = yawFromQuaternion(pose.orientation);
    const double dx = goal_.position.x - pose.position.x;
    const double dy = goal_.position.y - pose.position.y;
    const double distance = std::hypot(dx, dy);

    if (initial_distance_ < 0.0) {
      initial_distance_ = std::max(distance, 0.01);
    }
    state.distance_to_goal = static_cast<float>(distance);
    state.progress = static_cast<float>(
      std::clamp(1.0 - distance / std::max(initial_distance_, 0.01), 0.0, 1.0));

    const auto current_time = now();
    double dt = 1.0 / publish_rate_;
    if (last_timer_time_.nanoseconds() > 0) {
      dt = std::clamp((current_time - last_timer_time_).seconds(), 0.0, 0.5);
    }
    last_timer_time_ = current_time;
    if (distance < arrive_radius_) {
      blocked_time_ = 0.0;
      distance_history_.clear();
      state.phase = "ARRIVED";
      state.goal_elapsed = static_cast<float>(
        (now() - goal_start_).seconds());
      state.blocked_time = 0.0F;
      state_pub_->publish(state);
      return;
    }

    double obstacle_x = pose.position.x;
    double obstacle_y = pose.position.y;
    const double clearance = frontClearance(pose, &obstacle_x, &obstacle_y);
    state.front_clearance = static_cast<float>(clearance);
    state.min_clearance = static_cast<float>(clearance);

    distance_history_.emplace_back(now(), distance);
    while (distance_history_.size() > 2 &&
      (now() - distance_history_.front().first).seconds() > progress_window_)
    {
      distance_history_.pop_front();
    }
    const double stalled_distance = distance_history_.size() > 1 ?
      distance_history_.front().second - distance_history_.back().second : 0.0;
    const bool stalled = stalled_distance < progress_distance_;
    const bool settled = (now() - goal_start_).seconds() > block_grace_;

    if (!stalled) {
      stall_time_ = 0.0;
      blocked_time_ = std::max(0.0, blocked_time_ - 2.0 * dt);
    } else if (!settled) {
      blocked_time_ = std::max(0.0, blocked_time_ - dt * 0.5);
    } else {
      stall_time_ += dt;
      if (stall_time_ >= stall_confirm_ && clearance < block_range_) {
        blocked_time_ += dt;
        last_valid_time_ = now();
      } else {
        blocked_time_ = std::max(0.0, blocked_time_ - dt * 0.5);
      }
    }

    state.blocked_time = static_cast<float>(blocked_time_);
    state.sustained_block = blocked_time_ >= sustained_block_time_;
    state.goal_elapsed = static_cast<float>((now() - goal_start_).seconds());

    if (blocked_time_ > 0.0) {
      geometry_msgs::msg::PoseStamped blockage;
      blockage.header.stamp = now();
      blockage.header.frame_id = "map";
      blockage.pose.position.x = obstacle_x;
      blockage.pose.position.y = obstacle_y;
      blockage.pose.orientation.w = 1.0;
      blockage_pub_->publish(blockage);
    }

    if (blocked_time_ > 0.5) {
      state.phase = "BLOCKED";
    } else {
      state.phase = "NAVIGATING";
    }

    const double heading_error = normalizeAngle(
      std::atan2(dy, dx) - yaw);
    if (std::fabs(heading_error) > 1.2 && clearance < clear_clearance_) {
      state.phase = "BLOCKED";
    }

    state_pub_->publish(state);
  }

  rclcpp::Publisher<inspection_interfaces::msg::TaskState>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr blockage_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr task_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_id_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  geometry_msgs::msg::Pose odom_pose_;
  geometry_msgs::msg::Pose amcl_pose_;
  builtin_interfaces::msg::Time odom_stamp_;
  builtin_interfaces::msg::Time amcl_stamp_;
  geometry_msgs::msg::Pose goal_;
  std::string task_id_;
  bool has_goal_{false};

  double front_half_angle_{0.61};
  double block_clearance_{0.65};
  double block_range_{2.50};
  double block_grace_{3.0};
  double stall_confirm_{6.0};
  double stall_time_{0.0};
  double clear_clearance_{1.10};
  double progress_distance_{0.15};
  double progress_window_{4.0};
  double sustained_block_time_{6.0};
  double arrive_radius_{0.40};
  double publish_rate_{10.0};

  double initial_distance_{-1.0};
  double blocked_time_{0.0};
  rclcpp::Time goal_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_valid_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_timer_time_{0, 0, RCL_ROS_TIME};
  std::deque<std::pair<rclcpp::Time, double>> distance_history_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskStateNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
