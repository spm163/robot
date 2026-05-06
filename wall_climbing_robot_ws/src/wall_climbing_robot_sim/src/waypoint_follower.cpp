#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace
{
double normalize_angle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

struct Point2D
{
  double x;
  double y;
};
}  // namespace

class WaypointFollower : public rclcpp::Node
{
public:
  explicit WaypointFollower(const rclcpp::NodeOptions & options)
  : Node("waypoint_follower", options)
  {
    plate_x_min_ = declare_parameter<double>("plate_x_min", -4.0);
    plate_x_max_ = declare_parameter<double>("plate_x_max", 4.0);
    plate_y_min_ = declare_parameter<double>("plate_y_min", -2.5);
    plate_y_max_ = declare_parameter<double>("plate_y_max", 2.5);
    start_x_ = declare_parameter<double>("start_x", -3.6);
    start_y_ = declare_parameter<double>("start_y", -2.0);
    start_yaw_ = declare_parameter<double>("start_yaw", 0.0);
    drive_speed_ = declare_parameter<double>("drive_speed", 0.18);
    turn_gain_ = declare_parameter<double>("turn_gain", 0.8);
    drive_heading_gain_ = declare_parameter<double>("drive_heading_gain", 1.0);
    yaw_tolerance_ = declare_parameter<double>("yaw_tolerance", 0.05);
    waypoint_tolerance_ = declare_parameter<double>("waypoint_tolerance", 0.10);
    max_turn_speed_ = declare_parameter<double>("max_turn_speed", 0.35);
    max_drive_angular_speed_ = declare_parameter<double>("max_drive_angular_speed", 0.15);
    pause_duration_sec_ = declare_parameter<double>("pause_duration_sec", 0.3);

    rclcpp::QoS path_qos(1);
    path_qos.transient_local().reliable();

    planned_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/planned_path",
      path_qos,
      std::bind(&WaypointFollower::planned_path_callback, this, std::placeholders::_1));

    wheel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/wheel/odom",
      50,
      std::bind(&WaypointFollower::odom_callback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 20);

    control_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&WaypointFollower::control_loop, this));
  }

private:
  enum class State
  {
    WAIT_FOR_DATA,
    TURN_TO_TARGET,
    DRIVE_TO_TARGET,
    FINISHED,
    EMERGENCY_STOP
  };

  void planned_path_callback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (path_initialized_) {
      return;
    }

    path_points_.clear();
    path_points_.reserve(msg->poses.size());
    for (const auto & pose : msg->poses) {
      path_points_.push_back(Point2D{pose.pose.position.x, pose.pose.position.y});
    }

    has_path_ = !path_points_.empty();
    if (!has_path_) {
      RCLCPP_WARN(get_logger(), "Received empty /planned_path.");
      return;
    }

    if (path_points_.size() < 2U) {
      RCLCPP_WARN(get_logger(), "planned_path has fewer than 2 points. Nothing to track.");
      state_ = State::FINISHED;
      finish_reason_ = "planned_path has fewer than 2 points";
      path_initialized_ = true;
      return;
    }

    current_index_ = 1U;
    path_initialized_ = true;
    state_ = State::TURN_TO_TARGET;

    RCLCPP_INFO(
      get_logger(),
      "Initialized planned_path with %zu points. Start=(%.2f, %.2f) first_target=(%.2f, %.2f).",
      path_points_.size(),
      path_points_.front().x,
      path_points_.front().y,
      path_points_[current_index_].x,
      path_points_[current_index_].y);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;
    current_yaw_ = tf2::getYaw(msg->pose.pose.orientation);

    if (!has_odom_) {
      RCLCPP_INFO(
        get_logger(),
        "Received initial /wheel/odom pose (%.3f, %.3f, %.3f). Expected start is (%.3f, %.3f, %.3f).",
        current_x_,
        current_y_,
        current_yaw_,
        start_x_,
        start_y_,
        start_yaw_);
    }

    has_odom_ = true;
  }

  bool outside_plate_boundary() const
  {
    return current_x_ < (plate_x_min_ - 0.3) ||
           current_x_ > (plate_x_max_ + 0.3) ||
           current_y_ < (plate_y_min_ - 0.3) ||
           current_y_ > (plate_y_max_ + 0.3);
  }

  void publish_stop()
  {
    geometry_msgs::msg::Twist cmd;
    cmd_pub_->publish(cmd);
  }

  std::string state_to_string(State state) const
  {
    switch (state) {
      case State::WAIT_FOR_DATA:
        return "WAIT_FOR_DATA";
      case State::TURN_TO_TARGET:
        return "TURN_TO_TARGET";
      case State::DRIVE_TO_TARGET:
        return "DRIVE_TO_TARGET";
      case State::FINISHED:
        return "FINISHED";
      case State::EMERGENCY_STOP:
        return "EMERGENCY_STOP";
    }
    return "UNKNOWN";
  }

  void log_debug(
    const Point2D & target,
    double distance,
    double yaw_error,
    double linear_cmd,
    double angular_cmd)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "[follower]\n"
      "odom_source: /wheel/odom\n"
      "state: %s\n"
      "current_index: %zu\n"
      "path_size: %zu\n"
      "x: %.3f\n"
      "y: %.3f\n"
      "yaw: %.3f\n"
      "target_x: %.3f\n"
      "target_y: %.3f\n"
      "distance: %.3f\n"
      "yaw_error: %.3f\n"
      "cmd_linear: %.3f\n"
      "cmd_angular: %.3f",
      state_to_string(state_).c_str(),
      current_index_,
      path_points_.size(),
      current_x_,
      current_y_,
      current_yaw_,
      target.x,
      target.y,
      distance,
      yaw_error,
      linear_cmd,
      angular_cmd);
  }

  void warn_missing_inputs()
  {
    std::string warning = "waypoint_follower waiting for";
    if (!has_path_) {
      warning += " /planned_path";
    }
    if (!has_odom_) {
      warning += " /wheel/odom";
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", warning.c_str());
  }

  void control_loop()
  {
    if (!has_path_ || !has_odom_ || !path_initialized_) {
      state_ = State::WAIT_FOR_DATA;
      publish_stop();
      warn_missing_inputs();
      log_debug(Point2D{start_x_, start_y_}, 0.0, 0.0, 0.0, 0.0);
      return;
    }

    if (outside_plate_boundary()) {
      state_ = State::EMERGENCY_STOP;
      publish_stop();
      if (!emergency_stop_reported_) {
        RCLCPP_ERROR(get_logger(), "Emergency stop: robot out of boundary.");
        emergency_stop_reported_ = true;
      }
      log_debug(Point2D{current_x_, current_y_}, 0.0, 0.0, 0.0, 0.0);
      return;
    }

    if (state_ == State::FINISHED) {
      publish_stop();
      if (!completion_reported_) {
        RCLCPP_INFO(get_logger(), "Path completed. Reason: %s", finish_reason_.c_str());
        completion_reported_ = true;
      }
      log_debug(path_points_.back(), 0.0, 0.0, 0.0, 0.0);
      return;
    }

    if (now() < pause_until_) {
      publish_stop();
      const Point2D target = path_points_[std::min(current_index_, path_points_.size() - 1U)];
      const double distance = std::hypot(target.x - current_x_, target.y - current_y_);
      const double target_yaw = std::atan2(target.y - current_y_, target.x - current_x_);
      const double yaw_error = normalize_angle(target_yaw - current_yaw_);
      log_debug(target, distance, yaw_error, 0.0, 0.0);
      return;
    }

    if (current_index_ >= path_points_.size()) {
      state_ = State::FINISHED;
      finish_reason_ = "current_index reached path_size";
      publish_stop();
      return;
    }

    const Point2D target = path_points_[current_index_];
    const double dx = target.x - current_x_;
    const double dy = target.y - current_y_;
    const double distance = std::hypot(dx, dy);
    const double target_yaw = std::atan2(dy, dx);
    const double yaw_error = normalize_angle(target_yaw - current_yaw_);

    geometry_msgs::msg::Twist cmd;

    if (state_ == State::TURN_TO_TARGET) {
      if (std::abs(yaw_error) > yaw_tolerance_) {
        cmd.angular.z = std::clamp(turn_gain_ * yaw_error, -max_turn_speed_, max_turn_speed_);
      } else {
        state_ = State::DRIVE_TO_TARGET;
      }
    }

    if (state_ == State::DRIVE_TO_TARGET) {
      const double heading_error = normalize_angle(target_yaw - current_yaw_);
      if (distance > waypoint_tolerance_) {
        cmd.linear.x = drive_speed_;
        cmd.angular.z = std::clamp(
          drive_heading_gain_ * heading_error,
          -max_drive_angular_speed_,
          max_drive_angular_speed_);
      } else {
        publish_stop();
        if (current_index_ + 1U >= path_points_.size()) {
          state_ = State::FINISHED;
          finish_reason_ = "final waypoint reached";
        } else {
          current_index_++;
          state_ = State::TURN_TO_TARGET;
          pause_until_ = now() + rclcpp::Duration::from_seconds(pause_duration_sec_);
          RCLCPP_INFO(
            get_logger(),
            "Reached waypoint %zu. Next target index %zu = (%.3f, %.3f).",
            current_index_ - 1U,
            current_index_,
            path_points_[current_index_].x,
            path_points_[current_index_].y);
        }
        log_debug(target, distance, heading_error, 0.0, 0.0);
        return;
      }
    }

    cmd_pub_->publish(cmd);
    log_debug(target, distance, yaw_error, cmd.linear.x, cmd.angular.z);
  }

  double plate_x_min_{};
  double plate_x_max_{};
  double plate_y_min_{};
  double plate_y_max_{};
  double start_x_{};
  double start_y_{};
  double start_yaw_{};
  double drive_speed_{};
  double turn_gain_{};
  double drive_heading_gain_{};
  double yaw_tolerance_{};
  double waypoint_tolerance_{};
  double max_turn_speed_{};
  double max_drive_angular_speed_{};
  double pause_duration_sec_{};

  bool has_path_{false};
  bool has_odom_{false};
  bool path_initialized_{false};
  bool completion_reported_{false};
  bool emergency_stop_reported_{false};
  std::size_t current_index_{0U};
  double current_x_{0.0};
  double current_y_{0.0};
  double current_yaw_{0.0};
  State state_{State::WAIT_FOR_DATA};
  rclcpp::Time pause_until_{0, 0, RCL_ROS_TIME};
  std::string finish_reason_;
  std::vector<Point2D> path_points_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr planned_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaypointFollower>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
