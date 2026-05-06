#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <random>
#include <string>

class WheelOdomNode : public rclcpp::Node
{
public:
  explicit WheelOdomNode(const rclcpp::NodeOptions & options)
  : Node("wheel_odom_node", options),
    steady_clock_(RCL_STEADY_TIME),
    random_engine_(std::random_device{}())
  {
    start_x_ = declare_parameter<double>("start_x", -3.6);
    start_y_ = declare_parameter<double>("start_y", -2.0);
    start_yaw_ = declare_parameter<double>("start_yaw", 0.0);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.08);
    front_track_ = declare_parameter<double>("front_track", 0.44);
    wheelbase_ = declare_parameter<double>("wheelbase", 0.36);
    linear_noise_stddev_ = declare_parameter<double>("linear_noise_stddev", 0.0);
    angular_noise_stddev_ = declare_parameter<double>("angular_noise_stddev", 0.0);
    command_timeout_sec_ = declare_parameter<double>("command_timeout_sec", 0.5);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel",
      20,
      std::bind(&WheelOdomNode::cmd_callback, this, std::placeholders::_1));

    wheel_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/wheel/odom", 20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    x_ = start_x_;
    y_ = start_y_;
    yaw_ = start_yaw_;
    last_update_time_ = steady_clock_.now();
    last_cmd_time_ = now();

    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&WheelOdomNode::update, this));

    RCLCPP_INFO(
      get_logger(),
      "wheel_odom_node started at pose (%.2f, %.2f, %.2f). Publishing /wheel/odom, /odom and /joint_states at 50 Hz.",
      x_,
      y_,
      yaw_);
  }

private:
  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    latest_cmd_ = *msg;
    last_cmd_time_ = now();
  }

  double sample_noise(double stddev)
  {
    if (stddev <= 1e-9) {
      return 0.0;
    }
    std::normal_distribution<double> distribution(0.0, stddev);
    return distribution(random_engine_);
  }

  geometry_msgs::msg::Twist get_active_command() const
  {
    geometry_msgs::msg::Twist cmd = latest_cmd_;
    if ((now() - last_cmd_time_).seconds() > command_timeout_sec_) {
      cmd = geometry_msgs::msg::Twist();
    }
    return cmd;
  }

  void publish_joint_states(const rclcpp::Time & stamp, double linear_v, double angular_v, double dt)
  {
    const double left_linear = linear_v - angular_v * front_track_ * 0.5;
    const double right_linear = linear_v + angular_v * front_track_ * 0.5;
    const double rear_linear = linear_v - angular_v * wheelbase_ * 0.25;

    wheel_positions_[0] += (left_linear / wheel_radius_) * dt;
    wheel_positions_[1] += (right_linear / wheel_radius_) * dt;
    wheel_positions_[2] += (rear_linear / wheel_radius_) * dt;

    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = stamp;
    joint_state.name = {
      "front_left_wheel_joint",
      "front_right_wheel_joint",
      "rear_wheel_joint"
    };
    joint_state.position = {
      wheel_positions_[0],
      wheel_positions_[1],
      wheel_positions_[2]
    };
    joint_state.velocity = {
      left_linear / wheel_radius_,
      right_linear / wheel_radius_,
      rear_linear / wheel_radius_
    };
    joint_state_pub_->publish(joint_state);
  }

  void publish_odometry(
    const rclcpp::Time & stamp,
    double linear_v,
    double angular_v)
  {
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_link";
    odom_msg.pose.pose.position.x = x_;
    odom_msg.pose.pose.position.y = y_;
    odom_msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_);
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    odom_msg.twist.twist.linear.x = linear_v;
    odom_msg.twist.twist.angular.z = angular_v;

    odom_msg.pose.covariance = {
      0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.03
    };
    odom_msg.twist.covariance = {
      0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0, 0.03
    };

    wheel_odom_pub_->publish(odom_msg);
    odom_pub_->publish(odom_msg);

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = odom_msg.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  void update()
  {
    const rclcpp::Time current_time = now();
    const rclcpp::Time current_steady_time = steady_clock_.now();
    const double dt = std::max(0.0, (current_steady_time - last_update_time_).seconds());
    if (dt < 1e-6) {
      return;
    }
    last_update_time_ = current_steady_time;

    const auto cmd = get_active_command();
    const double linear_v = cmd.linear.x + sample_noise(linear_noise_stddev_);
    const double angular_v = cmd.angular.z + sample_noise(angular_noise_stddev_);

    x_ += linear_v * std::cos(yaw_) * dt;
    y_ += linear_v * std::sin(yaw_) * dt;
    yaw_ += angular_v * dt;

    publish_odometry(current_time, linear_v, angular_v);
    publish_joint_states(current_time, linear_v, angular_v, dt);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "publishing /wheel/odom x=%.3f y=%.3f yaw=%.3f vx=%.3f wz=%.3f",
      x_,
      y_,
      yaw_,
      linear_v,
      angular_v);
  }

  double start_x_{};
  double start_y_{};
  double start_yaw_{};
  double wheel_radius_{};
  double front_track_{};
  double wheelbase_{};
  double linear_noise_stddev_{};
  double angular_noise_stddev_{};
  double command_timeout_sec_{};

  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  std::array<double, 3> wheel_positions_{{0.0, 0.0, 0.0}};

  geometry_msgs::msg::Twist latest_cmd_;
  rclcpp::Clock steady_clock_;
  rclcpp::Time last_update_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  std::mt19937 random_engine_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WheelOdomNode>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
