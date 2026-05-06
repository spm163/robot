#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

class PathRecorder : public rclcpp::Node
{
public:
  explicit PathRecorder(const rclcpp::NodeOptions & options)
  : Node("path_recorder", options)
  {
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/wheel/odom");

    rclcpp::QoS path_qos(1);
    path_qos.transient_local().reliable();

    planned_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/planned_path",
      path_qos,
      std::bind(&PathRecorder::planned_path_callback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_,
      50,
      std::bind(&PathRecorder::odom_callback, this, std::placeholders::_1));

    actual_path_pub_ = create_publisher<nav_msgs::msg::Path>("/actual_path", 20);
    actual_path_.header.frame_id = "map";

    initialize_output_files();
  }

private:
  void initialize_output_files()
  {
    const std::string share_dir =
      ament_index_cpp::get_package_share_directory("wall_climbing_robot_sim");
    const std::filesystem::path data_dir = std::filesystem::path(share_dir) / "data";
    std::filesystem::create_directories(data_dir);

    actual_path_file_.open(data_dir / "actual_path.csv", std::ios::out | std::ios::trunc);
    error_file_.open(data_dir / "error.csv", std::ios::out | std::ios::trunc);

    actual_path_file_ << "time,x,y,yaw\n";
    error_file_ << "time,error\n";
  }

  void planned_path_callback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    planned_path_points_.clear();
    for (const auto & pose : msg->poses) {
      planned_path_points_.emplace_back(pose.pose.position.x, pose.pose.position.y);
    }
  }

  static double point_to_segment_distance(
    double px, double py, double x1, double y1, double x2, double y2)
  {
    const double vx = x2 - x1;
    const double vy = y2 - y1;
    const double wx = px - x1;
    const double wy = py - y1;
    const double seg_len_sq = vx * vx + vy * vy;

    if (seg_len_sq < 1e-9) {
      return std::hypot(px - x1, py - y1);
    }

    const double projection = std::clamp((wx * vx + wy * vy) / seg_len_sq, 0.0, 1.0);
    const double closest_x = x1 + projection * vx;
    const double closest_y = y1 + projection * vy;
    return std::hypot(px - closest_x, py - closest_y);
  }

  double compute_tracking_error(double x, double y) const
  {
    if (planned_path_points_.empty()) {
      return 0.0;
    }

    if (planned_path_points_.size() == 1U) {
      return std::hypot(
        x - planned_path_points_.front().first,
        y - planned_path_points_.front().second);
    }

    double min_error = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i + 1U < planned_path_points_.size(); ++i) {
      const auto & p1 = planned_path_points_[i];
      const auto & p2 = planned_path_points_[i + 1U];
      min_error = std::min(
        min_error,
        point_to_segment_distance(x, y, p1.first, p1.second, p2.first, p2.second));
    }
    return min_error;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const rclcpp::Time current_stamp(msg->header.stamp);

    if (!start_time_initialized_) {
      start_time_ = current_stamp;
      start_time_initialized_ = true;
    }

    const double x = msg->pose.pose.position.x;
    const double y = msg->pose.pose.position.y;
    const double yaw = tf2::getYaw(msg->pose.pose.orientation);
    const double time_sec = (current_stamp - start_time_).seconds();
    const double error = compute_tracking_error(x, y);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = msg->header.stamp;
    pose.pose = msg->pose.pose;
    actual_path_.poses.push_back(pose);
    actual_path_.header.stamp = msg->header.stamp;
    actual_path_pub_->publish(actual_path_);

    actual_path_file_ << time_sec << "," << x << "," << y << "," << yaw << "\n";
    error_file_ << time_sec << "," << error << "\n";
  }

  bool start_time_initialized_{false};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  std::string odom_topic_;
  nav_msgs::msg::Path actual_path_;
  std::vector<std::pair<double, double>> planned_path_points_;
  std::ofstream actual_path_file_;
  std::ofstream error_file_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr planned_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr actual_path_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PathRecorder>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
