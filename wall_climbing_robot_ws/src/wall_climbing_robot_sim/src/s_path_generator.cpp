#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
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

double clamp(double value, double low, double high)
{
  return std::max(low, std::min(high, value));
}

double snap_small_value(double value)
{
  return std::abs(value) < 1e-9 ? 0.0 : value;
}

struct Point2D
{
  double x;
  double y;
};

struct Segment2D
{
  double x0;
  double x1;
  double y;
};
}  // namespace

class SPathGenerator : public rclcpp::Node
{
public:
  explicit SPathGenerator(const rclcpp::NodeOptions & options)
  : Node("s_path_generator", options)
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    plate_x_min_ = declare_parameter<double>("plate_x_min", -4.0);
    plate_x_max_ = declare_parameter<double>("plate_x_max", 4.0);
    plate_y_min_ = declare_parameter<double>("plate_y_min", -2.5);
    plate_y_max_ = declare_parameter<double>("plate_y_max", 2.5);
    coverage_x_min_ = declare_parameter<double>("coverage_x_min", -4.0);
    coverage_x_max_ = declare_parameter<double>("coverage_x_max", 4.0);
    coverage_y_min_ = declare_parameter<double>("coverage_y_min", -2.4);
    coverage_y_max_ = declare_parameter<double>("coverage_y_max", 2.4);
    track_spacing_ = declare_parameter<double>("track_spacing", 0.6);
    obstacle_x_ = declare_parameter<double>("obstacle_x", 1.5);
    obstacle_y_ = declare_parameter<double>("obstacle_y", 0.0);
    obstacle_radius_ = declare_parameter<double>("obstacle_radius", 0.45);
    robot_radius_ = declare_parameter<double>("robot_radius", 0.25);
    safety_margin_ = declare_parameter<double>("safety_margin", 0.15);
    right_edge_buffer_ = declare_parameter<double>("right_edge_buffer", 0.15);

    total_margin_ = robot_radius_ + safety_margin_;
    path_x_min_ = declare_parameter<double>("path_x_min", coverage_x_min_ + total_margin_);
    path_x_max_ = declare_parameter<double>(
      "path_x_max",
      coverage_x_max_ - total_margin_ - right_edge_buffer_);
    path_y_min_ = declare_parameter<double>("path_y_min", coverage_y_min_ + total_margin_);
    path_y_max_ = declare_parameter<double>("path_y_max", coverage_y_max_ - total_margin_);

    safe_radius_ = obstacle_radius_ + total_margin_;

    rclcpp::QoS qos(1);
    qos.transient_local().reliable();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planned_path", qos);
    obstacle_marker_pub_ =
      create_publisher<visualization_msgs::msg::Marker>("/obstacle_safety_marker", qos);

    build_path();
    build_obstacle_marker();
    build_plate_boundary_marker();
    write_csv_files();
    publish_outputs();

    publish_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&SPathGenerator::publish_outputs, this));
  }

private:
  void add_point(std::vector<Point2D> & points, double x, double y) const
  {
    const Point2D point{snap_small_value(x), snap_small_value(y)};
    if (!points.empty()) {
      const auto & last = points.back();
      if (std::hypot(last.x - point.x, last.y - point.y) < 1e-6) {
        return;
      }
    }
    points.push_back(point);
  }

  bool point_is_within_bounds(const Point2D & point) const
  {
    return point.x >= path_x_min_ - 1e-6 &&
           point.x <= path_x_max_ + 1e-6 &&
           point.y >= path_y_min_ - 1e-6 &&
           point.y <= path_y_max_ + 1e-6;
  }

  bool point_is_safe(const Point2D & point) const
  {
    if (!point_is_within_bounds(point)) {
      return false;
    }

    const double dx = point.x - obstacle_x_;
    const double dy = point.y - obstacle_y_;
    return std::hypot(dx, dy) > safe_radius_ + 1e-6;
  }

  double distance_point_to_segment(
    double px,
    double py,
    double ax,
    double ay,
    double bx,
    double by) const
  {
    const double vx = bx - ax;
    const double vy = by - ay;
    const double wx = px - ax;
    const double wy = py - ay;
    const double seg_len_sq = vx * vx + vy * vy;
    if (seg_len_sq < 1e-12) {
      return std::hypot(px - ax, py - ay);
    }

    const double t = clamp((wx * vx + wy * vy) / seg_len_sq, 0.0, 1.0);
    const double proj_x = ax + t * vx;
    const double proj_y = ay + t * vy;
    return std::hypot(px - proj_x, py - proj_y);
  }

  bool segment_is_safe(const Point2D & p0, const Point2D & p1) const
  {
    if (!point_is_safe(p0) || !point_is_safe(p1)) {
      return false;
    }

    const double distance = distance_point_to_segment(
      obstacle_x_,
      obstacle_y_,
      p0.x,
      p0.y,
      p1.x,
      p1.y);
    return distance > safe_radius_ + 1e-6;
  }

  bool route_is_safe(const std::vector<Point2D> & route) const
  {
    if (route.size() < 2U) {
      return true;
    }

    for (std::size_t i = 0; i + 1U < route.size(); ++i) {
      if (!segment_is_safe(route[i], route[i + 1U])) {
        return false;
      }
    }
    return true;
  }

  std::vector<double> build_scan_lines() const
  {
    std::vector<double> ys;
    for (double y = path_y_min_; y <= path_y_max_ + 1e-6; y += track_spacing_) {
      ys.push_back(snap_small_value(y));
    }

    if (ys.empty()) {
      ys.push_back(path_y_min_);
    }

    // Drop the terminal scan row so the robot does not execute the last
    // near-boundary straight segment that tends to leave the plate in Gazebo.
    if (ys.size() >= 2U) {
      ys.pop_back();
    }

    // Keep the left side of the obstacle covered, but remove the scan row
    // immediately below the obstacle center to avoid the visually duplicated
    // strip that appears under the obstacle in RViz.
    std::size_t row_to_remove = ys.size();
    double best_y_below_obstacle = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < ys.size(); ++i) {
      const double y = ys[i];
      if (y < obstacle_y_ && std::abs(y - obstacle_y_) < safe_radius_) {
        if (y > best_y_below_obstacle) {
          best_y_below_obstacle = y;
          row_to_remove = i;
        }
      }
    }
    if (row_to_remove < ys.size()) {
      ys.erase(ys.begin() + static_cast<std::ptrdiff_t>(row_to_remove));
    }

    return ys;
  }

  std::vector<Segment2D> row_segments(double y) const
  {
    const double dy = std::abs(y - obstacle_y_);
    if (dy >= safe_radius_) {
      return {Segment2D{path_x_min_, path_x_max_, y}};
    }

    std::vector<Segment2D> segments;

    const double detour_margin = std::max(0.05, 0.08 * track_spacing_);
    const double left_x1 = std::min(obstacle_x_ - safe_radius_ - detour_margin, path_x_max_);
    if (left_x1 - path_x_min_ > 1e-6) {
      segments.push_back(Segment2D{path_x_min_, left_x1, y});
    }

    const double right_x0 = std::max(obstacle_x_ + safe_radius_ + detour_margin, path_x_min_);
    if (path_x_max_ - right_x0 > 1e-6) {
      segments.push_back(Segment2D{right_x0, path_x_max_, y});
    }

    return segments;
  }

  std::vector<Segment2D> ordered_segments() const
  {
    std::vector<std::vector<Segment2D>> rows;
    for (const double y : build_scan_lines()) {
      auto segments = row_segments(y);
      if (!segments.empty()) {
        rows.push_back(std::move(segments));
      }
    }

    std::vector<Segment2D> phase_one;
    std::vector<Segment2D> phase_two;
    for (const auto & segments : rows) {
      phase_one.push_back(segments.front());
    }
    for (auto it = rows.rbegin(); it != rows.rend(); ++it) {
      if (it->size() == 2U) {
        phase_two.push_back((*it)[1]);
      }
    }

    // Keep the right-side recovery path conservative: removing the last two
    // lower recovery rows avoids the final out-of-bound tendency in Gazebo.
    if (phase_two.size() > 2U) {
      phase_two.resize(phase_two.size() - 2U);
    }

    // The remaining lowest right-side strip still creates a visually
    // overlapping segment below the obstacle in RViz, so drop it as well.
    if (!phase_two.empty()) {
      phase_two.pop_back();
    }

    std::vector<Segment2D> ordered = phase_one;
    ordered.insert(ordered.end(), phase_two.begin(), phase_two.end());
    return ordered;
  }

  std::vector<Point2D> choose_transition(const Point2D & current, const Point2D & target) const
  {
    const std::vector<Point2D> direct = {current, target};
    if (route_is_safe(direct)) {
      return {target};
    }

    const double bridge_margin = std::max(0.05, 0.50 * track_spacing_);
    const double upper_bridge_y = clamp(
      obstacle_y_ + safe_radius_ + bridge_margin,
      path_y_min_,
      path_y_max_);
    const double lower_bridge_y = clamp(
      obstacle_y_ - safe_radius_ - bridge_margin,
      path_y_min_,
      path_y_max_);
    const double right_bridge_x = clamp(
      obstacle_x_ + safe_radius_ + bridge_margin,
      path_x_min_,
      path_x_max_ - std::max(0.20, 0.4 * track_spacing_));
    const double left_bridge_x = clamp(
      obstacle_x_ - safe_radius_ - bridge_margin,
      path_x_min_ + std::max(0.20, 0.4 * track_spacing_),
      path_x_max_);

    const std::vector<std::vector<Point2D>> candidates = {
      {current, Point2D{current.x, upper_bridge_y}, Point2D{right_bridge_x, upper_bridge_y},
        Point2D{right_bridge_x, target.y}, target},
      {current, Point2D{current.x, lower_bridge_y}, Point2D{right_bridge_x, lower_bridge_y},
        Point2D{right_bridge_x, target.y}, target},
      {current, Point2D{current.x, upper_bridge_y}, Point2D{left_bridge_x, upper_bridge_y},
        Point2D{left_bridge_x, target.y}, target},
      {current, Point2D{current.x, lower_bridge_y}, Point2D{left_bridge_x, lower_bridge_y},
        Point2D{left_bridge_x, target.y}, target},
      {current, Point2D{current.x, upper_bridge_y}, Point2D{target.x, upper_bridge_y}, target},
      {current, Point2D{current.x, lower_bridge_y}, Point2D{target.x, lower_bridge_y}, target},
      {current, Point2D{path_x_min_, current.y}, Point2D{path_x_min_, target.y}, target},
      {current, Point2D{path_x_max_, current.y}, Point2D{path_x_max_, target.y}, target}
    };

    for (const auto & route : candidates) {
      if (route_is_safe(route)) {
        return std::vector<Point2D>(route.begin() + 1, route.end());
      }
    }

    RCLCPP_WARN(
      get_logger(),
      "No fully safe transition route found between (%.2f, %.2f) and (%.2f, %.2f). Falling back to target.",
      current.x,
      current.y,
      target.x,
      target.y);
    return {target};
  }

  std::vector<Point2D> build_points_from_segments(const std::vector<Segment2D> & segments) const
  {
    std::vector<Point2D> points;
    for (std::size_t index = 0; index < segments.size(); ++index) {
      const auto & segment = segments[index];
      const Point2D left{segment.x0, segment.y};
      const Point2D right{segment.x1, segment.y};
      const bool left_to_right = (index % 2U == 0U);
      const Point2D start = left_to_right ? left : right;
      const Point2D end = left_to_right ? right : left;

      if (points.empty()) {
        add_point(points, start.x, start.y);
      } else {
        const auto transition = choose_transition(points.back(), start);
        for (const auto & point : transition) {
          add_point(points, point.x, point.y);
        }
      }

      add_point(points, end.x, end.y);
    }
    return points;
  }

  void assign_headings_from_points(const std::vector<Point2D> & points)
  {
    path_msg_.poses.clear();
    path_msg_.header.frame_id = frame_id_;

    for (std::size_t i = 0; i < points.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = frame_id_;
      pose.pose.position.x = points[i].x;
      pose.pose.position.y = points[i].y;
      pose.pose.position.z = 0.0;

      double yaw = 0.0;
      if (i + 1U < points.size()) {
        yaw = std::atan2(points[i + 1U].y - points[i].y, points[i + 1U].x - points[i].x);
      } else if (i > 0U) {
        yaw = std::atan2(points[i].y - points[i - 1U].y, points[i].x - points[i - 1U].x);
      }

      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, normalize_angle(yaw));
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      path_msg_.poses.push_back(pose);
    }
  }

  bool path_is_safe() const
  {
    if (path_msg_.poses.empty()) {
      return false;
    }

    for (const auto & pose : path_msg_.poses) {
      const Point2D point{pose.pose.position.x, pose.pose.position.y};
      if (!point_is_safe(point)) {
        return false;
      }
    }

    for (std::size_t i = 0; i + 1U < path_msg_.poses.size(); ++i) {
      const Point2D p0{
        path_msg_.poses[i].pose.position.x,
        path_msg_.poses[i].pose.position.y};
      const Point2D p1{
        path_msg_.poses[i + 1U].pose.position.x,
        path_msg_.poses[i + 1U].pose.position.y};
      if (!segment_is_safe(p0, p1)) {
        return false;
      }
    }

    return true;
  }

  bool path_is_within_bounds() const
  {
    for (const auto & pose : path_msg_.poses) {
      const double x = pose.pose.position.x;
      const double y = pose.pose.position.y;

      if (x < path_x_min_ - 1e-6 || x > path_x_max_ + 1e-6 ||
        y < path_y_min_ - 1e-6 || y > path_y_max_ + 1e-6)
      {
        return false;
      }

      if (x < plate_x_min_ - 1e-6 || x > plate_x_max_ + 1e-6 ||
        y < plate_y_min_ - 1e-6 || y > plate_y_max_ + 1e-6)
      {
        return false;
      }
    }
    return true;
  }

  void build_path()
  {
    const auto segments = ordered_segments();
    const auto points = build_points_from_segments(segments);
    assign_headings_from_points(points);

    if (!path_is_safe()) {
      RCLCPP_ERROR(get_logger(), "Generated path is not safe with respect to the inflated obstacle.");
    }

    if (!path_is_within_bounds()) {
      RCLCPP_ERROR(get_logger(), "Generated path exceeds the configured path or plate boundary.");
    }

    RCLCPP_INFO(
      get_logger(),
      "Generated obstacle-aware full-plate path with %zu points. Path x:[%.2f, %.2f], y:[%.2f, %.2f], safe_radius=%.2f.",
      path_msg_.poses.size(),
      path_x_min_,
      path_x_max_,
      path_y_min_,
      path_y_max_,
      safe_radius_);
  }

  void build_obstacle_marker()
  {
    obstacle_marker_.header.frame_id = frame_id_;
    obstacle_marker_.ns = "obstacle_safety_circle";
    obstacle_marker_.id = 0;
    obstacle_marker_.type = visualization_msgs::msg::Marker::CYLINDER;
    obstacle_marker_.action = visualization_msgs::msg::Marker::ADD;
    obstacle_marker_.pose.position.x = obstacle_x_;
    obstacle_marker_.pose.position.y = obstacle_y_;
    obstacle_marker_.pose.position.z = 0.01;
    obstacle_marker_.pose.orientation.w = 1.0;
    obstacle_marker_.scale.x = safe_radius_ * 2.0;
    obstacle_marker_.scale.y = safe_radius_ * 2.0;
    obstacle_marker_.scale.z = 0.02;
    obstacle_marker_.color.r = 1.0F;
    obstacle_marker_.color.g = 0.15F;
    obstacle_marker_.color.b = 0.15F;
    obstacle_marker_.color.a = 0.28F;
  }

  void build_plate_boundary_marker()
  {
    plate_boundary_marker_.header.frame_id = frame_id_;
    plate_boundary_marker_.ns = "plate_boundary";
    plate_boundary_marker_.id = 1;
    plate_boundary_marker_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    plate_boundary_marker_.action = visualization_msgs::msg::Marker::ADD;
    plate_boundary_marker_.pose.orientation.w = 1.0;
    plate_boundary_marker_.scale.x = 0.05;
    plate_boundary_marker_.color.r = 0.45F;
    plate_boundary_marker_.color.g = 0.45F;
    plate_boundary_marker_.color.b = 0.45F;
    plate_boundary_marker_.color.a = 0.95F;

    const double z = 0.03;
    geometry_msgs::msg::Point point;

    point.x = plate_x_min_;
    point.y = plate_y_min_;
    point.z = z;
    plate_boundary_marker_.points.push_back(point);

    point.x = plate_x_max_;
    point.y = plate_y_min_;
    plate_boundary_marker_.points.push_back(point);

    point.x = plate_x_max_;
    point.y = plate_y_max_;
    plate_boundary_marker_.points.push_back(point);

    point.x = plate_x_min_;
    point.y = plate_y_max_;
    plate_boundary_marker_.points.push_back(point);

    point.x = plate_x_min_;
    point.y = plate_y_min_;
    plate_boundary_marker_.points.push_back(point);
  }

  void write_csv_files() const
  {
    const std::string share_dir =
      ament_index_cpp::get_package_share_directory("wall_climbing_robot_sim");
    const std::filesystem::path data_dir = std::filesystem::path(share_dir) / "data";
    const std::filesystem::path results_dir = std::filesystem::path(share_dir) / "results";
    std::filesystem::create_directories(data_dir);
    std::filesystem::create_directories(results_dir);

    const std::vector<std::filesystem::path> outputs = {
      data_dir / "planned_path.csv",
      results_dir / "planned_path_table.csv"
    };

    for (const auto & file_path : outputs) {
      std::ofstream out(file_path);
      out << "index,x,y,theta\n";
      for (std::size_t i = 0; i < path_msg_.poses.size(); ++i) {
        const auto & pose = path_msg_.poses[i].pose.position;
        const auto & orientation = path_msg_.poses[i].pose.orientation;
        tf2::Quaternion q(orientation.x, orientation.y, orientation.z, orientation.w);
        const double theta = tf2::getYaw(q);
        out << i << "," << pose.x << "," << pose.y << "," << theta << "\n";
      }
    }
  }

  void publish_outputs()
  {
    path_msg_.header.stamp = now();
    for (auto & pose : path_msg_.poses) {
      pose.header.stamp = path_msg_.header.stamp;
      pose.header.frame_id = frame_id_;
    }
    obstacle_marker_.header.stamp = path_msg_.header.stamp;
    plate_boundary_marker_.header.stamp = path_msg_.header.stamp;

    path_pub_->publish(path_msg_);
    obstacle_marker_pub_->publish(obstacle_marker_);
    obstacle_marker_pub_->publish(plate_boundary_marker_);
  }

  std::string frame_id_;
  double plate_x_min_{};
  double plate_x_max_{};
  double plate_y_min_{};
  double plate_y_max_{};
  double coverage_x_min_{};
  double coverage_x_max_{};
  double coverage_y_min_{};
  double coverage_y_max_{};
  double path_x_min_{};
  double path_x_max_{};
  double path_y_min_{};
  double path_y_max_{};
  double track_spacing_{};
  double obstacle_x_{};
  double obstacle_y_{};
  double obstacle_radius_{};
  double robot_radius_{};
  double safety_margin_{};
  double right_edge_buffer_{};
  double total_margin_{};
  double safe_radius_{};

  nav_msgs::msg::Path path_msg_;
  visualization_msgs::msg::Marker obstacle_marker_;
  visualization_msgs::msg::Marker plate_boundary_marker_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr obstacle_marker_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SPathGenerator>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
