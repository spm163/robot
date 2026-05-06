#!/usr/bin/env python3

import math
from dataclasses import dataclass
from typing import List, Sequence

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


@dataclass
class Point2D:
    x: float
    y: float


@dataclass
class Segment2D:
    x0: float
    x1: float
    y: float


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def distance_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx = bx - ax
    vy = by - ay
    wx = px - ax
    wy = py - ay
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq < 1e-12:
      return math.hypot(px - ax, py - ay)

    t = clamp((wx * vx + wy * vy) / seg_len_sq, 0.0, 1.0)
    proj_x = ax + t * vx
    proj_y = ay + t * vy
    return math.hypot(px - proj_x, py - proj_y)


class ObstacleAwarePathPlanner(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_aware_path_planner")

        self.frame_id = self.declare_parameter("frame_id", "map").value

        self.x_min = float(self.declare_parameter("x_min", -4.0).value)
        self.x_max = float(self.declare_parameter("x_max", 4.0).value)
        self.y_min = float(self.declare_parameter("y_min", -2.5).value)
        self.y_max = float(self.declare_parameter("y_max", 2.5).value)

        self.x_obs = float(self.declare_parameter("x_obs", 1.5).value)
        self.y_obs = float(self.declare_parameter("y_obs", 0.0).value)
        self.r_obs = float(self.declare_parameter("r_obs", 0.45).value)

        self.robot_length = float(self.declare_parameter("robot_length", 0.60).value)
        self.robot_width = float(self.declare_parameter("robot_width", 0.50).value)
        self.obstacle_padding = float(self.declare_parameter("obstacle_padding", 0.10).value)
        self.track_spacing = float(self.declare_parameter("track_spacing", 0.60).value)
        self.publish_period = float(self.declare_parameter("publish_period", 1.0).value)

        self.inner_x_min = self.x_min + self.robot_length * 0.5
        self.inner_x_max = self.x_max - self.robot_length * 0.5
        self.inner_y_min = self.y_min + self.robot_width * 0.5
        self.inner_y_max = self.y_max - self.robot_width * 0.5
        self.r_safe = self.r_obs + self.robot_length * 0.5 + self.obstacle_padding

        if self.inner_x_min >= self.inner_x_max or self.inner_y_min >= self.inner_y_max:
            raise RuntimeError("Robot footprint is larger than the board interior.")

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.path_pub = self.create_publisher(Path, "/planned_path", qos)
        self.path_msg = self.generate_path()
        self.publish_path()
        self.timer = self.create_timer(self.publish_period, self.publish_path)

    def publish_path(self) -> None:
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        for pose in self.path_msg.poses:
            pose.header.stamp = self.path_msg.header.stamp
        self.path_pub.publish(self.path_msg)

    def generate_scanlines(self) -> List[float]:
        ys: List[float] = []
        y = self.inner_y_min
        while y <= self.inner_y_max + 1e-9:
            ys.append(round(y, 6))
            y += self.track_spacing

        if not ys:
            ys.append(round(self.inner_y_min, 6))
        return ys

    def row_segments(self, y: float) -> List[Segment2D]:
        dy = abs(y - self.y_obs)
        if dy >= self.r_safe:
            return [Segment2D(self.inner_x_min, self.inner_x_max, y)]

        dx = math.sqrt(max(0.0, self.r_safe * self.r_safe - dy * dy))
        blocked_left = self.x_obs - dx
        blocked_right = self.x_obs + dx

        segments: List[Segment2D] = []
        left_x1 = min(blocked_left, self.inner_x_max)
        if left_x1 - self.inner_x_min > 1e-6:
            segments.append(Segment2D(self.inner_x_min, left_x1, y))

        right_x0 = max(blocked_right, self.inner_x_min)
        if self.inner_x_max - right_x0 > 1e-6:
            segments.append(Segment2D(right_x0, self.inner_x_max, y))

        return segments

    def ordered_segments(self) -> List[Segment2D]:
        rows = []
        for y in self.generate_scanlines():
            segments = self.row_segments(y)
            if segments:
                rows.append(segments)

        phase_one: List[Segment2D] = []
        phase_two: List[Segment2D] = []

        for segments in rows:
            if len(segments) == 1:
                phase_one.append(segments[0])
            else:
                phase_one.append(segments[0])

        for segments in reversed(rows):
            if len(segments) == 2:
                phase_two.append(segments[1])

        return phase_one + phase_two

    def point_is_valid(self, point: Point2D) -> bool:
        in_bounds = (
            self.inner_x_min - 1e-6 <= point.x <= self.inner_x_max + 1e-6
            and self.inner_y_min - 1e-6 <= point.y <= self.inner_y_max + 1e-6
        )
        if not in_bounds:
            return False

        dist = math.hypot(point.x - self.x_obs, point.y - self.y_obs)
        return dist > self.r_safe + 1e-6

    def segment_is_clear(self, p0: Point2D, p1: Point2D) -> bool:
        if not self.point_is_valid(p0) or not self.point_is_valid(p1):
            return False

        distance = distance_point_to_segment(self.x_obs, self.y_obs, p0.x, p0.y, p1.x, p1.y)
        return distance > self.r_safe + 1e-6

    def route_is_clear(self, route: Sequence[Point2D]) -> bool:
        if len(route) < 2:
            return True
        for i in range(len(route) - 1):
            if not self.segment_is_clear(route[i], route[i + 1]):
                return False
        return True

    def choose_transition(self, current: Point2D, target: Point2D) -> List[Point2D]:
        direct = [current, target]
        if self.route_is_clear(direct):
            return [target]

        candidates: List[List[Point2D]] = [
            [current, Point2D(current.x, target.y), target],
            [current, Point2D(target.x, current.y), target],
        ]

        upper_bridge_y = clamp(
            self.y_obs + self.r_safe + max(0.05, 0.25 * self.track_spacing),
            self.inner_y_min,
            self.inner_y_max,
        )
        lower_bridge_y = clamp(
            self.y_obs - self.r_safe - max(0.05, 0.25 * self.track_spacing),
            self.inner_y_min,
            self.inner_y_max,
        )

        candidates.append(
            [current, Point2D(current.x, upper_bridge_y), Point2D(target.x, upper_bridge_y), target]
        )
        candidates.append(
            [current, Point2D(current.x, lower_bridge_y), Point2D(target.x, lower_bridge_y), target]
        )
        candidates.append(
            [current, Point2D(self.inner_x_min, current.y), Point2D(self.inner_x_min, target.y), target]
        )
        candidates.append(
            [current, Point2D(self.inner_x_max, current.y), Point2D(self.inner_x_max, target.y), target]
        )

        for route in candidates:
            if self.route_is_clear(route):
                return route[1:]

        self.get_logger().warn(
            "No fully safe transition route was found between consecutive scan segments. "
            "Falling back to the target point directly."
        )
        return [target]

    def segments_to_points(self, segments: Sequence[Segment2D]) -> List[Point2D]:
        if not segments:
            raise RuntimeError("No valid scan segments were generated.")

        points: List[Point2D] = []

        for index, segment in enumerate(segments):
            left = Point2D(segment.x0, segment.y)
            right = Point2D(segment.x1, segment.y)
            start = left if index % 2 == 0 else right
            end = right if index % 2 == 0 else left

            if not points:
                points.append(start)
            else:
                points.extend(self.choose_transition(points[-1], start))

            if math.hypot(points[-1].x - end.x, points[-1].y - end.y) > 1e-6:
                points.append(end)

        deduped: List[Point2D] = []
        for point in points:
            if not deduped:
                deduped.append(point)
                continue
            if math.hypot(point.x - deduped[-1].x, point.y - deduped[-1].y) > 1e-6:
                deduped.append(point)

        return deduped

    def validate_points(self, points: Sequence[Point2D]) -> None:
        if not points:
            raise RuntimeError("Path generation produced no points.")

        for point in points:
            if not self.point_is_valid(point):
                raise RuntimeError(
                    f"Point ({point.x:.3f}, {point.y:.3f}) is outside the board or inside the inflated obstacle."
                )

        for i in range(len(points) - 1):
            if not self.segment_is_clear(points[i], points[i + 1]):
                raise RuntimeError(
                    "Generated path contains a segment that crosses the inflated obstacle or leaves the board."
                )

    def build_path_message(self, points: Sequence[Point2D]) -> Path:
        path = Path()
        path.header.frame_id = self.frame_id

        for index, point in enumerate(points):
            pose = PoseStamped()
            pose.header.frame_id = self.frame_id
            pose.pose.position.x = float(point.x)
            pose.pose.position.y = float(point.y)
            pose.pose.position.z = 0.0

            if index + 1 < len(points):
                next_point = points[index + 1]
                yaw = math.atan2(next_point.y - point.y, next_point.x - point.x)
            elif index > 0:
                prev_point = points[index - 1]
                yaw = math.atan2(point.y - prev_point.y, point.x - prev_point.x)
            else:
                yaw = 0.0

            pose.pose.orientation = yaw_to_quaternion(yaw)
            path.poses.append(pose)

        return path

    def generate_path(self) -> Path:
        segments = self.ordered_segments()
        points = self.segments_to_points(segments)
        self.validate_points(points)

        self.get_logger().info(
            "Generated obstacle-aware zig-zag path with %d points. "
            "Board=[%.2f, %.2f]x[%.2f, %.2f], start=(%.2f, %.2f), r_safe=%.2f",
            len(points),
            self.x_min,
            self.x_max,
            self.y_min,
            self.y_max,
            self.inner_x_min,
            self.inner_y_min,
            self.r_safe,
        )

        return self.build_path_message(points)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleAwarePathPlanner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
