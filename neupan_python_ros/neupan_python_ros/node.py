import math
from collections import deque
from pathlib import Path as FilePath

import numpy as np
import rclpy
import torch
import yaml
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from neupan import neupan
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(rotation):
    return math.atan2(
        2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y**2 + rotation.z**2),
    )


class NeuPANNode(Node):
    def __init__(self, **kwargs):
        super().__init__("neupan_python_node", **kwargs)
        config_file = self.declare_parameter("config_file", "").value
        checkpoint = self.declare_parameter("dune_checkpoint", "").value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self.scan_timeout = self.declare_parameter("scan_timeout", 0.6).value
        control_rate = self.declare_parameter("control_rate", 10.0).value
        torch_threads = self.declare_parameter("torch_threads", 1).value

        if not FilePath(config_file).is_file():
            raise ValueError("config_file must point to a planner YAML")
        if not FilePath(checkpoint).is_file():
            raise ValueError("dune_checkpoint must point to a matching Python .pth file")
        if control_rate <= 0 or self.scan_timeout <= 0 or torch_threads < 1:
            raise ValueError("control_rate, scan_timeout and torch_threads must be positive")

        with open(config_file, encoding="utf-8") as config_stream:
            config = yaml.safe_load(config_stream)
        if config["robot"]["kinematics"] != "diff":
            raise ValueError("This ROS adapter supports differential drive")
        if config.get("ipath", {}).get("curve_style", "line") != "line":
            raise ValueError("This ROS adapter consumes polyline reference paths")
        pan_config = dict(config.get("pan", {}), dune_checkpoint=str(FilePath(checkpoint).resolve()))
        torch.set_num_threads(torch_threads)
        self.planner = neupan.init_from_yaml(str(FilePath(config_file).resolve()), pan=pan_config)
        self.planner.eval()
        self.waypoints = None
        self.arrived = False
        self.scans = deque(maxlen=16)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.velocity_pub = self.create_publisher(Twist, "/neupan_cmd_vel", 10)
        self.plan_pub = self.create_publisher(Path, "/neupan_plan", 10)
        self.arrive_pub = self.create_publisher(Bool, "/neupan_arrive", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, "/initial_path", self.on_path, 10)
        self.timer = self.create_timer(1.0 / control_rate, self.control)
        self.get_logger().info("Python NeuPAN ready, waiting for TF, scan and path")

    def on_scan(self, scan):
        if not scan.header.frame_id or not len(scan.ranges):
            return
        if not self.scans:
            self.get_logger().info(f"First scan: {len(scan.ranges)} beams in {scan.header.frame_id}")
        self.scans.append((self.get_clock().now(), scan))

    def scan_with_transform(self, now):
        # SLAM's map TF can trail the newest scan. Use the newest recent
        # sample whose sensor pose is available at its acquisition time.
        timeout_ns = self.scan_timeout * 1e9
        for received, scan in reversed(self.scans):
            if not 0 <= (now - received).nanoseconds <= timeout_ns:
                continue
            stamp = Time.from_msg(scan.header.stamp)
            if self.tf.can_transform(self.map_frame, scan.header.frame_id, stamp):
                transform = self.tf.lookup_transform(
                    self.map_frame, scan.header.frame_id, stamp
                ).transform
                return scan, transform
        return None

    def on_path(self, path):
        if any(
            frame and frame != self.map_frame
            for frame in [path.header.frame_id, *(pose.header.frame_id for pose in path.poses)]
        ):
            self.get_logger().warning(f"Path must use frame {self.map_frame}")
            return

        waypoints = []
        for pose in path.poses:
            position = pose.pose.position
            point = (position.x, position.y)
            if not all(map(math.isfinite, point)):
                self.get_logger().warning("Path has a non-finite coordinate")
                return
            if not waypoints or math.dist(waypoints[-1], point) > 1e-6:
                waypoints.append(point)

        if len(waypoints) < 2:
            self.waypoints = None
            self.arrived = False
            self.publish_stop(self.get_clock().now())
            return
        if waypoints == self.waypoints:
            return

        points = [np.array([[x], [y], [0.0]]) for x, y in waypoints]
        self.planner.ipath.set_ipath_with_waypoints(points)
        self.planner.reset()
        self.waypoints = waypoints
        self.arrived = False
        self.get_logger().info(f"Accepted reference path with {len(points)} poses")

    def obstacle_points(self, scan, transform):
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = (
            np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
        )
        if not np.any(valid):
            return None
        yaw = yaw_from_quaternion(transform.rotation)
        angles = angles[valid] + yaw
        ranges = ranges[valid]
        return np.vstack((
            transform.translation.x + ranges * np.cos(angles),
            transform.translation.y + ranges * np.sin(angles),
        ))

    def publish_stop(self, stamp):
        self.velocity_pub.publish(Twist())
        self.arrive_pub.publish(Bool(data=self.arrived))
        self.publish_plan(stamp, [])

    def publish_plan(self, stamp, states):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = stamp.to_msg()
        for index, state in enumerate(states):
            x, y, yaw = state[:, 0]
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = (stamp + Duration(seconds=index * self.planner.dt)).to_msg()
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(pose)
        self.plan_pub.publish(path)

    def control(self):
        now = self.get_clock().now()
        if self.waypoints is None or self.arrived:
            self.publish_stop(now)
            return
        try:
            scan_input = self.scan_with_transform(now)
            if scan_input is None:
                self.publish_stop(now)
                return
            robot_tf = self.tf.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except TransformException as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            self.publish_stop(now)
            return

        state = np.array([
            [robot_tf.translation.x],
            [robot_tf.translation.y],
            [yaw_from_quaternion(robot_tf.rotation)],
        ])
        try:
            points = self.obstacle_points(*scan_input)
            if points is None and self.planner.pan.dune_layer is not None:
                # No return in range is a valid scan. Clear the previous DUNE distance.
                self.planner.pan.dune_layer.min_distance = math.inf
            # Use the nearest forward sample before the upstream tolerance check.
            # Stopping at the first sample in tolerance can strand progress near the goal.
            self.planner.ipath.closest_point(state, 0.0, self.planner.ipath.ind_range)
            with torch.no_grad():
                action, info = self.planner(state, points)
            self.arrived = bool(info["arrive"])
            if self.arrived or info["stop"] or not np.all(np.isfinite(action)):
                self.publish_stop(now)
                return
            velocity = Twist()
            velocity.linear.x = float(action[0, 0])
            velocity.angular.z = float(action[1, 0])
            self.velocity_pub.publish(velocity)
            self.arrive_pub.publish(Bool(data=False))
            self.publish_plan(now, info["opt_state_list"])
        except Exception as error:
            self.get_logger().error(f"NeuPAN control failed: {error}", throttle_duration_sec=2.0)
            self.publish_stop(now)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NeuPANNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_stop(node.get_clock().now())
            node.destroy_node()
        rclpy.try_shutdown()
