// Copyright (c) 2025 Ruihua Han. See LICENSE.

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <utility>
#include <vector>

#include "absl/status/status.h"
#include "planner.h"

namespace neupan_cpp {
namespace {

using LaserScan = sensor_msgs::msg::LaserScan;
using Path = nav_msgs::msg::Path;
using Twist = geometry_msgs::msg::Twist;

constexpr std::size_t kScanHistoryDepth = 16;

double Yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class NeupanNode : public rclcpp::Node {
 public:
  NeupanNode() : Node("neupan_cpp_node"), tf_(get_clock()), tf_listener_(tf_) {}

  absl::Status Initialize() {
    const auto config = declare_parameter<std::string>("config_file", "");
    const auto checkpoint =
        declare_parameter<std::string>("dune_checkpoint", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ =
        declare_parameter<std::string>("base_frame", "base_footprint");
    scan_timeout_ = declare_parameter("scan_timeout", 0.6);
    const double control_rate = declare_parameter("control_rate", 10.0);
    if (config.empty() || map_frame_.empty() || base_frame_.empty() ||
        !std::isfinite(control_rate) || control_rate < 1.0 ||
        control_rate > 1000.0 || !std::isfinite(scan_timeout_) ||
        scan_timeout_ <= 0.0) {
      return absl::InvalidArgumentError(
          "Provide config_file and nonempty frames, a control rate in [1, "
          "1000] Hz, and a positive scan timeout");
    }

    auto planner = Planner::FromYaml(config, checkpoint);
    if (!planner.ok()) return planner.status();
    planner_.emplace(std::move(*planner));
    control_period_ = 1.0 / control_rate;

    // 发布器
    velocity_pub_ = create_publisher<Twist>("/neupan_cmd_vel", 10);
    plan_pub_ = create_publisher<Path>("/neupan_plan", 10);
    arrived_pub_ = create_publisher<std_msgs::msg::Bool>("/neupan_arrive", 10);

    // 订阅器
    scan_sub_ = create_subscription<LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](LaserScan::ConstSharedPtr scan) { OnScan(std::move(scan)); });
    path_sub_ = create_subscription<Path>(
        "/initial_path", 10, [this](const Path& path) { OnPath(path); });
    
    // 定时器
    // The control period and scan freshness use the same ROS clock.
    timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(control_period_),
        [this] { Control(); });
    RCLCPP_INFO(get_logger(), "C++ NeuPAN ready (%s)", config.c_str());
    return absl::OkStatus();
  }

 private:
  struct ScanSample {
    rclcpp::Time received;
    LaserScan::ConstSharedPtr scan;
  };

  // 扫描检查
  void OnScan(LaserScan::ConstSharedPtr scan) {
    if (scan->header.frame_id.empty() || scan->ranges.empty() ||
        !std::isfinite(scan->angle_min) ||
        !std::isfinite(scan->angle_increment) ||
        !std::isfinite(scan->range_min) || !std::isfinite(scan->range_max) ||
        scan->range_min < 0.0F || scan->range_max <= scan->range_min) {
      return;
    }
    // Positive infinity means an unobstructed beam. An entirely corrupt
    // scan must not refresh the watchdog.
    const bool has_valid_beam = std::ranges::any_of(scan->ranges, [&](float r) {
      return (std::isinf(r) && r > 0.0F) ||
             (std::isfinite(r) && r >= scan->range_min && r <= scan->range_max);
    });
    if (!has_valid_beam) return;
    if (scans_.size() == kScanHistoryDepth) scans_.pop_front();
    if (scans_.empty()) {
      RCLCPP_INFO(get_logger(), "First scan: %zu beams in %s",
                  scan->ranges.size(), scan->header.frame_id.c_str());
    }
    scans_.push_back({now(), std::move(scan)});
  }


  // 参考路径处理
  void OnPath(const Path& message) {
    if (!message.header.frame_id.empty() &&
        message.header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "Reference path must use %s",
                  map_frame_.c_str());
      return;
    }

    // 路径数据转换
    std::vector<ReferencePath::PathPoint> path;
    path.reserve(message.poses.size());
    for (const auto& pose : message.poses) {
      if (!pose.header.frame_id.empty() && pose.header.frame_id != map_frame_) {
        RCLCPP_WARN(get_logger(), "Reference poses must use %s",
                    map_frame_.c_str());
        return;
      }
      const Vec2 xy(pose.pose.position.x, pose.pose.position.y);
      if (!xy.allFinite()) {
        RCLCPP_WARN(get_logger(),
                    "Ignoring a path with non-finite coordinates");
        return;
      }
      if (path.empty() || (path.back().head<2>() - xy).norm() > 1e-6) {
        path.emplace_back(xy.x(), xy.y(), 0.0, 1.0);
      }
    }

    // 有效性检测
    if (path.size() < 2) path.clear();
    if (std::ranges::equal(path, path_, [](const auto& a, const auto& b) {
          return a.isApprox(b, 1e-9);
        })) {
      return;
    }

    // 重置规划器，如果已经在规划，就直接重新规划
    // Repeated messages are ignored. A new route starts from the closest
    // sample to the last known pose while retaining the current command.
    planner_->Reset();
    if (last_pose_ && !path.empty()) {  // 已经在规划了，重规划
      planner_->ReplaceInitialPath(path, *last_pose_);
    } else {                            // 第一次规划，就设置为初始化路径
      planner_->SetInitialPath(path);
    }
    path_ = std::move(path);
    arrived_ = false;
    RCLCPP_INFO(get_logger(), "Accepted reference path with %zu poses",
                path_.size());
  }

  std::optional<Mat2X> FindObstaclePoints(const rclcpp::Time& time) {
    for (auto it = scans_.rbegin(); it != scans_.rend(); ++it) {
      const auto& scan = *it->scan;
      const double age = (time - it->received).seconds();
      const rclcpp::Time stamp(scan.header.stamp,
                               get_clock()->get_clock_type());
      const double measurement_age =
          stamp.nanoseconds() == 0 ? age : (time - stamp).seconds();
      if (age < 0.0 || age > scan_timeout_ || measurement_age < 0.0 ||
          measurement_age > scan_timeout_) {
        continue;
      }

      // SLAM TF may trail the latest scan. Fall back to the newest still
      // fresh scan with a transform at acquisition time, not today's pose.
      if (!tf_.canTransform(map_frame_, scan.header.frame_id, stamp,
                            rclcpp::Duration::from_seconds(0.0))) {
        continue;
      }
      const auto transform =
          tf_.lookupTransform(map_frame_, scan.header.frame_id, stamp)
              .transform;
      const auto& q = transform.rotation;
      const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
      Mat2X points(2, static_cast<Eigen::Index>(scan.ranges.size()));
      Eigen::Index count = 0;
      for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        const double range = scan.ranges[i];
        if (!std::isfinite(range) || range < scan.range_min ||
            range >= scan.range_max) {
          continue;
        }
        const double angle =
            scan.angle_min + static_cast<double>(i) * scan.angle_increment;
        const auto rotated = tf2::quatRotate(
            rotation, tf2::Vector3(range * std::cos(angle),
                                   range * std::sin(angle), 0.0));
        points.col(count++) << rotated.x() + transform.translation.x,
            rotated.y() + transform.translation.y;
      }
      points.conservativeResize(Eigen::NoChange, count);
      return points;
    }
    return std::nullopt;
  }

  void Publish(const rclcpp::Time& time, const Twist& twist,
               const Mat3X& states) {
    velocity_pub_->publish(twist);
    std_msgs::msg::Bool arrived;
    arrived.data = arrived_;
    arrived_pub_->publish(arrived);

    Path plan;
    plan.header.frame_id = map_frame_;
    plan.header.stamp = time;
    plan.poses.reserve(states.cols());
    for (Eigen::Index i = 0; i < states.cols(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = map_frame_;
      pose.header.stamp =
          time + rclcpp::Duration::from_seconds(i * planner_->robot().dt);
      pose.pose.position.x = states(0, i);
      pose.pose.position.y = states(1, i);
      pose.pose.orientation.z = std::sin(states(2, i) / 2.0);
      pose.pose.orientation.w = std::cos(states(2, i) / 2.0);
      plan.poses.push_back(std::move(pose));
    }
    plan_pub_->publish(plan);
  }

  void Stop(const rclcpp::Time& time) {
    // Consumers may hold the last twist. Publish an explicit zero and
    // an empty trajectory on every stopped control cycle.
    command_.setZero();
    last_command_time_ = time;
    Publish(time, Twist{}, Mat3X(3, 0));
  }

  // 控制定时回调
  void Control() {
    const auto time = now();
    if (arrived_ || (!planner_->ipath().HasPath() &&
                     !planner_->ipath().HasConfiguredWaypoints())) {
      Stop(time);
      return;
    }
    std::optional<Mat2X> points;
    try {
      points = FindObstaclePoints(time);
      if (!points) {
        Stop(time);
        return;
      }
      const auto transform =
          tf_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero)
              .transform;
      last_pose_ = Vec3(transform.translation.x, transform.translation.y,
                        Yaw(transform.rotation));
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s",
                           error.what());
      Stop(time);
      return;
    }

    const double elapsed = last_command_time_
                               ? (time - *last_command_time_).seconds()
                               : control_period_;
    Planner::Info info;
    const Vec2 action = planner_->Forward(
        *last_pose_, *points, info,
        Planner::Command{.action = command_, .elapsed = elapsed});
    arrived_ = info.arrive;
    if (arrived_ || info.stop || !info.solved) {
      if (!info.error.ok()) {
        const auto error = info.error.ToString();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s",
                             error.c_str());
      } else if (!info.solved && !arrived_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "OSQP produced no usable plan (status %d)",
                             info.solver_status);
      }
      Stop(time);
      return;
    }

    Twist twist;

    
    if (planner_->robot().kinematics == Kinematics::kOmni) { // 1.Omni 动力学方程
      const double c = std::cos(last_pose_->z());
      const double s = std::sin(last_pose_->z());
      twist.linear.x = c * action.x() + s * action.y();
      twist.linear.y = -s * action.x() + c * action.y();
    } else {  // 2.diff 差速小车动力学方差
      twist.linear.x = action.x();
      twist.angular.z = action.y();
    }
    command_ = action;
    last_command_time_ = time;
    Publish(time, twist, info.opt_s);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  std::optional<Planner> planner_;
  std::string map_frame_;
  std::string base_frame_;
  double scan_timeout_ = 0.0;
  double control_period_ = 0.0;
  std::deque<ScanSample> scans_;
  std::vector<ReferencePath::PathPoint> path_;
  std::optional<Vec3> last_pose_;
  std::optional<rclcpp::Time> last_command_time_;
  Vec2 command_ = Vec2::Zero();
  bool arrived_ = false;

  rclcpp::Publisher<Twist>::SharedPtr velocity_pub_;
  rclcpp::Publisher<Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arrived_pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace neupan_cpp

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<neupan_cpp::NeupanNode>();
  const auto status = node->Initialize();
  if (!status.ok()) {
    RCLCPP_ERROR(node->get_logger(), "%s", status.ToString().c_str());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
