/*
 * neupan_cpp: C++ port of the NeuPAN planner.
 *
 * Ported from NeuPAN (https://github.com/hanruihua/NeuPAN),
 * Copyright (c) 2025 Ruihua Han <hanrh@connect.hku.hk>.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version. See <https://www.gnu.org/licenses/>.
 */

#include "reference_path.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace neupan_cpp {

double WrapToPi(double rad) {
  constexpr double kFullTurn = 2.0 * std::numbers::pi;
  rad = std::fmod(rad, kFullTurn);
  if (rad > std::numbers::pi) rad -= kFullTurn;
  if (rad < -std::numbers::pi) rad += kFullTurn;
  return rad;
}

ReferencePath::ReferencePath(const RobotModel& robot, double ref_speed,
                             const Options& opts)
    : robot_(robot),
      prediction_steps_(robot.prediction_steps),
      dt_(robot.dt),
      ref_speed_(ref_speed),
      opts_(opts) {
  interval_ = opts.interval > 0.0 ? opts.interval : dt_ * ref_speed_;
}

std::vector<ReferencePath::PathPoint> ReferencePath::GenerateLineCurve(
    const std::vector<Vec3>& waypoints) const {
  // Port of gctl curve_generator.generate_line + curve_from_waypoints
  // followed by initial_path._ensure_consistent_angles.
  constexpr std::size_t kMaxPathSamples = 200000;
  std::vector<PathPoint> curve;
  if (waypoints.empty()) return curve;
  curve.emplace_back(waypoints[0].x(), waypoints[0].y(), waypoints[0].z(), 1.0);

  for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
    const Vec2 sp = waypoints[i].head<2>();
    const Vec2 ep = waypoints[i + 1].head<2>();
    const Vec2 diff = ep - sp;
    const double length = diff.norm();
    if (!std::isfinite(length) ||
        length / interval_ + 1.0 > kMaxPathSamples - curve.size()) {
      return {};  // Bound the interpolation work for malformed or oversized
                  // paths.
    }
    if (length < 1e-9) continue;  // skip duplicate/degenerate waypoints
    const Vec2 dir = diff / length;
    const double theta = std::atan2(diff.y(), diff.x());

    double cur_len = 0.0;
    while (cur_len + interval_ < length) {
      cur_len += interval_;
      const Vec2 p = sp + cur_len * dir;
      curve.emplace_back(p.x(), p.y(), theta, 1.0);
    }
    curve.emplace_back(ep.x(), ep.y(), waypoints[i + 1].z(), 1.0);
  }

  // _ensure_consistent_angles: theta = direction to the next point,
  // last point copies the second to last.
  for (size_t i = 0; i + 1 < curve.size(); ++i) {
    const double dx = curve[i + 1].x() - curve[i].x();
    const double dy = curve[i + 1].y() - curve[i].y();
    curve[i](2) = std::atan2(dy, dx);
  }
  if (curve.size() >= 2)
    curve[curve.size() - 1](2) = curve[curve.size() - 2](2);

  return curve;
}

void ReferencePath::SetPath(std::vector<PathPoint> path) {
  initial_path_ = std::move(path);
  SplitPathWithGear();
  Reset();
}

void ReferencePath::SplitPathWithGear() {
  curve_list_.clear();
  std::vector<PathPoint> current;
  if (initial_path_.empty()) return;
  double current_gear = initial_path_.front()(3);
  for (const auto& p : initial_path_) {
    if (p(3) != current_gear) {
      curve_list_.push_back(std::move(current));
      current.clear();
      current_gear = p(3);
    }
    current.push_back(p);
  }
  if (!current.empty()) curve_list_.push_back(std::move(current));
}

void ReferencePath::SetPathFromState(const Vec3& state) {
  if (opts_.waypoints.empty()) return;
  std::vector<Vec3> wps;
  wps.push_back(state);
  wps.insert(wps.end(), opts_.waypoints.begin(), opts_.waypoints.end());
  SetPath(GenerateLineCurve(wps));
}

void ReferencePath::SetInitialPath(std::vector<PathPoint> path) {
  if (path.size() < 2) {
    initial_path_.clear();
    curve_list_.clear();
    Reset();
    return;
  }
  // Densify the external path to interval_, exactly like GenerateLineCurve.
  std::vector<Vec3> waypoints;
  waypoints.reserve(path.size());
  for (const auto& p : path) waypoints.emplace_back(p.head<3>());
  SetPath(GenerateLineCurve(waypoints));
}

void ReferencePath::ReplaceInitialPath(std::vector<PathPoint> path,
                                       const Vec3& state) {
  SetInitialPath(std::move(path));

  double best = std::numeric_limits<double>::infinity();
  for (size_t c = 0; c < curve_list_.size(); ++c) {
    const auto& curve = curve_list_[c];
    for (size_t i = 0; i < curve.size(); ++i) {
      const double dis = (state.head<2>() - curve[i].head<2>()).norm();
      if (dis < best) {
        best = dis;
        curve_index_ = static_cast<int>(c);
        point_index_ = static_cast<int>(i);
      }
    }
  }
  arrive_flag_ = false;
}

void ReferencePath::SetWaypoints(const std::vector<Vec3>& waypoints) {
  SetPath(GenerateLineCurve(waypoints));
}

void ReferencePath::SetGoal(const Vec3& start, const Vec3& goal) {
  SetPath(GenerateLineCurve({start, goal}));
}

void ReferencePath::Reset() {
  curve_index_ = 0;
  point_index_ = 0;
  arrive_flag_ = false;
}

double ReferencePath::ClosestPoint(const Vec3& state, double threshold,
                                   int ind_range) {
  double min_dis = std::numeric_limits<double>::infinity();
  const auto& curve = current_curve();
  const int start = std::max(point_index_, 0);
  const int end =
      std::min<int>(point_index_ + ind_range, static_cast<int>(curve.size()));

  for (int i = start; i < end; ++i) {
    const double dis = (state.head<2>() - curve[i].head<2>()).norm();
    if (dis < min_dis) {
      min_dis = dis;
      point_index_ = i;
      if (dis < threshold) break;
    }
  }
  return min_dis;
}

bool ReferencePath::CheckCurveArrival(const Vec3& state) const {
  const auto& curve = current_curve();
  const double arrive_distance =
      (state.head<2>() - curve.back().head<2>()).norm();
  return arrive_distance < opts_.arrive_threshold &&
         point_index_ >=
             static_cast<int>(curve.size()) - opts_.arrive_index_threshold - 2;
}

bool ReferencePath::CheckArrival(const Vec3& state) {
  if (!HasPath()) SetPathFromState(state);
  if (!HasPath()) return false;
  // Latch: recomputing every cycle flickers off when the robot settles past the
  // end.
  if (arrive_flag_) return true;
  // Select the nearest sample in projected mode; the first sample within
  // close_threshold can leave the progress index stuck just before arrival.
  ClosestPoint(state, opts_.projected_reference ? 0.0 : opts_.close_threshold,
               opts_.ind_range);

  if (CheckCurveArrival(state)) {
    if (curve_index_ + 1 >= static_cast<int>(curve_list_.size())) {
      if (opts_.loop) {
        curve_index_ = 0;
        point_index_ = 0;
        return false;
      }
      arrive_flag_ = true;
      return true;
    }
    ++curve_index_;
    point_index_ = 0;
  }
  return false;
}

Vec3 ReferencePath::FindInteractionPoint(const Vec3& ref_state, int& ref_index,
                                         double length) const {
  const auto& curve = current_curve();
  const Vec2 circle = ref_state.head<2>();

  while (true) {
    if (ref_index > static_cast<int>(curve.size()) - 2) {
      Vec3 end = curve.back().head<3>();
      end(2) = WrapToPi(end(2));
      return end;
    }

    const PathPoint& cur = curve[ref_index];
    const PathPoint& next = curve[ref_index + 1];

    // range_cir_seg: circle-segment intersection, larger root only.
    const Vec2 sp = cur.head<2>(), ep = next.head<2>();
    const Vec2 d = ep - sp;
    bool found = false;
    Vec2 int_point;
    if (d.norm() != 0.0) {
      const Vec2 f = sp - circle;
      const double a = d.dot(d);
      const double b = 2.0 * f.dot(d);
      const double c = f.dot(f) - length * length;
      const double disc = b * b - 4.0 * a * c;
      if (disc >= 0.0) {
        const double t2 = (-b + std::sqrt(disc)) / (2.0 * a);
        if (t2 >= 0.0 && t2 <= 1.0) {
          int_point = sp + t2 * d;
          found = true;
        }
      }
    }

    if (found) {
      const double diff = WrapToPi(next(2) - cur(2));
      const double theta = WrapToPi(cur(2) + diff / 2.0);
      return Vec3(int_point.x(), int_point.y(), theta);
    }
    ++ref_index;
  }
}

Vec3 ReferencePath::PredictMotion(const Vec3& state, const Vec2& vel) const {
  switch (robot_.kinematics) {
    case Kinematics::kDiff: {
      const double phi = state(2);
      return state +
             dt_ * Vec3(vel(0) * std::cos(phi), vel(0) * std::sin(phi), vel(1));
    }
    case Kinematics::kOmni:  // omni_model
      return state + dt_ * Vec3(vel(0) * std::cos(vel(1)),
                                vel(0) * std::sin(vel(1)), 0.0);
  }
  return state;
}

Vec2 ReferencePath::SeedOmni(const Vec2& u, double path_dir, double ref_v,
                             double prev_dir) const {
  double v = u(0), dir = u(1);
  if (v < 0.0) {  // the same motion, with a positive speed
    v = -v;
    dir += std::numbers::pi;
  }
  const bool still = v < 0.01 * robot_.max_speed(0);
  if (still || std::cos(dir - path_dir) <= 0.0) dir = path_dir;
  if (still) v = ref_v;
  return Vec2(v, prev_dir + WrapToPi(dir - prev_dir));
}

ReferencePath::NomRef ReferencePath::GenerateNominalReference(
    const Vec3& state, const Mat2X& cur_vel_array, double ref_speed) const {
  const auto& curve = current_curve();
  const int n = static_cast<int>(curve.size());

  Vec3 ref_state = curve[point_index_].head<3>();
  int ref_index = point_index_;
  if (opts_.projected_reference) {
    double best = std::numeric_limits<double>::infinity();
    const int last = std::min(point_index_ + opts_.ind_range, n - 1);
    for (int i = std::max(point_index_ - 1, 0); i < last; ++i) {
      const Vec2 a = curve[i].head<2>(), d = curve[i + 1].head<2>() - a;
      const double u =
          d.squaredNorm() > 0.0
              ? std::clamp((state.head<2>() - a).dot(d) / d.squaredNorm(), 0.0,
                           1.0)
              : 0.0;
      const Vec2 p = a + u * d;
      const double dist = (state.head<2>() - p).norm();
      if (dist < best) {
        best = dist;
        ref_state << p, curve[i](2);
        ref_index = i;
      }
    }
  }
  Vec3 pre_state = state;

  NomRef out;
  out.nom_s.resize(3, prediction_steps_ + 1);
  out.ref_s.resize(3, prediction_steps_ + 1);
  out.nom_u = cur_vel_array;
  out.ref_us.resize(prediction_steps_);

  out.nom_s.col(0) = pre_state;
  out.ref_s.col(0) = ref_state;

  Vec gear = Vec::Constant(prediction_steps_, curve[point_index_](3));
  const double ref_speed_forward = ref_speed * dt_;

  for (int t = 0; t < prediction_steps_; ++t) {
    if (opts_.projected_reference) {
      ref_state = FindInteractionPoint(ref_state, ref_index, ref_speed_forward);
      if (ref_index > n - 2) gear(t) = 0.0;  // at the end of the path
    } else if (ref_speed_forward >= interval_) {
      const int inc = static_cast<int>(ref_speed_forward / interval_);
      ref_index += inc;
      if (ref_index > n - 1) {
        ref_index = n - 1;
        gear(t) = 0.0;
      }
      ref_state = curve[ref_index].head<3>();
    } else {
      ref_state = FindInteractionPoint(ref_state, ref_index, ref_speed_forward);
      if (ref_index > n - 1) gear(t) = 0.0;
    }

    if (robot_.kinematics == Kinematics::kOmni)
      out.nom_u.col(t) =
          SeedOmni(out.nom_u.col(t), ref_state(2), gear(t) * ref_speed,
                   t > 0 ? out.nom_u(1, t - 1) : WrapToPi(cur_vel_array(1, 0)));
    pre_state = PredictMotion(pre_state, out.nom_u.col(t));
    out.nom_s.col(t + 1) = pre_state;

    ref_state(2) = pre_state(2) + WrapToPi(ref_state(2) - pre_state(2));
    out.ref_s.col(t + 1) = ref_state;
  }

  out.ref_us = gear * ref_speed;
  return out;
}

}  // namespace neupan_cpp
