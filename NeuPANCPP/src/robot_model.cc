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

#include "robot_model.h"

#include <cmath>
#include <utility>

#include "absl/status/status.h"

namespace neupan_cpp {

namespace {

// Checking every vertex against each directed edge rejects both concavity
// and polygons with crossing edges. The footprint is small and loaded once.
int ConvexOrientation(const Mat2X& vertices) {
  const Eigen::Index count = vertices.cols();
  if (count < 3 || !vertices.allFinite()) return 0;
  constexpr double kTolerance = 1e-12;
  double signed_area = 0.0;
  for (Eigen::Index i = 0; i < count; ++i) {
    const Vec2 start = vertices.col(i);
    const Vec2 end = vertices.col((i + 1) % count);
    if ((end - start).squaredNorm() <= kTolerance) return 0;
    signed_area += start.x() * end.y() - start.y() * end.x();
  }
  if (!std::isfinite(signed_area) || std::abs(signed_area) <= kTolerance) {
    return 0;
  }
  const int direction = signed_area > 0 ? 1 : -1;
  for (Eigen::Index i = 0; i < count; ++i) {
    const Vec2 start = vertices.col(i);
    const Vec2 edge = vertices.col((i + 1) % count) - start;
    for (Eigen::Index j = 0; j < count; ++j) {
      if (j == i || j == (i + 1) % count) continue;
      const Vec2 delta = vertices.col(j) - start;
      const double cross = edge.x() * delta.y() - edge.y() * delta.x();
      if (!std::isfinite(cross) || direction * cross <= kTolerance) return 0;
    }
  }
  return direction;
}

}  // namespace

absl::Status BuildFootprintInequalities(const Mat2X& vertices, Mat& G, Vec& h) {
  Mat2X v = vertices;
  const int orientation = ConvexOrientation(v);
  if (orientation == 0) {
    return absl::InvalidArgumentError(
        "Robot footprint must be a convex polygon with distinct vertices");
  }
  if (orientation < 0) {
    // CW input: keep first vertex, reverse the rest (as upstream does).
    Mat2X r(2, v.cols());
    r.col(0) = v.col(0);
    for (Eigen::Index i = 1; i < v.cols(); ++i) r.col(i) = v.col(v.cols() - i);
    v = r;
  }

  const Eigen::Index num = v.cols();
  G.resize(num, 2);
  h.resize(num);

  for (Eigen::Index i = 0; i < num; ++i) {
    const Vec2 pre = v.col(i);
    const Vec2 next = v.col((i + 1) % num);
    const Vec2 diff = next - pre;
    G(i, 0) = diff.y();
    G(i, 1) = -diff.x();
    h(i) = G(i, 0) * pre.x() + G(i, 1) * pre.y();
  }
  return absl::OkStatus();
}

absl::StatusOr<RobotModel> RobotModel::Create(Kinematics kinematics,
                                              int receding, double step_time,
                                              Vec2 max_speed,
                                              Vec2 max_acceleration,
                                              const Mat2X& vertices) {
  RobotModel robot;
  robot.kinematics = kinematics;
  robot.prediction_steps = receding;
  robot.dt = step_time;
  robot.max_speed = std::move(max_speed);
  robot.acce_bound = max_acceleration * step_time;
  robot.vertices = vertices;
  auto status =
      BuildFootprintInequalities(vertices, robot.geometry, robot.offsets);
  if (!status.ok()) return status;
  return robot;
}

absl::StatusOr<RobotModel> RobotModel::Rectangle(Kinematics kinematics,
                                                 int receding, double step_time,
                                                 Vec2 max_speed, Vec2 max_acce,
                                                 double length, double width,
                                                 double wheelbase) {
  const double sx = -(length - wheelbase) / 2.0;
  const double sy = -width / 2.0;
  Mat2X v(2, 4);
  v.col(0) << sx, sy;
  v.col(1) << sx + length, sy;
  v.col(2) << sx + length, sy + width;
  v.col(3) << sx, sy + width;
  return Create(kinematics, receding, step_time, std::move(max_speed),
                std::move(max_acce), v);
}

void RobotModel::Linearize(const Vec3& nom_s_t, const Vec2& nom_u_t, Mat33& A,
                           Mat32& B, Vec3& C) const {
  const double phi = nom_s_t(2);
  const double v = nom_u_t(0);

  switch (kinematics) {
    case Kinematics::kDiff:
      A << 1, 0, -v * dt * std::sin(phi),  //
          0, 1, v * dt * std::cos(phi),    //
          0, 0, 1;
      B << std::cos(phi) * dt, 0,  //
          std::sin(phi) * dt, 0,   //
          0, dt;
      C << phi * v * std::sin(phi) * dt, -phi * v * std::cos(phi) * dt, 0;
      break;
    case Kinematics::kOmni: {  // robot.linear_omni_model
      const double psi = nom_u_t(1);
      A.setIdentity();
      B << std::cos(psi) * dt, -v * std::sin(psi) * dt,  //
          std::sin(psi) * dt, v * std::cos(psi) * dt,    //
          0, 0;
      C << psi * v * std::sin(psi) * dt, -psi * v * std::cos(psi) * dt, 0;
      break;
    }
  }
}

}  // namespace neupan_cpp
