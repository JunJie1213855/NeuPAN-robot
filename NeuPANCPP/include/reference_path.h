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

#ifndef NEUPANCPP_INCLUDE_REFERENCE_PATH_H_
#define NEUPANCPP_INCLUDE_REFERENCE_PATH_H_

#include <vector>

#include "robot_model.h"
#include "types.h"

namespace neupan_cpp {

double WrapToPi(double rad);

// Port of neupan/blocks/initial_path.py restricted to curve_style == "line"
// (each path point is [x, y, theta, gear], gear always 1 for line paths).
class ReferencePath {
 public:
  struct Options {
    std::vector<Vec3> waypoints;
    bool loop = false;
    double interval = -1.0;  // < 0: default dt * ref_speed
    double arrive_threshold = 0.1;
    double close_threshold = 0.1;
    int ind_range = 10;
    int arrive_index_threshold = 1;
    // The reference starts at the robot's projection on the path and steps
    // exactly ref_speed * dt along it. Upstream starts at the first path point
    // within close_threshold, up to a point behind the robot, and the plan
    // zigzags at full speed to fall back to it.
    bool projected_reference = false;
  };

  using PathPoint = Eigen::Vector4d;  // x, y, theta, gear

  ReferencePath(const RobotModel& robot, double ref_speed, const Options& opts);

  // neupan.Forward step 1: returns true when arrived at the path end.
  // Generates the initial path from the current state on first call.
  bool CheckArrival(const Vec3& state);

  struct NomRef {
    Mat3X nom_s;  // (3, T+1)
    Mat2X nom_u;  // (2, T) cur_vel_array (omni: through SeedOmni)
    Mat3X ref_s;  // (3, T+1)
    Vec ref_us;   // (T,)
  };
  NomRef GenerateNominalReference(const Vec3& state, const Mat2X& cur_vel_array,
                                  double ref_speed) const;

  void SetPathFromState(const Vec3& state);
  void SetWaypoints(const std::vector<Vec3>& waypoints);
  void SetGoal(const Vec3& start, const Vec3& goal);
  // Port of set_initial_path: installs an external path, re-densified to
  // interval_.
  void SetInitialPath(std::vector<PathPoint> path);
  // SetInitialPath, but re-projects the state onto the new path to keep
  // progress.
  void ReplaceInitialPath(std::vector<PathPoint> path, const Vec3& state);
  void Reset();

  bool HasPath() const { return !curve_list_.empty(); }
  bool HasConfiguredWaypoints() const { return !opts_.waypoints.empty(); }
  const std::vector<PathPoint>& initial_path() const { return initial_path_; }

 private:
  std::vector<PathPoint> GenerateLineCurve(
      const std::vector<Vec3>& waypoints) const;
  void SetPath(std::vector<PathPoint> path);
  void SplitPathWithGear();
  double ClosestPoint(const Vec3& state, double threshold, int ind_range);
  bool CheckCurveArrival(const Vec3& state) const;
  // Returns intersection of circle (ref xy, radius=length) with the curve,
  // advancing ref_index; mirrors find_interaction_point.
  Vec3 FindInteractionPoint(const Vec3& ref_state, int& ref_index,
                            double length) const;
  Vec3 PredictMotion(const Vec3& state, const Vec2& vel) const;
  // Omni nominal step u = (v, direction). The linearized model only sees
  // small turns of the direction of travel, and none at all at zero speed, so
  // a nominal that stands still or runs against the path would never turn
  // round (upstream then drives straight on). A still step is seeded moving
  // along the path at ref_v, one running against it is turned along it.
  // The direction is kept within half a turn of prev_dir, as the acceleration
  // bound on it expects, and the first one within half a turn of zero: the
  // direction is bounded by max_speed(1) like a speed, and upstream lets it
  // pile up when the robot keeps turning the same way.
  Vec2 SeedOmni(const Vec2& u, double path_dir, double ref_v,
                double prev_dir) const;

  const std::vector<PathPoint>& current_curve() const {
    return curve_list_[curve_index_];
  }

  RobotModel robot_;
  int prediction_steps_;
  double dt_;
  double ref_speed_;
  Options opts_;
  double interval_ = 0.0;

  std::vector<PathPoint> initial_path_;
  std::vector<std::vector<PathPoint>> curve_list_;
  int curve_index_ = 0;

 public:
  // exposed for the planner / visualization (mutated by CheckArrival)
  int point_index_ = 0;
  bool arrive_flag_ = false;
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_REFERENCE_PATH_H_
