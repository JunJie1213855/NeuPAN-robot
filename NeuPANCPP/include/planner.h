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

#ifndef NEUPANCPP_INCLUDE_PLANNER_H_
#define NEUPANCPP_INCLUDE_PLANNER_H_

#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/status/statusor.h"
#include "pan.h"
#include "reference_path.h"
#include "robot_model.h"
#include "types.h"

namespace neupan_cpp {

// Top-level planner API, port of neupan/neupan.py.
class Planner {
 public:
  struct Config {
    int receding = 10;
    double step_time = 0.1;
    double ref_speed = 4.0;
    double collision_threshold = 0.1;

    // robot: a length x width Rectangle unless vertices are given
    Kinematics kinematics = Kinematics::kDiff;
    Vec2 max_speed{8.0, 1.0};
    Vec2 max_acce{8.0, 3.0};
    double length = 1.6;
    double width = 2.0;
    double wheelbase = 0.0;
    Mat2X vertices;  // (2, N) convex footprint in the robot frame

    ReferencePath::Options ipath;
    Pan::Options pan;
    NrmpParameters adjust;

    std::string dune_checkpoint;  // NPTF .bin model path
  };

  static absl::Status Validate(const Config& config);
  static absl::StatusOr<Planner> Create(const Config& config);

  // Loads the upstream-compatible YAML (planner.yaml). `dune_checkpoint`
  // must point to an exported .bin model; the value can also be overridden
  // by the second argument.
  static absl::StatusOr<Planner> FromYaml(
      const std::string& yaml_path,
      const std::string& checkpoint_override = "");

  struct Info {
    bool arrive = false;
    bool stop = false;
    // False indicates the solver did not produce a usable command.
    bool solved = false;
    absl::Status error;
    int solver_status = -1;
    // inf when nothing was measured this cycle (no points, or arrived).
    double min_distance = std::numeric_limits<double>::infinity();
    Mat3X opt_s;        // MPC trajectory
    Mat2X opt_u;        // full control sequence
    Mat3X ref_s;        // reference states
    Mat2X dune_points;  // visualization: points fed to Dune
    Mat2X nrmp_points;  // visualization: closest points in Nrmp
  };

  // What the robot is doing now: the last action it was given (zero once it
  // was stopped) and the time since [s].
  struct Command {
    Vec2 action = Vec2::Zero();
    double elapsed = 0.0;
  };

  // state: (3,1) x,y,theta; points: (2,N) global frame (N may be 0).
  // Returns the action (2,1), (v, w) for diff and the global-frame velocity
  // (vx, vy) for omni, and fills info.
  // With a command, the action differs from it by at most max_acce * elapsed
  // (elapsed up to one step). Upstream bounds only u_{t+1} - u_t within a
  // plan, so without one every cycle may jump anywhere in the speed box.
  Vec2 Forward(const Vec3& state, const Mat2X& points, Info& info,
               const std::optional<Command>& command = std::nullopt);

  void Reset();
  void set_reference_speed(double speed) { ref_speed_ = speed; }
  // Override the internal nominal control sequence (testing / bridging).
  void set_nominal_controls(const Mat2X& u) { cur_vel_array_ = u; }
  void SetGoal(const Vec3& start, const Vec3& goal) {
    ipath_.SetGoal(start, goal);
  }
  void SetWaypoints(const std::vector<Vec3>& wps) { ipath_.SetWaypoints(wps); }
  void SetInitialPath(std::vector<ReferencePath::PathPoint> path) {
    ipath_.SetInitialPath(std::move(path));
  }
  // Replan without a cold start: keeps progress and the nominal, unlike Reset.
  void ReplaceInitialPath(std::vector<ReferencePath::PathPoint> path,
                          const Vec3& state) {
    ipath_.ReplaceInitialPath(std::move(path), state);
  }
  double collision_threshold() const { return cfg_.collision_threshold; }
  const Config& config() const { return cfg_; }

  ReferencePath& ipath() { return ipath_; }
  Pan& pan() { return pan_; }
  const RobotModel& robot() const { return robot_; }

 private:
  Planner(const Config& config, RobotModel robot, Dune dune);

  Nrmp::Box FirstInputBox(const Command& command, double nom_dir) const;

  Config cfg_;
  RobotModel robot_;
  ReferencePath ipath_;
  Pan pan_;
  double ref_speed_;
  Mat2X cur_vel_array_;  // (2, T)
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_PLANNER_H_
