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

#include "planner.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "absl/status/status.h"

namespace neupan_cpp {

namespace {

absl::StatusOr<RobotModel> MakeRobot(const Planner::Config& c) {
  if (c.vertices.cols() > 0)
    return RobotModel::Create(c.kinematics, c.receding, c.step_time,
                              c.max_speed, c.max_acce, c.vertices);
  return RobotModel::Rectangle(c.kinematics, c.receding, c.step_time,
                               c.max_speed, c.max_acce, c.length, c.width,
                               c.wheelbase);
}

}  // namespace

absl::Status Planner::Validate(const Config& c) {
  const NrmpParameters& a = c.adjust;
  if (c.receding < 1 || c.receding > 200 || !std::isfinite(c.step_time) ||
      c.step_time <= 0.0 || !std::isfinite(c.ref_speed) || c.ref_speed <= 0.0 ||
      !std::isfinite(c.ref_speed * c.step_time) ||
      c.ref_speed * c.step_time < 1e-6) {
    return absl::InvalidArgumentError(
        "Invalid horizon, step_time or ref_speed");
  }
  if (!c.max_speed.allFinite() || (c.max_speed.array() <= 0).any() ||
      !c.max_acce.allFinite() || (c.max_acce.array() <= 0).any() ||
      !(c.max_acce * c.step_time).allFinite()) {
    return absl::InvalidArgumentError(
        "Speed and acceleration limits must be finite and positive");
  }
  if (c.vertices.cols() == 0 &&
      (!std::isfinite(c.length) || c.length <= 0.0 || !std::isfinite(c.width) ||
       c.width <= 0.0 || !std::isfinite(c.wheelbase))) {
    return absl::InvalidArgumentError(
        "Invalid rectangular footprint dimensions");
  }
  if (!std::isfinite(c.collision_threshold) || c.collision_threshold <= 0.0 ||
      !std::isfinite(c.ipath.interval) ||
      (c.ipath.interval > 0.0 && c.ipath.interval < 1e-6) ||
      !std::isfinite(c.ipath.arrive_threshold) ||
      c.ipath.arrive_threshold <= 0.0 ||
      !std::isfinite(c.ipath.close_threshold) ||
      c.ipath.close_threshold < 0.0 || c.ipath.ind_range < 1 ||
      c.ipath.arrive_index_threshold < 0 || c.ipath.loop) {
    return absl::InvalidArgumentError(
        "Invalid clearance or reference path configuration; loop mode is "
        "unsupported");
  }
  if (c.pan.iter_num < 1 || c.pan.iter_num > 50 || c.pan.dune_max_num < 1 ||
      c.pan.dune_max_num > 2048 || a.max_num < 1 ||
      a.max_num > c.pan.dune_max_num || !std::isfinite(c.pan.iter_threshold) ||
      c.pan.iter_threshold < 0.0 || !a.q_s.allFinite() ||
      !std::isfinite(a.p_u) || !std::isfinite(a.d_min) ||
      !std::isfinite(a.d_max) || !std::isfinite(a.eta) ||
      !std::isfinite(a.bk) || !std::isfinite(a.ro_obs) || a.d_min < 0.0 ||
      a.d_max < a.d_min || a.bk < 0.0 || a.ro_obs <= 0.0 ||
      (a.eta > 0.0 && a.d_max <= 0.0)) {
    return absl::InvalidArgumentError("Invalid PAN or NRMP settings");
  }
  if (c.dune_checkpoint.empty()) {
    return absl::InvalidArgumentError("dune_checkpoint (.bin) is required");
  }
  return absl::OkStatus();
}

Planner::Planner(const Config& config, RobotModel robot, Dune dune)
    : cfg_(config),
      robot_(std::move(robot)),
      ipath_(robot_, config.ref_speed, config.ipath),
      pan_(robot_, std::move(dune), config.adjust, config.pan),
      ref_speed_(config.ref_speed),
      cur_vel_array_(Mat2X::Zero(2, config.receding)) {}

absl::StatusOr<Planner> Planner::Create(const Config& config) {
  auto status = Validate(config);
  if (!status.ok()) return status;
  auto robot = MakeRobot(config);
  if (!robot.ok()) return robot.status();
  auto dune = Dune::Load(*robot, config.dune_checkpoint);
  if (!dune.ok()) return dune.status();
  return Planner(config, std::move(*robot), std::move(*dune));
}

absl::StatusOr<Planner> Planner::FromYaml(
    const std::string& yaml_path, const std::string& checkpoint_override) {
  // yaml-cpp reports malformed files through exceptions. Translate those
  // at the library boundary so callers receive the same explicit status
  // as they do for invalid weights or geometry.
  try {
    const YAML::Node y = YAML::LoadFile(yaml_path);
    if (!y.IsMap())
      return absl::InvalidArgumentError("Planner YAML must contain a mapping");
    Config c;

    c.receding = y["receding"].as<int>(c.receding);
    c.step_time = y["step_time"].as<double>(c.step_time);
    c.ref_speed = y["ref_speed"].as<double>(c.ref_speed);
    c.collision_threshold =
        y["collision_threshold"].as<double>(c.collision_threshold);

    if (const auto r = y["robot"]) {
      const auto kin = r["kinematics"].as<std::string>("diff");
      if (kin == "diff")
        c.kinematics = Kinematics::kDiff;
      else if (kin == "omni")
        c.kinematics = Kinematics::kOmni;
      else
        return absl::InvalidArgumentError("Unsupported kinematics: " + kin);
      if (r["max_speed"]) {
        const auto v = r["max_speed"].as<std::vector<double>>();
        if (v.size() != 2)
          return absl::InvalidArgumentError("max_speed requires two values");
        c.max_speed = Vec2(v[0], v[1]);
      }
      if (r["max_acce"]) {
        const auto v = r["max_acce"].as<std::vector<double>>();
        if (v.size() != 2)
          return absl::InvalidArgumentError("max_acce requires two values");
        c.max_acce = Vec2(v[0], v[1]);
      }
      c.length = r["length"].as<double>(c.length);
      c.width = r["width"].as<double>(c.width);
      c.wheelbase = r["wheelbase"].as<double>(0.0);
      if (r["vertices"]) {
        const auto v = r["vertices"].as<std::vector<std::vector<double>>>();
        if (v.size() < 3 || v.size() > 128) {
          return absl::InvalidArgumentError(
              "vertices requires 3 to 128 points");
        }
        c.vertices.resize(2, static_cast<Eigen::Index>(v.size()));
        for (std::size_t i = 0; i < v.size(); ++i) {
          if (v[i].size() != 2)
            return absl::InvalidArgumentError(
                "Each footprint vertex needs x and y");
          c.vertices.col(static_cast<Eigen::Index>(i)) = Vec2(v[i][0], v[i][1]);
        }
      }
    }

    if (const auto ip = y["ipath"]) {
      const auto style = ip["curve_style"].as<std::string>("line");
      if (style != "line")
        return absl::InvalidArgumentError("Unsupported curve_style: " + style);
      if (ip["waypoints"])
        for (const auto& w : ip["waypoints"]) {
          const auto v = w.as<std::vector<double>>();
          if (v.size() != 3 || !std::isfinite(v[0]) || !std::isfinite(v[1]) ||
              !std::isfinite(v[2])) {
            return absl::InvalidArgumentError(
                "A waypoint requires finite x, y and yaw");
          }
          c.ipath.waypoints.emplace_back(v[0], v[1], v[2]);
        }
      c.ipath.loop = ip["loop"].as<bool>(false);
      c.ipath.interval = ip["interval"].as<double>(-1.0);
      c.ipath.arrive_threshold =
          ip["arrive_threshold"].as<double>(c.ipath.arrive_threshold);
      c.ipath.close_threshold =
          ip["close_threshold"].as<double>(c.ipath.close_threshold);
      c.ipath.ind_range = ip["ind_range"].as<int>(c.ipath.ind_range);
      c.ipath.arrive_index_threshold =
          ip["arrive_index_threshold"].as<int>(c.ipath.arrive_index_threshold);
      c.ipath.projected_reference =
          ip["projected_reference"].as<bool>(c.ipath.projected_reference);
    }

    if (const auto p = y["pan"]) {
      c.pan.iter_num = p["iter_num"].as<int>(c.pan.iter_num);
      c.pan.dune_max_num = p["dune_max_num"].as<int>(c.pan.dune_max_num);
      c.pan.iter_threshold =
          p["iter_threshold"].as<double>(c.pan.iter_threshold);
      c.adjust.max_num = p["nrmp_max_num"].as<int>(c.adjust.max_num);
      c.dune_checkpoint = p["dune_checkpoint"].as<std::string>("");
    }

    if (const auto a = y["adjust"]) {
      if (a["q_s"]) {
        if (a["q_s"].IsSequence()) {
          const auto v = a["q_s"].as<std::vector<double>>();
          if (v.size() != 3)
            return absl::InvalidArgumentError("q_s needs one or three values");
          c.adjust.q_s = Vec3(v[0], v[1], v[2]);
        } else {
          c.adjust.q_s = Vec3::Constant(a["q_s"].as<double>());
        }
      }
      c.adjust.p_u = a["p_u"].as<double>(c.adjust.p_u);
      c.adjust.eta = a["eta"].as<double>(c.adjust.eta);
      c.adjust.d_max = a["d_max"].as<double>(c.adjust.d_max);
      c.adjust.d_min = a["d_min"].as<double>(c.adjust.d_min);
      c.adjust.ro_obs = a["ro_obs"].as<double>(c.adjust.ro_obs);
      c.adjust.bk = a["bk"].as<double>(c.adjust.bk);
    }

    if (!checkpoint_override.empty()) c.dune_checkpoint = checkpoint_override;
    return Create(c);
  } catch (const YAML::Exception& error) {
    return absl::InvalidArgumentError("Cannot read planner YAML " + yaml_path +
                                      ": " + error.what());
  }
}

Vec2 Planner::Forward(const Vec3& state, const Mat2X& points, Info& info,
                      const std::optional<Command>& command) {
  info = Info{};
  if (!state.allFinite() || !points.allFinite() ||
      (command &&
       (!command->action.allFinite() || !std::isfinite(command->elapsed)))) {
    info.stop = true;
    info.error =
        absl::InvalidArgumentError("Planner input contains non-finite values");
    return Vec2::Zero();
  }
  if (!ipath_.HasPath() && !ipath_.HasConfiguredWaypoints()) {
    info.stop = true;
    info.error = absl::FailedPreconditionError(
        "Planner is waiting for a reference path");
    return Vec2::Zero();
  }

  if (ipath_.CheckArrival(state)) {
    info.arrive = true;
    return Vec2::Zero();
  }

  if (!ipath_.HasPath()) {
    info.stop = true;
    info.error =
        absl::InvalidArgumentError("Could not interpolate the reference path");
    return Vec2::Zero();
  }

  const ReferencePath::NomRef nom =
      ipath_.GenerateNominalReference(state, cur_vel_array_, ref_speed_);

  std::optional<Nrmp::Box> first;
  if (command) first = FirstInputBox(*command, nom.nom_u(1, 0));
  const Pan::Output out =
      pan_.Forward(nom.nom_s, nom.nom_u, nom.ref_s, nom.ref_us, points, first);

  cur_vel_array_ = out.opt_u;

  info.solved = out.solved;
  info.solver_status = out.solver_status;
  info.error = out.error;
  info.min_distance = out.min_distance;
  info.opt_s = out.opt_s;
  info.opt_u = out.opt_u;
  info.ref_s = nom.ref_s;
  info.dune_points = out.dune_points;
  info.nrmp_points = out.nrmp_points;

  if (!out.solved || out.min_distance < cfg_.collision_threshold) {
    info.stop = true;
    cur_vel_array_.setZero();
    return Vec2::Zero();
  }

  // Clamp the published first input to the configured speed bounds.
  const Vec2 u =
      out.opt_u.col(0).cwiseMax(-robot_.max_speed).cwiseMin(robot_.max_speed);
  if (robot_.kinematics == Kinematics::kOmni)
    return Vec2(u(0) * std::cos(u(1)), u(0) * std::sin(u(1)));
  return u;
}

Nrmp::Box Planner::FirstInputBox(const Command& command, double nom_dir) const {
  const Vec2 b =
      robot_.acce_bound * std::clamp(command.elapsed / robot_.dt, 0.0, 1.0);
  const Vec2& a = command.action;
  if (robot_.kinematics != Kinematics::kOmni)
    return {(a - b).cwiseMax(-robot_.max_speed),
            (a + b).cwiseMin(robot_.max_speed)};

  // The omni input is (speed, direction): bound it round the disk of
  // velocities within b(0) of the action, with the direction taken on the
  // nominal's side of the wrap. Slower than b(0), any direction will do.
  const double speed = a.norm();
  if (speed <= b(0))
    return {Vec2(-b(0), -robot_.max_speed(1)), Vec2(b(0), robot_.max_speed(1))};
  const double dir = nom_dir + WrapToPi(std::atan2(a.y(), a.x()) - nom_dir);
  const double half = std::asin(b(0) / speed);
  return {Vec2(speed - b(0), dir - half),
          Vec2(std::min(speed + b(0), robot_.max_speed(0)), dir + half)};
}

void Planner::Reset() {
  ipath_.Reset();
  pan_.Reset();
  cur_vel_array_.setZero();
}

}  // namespace neupan_cpp
