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

#ifndef NEUPANCPP_INCLUDE_PAN_H_
#define NEUPANCPP_INCLUDE_PAN_H_

#include <optional>
#include <vector>

#include "absl/status/status.h"
#include "dune.h"
#include "nrmp.h"
#include "robot_model.h"
#include "types.h"

namespace neupan_cpp {

// Port of neupan/blocks/pan.py: the proximal alternating-minimization
// outer loop coupling Dune and Nrmp.
class Pan {
 public:
  struct Options {
    int iter_num = 2;
    int dune_max_num = 100;
    double iter_threshold = 0.1;
  };

  Pan(const RobotModel& robot, Dune dune, const NrmpParameters& nrmp_params,
      const Options& opts);

  struct Output {
    Mat3X opt_s;
    Mat2X opt_u;
    Vec opt_d;
    double min_distance;  // min Dune distance at stage 0 (inf if no points)
    Mat2X dune_points;    // downsampled obstacle points fed to Dune (stage 0)
    Mat2X nrmp_points;    // closest points used by Nrmp (visualization)
    // False: no Solve converged, so opt_u is the nominal with no avoidance.
    bool solved = false;
    absl::Status error;
    int solver_status = -1;  // raw OsqpEigen::Status of the last Solve
  };

  // points: (2, N) global frame, may be empty (0 cols). first: bounds on the
  // first input (Nrmp::Solve).
  Output Forward(Mat3X nom_s, Mat2X nom_u, const Mat3X& ref_s,
                 const Vec& ref_us, const Mat2X& points,
                 const std::optional<Nrmp::Box>& first = std::nullopt);

  void Reset() { prev_.reset(); }
  Nrmp& nrmp() { return nrmp_; }

 private:
  struct PointFlow {
    std::vector<Mat2X> point_flow, obs_points;
    std::vector<Mat22> R;
  };
  PointFlow GeneratePointFlow(const Mat3X& nom_s, const Mat2X& points) const;
  bool ShouldStopIteration(const Mat3X& nom_s, const Mat2X& nom_u,
                           const Dune::Output* dune_out);

  RobotModel robot_;
  Dune dune_;
  Nrmp nrmp_;
  Options opts_;

  // previous iteration values for the stop criterion (persists across
  // frames, as upstream)
  struct Prev {
    Mat3X nom_s;
    Mat2X nom_u;
    std::vector<Mat> mu_list;
    std::vector<Mat2X> lam_list;
  };
  std::optional<Prev> prev_;
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_PAN_H_
