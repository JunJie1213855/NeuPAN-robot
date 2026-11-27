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

#ifndef NEUPANCPP_INCLUDE_NRMP_H_
#define NEUPANCPP_INCLUDE_NRMP_H_

#include <OsqpEigen/OsqpEigen.h>

#include <memory>
#include <optional>
#include <vector>

#include "absl/status/status.h"
#include "robot_model.h"
#include "types.h"

namespace neupan_cpp {

// Adjustable weights, mirroring the Nrmp / adjust kwargs in nrmp.py.
struct NrmpParameters {
  int max_num = 10;         // nrmp_max_num
  Vec3 q_s = Vec3::Ones();  // scalar q_s == all three entries equal
  double p_u = 1.0;
  double eta = 10.0;
  double d_max = 1.0;
  double d_min = 0.1;
  double ro_obs = 400.0;
  double bk = 0.1;
};

// Port of neupan/blocks/nrmp.py with the cvxpy problem restated as a QP for
// OSQP. The neg()-penalty cost 0.5*ro_obs*||neg(I)||^2 is reformulated with
// slack variables e >= max(0, -I), which is exact at the optimum.
//
// Decision vector z = [ s (3*(T+1)) | u (2*T) | d (T) | e (max_num*T) ].
class Nrmp {
 public:
  Nrmp(const RobotModel& robot, const NrmpParameters& params);
  ~Nrmp();

  // The user-declared destructor suppresses the implicit move members; bring
  // them back so Nrmp (and Pan/Planner above it) stay movable. Defined
  // in the .cc where OsqpEigen::Solver is a complete type.
  Nrmp(Nrmp&&) noexcept;
  Nrmp& operator=(Nrmp&&) noexcept;

  struct Result {
    Mat3X s;                 // (3, T+1)
    Mat2X u;                 // (2, T)
    Vec d;                   // (T,)
    double objective = 0.0;  // recomputed in the original cvxpy form
    absl::Status error;
    bool success = false;
    int status = -1;  // raw OsqpEigen::Status value, for diagnostics
  };

  // Bounds on the first input, in place of the speed box at t = 0.
  struct Box {
    Vec2 lo, hi;
  };

  // fa_list: T of (max_num, 2); fb_list: T of (max_num,). Pass empty lists
  // for the no-point case (equivalent to zero fa/fb upstream).
  Result Solve(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
               const Vec& ref_us, const std::vector<Mat>& fa_list,
               const std::vector<Vec>& fb_list,
               const std::optional<Box>& first = std::nullopt);

  // Port of generate_coefficient_parameter_value: build fa/fb for stages
  // 1..T from the Dune outputs (mu/lam/points are distance-sorted, the
  // first max_num points are kept, short stages padded with point 0).
  void BuildObstacleConstraints(const std::vector<Mat>& mu_list,
                                const std::vector<Mat2X>& lam_list,
                                const std::vector<Mat2X>& point_list,
                                std::vector<Mat>& fa_list,
                                std::vector<Vec>& fb_list) const;

  const NrmpParameters& params() const { return p_; }

  // Objective in the original cvxpy form, evaluated at a given solution.
  double EvaluateObjective(const Mat3X& s, const Mat2X& u, const Vec& d,
                           const Mat3X& nom_s, const Mat3X& ref_s,
                           const Vec& ref_us, const std::vector<Mat>& fa_list,
                           const std::vector<Vec>& fb_list) const;

 private:
  void Assemble(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
                const Vec& ref_us, const std::vector<Mat>& fa_list,
                const std::vector<Vec>& fb_list,
                const std::optional<Box>& first);

  // Weight of state row r in the reference cost: the omni model leaves the
  // heading out (robot.py builds C_state from x, y only).
  double StateWeight(int r) const {
    return r == 2 && robot_.kinematics == Kinematics::kOmni ? 0.0 : p_.q_s(r);
  }

  RobotModel robot_;
  NrmpParameters p_;
  int prediction_steps_, obstacle_limit_, nz_, nc_;
  int off_u_, off_d_, off_e_;

  Eigen::SparseMatrix<double> hessian_, constraint_matrix_;
  Vec q_, lb_, ub_;

  std::unique_ptr<OsqpEigen::Solver> solver_;
  bool initialized_ = false;
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_NRMP_H_
