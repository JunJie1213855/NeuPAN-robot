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

#include "nrmp.h"

#include <algorithm>
#include <cassert>
#include <cstdlib>

namespace neupan_cpp {

namespace {
// real inf in the bounds makes the v1.0 duality-gap
// termination check produce NaN and the solver never reports Solved.
constexpr double kInf = OSQP_INFTY;
}  // namespace

Nrmp::Nrmp(const RobotModel& robot, const NrmpParameters& params)
    : robot_(robot),
      p_(params),
      prediction_steps_(robot.prediction_steps),
      obstacle_limit_(params.max_num) {
  off_u_ = 3 * (prediction_steps_ + 1);
  off_d_ = off_u_ + 2 * prediction_steps_;
  off_e_ = off_d_ + prediction_steps_;
  nz_ = off_e_ + obstacle_limit_ * prediction_steps_;

  // rows: init eq (3) | dynamics (3T) | speed (2T) | acce (2(T-1)) |
  //       d box (T) | avoidance (M*T) | e >= 0 (M*T)
  nc_ = 3 + 3 * prediction_steps_ + 2 * prediction_steps_ +
        2 * (prediction_steps_ - 1) + prediction_steps_ +
        2 * obstacle_limit_ * prediction_steps_;

  hessian_.resize(nz_, nz_);
  constraint_matrix_.resize(nc_, nz_);
  q_.resize(nz_);
  lb_.resize(nc_);
  ub_.resize(nc_);
}

Nrmp::~Nrmp() = default;
Nrmp::Nrmp(Nrmp&&) noexcept = default;
Nrmp& Nrmp::operator=(Nrmp&&) noexcept = default;

void Nrmp::BuildObstacleConstraints(const std::vector<Mat>& mu_list,
                                    const std::vector<Mat2X>& lam_list,
                                    const std::vector<Mat2X>& point_list,
                                    std::vector<Mat>& fa_list,
                                    std::vector<Vec>& fb_list) const {
  fa_list.assign(prediction_steps_, Mat::Zero(obstacle_limit_, 2));
  fb_list.assign(prediction_steps_, Vec::Zero(obstacle_limit_));

  if (mu_list.empty()) return;

  for (int t = 0; t < prediction_steps_; ++t) {
    const Mat& mu = mu_list[t + 1];
    const Mat2X& lam = lam_list[t + 1];
    const Mat2X& pts = point_list[t + 1];

    const int pn = std::min<int>(static_cast<int>(mu.cols()), obstacle_limit_);
    for (int k = 0; k < pn; ++k) {
      fa_list[t].row(k) = lam.col(k).transpose();
      fb_list[t](k) =
          lam.col(k).dot(pts.col(k)) + mu.col(k).dot(robot_.offsets);
    }
    // Upstream pads missing rows with the closest point's constraint.
    for (int k = pn; k < obstacle_limit_; ++k) {
      fa_list[t].row(k) = fa_list[t].row(0);
      fb_list[t](k) = fb_list[t](0);
    }
  }
}

void Nrmp::Assemble(const Mat3X& nom_s, const Mat2X& nom_u, const Mat3X& ref_s,
                    const Vec& ref_us, const std::vector<Mat>& fa_list,
                    const std::vector<Vec>& fb_list,
                    const std::optional<Box>& first) {
  // ---- Hessian P (diagonal) and gradient q ----
  // cvxpy objective J(z) = z' Q z + c' z; OSQP form 0.5 z' P z + q' z
  // with P = 2 Q. Terms: ||q_s .* s - q_s .* ref_s||^2, ||p_u u_v - p_u
  // ref_us||^2, 0.5 bk ||s - nom_s||^2, -eta sum(d), 0.5 ro_obs ||e||^2.
  std::vector<Eigen::Triplet<double>> hessian_entries;
  hessian_entries.reserve(nz_);
  q_.setZero();

  for (int t = 0; t <= prediction_steps_; ++t) {
    for (int r = 0; r < 3; ++r) {
      const int j = 3 * t + r;
      const double w = StateWeight(r);
      hessian_entries.emplace_back(j, j, 2.0 * w * w + p_.bk);
      const double gamma_a = w * ref_s(r, t);
      q_(j) = -2.0 * w * gamma_a - p_.bk * nom_s(r, t);
    }
  }
  for (int t = 0; t < prediction_steps_; ++t) {
    const int jv = off_u_ + 2 * t;
    hessian_entries.emplace_back(jv, jv, 2.0 * p_.p_u * p_.p_u);
    hessian_entries.emplace_back(jv + 1, jv + 1, 0.0);
    q_(jv) = -2.0 * p_.p_u * (p_.p_u * ref_us(t));
  }
  for (int t = 0; t < prediction_steps_; ++t) {
    const int jd = off_d_ + t;
    hessian_entries.emplace_back(jd, jd, 0.0);
    q_(jd) = -p_.eta;
  }
  for (int j = off_e_; j < nz_; ++j)
    hessian_entries.emplace_back(j, j, p_.ro_obs);

  hessian_.setZero();
  hessian_.setFromTriplets(hessian_entries.begin(), hessian_entries.end());

  // ---- Constraints ----
  std::vector<Eigen::Triplet<double>> constraint_entries;
  constraint_entries.reserve(20 * prediction_steps_ +
                             6 * obstacle_limit_ * prediction_steps_);
  int row = 0;

  // init: s_0 == nom_s[:, 0]
  for (int r = 0; r < 3; ++r) {
    constraint_entries.emplace_back(row, r, 1.0);
    lb_(row) = ub_(row) = nom_s(r, 0);
    ++row;
  }

  // dynamics: A_t s_t + B_t u_t - s_{t+1} == -C_t
  for (int t = 0; t < prediction_steps_; ++t) {
    Mat33 A;
    Mat32 B;
    Vec3 C;
    robot_.Linearize(nom_s.col(t), nom_u.col(t), A, B, C);

    for (int r = 0; r < 3; ++r) {
      // Keep a fixed sparsity pattern: insert every entry that any model can
      // make nonzero, even when it is zero now (OSQP is updated in place).
      constraint_entries.emplace_back(row, 3 * t + r, A(r, r));
      if (r < 2) constraint_entries.emplace_back(row, 3 * t + 2, A(r, 2));
      constraint_entries.emplace_back(row, off_u_ + 2 * t, B(r, 0));
      constraint_entries.emplace_back(row, off_u_ + 2 * t + 1, B(r, 1));
      constraint_entries.emplace_back(row, 3 * (t + 1) + r, -1.0);
      lb_(row) = ub_(row) = -C(r);
      ++row;
    }
  }

  // speed box: |u| <= max_speed, or the given box for the first input
  for (int t = 0; t < prediction_steps_; ++t) {
    for (int r = 0; r < 2; ++r) {
      constraint_entries.emplace_back(row, off_u_ + 2 * t + r, 1.0);
      lb_(row) = t == 0 && first ? first->lo(r) : -robot_.max_speed(r);
      ub_(row) = t == 0 && first ? first->hi(r) : robot_.max_speed(r);
      ++row;
    }
  }

  // acceleration box: |u_{t+1} - u_t| <= max_acce * dt
  for (int t = 0; t + 1 < prediction_steps_; ++t) {
    for (int r = 0; r < 2; ++r) {
      constraint_entries.emplace_back(row, off_u_ + 2 * (t + 1) + r, 1.0);
      constraint_entries.emplace_back(row, off_u_ + 2 * t + r, -1.0);
      lb_(row) = -robot_.acce_bound(r);
      ub_(row) = robot_.acce_bound(r);
      ++row;
    }
  }

  // distance box: d_min <= d <= d_max
  for (int t = 0; t < prediction_steps_; ++t) {
    constraint_entries.emplace_back(row, off_d_ + t, 1.0);
    lb_(row) = p_.d_min;
    ub_(row) = p_.d_max;
    ++row;
  }

  // avoidance: fa . s_xy(t+1) - d_t + e_{t,k} >= fb
  for (int t = 0; t < prediction_steps_; ++t) {
    for (int k = 0; k < obstacle_limit_; ++k) {
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k);
      constraint_entries.emplace_back(row, 3 * (t + 1) + 0, fax);
      constraint_entries.emplace_back(row, 3 * (t + 1) + 1, fay);
      constraint_entries.emplace_back(row, off_d_ + t, -1.0);
      constraint_entries.emplace_back(row, off_e_ + obstacle_limit_ * t + k,
                                      1.0);
      lb_(row) = fb;
      ub_(row) = kInf;
      ++row;
    }
  }

  // e >= 0
  for (int j = 0; j < obstacle_limit_ * prediction_steps_; ++j) {
    constraint_entries.emplace_back(row, off_e_ + j, 1.0);
    lb_(row) = 0.0;
    ub_(row) = kInf;
    ++row;
  }

  assert(row == nc_);

  constraint_matrix_.setZero();
  constraint_matrix_.setFromTriplets(constraint_entries.begin(),
                                     constraint_entries.end());
}

Nrmp::Result Nrmp::Solve(const Mat3X& nom_s, const Mat2X& nom_u,
                         const Mat3X& ref_s, const Vec& ref_us,
                         const std::vector<Mat>& fa_list,
                         const std::vector<Vec>& fb_list,
                         const std::optional<Box>& first) {
  Result res;
  Assemble(nom_s, nom_u, ref_s, ref_us, fa_list, fb_list, first);

  if (!initialized_) {
    solver_ = std::make_unique<OsqpEigen::Solver>();
    solver_->settings()->setVerbosity(std::getenv("NEUPAN_OSQP_VERBOSE") !=
                                      nullptr);
    solver_->settings()->setWarmStart(true);
    solver_->settings()->setPolish(true);
    solver_->settings()->setAbsoluteTolerance(1e-5);
    solver_->settings()->setRelativeTolerance(1e-5);
    solver_->settings()->setMaxIteration(10000);
    solver_->data()->setNumberOfVariables(nz_);
    solver_->data()->setNumberOfConstraints(nc_);
    if (!solver_->data()->setHessianMatrix(hessian_) ||
        !solver_->data()->setGradient(q_) ||
        !solver_->data()->setLinearConstraintsMatrix(constraint_matrix_) ||
        !solver_->data()->setLowerBound(lb_) ||
        !solver_->data()->setUpperBound(ub_) || !solver_->initSolver()) {
      res.error = absl::InternalError("OSQP initialization failed");
      return res;
    }
    initialized_ = true;
  } else {
    // Use the wrapper's public update API. Keeping explicit zero entries
    // preserves the CSC pattern as heading and obstacle constraints change.
    if (!solver_->updateLinearConstraintsMatrix(constraint_matrix_) ||
        !solver_->updateGradient(q_) || !solver_->updateBounds(lb_, ub_)) {
      initialized_ = false;
      res.error = absl::InternalError("OSQP update failed");
      return res;
    }
  }

  const bool no_error =
      solver_->solveProblem() == OsqpEigen::ErrorExitFlag::NoError;
  res.status = static_cast<int>(solver_->getStatus());
  res.success = no_error && solver_->getStatus() == OsqpEigen::Status::Solved;

  if (!res.success) return res;
  const Vec z = solver_->getSolution();
  if (z.size() != nz_ || !z.allFinite()) {
    res.success = false;
    res.error = absl::InternalError("OSQP returned a non-finite solution");
    return res;
  }
  res.s = Eigen::Map<const Mat>(z.data(), 3, prediction_steps_ + 1);
  res.u = Eigen::Map<const Mat>(z.data() + off_u_, 2, prediction_steps_);
  res.d = z.segment(off_d_, prediction_steps_);
  res.objective = EvaluateObjective(res.s, res.u, res.d, nom_s, ref_s, ref_us,
                                    fa_list, fb_list);
  return res;
}

double Nrmp::EvaluateObjective(const Mat3X& s, const Mat2X& u, const Vec& d,
                               const Mat3X& nom_s, const Mat3X& ref_s,
                               const Vec& ref_us,
                               const std::vector<Mat>& fa_list,
                               const std::vector<Vec>& fb_list) const {
  double J = 0.0;
  for (int t = 0; t <= prediction_steps_; ++t)
    for (int r = 0; r < 3; ++r) {
      const double diff = StateWeight(r) * (s(r, t) - ref_s(r, t));
      J += diff * diff;
    }
  for (int t = 0; t < prediction_steps_; ++t) {
    const double diff = p_.p_u * u(0, t) - p_.p_u * ref_us(t);
    J += diff * diff;
  }
  J += 0.5 * p_.bk * (s - nom_s).squaredNorm();
  J -= p_.eta * d.sum();
  for (int t = 0; t < prediction_steps_; ++t)
    for (int k = 0; k < obstacle_limit_; ++k) {
      const double fax = fa_list.empty() ? 0.0 : fa_list[t](k, 0);
      const double fay = fa_list.empty() ? 0.0 : fa_list[t](k, 1);
      const double fb = fb_list.empty() ? 0.0 : fb_list[t](k);
      const double I = fax * s(0, t + 1) + fay * s(1, t + 1) - fb - d(t);
      const double neg = std::max(-I, 0.0);
      J += 0.5 * p_.ro_obs * neg * neg;
    }
  return J;
}

}  // namespace neupan_cpp
