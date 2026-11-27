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

#ifndef NEUPANCPP_INCLUDE_MLP_H_
#define NEUPANCPP_INCLUDE_MLP_H_

#include <string>
#include <vector>

#include "absl/status/statusor.h"
#include "types.h"

namespace neupan_cpp {

struct ModelFile;

// Sequential Mlp equivalent to neupan ObsPointNet (obs_point_net.py).
// Runs in float32 to match PyTorch numerics.
class Mlp {
 public:
  enum class LayerType { kLinear, kLayerNorm, kTanh, kRelu };

  struct Layer {
    LayerType type = LayerType::kLinear;
    MatF weights;  // Linear: (out, in)
    VecF bias;     // Linear bias
    VecF gamma;    // LayerNorm scale
    VecF beta;     // LayerNorm shift
  };

  // Load from a NPTF weight file written by tools/export_dune_weights.py.
  // Record names: "L<i>.linear.weight" / "L<i>.linear.bias" /
  // "L<i>.ln.gamma" / "L<i>.ln.beta" / "L<i>.tanh" / "L<i>.relu".
  static absl::StatusOr<Mlp> Load(const std::string& path);
  // Same, from an already-parsed file (callers that also read other records).
  static absl::StatusOr<Mlp> FromTensors(const ModelFile& tf);

  // X: (in_dim, N) column-per-sample -> (out_dim, N)
  MatF Forward(const MatF& X) const;

  int input_dim() const;
  int output_dim() const;

 private:
  Mlp() = default;

  std::vector<Layer> layers_;
  static constexpr float kLayerNormEps = 1e-5f;  // torch default
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_MLP_H_
