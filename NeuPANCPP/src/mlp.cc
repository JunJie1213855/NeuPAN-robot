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

#include "mlp.h"

#include <cmath>
#include <cstddef>
#include <iomanip>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>

#include "absl/status/status.h"
#include "model_io.h"

namespace neupan_cpp {
namespace {

constexpr std::string_view kLinearRecords[] = {"linear.weight", "linear.bias"};
constexpr std::string_view kLayerNormRecords[] = {"ln.gamma", "ln.beta"};
constexpr std::string_view kTanhRecords[] = {"tanh"};
constexpr std::string_view kReluRecords[] = {"relu"};
using LayerType = Mlp::LayerType;
constexpr LayerType kTopology[] = {
    LayerType::kLinear,    LayerType::kLayerNorm, LayerType::kTanh,
    LayerType::kLinear,    LayerType::kRelu,      LayerType::kLinear,
    LayerType::kLayerNorm, LayerType::kTanh,      LayerType::kLinear,
    LayerType::kRelu,      LayerType::kLinear,    LayerType::kLayerNorm,
    LayerType::kTanh,      LayerType::kLinear,    LayerType::kRelu,
};

std::span<const std::string_view> RecordNames(LayerType type) {
  switch (type) {
    case LayerType::kLinear:
      return kLinearRecords;
    case LayerType::kLayerNorm:
      return kLayerNormRecords;
    case LayerType::kTanh:
      return kTanhRecords;
    case LayerType::kRelu:
      return kReluRecords;
  }
  return {};
}

bool IsVector(const Mat& values, Eigen::Index width) {
  return values.size() == width && (values.rows() == 1 || values.cols() == 1);
}

}  // namespace

absl::StatusOr<Mlp> Mlp::Load(const std::string& path) {
  auto model = ModelFile::Load(path);
  if (!model.ok()) return model.status();
  return FromTensors(*model);
}

absl::StatusOr<Mlp> Mlp::FromTensors(const ModelFile& model) {
  Mlp mlp;
  Eigen::Index width = 2;
  std::size_t record_index = 0;
  for (std::size_t index = 0; index < std::size(kTopology); ++index) {
    const LayerType type = kTopology[index];
    std::ostringstream prefix;
    prefix << 'L' << std::setfill('0') << std::setw(2) << index << '.';
    const auto suffixes = RecordNames(type);
    const Mat* tensors[2] = {};
    for (std::size_t i = 0; i < suffixes.size(); ++i) {
      const std::string name = prefix.str() + std::string(suffixes[i]);
      if (record_index >= model.order.size() ||
          model.order[record_index] != name) {
        return absl::InvalidArgumentError("Expected DUNE record: " + name);
      }
      ++record_index;
      tensors[i] = model.Find(name);
      const auto dtype = model.dtypes.find(name);
      if (tensors[i] == nullptr || dtype == model.dtypes.end() ||
          dtype->second != 0) {
        return absl::InvalidArgumentError("Expected float32 tensor: " + name);
      }
    }

    Layer layer;
    layer.type = type;
    switch (type) {
      case LayerType::kLinear: {
        const Mat& weights = *tensors[0];
        const bool is_output = index + 2 == std::size(kTopology);
        if (weights.cols() != width ||
            (is_output ? weights.rows() < 3 : weights.rows() != 32) ||
            !IsVector(*tensors[1], weights.rows())) {
          return absl::InvalidArgumentError("Invalid Linear dimensions at " +
                                            prefix.str());
        }
        width = weights.rows();
        layer.weights = weights.cast<float>();
        layer.bias = tensors[1]->reshaped().cast<float>();
        break;
      }
      case LayerType::kLayerNorm:
        if (!IsVector(*tensors[0], width) || !IsVector(*tensors[1], width)) {
          return absl::InvalidArgumentError("Invalid LayerNorm dimensions at " +
                                            prefix.str());
        }
        layer.gamma = tensors[0]->reshaped().cast<float>();
        layer.beta = tensors[1]->reshaped().cast<float>();
        break;
      case LayerType::kTanh:
      case LayerType::kRelu:
        if (tensors[0]->size() != 0) {
          return absl::InvalidArgumentError(
              "Unexpected activation payload at " + prefix.str());
        }
        break;
    }
    mlp.layers_.push_back(std::move(layer));
  }
  for (; record_index < model.order.size(); ++record_index) {
    if (!model.order[record_index].starts_with("meta.")) {
      return absl::InvalidArgumentError("Unexpected DUNE record: " +
                                        model.order[record_index]);
    }
  }
  return mlp;
}

MatF Mlp::Forward(const MatF& points) const {
  MatF features = points;
  for (const auto& layer : layers_) {
    switch (layer.type) {
      case LayerType::kLinear:
        features = (layer.weights * features).colwise() + layer.bias;
        break;
      case LayerType::kLayerNorm:
        // Each column is one sample. PyTorch divides by the feature count,
        // then applies its scale and bias after normalization.
        for (Eigen::Index col = 0; col < features.cols(); ++col) {
          auto sample = features.col(col);
          const float mean = sample.mean();
          const float variance = (sample.array() - mean).square().mean();
          sample =
              ((sample.array() - mean) / std::sqrt(variance + kLayerNormEps)) *
                  layer.gamma.array() +
              layer.beta.array();
        }
        break;
      case LayerType::kTanh:
        features = features.array().tanh().matrix();
        break;
      case LayerType::kRelu:
        features = features.cwiseMax(0.0f);
        break;
    }
  }
  return features;
}

int Mlp::input_dim() const {
  return static_cast<int>(layers_.front().weights.cols());
}

int Mlp::output_dim() const {
  return static_cast<int>(layers_[layers_.size() - 2].weights.rows());
}

}  // namespace neupan_cpp
