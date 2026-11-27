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

#include "model_io.h"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "absl/status/status.h"

namespace neupan_cpp {
namespace {

constexpr std::size_t kMaxFileSize = 16 * 1024 * 1024;
constexpr uint32_t kMaxRecords = 8192;
constexpr uint32_t kMaxNameSize = 256;

class Reader {
 public:
  explicit Reader(std::span<const std::byte> bytes) : bytes_(bytes) {}

  std::optional<std::span<const std::byte>> Take(std::size_t size) {
    if (size > bytes_.size()) return std::nullopt;
    auto value = bytes_.first(size);
    bytes_ = bytes_.subspan(size);
    return value;
  }

  template <typename UInt>
  std::optional<UInt> ReadUnsigned() {
    const auto bytes = Take(sizeof(UInt));
    if (!bytes) return std::nullopt;
    UInt value = 0;
    // NPTF stores little-endian scalars independently of host byte order.
    for (std::size_t i = 0; i < bytes->size(); ++i) {
      value |= std::to_integer<UInt>((*bytes)[i]) << (8 * i);
    }
    return value;
  }

  std::size_t remaining() const { return bytes_.size(); }

 private:
  std::span<const std::byte> bytes_;
};

}  // namespace

absl::StatusOr<ModelFile> ModelFile::Load(const std::string& path) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) return absl::NotFoundError("Cannot open NPTF file: " + path);
  const auto size = file.tellg();
  if (size < 0 || size > static_cast<std::streamoff>(kMaxFileSize)) {
    return absl::InvalidArgumentError("Invalid NPTF file size: " + path);
  }
  std::vector<char> bytes(static_cast<std::size_t>(size));
  file.seekg(0);
  if (!file.read(bytes.data(), size)) {
    return absl::DataLossError("Cannot read NPTF file: " + path);
  }
  Reader reader(std::as_bytes(std::span<const char>(bytes)));
  const auto magic = reader.Take(4);
  if (!magic || std::string_view(reinterpret_cast<const char*>(magic->data()),
                                 magic->size()) != "NPTF") {
    return absl::InvalidArgumentError("Invalid NPTF header: " + path);
  }
  const auto version = reader.ReadUnsigned<uint32_t>();
  const auto count = reader.ReadUnsigned<uint32_t>();
  if (version != 1 || !count || *count == 0 || *count > kMaxRecords) {
    return absl::InvalidArgumentError("Invalid NPTF version or record count: " +
                                      path);
  }

  ModelFile model;
  for (uint32_t i = 0; i < *count; ++i) {
    const auto name_size = reader.ReadUnsigned<uint32_t>();
    if (!name_size || *name_size == 0 || *name_size > kMaxNameSize) {
      return absl::DataLossError("Invalid NPTF record name length: " + path);
    }
    const auto name_bytes = reader.Take(*name_size);
    const auto dtype = reader.ReadUnsigned<uint32_t>();
    const auto rows = reader.ReadUnsigned<uint32_t>();
    const auto cols = reader.ReadUnsigned<uint32_t>();
    if (!name_bytes || !dtype || *dtype > 1 || !rows || !cols) {
      return absl::DataLossError("Invalid NPTF record header: " + path);
    }
    std::string name(reinterpret_cast<const char*>(name_bytes->data()),
                     name_bytes->size());
    const std::size_t scalar_bytes =
        *dtype == 0 ? sizeof(float) : sizeof(double);
    const uint64_t elements = static_cast<uint64_t>(*rows) * *cols;
    // Check the payload size before giving dimensions to Eigen.
    if (elements > reader.remaining() / scalar_bytes ||
        (*rows == 0) != (*cols == 0)) {
      return absl::DataLossError("Invalid NPTF tensor size: " + name);
    }
    Mat tensor(*rows, *cols);
    for (uint32_t row = 0; row < *rows; ++row) {
      for (uint32_t col = 0; col < *cols; ++col) {
        const double scalar =
            *dtype == 0
                ? std::bit_cast<float>(*reader.ReadUnsigned<uint32_t>())
                : std::bit_cast<double>(*reader.ReadUnsigned<uint64_t>());
        if (!std::isfinite(scalar)) {
          return absl::DataLossError("Non-finite NPTF tensor: " + name);
        }
        tensor(row, col) = scalar;
      }
    }
    if (!model.tensors.emplace(name, std::move(tensor)).second) {
      return absl::DataLossError("Duplicate NPTF tensor: " + name);
    }
    model.dtypes.emplace(name, static_cast<int>(*dtype));
    model.order.push_back(std::move(name));
  }
  if (reader.remaining() != 0) {
    return absl::DataLossError("Trailing NPTF data: " + path);
  }
  return model;
}

const Mat* ModelFile::Find(const std::string& name) const {
  const auto it = tensors.find(name);
  return it == tensors.end() ? nullptr : &it->second;
}

}  // namespace neupan_cpp
