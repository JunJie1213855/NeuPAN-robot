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

#ifndef NEUPANCPP_INCLUDE_MODEL_IO_H_
#define NEUPANCPP_INCLUDE_MODEL_IO_H_

#include <map>
#include <string>
#include <vector>

#include "absl/status/statusor.h"
#include "types.h"

namespace neupan_cpp {

// Simple named-tensor container file ("NPTF"): used for Dune weights and
// for reference data dumped from the Python implementation.
//
// Layout (little endian):
//   magic 'NPTF' | uint32 version | uint32 count
//   per record: uint32 name_len | name bytes |
//               uint32 dtype (0=f32, 1=f64) | uint32 rows | uint32 cols |
//               row-major data
struct ModelFile {
  // All tensors are widened to double on load; original dtype is preserved
  // in `dtypes` (weights are stored/used as float32 to match PyTorch).
  std::map<std::string, Mat> tensors;
  std::map<std::string, int> dtypes;
  std::vector<std::string> order;  // record order in file

  static absl::StatusOr<ModelFile> Load(const std::string& path);

  const Mat* Find(const std::string& name) const;
};

}  // namespace neupan_cpp

#endif  // NEUPANCPP_INCLUDE_MODEL_IO_H_
