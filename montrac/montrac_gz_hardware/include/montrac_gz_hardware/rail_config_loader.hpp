// Copyright 2026 Niel MBEDE
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MONTRAC_GZ_HARDWARE__RAIL_CONFIG_LOADER_HPP_
#define MONTRAC_GZ_HARDWARE__RAIL_CONFIG_LOADER_HPP_

#include <istream>
#include <string>
#include <vector>

#include "montrac_gz_hardware/rail_config.hpp"

namespace montrac_gz_hardware
{

/// Reads the points of a segment file: a header line naming the columns (x, y and z at least,
/// other columns ignored), then one point per line. Throws std::invalid_argument on error.
std::vector<Point> read_segment_points(std::istream & csv, const std::string & source);

/// Reads the rail file (montrac_description/config/montrac_right_rail.yaml) and the segment files
/// it names, relative to its own directory. Throws std::invalid_argument with the place of the
/// error.
RailConfig load_rail_config(const std::string & yaml_path);

}  // namespace montrac_gz_hardware

#endif  // MONTRAC_GZ_HARDWARE__RAIL_CONFIG_LOADER_HPP_
