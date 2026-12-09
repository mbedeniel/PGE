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

#include "montrac_gz_hardware/rail_config_loader.hpp"

#include <cstddef>
#include <sstream>
#include <stdexcept>

namespace montrac_gz_hardware
{

namespace
{

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    const auto first = field.find_first_not_of(" \t\r");
    const auto last = field.find_last_not_of(" \t\r");
    fields.push_back(first == std::string::npos ? "" : field.substr(first, last - first + 1));
  }
  return fields;
}

}  // namespace

std::vector<Point> read_segment_points(std::istream & csv, const std::string & source)
{
  std::string line;
  if (!std::getline(csv, line)) {
    throw std::invalid_argument(source + ": empty file");
  }
  const std::vector<std::string> header = split(line);
  std::size_t column[3] = {header.size(), header.size(), header.size()};
  const char * names[3] = {"x", "y", "z"};
  for (std::size_t i = 0; i < header.size(); ++i) {
    for (std::size_t k = 0; k < 3; ++k) {
      if (header[i] == names[k]) {column[k] = i;}
    }
  }
  for (std::size_t k = 0; k < 3; ++k) {
    if (column[k] == header.size()) {
      throw std::invalid_argument(source + ": no column '" + names[k] + "' in the header");
    }
  }

  std::vector<Point> points;
  std::size_t line_number = 1;
  while (std::getline(csv, line)) {
    ++line_number;
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }
    const std::vector<std::string> fields = split(line);
    double value[3];
    for (std::size_t k = 0; k < 3; ++k) {
      try {
        std::size_t used = 0;
        value[k] = std::stod(fields.at(column[k]), &used);
        if (used != fields.at(column[k]).size()) {
          throw std::invalid_argument("trailing characters");
        }
      } catch (const std::exception &) {
        throw std::invalid_argument(
                source + ", line " + std::to_string(line_number) + ": '" + names[k] +
                "' is not a number");
      }
    }
    points.push_back(Point{value[0], value[1], value[2]});
  }
  return points;
}

}  // namespace montrac_gz_hardware
