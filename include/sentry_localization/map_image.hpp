// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace sentry_localization
{

constexpr double FREE_THRESH = 0.196;  // nav2 Jazzy map_saver defaults
constexpr double OCCUPIED_THRESH = 0.65;

// Top image row is the highest y.
std::string to_pgm(const std::vector<int8_t> & data, uint32_t width, uint32_t height);

std::string to_yaml(
  const std::string & image, double resolution, double x, double y, double qz, double qw);

void write_atomic(const std::string & path, const std::string & content);

void sync_path(const std::string & path);

}
