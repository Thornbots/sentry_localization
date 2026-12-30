// Copyright 2026 Thornbots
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
