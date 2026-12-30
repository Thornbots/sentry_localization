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

#include <array>

namespace sentry_localization
{

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

using Cov2 = std::array<std::array<double, 2>, 2>;

Pose2D compose(const Pose2D & map_odom, const Pose2D & odom_root);

Pose2D map_correction(const Pose2D & map_root, const Pose2D & nav_root);

// cov is [x, y, yaw].
struct PoseCov
{
  Pose2D pose;
  std::array<std::array<double, 3>, 3> cov;
};

PoseCov root_from_tracked(const PoseCov & map_tracked, const Pose2D & root_tracked);

PoseCov resume_pose(const PoseCov & map_nav, const Pose2D & nav_root, double age_s);
constexpr double kResumeMaxAge = 10.0;    // s
constexpr double kResumeDriftRate = 0.05;  // m std-dev per second

bool usable_backend_covariance(const Cov2 & cov, double yaw_var,
  double backend_t, double pose_t, double max_age_s);

// Row-major x, y, z, roll, pitch, yaw.
using Cov6 = std::array<double, 36>;

Cov6 rotate_pose_cov(const Cov6 & cov, double yaw);

}
