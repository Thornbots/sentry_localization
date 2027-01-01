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
