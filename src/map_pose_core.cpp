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

#include "sentry_localization/map_pose_core.hpp"

#include <cmath>

namespace sentry_localization
{

Pose2D compose(const Pose2D & map_odom, const Pose2D & odom_root)
{
  const double c = std::cos(map_odom.yaw);
  const double s = std::sin(map_odom.yaw);
  const double sum = map_odom.yaw + odom_root.yaw;
  return {
    map_odom.x + c * odom_root.x - s * odom_root.y,
    map_odom.y + s * odom_root.x + c * odom_root.y,
    std::atan2(std::sin(sum), std::cos(sum))};
}

Pose2D map_correction(const Pose2D & map_root, const Pose2D & nav_root)
{
  const double c = std::cos(nav_root.yaw), s = std::sin(nav_root.yaw);
  return compose(map_root, {-c*nav_root.x-s*nav_root.y,
    s*nav_root.x-c*nav_root.y, -nav_root.yaw});
}

PoseCov root_from_tracked(const PoseCov & map_tracked, const Pose2D & root_tracked)
{
  PoseCov out{map_correction(map_tracked.pose, root_tracked), {}};
  // d(root)/d(tracked yaw): the map-frame arm from tracked to root, turned by +90 deg.
  const double jx = -(out.pose.y - map_tracked.pose.y), jy = out.pose.x - map_tracked.pose.x;
  const double J[3][3] = {{1, 0, jx}, {0, 1, jy}, {0, 0, 1}};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) {out.cov[r][c] += J[r][i] * map_tracked.cov[i][k] * J[c][k];}
      }
    }
  }
  return out;
}

PoseCov resume_pose(const PoseCov & map_nav, const Pose2D & nav_root, double age_s)
{
  const double c = std::cos(nav_root.yaw), s = std::sin(nav_root.yaw);
  const Pose2D root_nav{-c * nav_root.x - s * nav_root.y, s * nav_root.x - c * nav_root.y,
    -nav_root.yaw};
  auto out = root_from_tracked(map_nav, root_nav);
  const double drift = kResumeDriftRate * age_s;
  out.cov[0][0] += drift * drift;
  out.cov[1][1] += drift * drift;
  out.cov[2][2] += 1e-4;  // the filter needs some yaw spread
  return out;
}

bool usable_backend_covariance(const Cov2 & cov, double yaw_var,
  double backend_t, double pose_t, double max_age_s)
{
  const double a = cov[0][0], b = cov[0][1], d = cov[1][1];
  return std::isfinite(backend_t) && std::isfinite(pose_t) &&
    pose_t >= backend_t && pose_t - backend_t <= max_age_s &&
    std::isfinite(a) && std::isfinite(b) && std::isfinite(d) &&
    std::isfinite(cov[1][0]) && std::abs(b - cov[1][0]) < 1e-9 &&
    // AMCL's zero-spread prior can have roundoff near -1e-12 m^2.
    .5 * (a + d - std::hypot(a - d, 2*b)) >= -1e-9 &&
    std::isfinite(yaw_var) && yaw_var >= -1e-9;
}

Cov6 rotate_pose_cov(const Cov6 & cov, double yaw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  Cov6 out = cov;
  // x/y and roll/pitch: rotate the rows, then the columns.
  for (const int a : {0, 3}) {
    for (int col = 0; col < 6; ++col) {
      const double u = out[6 * a + col], v = out[6 * (a + 1) + col];
      out[6 * a + col] = c * u - s * v;
      out[6 * (a + 1) + col] = s * u + c * v;
    }
  }
  for (const int a : {0, 3}) {
    for (int row = 0; row < 6; ++row) {
      const double u = out[6 * row + a], v = out[6 * row + a + 1];
      out[6 * row + a] = c * u - s * v;
      out[6 * row + a + 1] = s * u + c * v;
    }
  }
  return out;
}

}  // namespace sentry_localization
