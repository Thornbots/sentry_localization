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
#ifndef SENTRY_LOCALIZATION__EKF_INPUT_HPP_
#define SENTRY_LOCALIZATION__EKF_INPUT_HPP_

#include <string>
#include "nav_msgs/msg/odometry.hpp"

namespace sentry_localization
{
inline nav_msgs::msg::Odometry ekf_input(
  const nav_msgs::msg::Odometry & raw, const std::string & navigation_frame)
{
  nav_msgs::msg::Odometry out;
  out.header = raw.header;
  out.header.frame_id = navigation_frame;
  out.child_frame_id = raw.child_frame_id;
  out.pose.pose.orientation.w = 1.0;
  out.pose.covariance[35] = raw.pose.covariance[35];
  out.twist = raw.twist;
  return out;
}
}
#endif
