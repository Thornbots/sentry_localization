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
#ifndef SENTRY_LOCALIZATION__NAVIGATION_OFFSET_HPP_
#define SENTRY_LOCALIZATION__NAVIGATION_OFFSET_HPP_

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include "nav_msgs/msg/odometry.hpp"

namespace sentry_localization
{
struct TeamStarts
{
  double red_x, red_y, blue_x, blue_y;
};

class NavigationOffset
{
public:
  explicit NavigationOffset(
    TeamStarts starts, bool require_team = true, const std::string & explicit_team = "")
  : starts_(starts), require_zero_start_(require_team || !explicit_team.empty())
  {
    if (!std::isfinite(starts.red_x) || !std::isfinite(starts.red_y) ||
      !std::isfinite(starts.blue_x) || !std::isfinite(starts.blue_y))
    {
      throw std::invalid_argument("Team starts must be finite field coordinates");
    }
    if (!require_team) {
      start_x_ = explicit_team.empty() ? 0.0 :
        (explicit_team == "blue" ? starts_.blue_x : starts_.red_x);
      start_y_ = explicit_team.empty() ? 0.0 :
        (explicit_team == "blue" ? starts_.blue_y : starts_.red_y);
    }
  }

  void observe(unsigned int robot_id, bool blue)
  {
    if (robot_id != 0 && !start_x_) {
      start_x_ = blue ? starts_.blue_x : starts_.red_x;
      start_y_ = blue ? starts_.blue_y : starts_.red_y;
    }
  }

  std::optional<nav_msgs::msg::Odometry> apply(
    const nav_msgs::msg::Odometry & raw, const std::string & frame)
  {
    if (!start_x_) {
      return std::nullopt;
    }
    const auto & position = raw.pose.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
      return std::nullopt;
    }
    displaced_ = !started_ && require_zero_start_ && std::hypot(position.x, position.y) > 0.3;
    if (displaced_) {
      return std::nullopt;
    }
    started_ = true;
    auto out = raw;
    out.header.frame_id = frame;
    out.pose.pose.position.x += *start_x_;
    out.pose.pose.position.y += start_y_;
    return out;
  }

  bool displaced() const {return displaced_;}

private:
  TeamStarts starts_;
  bool require_zero_start_;
  bool started_{false};
  bool displaced_{false};
  std::optional<double> start_x_;
  double start_y_{0.0};
};
}
#endif
