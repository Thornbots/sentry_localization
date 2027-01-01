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
#ifndef SENTRY_LOCALIZATION__SCAN_ANCHOR_HPP_
#define SENTRY_LOCALIZATION__SCAN_ANCHOR_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <optional>
#include <string>
#include "nav_msgs/msg/odometry.hpp"

namespace sentry_localization
{
class ScanAnchor
{
public:
  using Source = std::array<uint8_t, 16>;  // publisher GID, one per rf2o process

  void add_navigation(const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return;}
    const int64_t t = nanoseconds(msg);
    if (!navigation_.empty() && t <= navigation_.back().t) {
      if (t == navigation_.back().t) {return;}
      navigation_.clear();
    }
    navigation_.push_back({t, p.x, p.y});
    while (navigation_.front().t < t - 2'000'000'000) {navigation_.pop_front();}
  }

  // s. A starting rf2o sends its queued scans in a burst; old ones would pull a moving robot back.
  static constexpr double kMaxFirstAge = 0.2;

  std::optional<nav_msgs::msg::Odometry> apply(
    const nav_msgs::msg::Odometry & scan, const Source & source, const std::string & frame,
    double age_s)
  {
    const auto & p = scan.pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return std::nullopt;}
    if (!anchored_ || source != source_) {
      anchored_ = false;
      if (!(age_s <= kMaxFirstAge)) {return std::nullopt;}
      const auto at = navigation_at(nanoseconds(scan));
      if (!at) {return std::nullopt;}
      x_ = at->x - p.x;
      y_ = at->y - p.y;
      source_ = source;
      anchored_ = true;
    }
    auto out = scan;
    out.header.frame_id = frame;
    out.pose.pose.position.x += x_;
    out.pose.pose.position.y += y_;
    return out;
  }

  double x() const {return x_;}
  double y() const {return y_;}

private:
  struct Sample {int64_t t; double x, y;};

  static int64_t nanoseconds(const nav_msgs::msg::Odometry & msg)
  {
    return msg.header.stamp.sec * int64_t{1'000'000'000} + msg.header.stamp.nanosec;
  }

  std::optional<Sample> navigation_at(int64_t t) const
  {
    for (auto b = navigation_.begin(); b != navigation_.end(); ++b) {
      if (b->t == t) {return *b;}
      if (b->t < t) {continue;}
      if (b == navigation_.begin()) {return std::nullopt;}
      const auto a = std::prev(b);
      if (b->t - a->t > 200'000'000) {return std::nullopt;}
      const double f = static_cast<double>(t - a->t) / static_cast<double>(b->t - a->t);
      return Sample{t, a->x + f * (b->x - a->x), a->y + f * (b->y - a->y)};
    }
    return std::nullopt;
  }

  std::deque<Sample> navigation_;
  bool anchored_{false};
  Source source_{};
  double x_{0.0}, y_{0.0};
};
}
#endif
