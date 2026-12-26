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
// Places scan odometry in the navigation frame by continuing the running navigation pose.
// rf2o starts at raw /odom's position, so a restarted rf2o has lost every wheel-slip
// correction it made, and a restarted adapter has lost the offset. Both take a new offset
// from the navigation pose at the scan's stamp, so scan position never jumps.
class ScanAnchor
{
public:
  using Source = std::array<uint8_t, 16>;  // the scan publisher's GID: one per rf2o process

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

  // Oldest scan position that may introduce a source. rf2o delivers about 0.1 s after the
  // sweep starts.
  static constexpr double kMaxFirstAge = 0.2;

  // Empty until navigation covers a current scan of this source. A starting rf2o queues scans
  // while it waits for TF, then sends them at once. The EKF takes each as the position now, so
  // they would pull a moving robot back.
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

  // Interpolated across at most 0.2 s, so a navigation outage is never bridged.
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
}  // namespace sentry_localization
#endif  // SENTRY_LOCALIZATION__SCAN_ANCHOR_HPP_
