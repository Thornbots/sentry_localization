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
#ifndef SENTRY_LOCALIZATION__SCAN_TIMING_CORE_HPP_
#define SENTRY_LOCALIZATION__SCAN_TIMING_CORE_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace sentry_localization::scan_timing
{
constexpr double kMinDistance = 2.0;     // m
constexpr double kMinSpeed = 2.0;        // m/s
constexpr double kMinRest = 0.5;         // s
constexpr double kMaxHeadTurn = 0.035;   // rad
constexpr double kSearch = 0.2;          // s
constexpr double kMaxLegSigma = 0.005;   // s
constexpr double kMaxSpread = 0.010;     // s
constexpr double kMaxUncertainty = 0.005;  // s, 95%

struct Pose {int64_t stamp; double x, y, vx, vy;};  // stamp in ns
struct Head {int64_t stamp; double yaw;};

struct Recording
{
  std::vector<Pose> odom;
  std::vector<Pose> scans;
  std::map<int64_t, bool> good;         // scan stamp -> graded good
  std::vector<Head> head;
  std::map<std::string, std::vector<int64_t>> arrivals;  // topic -> receive times, ns
  bool clock_stepped = false;

  void add_odom(const Pose & pose);
  void add_scan(const Pose & pose);
};

struct Leg
{
  double start, end;        // s after the first /odom stamp
  double ux, uy;
  double distance, peak;    // m, m/s
  bool forward = true;      // along the first counted leg
  bool pending = false;
  std::string problem;      // empty when it counts
  double delay = 0, sigma = 0;  // s
  double scale = 1, drift = 0;  // factor, m/s
};

struct Verdict
{
  std::string problem;  // empty on a pass
  double offset = 0, uncertainty = 0;  // s, 95%
  double forward = 0, back = 0;        // s
};

// from, to: receive times, ns.
std::vector<std::string> missing_topics(const Recording & recording, int64_t from, int64_t to);

std::vector<Leg> find_legs(const Recording & recording);

int count(const std::vector<Leg> & legs, bool forward);

Verdict judge(const Recording & recording, const std::vector<Leg> & legs, int per_direction);

// m the fused path runs ahead of the robot; NaN without fused poses at rest and at cruise.
double along_track_error(
  const Recording & recording, const Leg & leg, const std::vector<Pose> & fused);
}

#endif
