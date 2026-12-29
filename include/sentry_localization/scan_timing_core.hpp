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
#ifndef SENTRY_LOCALIZATION__SCAN_TIMING_CORE_HPP_
#define SENTRY_LOCALIZATION__SCAN_TIMING_CORE_HPP_

// ROS-free half of scan_timing_test: finds the driven legs in a recording and fits how long
// after its scan stamp each rf2o position was true. README.md, "Scan timing test", has the method.

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace sentry_localization::scan_timing
{
constexpr double kMinDistance = 2.0;     // m per leg
constexpr double kMinSpeed = 2.0;        // m/s, peak
constexpr double kMinRest = 0.5;         // s still before and after each leg
constexpr double kMaxHeadTurn = 0.035;   // rad within a leg
constexpr double kSearch = 0.2;          // s either side of the stamp
constexpr double kMaxLegSigma = 0.005;   // s, one leg's standard error
constexpr double kMaxSpread = 0.010;     // s, between any two legs or the two directions
constexpr double kMaxUncertainty = 0.005;  // s, 95% on the result

struct Pose {int64_t stamp; double x, y, vx, vy;};  // stamps in ns
struct Head {int64_t stamp; double yaw;};

struct Recording
{
  std::vector<Pose> odom;               // /odom, in stamp order
  std::vector<Pose> scans;              // /scan_odom, in stamp order
  std::map<int64_t, bool> good;         // /scan_odom/quality: scan stamp -> graded good
  std::vector<Head> head;               // may be empty
  std::map<std::string, std::vector<int64_t>> arrivals;  // topic -> receive times
  bool clock_stepped = false;           // a stamp went backwards

  void add_odom(const Pose & pose);
  void add_scan(const Pose & pose);
};

struct Leg
{
  double start, end;        // s, on Recording's clock: seconds after the first /odom stamp
  double ux, uy;            // direction of travel
  double distance, peak;    // m, m/s
  bool forward = true;      // along the first counted leg, else back
  bool pending = false;     // live: its last scans have not arrived yet
  std::string problem;      // why it does not count; empty when it counts
  // Fitted, valid only when it counts.
  double delay = 0, sigma = 0;  // s
  double scale = 1, drift = 0;  // wheel path to scan path: factor, m/s
};

struct Verdict
{
  std::string problem;  // empty on a pass; the numbers below are valid only then
  double offset = 0, uncertainty = 0;  // s; 95%
  double forward = 0, back = 0;        // s, mean per direction
};

// Topics that are absent, too slow or stopped in the window [from, to] of receive time (ns).
std::vector<std::string> missing_topics(const Recording & recording, int64_t from, int64_t to);

std::vector<Leg> find_legs(const Recording & recording);

int count(const std::vector<Leg> & legs, bool forward);

Verdict judge(const Recording & recording, const std::vector<Leg> & legs, int per_direction);

// Mean distance, along the leg and at cruise, that a fused path runs ahead of the robot. The
// reference is the wheel path with the leg's fitted scale and drift, tied to the fused path
// at rest, where timing cannot matter. NaN without fused poses in the rests and at cruise.
double along_track_error(
  const Recording & recording, const Leg & leg, const std::vector<Pose> & fused);
}  // namespace sentry_localization::scan_timing

#endif  // SENTRY_LOCALIZATION__SCAN_TIMING_CORE_HPP_
