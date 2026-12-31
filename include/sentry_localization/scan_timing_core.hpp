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
