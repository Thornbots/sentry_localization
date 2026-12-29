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
// Synthetic drives with a known delay: the fit must recover it, or give no number.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "sentry_localization/scan_timing_core.hpp"

using namespace sentry_localization::scan_timing;  // NOLINT(build/namespaces)

namespace
{
constexpr int64_t kEpoch = 1'790'000'000'000'000'000;

int64_t stamp(double t) {return kEpoch + std::llround(t * 1e9);}

struct Drive
{
  double delay = 0.022;            // s from scan stamp to when the position was true
  double wheel_scale = 1.05, wheel_drift = 0.02;  // /odom reads this much long, and creeps (m/s)
  double speed = 2.5, distance = 3.0, acceleration = 4.0, rest = 1.2;
  double heading = 0.4;            // rad, direction of the legs
  double stamp_jitter = 0.003;     // s, standard deviation
  int legs = 6;
  bool one_way = false, twist = true;
  unsigned seed = 1;
  std::function<double(int)> leg_delay = [](int) {return 0.0;};      // added per leg
  std::function<double(double)> head = [](double) {return 0.3;};     // yaw at a time

  double length() const {return distance / speed + speed / acceleration + rest;}
  double duration() const {return 2.0 + legs * length() + 1.0;}
  int leg(double t) const {return static_cast<int>(std::floor((t - 2.0) / length()));}

  // Distance along the line, of a trapezoidal speed profile each way.
  double truth(double t) const
  {
    const int k = leg(t);
    auto start = [this](int n) {return one_way ? n * distance : (n % 2) * distance;};
    if (t < 2.0) {return 0;}
    if (k >= legs) {return start(legs);}
    const double ramp = speed / acceleration, cruise = distance / speed - ramp;
    const double u = t - 2.0 - k * length();
    double s = distance;
    if (u < ramp) {
      s = acceleration * u * u / 2;
    } else if (u < ramp + cruise) {
      s = speed * (u - ramp / 2);
    } else if (u < 2 * ramp + cruise) {
      const double left = 2 * ramp + cruise - u;
      s = distance - acceleration * left * left / 2;
    }
    return start(k) + (start(k + 1) - start(k)) / distance * s;
  }

  Recording record() const
  {
    std::mt19937 random(seed);
    std::normal_distribution<double> normal;
    Recording out;
    const double cx = std::cos(heading), cy = std::sin(heading);
    for (double t = 0; t < duration(); t += 1.0 / 90) {
      const double wheel = wheel_scale * truth(t) + wheel_drift * t;
      const double v = twist ?
        wheel_scale * (truth(t + 0.001) - truth(t - 0.001)) / 0.002 + wheel_drift : 0.0;
      out.add_odom({stamp(t), 5 + cx * wheel, -3 + cy * wheel, cx * v, cy * v});
      out.head.push_back({stamp(t), head(t)});
      for (const char * topic : {"/odom", "/localization/odom"}) {
        out.arrivals[topic].push_back(stamp(t));
      }
    }
    double walk = 0;
    for (double t = 0; t < duration(); t += 0.088) {
      walk += 0.0015 * normal(random);
      const double at = t + stamp_jitter * normal(random);
      const double s = truth(t + delay + leg_delay(leg(t))) + walk + 0.002 * normal(random);
      const int64_t stamped = stamp(at);
      out.add_scan({stamped, 5 + cx * s, -3 + cy * s, 0, 0});
      out.good[stamped] = true;
      for (const char * topic : {"/scan", "/scan_odom", "/scan_odom/quality"}) {
        out.arrivals[topic].push_back(stamp(t + 0.09));
      }
    }
    return out;
  }
};

Verdict measure(const Recording & recording, int per_direction = 3)
{
  return judge(recording, find_legs(recording), per_direction);
}

void expect_rejected(const Recording & recording, const std::string & reason)
{
  const Verdict verdict = measure(recording);
  EXPECT_NE(verdict.problem.find(reason), std::string::npos) << "got: " << verdict.problem;
}
}  // namespace

class KnownDelay : public testing::TestWithParam<double> {};

TEST_P(KnownDelay, IsRecoveredDespiteWheelScaleErrorAndDrift)
{
  for (const double scale : {0.93, 1.0, 1.07}) {
    for (const double drift : {-0.03, 0.0, 0.03}) {
      for (unsigned seed = 1; seed <= 10; ++seed) {
        Drive drive;
        drive.delay = GetParam();
        drive.wheel_scale = scale;
        drive.wheel_drift = drift;
        drive.seed = seed;
        const Verdict verdict = measure(drive.record());
        ASSERT_EQ(verdict.problem, "") << scale << " " << drift << " " << seed;
        EXPECT_NEAR(verdict.offset, drive.delay, 0.005) << scale << " " << drift << " " << seed;
        EXPECT_NEAR(verdict.forward, drive.delay, 0.005);
        EXPECT_NEAR(verdict.back, drive.delay, 0.005);
        EXPECT_LE(verdict.uncertainty, 0.005);
      }
    }
  }
}
INSTANTIATE_TEST_SUITE_P(ScanTiming, KnownDelay, testing::Values(-0.022, 0.0, 0.022, 0.044));

TEST(ScanTiming, UncertaintyCoversTheError)
{
  int covered = 0;
  constexpr int kRuns = 200;
  for (unsigned seed = 1; seed <= kRuns; ++seed) {
    Drive drive;
    drive.seed = seed;
    const Verdict verdict = measure(drive.record());
    ASSERT_EQ(verdict.problem, "") << seed;
    covered += std::abs(verdict.offset - drive.delay) <= verdict.uncertainty;
  }
  EXPECT_GE(covered, 0.93 * kRuns);
}

TEST(ScanTiming, FailedMatchesDoNotBiasTheResult)
{
  // rf2o advances a failed match by /odom's motion, which carries no delay.
  Drive drive;
  drive.delay = 0.044;
  Recording recording = drive.record();
  const Recording wheel = recording;
  double shift = 0;
  for (size_t i = 1; i < recording.scans.size(); ++i) {
    auto & scan = recording.scans[i];
    scan.x += shift;
    const double t = (scan.stamp - kEpoch) * 1e-9;
    if (drive.leg(t) < 0 || i % 15) {continue;}
    recording.good[scan.stamp] = false;
    scan.x += 0.04;
    shift += 0.04;
  }
  const Verdict verdict = measure(recording);
  ASSERT_EQ(verdict.problem, "");
  EXPECT_NEAR(verdict.offset, drive.delay, 0.005);
}

TEST(ScanTiming, RejectsLegsThatCannotBeTimed)
{
  Drive slow;
  slow.speed = 1.5;  // the wheels over-read it
  expect_rejected(slow.record(), "peak speed 1.6 m/s, need 2");
  Drive small;
  small.distance = 1.6;
  small.speed = 2.2;
  expect_rejected(small.record(), "only 1.7 m, need 2 m");
  Drive one_way;
  one_way.one_way = true;
  expect_rejected(one_way.record(), "6 legs one way and 0 back counted, need 3 each");
  Drive few;
  few.legs = 4;
  expect_rejected(few.record(), "2 legs one way and 2 back counted, need 3 each");
  Drive hurried;
  hurried.rest = 0.1;
  expect_rejected(hurried.record(), "0 legs one way and 0 back counted");
  Drive turning;
  turning.head = [](double t) {return 3.1 + 0.2 * std::sin(t);};  // across the +-pi wrap
  expect_rejected(turning.record(), "the head turned");
  Drive parked;
  parked.legs = 0;
  expect_rejected(parked.record(), "0 legs one way and 0 back counted");
  expect_rejected(Recording(), "0 legs one way and 0 back counted");
}

TEST(ScanTiming, RejectsBadRecordings)
{
  Drive dead;
  dead.twist = false;
  expect_rejected(dead.record(), "/odom twist reads zero while driving");

  Recording ungraded = Drive().record();
  ungraded.good.clear();
  expect_rejected(ungraded, "graded good");

  Recording poor = Drive().record();
  for (size_t i = 0; i < poor.scans.size(); i += 3) {poor.good[poor.scans[i].stamp] = false;}
  expect_rejected(poor, "graded good");

  Recording gap = Drive().record();
  gap.odom.erase(std::remove_if(gap.odom.begin(), gap.odom.end(), [](const Pose & p) {
      return std::fmod((p.stamp - kEpoch) * 1e-9, 1.0) < 0.1;
    }), gap.odom.end());
  expect_rejected(gap, "/odom stopped for");

  Recording sparse = Drive().record();
  sparse.scans.resize(sparse.scans.size() / 10);
  expect_rejected(sparse, "rf2o positions in");

  Recording stepped = Drive().record();
  stepped.add_odom({kEpoch, 0, 0, 0, 0});
  expect_rejected(stepped, "stamps went backwards");

  Recording simulated;  // the same good drive, stamped from zero
  const Recording wall = Drive().record();
  auto from_zero = [](Pose p) {p.stamp -= kEpoch; return p;};
  for (const Pose & p : wall.odom) {simulated.add_odom(from_zero(p));}
  for (const Pose & p : wall.scans) {simulated.add_scan(from_zero(p));}
  for (const auto & [at, good] : wall.good) {simulated.good[at - kEpoch] = good;}
  expect_rejected(simulated, "simulation time");

  Drive noisy;
  noisy.stamp_jitter = 0.04;
  EXPECT_NE(measure(noisy.record()).problem, "");
}

TEST(ScanTiming, RejectsWheelSlipInsideALeg)
{
  Recording recording = Drive().record();
  Drive drive;
  double slip = 0;
  for (Pose & p : recording.odom) {  // 15 cm lost at once in the middle of every leg
    const double t = (p.stamp - kEpoch) * 1e-9 - 2.0;
    if (t > 0) {slip = 0.15 * std::floor(t / drive.length() + 0.6);}
    p.x += std::cos(drive.heading) * slip;
    p.y += std::sin(drive.heading) * slip;
  }
  EXPECT_NE(measure(recording).problem, "");
}

TEST(ScanTiming, RejectsLegsThatDisagreeByMoreThan10Ms)
{
  Drive agreeing;
  agreeing.stamp_jitter = 0;
  agreeing.leg_delay = [](int k) {return k == 2 ? 0.004 : 0.0;};
  EXPECT_EQ(measure(agreeing.record()).problem, "");
  Drive jump = agreeing;
  jump.leg_delay = [](int k) {return k == 2 ? 0.020 : 0.0;};
  expect_rejected(jump.record(), "legs disagree by");
  Drive directional = agreeing;
  directional.leg_delay = [](int k) {return k % 2 ? 0.018 : 0.0;};
  expect_rejected(directional.record(), "legs disagree by");
}

TEST(ScanTiming, NamesMissingTopics)
{
  Recording recording = Drive().record();
  const int64_t from = stamp(2), to = stamp(7);
  EXPECT_TRUE(missing_topics(recording, from, to).empty());
  recording.arrivals.erase("/scan_odom/quality");
  auto & odom = recording.arrivals["/odom"];
  odom.resize(odom.size() / 8);  // stops
  const auto missing = missing_topics(recording, from, to);
  ASSERT_EQ(missing.size(), 2U);
  EXPECT_EQ(missing[0], "/scan_odom/quality (nothing received)");
  EXPECT_NE(missing[1].find("/odom ("), std::string::npos);
}

TEST(ScanTiming, ScoresAFusedPathAgainstTheRobot)
{
  Drive drive;
  const Recording recording = drive.record();
  const auto legs = find_legs(recording);
  ASSERT_EQ(count(legs, true) + count(legs, false), 6);
  for (const double late : {0.0, 0.03}) {
    std::vector<Pose> fused;
    for (double t = 0; t < drive.duration(); t += 1.0 / 30) {
      const double s = drive.truth(t - late);
      fused.push_back({stamp(t), 1 + std::cos(drive.heading) * s,
          2 + std::sin(drive.heading) * s, 0, 0});
    }
    for (const Leg & leg : legs) {
      EXPECT_NEAR(along_track_error(recording, leg, fused), -late * drive.speed, 0.015);
    }
  }
  EXPECT_TRUE(std::isnan(along_track_error(recording, legs[0], {})));
}
