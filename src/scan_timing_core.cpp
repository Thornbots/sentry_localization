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
#include "sentry_localization/scan_timing_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <utility>

namespace sentry_localization::scan_timing
{
namespace
{
constexpr double kMoving = 0.15;       // m/s
constexpr double kMargin = 0.25;       // s of rest fitted on each side of a leg
// Nominal scan-path noise: matches add up as a random walk, stamp jitter and range noise do not.
constexpr double kWalk = 0.002, kWhite = 0.005;  // m
constexpr double kLostMatch = 1.0;     // m; a match not graded good says nothing about distance
constexpr double kMaxMisfit = 4.0;     // residuals over nominal noise

std::string text(const char * format, double a, double b = 0)
{
  char out[200];
  std::snprintf(out, sizeof(out), format, a, b);
  return out;
}

// /odom, projected on demand, with linear interpolation.
class Path
{
public:
  explicit Path(const std::vector<Pose> & poses)
  : poses_(poses) {}

  double time(size_t i) const {return (poses_[i].stamp - poses_.front().stamp) * 1e-9;}

  std::array<double, 2> at(double t) const
  {
    const size_t i = after(t);
    if (i == 0) {return {poses_.front().x, poses_.front().y};}
    if (i == poses_.size()) {return {poses_.back().x, poses_.back().y};}
    const Pose & a = poses_[i - 1], & b = poses_[i];
    const double f = (t - time(i - 1)) / (time(i) - time(i - 1));
    return {a.x + f * (b.x - a.x), a.y + f * (b.y - a.y)};
  }

  // Speed from position, so a dead twist cannot hide a leg.
  double speed(double t) const
  {
    const double from = std::max(t - 0.05, 0.0), to = std::min(t + 0.05, time(poses_.size() - 1));
    const auto a = at(from), b = at(to);
    return to > from ? std::hypot(b[0] - a[0], b[1] - a[1]) / (to - from) : 0.0;
  }

  size_t after(double t) const  // first index later than t
  {
    return std::upper_bound(poses_.begin(), poses_.end(), t, [this](double value, const Pose & p) {
               return value < (p.stamp - poses_.front().stamp) * 1e-9;
             }) - poses_.begin();
  }

private:
  const std::vector<Pose> & poses_;
};

double along(const Leg & leg, double x, double y) {return leg.ux * x + leg.uy * y;}

// Generalized least squares of the scan path s on [1, wheel path shifted by d, time], at one d.
class Fit
{
public:
  Fit(const Path & path, const Leg & leg, std::vector<double> t, const std::vector<double> & s,
    const std::vector<bool> & good)
  : path_(path), leg_(leg), t_(std::move(t)), n_(t_.size()), factor_(n_ * n_)
  {
    // Covariance: the walk's variance up to the earlier sample, plus white noise.
    std::vector<double> walk(n_, 0.0);
    for (size_t i = 1; i < n_; ++i) {
      const double step = good[i] ? kWalk : kLostMatch;
      walk[i] = walk[i - 1] + step * step;
    }
    for (size_t i = 0; i < n_; ++i) {  // Cholesky
      for (size_t j = 0; j <= i; ++j) {
        double sum = walk[j] + (i == j ? kWhite * kWhite : 0.0);
        for (size_t k = 0; k < j; ++k) {sum -= factor_[i * n_ + k] * factor_[j * n_ + k];}
        factor_[i * n_ + j] = i == j ? std::sqrt(sum) : sum / factor_[j * n_ + j];
      }
    }
    ones_ = whiten(std::vector<double>(n_, 1.0));
    time_ = whiten(t_);
    target_ = whiten(s);
  }

  // Weighted squared residual; sets scale and drift.
  double operator()(double d)
  {
    std::vector<double> x(n_);
    for (size_t i = 0; i < n_; ++i) {
      const auto p = path_.at(leg_.start + t_[i] + d);
      x[i] = along(leg_, p[0], p[1]);
    }
    std::array<std::vector<double>, 3> basis{ones_, whiten(x), time_};
    std::vector<double> rest = target_;
    double r[3][3] = {}, q[3] = {};
    for (int a = 0; a < 3; ++a) {  // modified Gram-Schmidt
      for (int b = 0; b < a; ++b) {
        r[b][a] = dot(basis[b], basis[a]);
        subtract(basis[a], basis[b], r[b][a]);
      }
      r[a][a] = std::sqrt(dot(basis[a], basis[a]));
      for (auto & v : basis[a]) {v /= r[a][a];}
      q[a] = dot(basis[a], rest);
      subtract(rest, basis[a], q[a]);
    }
    drift = q[2] / r[2][2];
    scale = (q[1] - r[1][2] * drift) / r[1][1];
    return dot(rest, rest);
  }

  double scale = 1, drift = 0;

private:
  static double dot(const std::vector<double> & a, const std::vector<double> & b)
  {
    double sum = 0;
    for (size_t i = 0; i < a.size(); ++i) {sum += a[i] * b[i];}
    return sum;
  }
  static void subtract(std::vector<double> & from, const std::vector<double> & v, double factor)
  {
    for (size_t i = 0; i < v.size(); ++i) {from[i] -= factor * v[i];}
  }
  std::vector<double> whiten(std::vector<double> v) const
  {
    for (size_t i = 0; i < n_; ++i) {
      for (size_t k = 0; k < i; ++k) {v[i] -= factor_[i * n_ + k] * v[k];}
      v[i] /= factor_[i * n_ + i];
    }
    return v;
  }

  const Path & path_;
  const Leg & leg_;
  std::vector<double> t_;  // s after the leg's start
  size_t n_;
  std::vector<double> factor_, ones_, time_, target_;
};

// Fits the leg's delay, or returns why it cannot.
std::string fit(const Recording & recording, const Path & path, Leg & leg)
{
  std::vector<double> t, s;
  std::vector<bool> good;
  size_t graded = 0;
  for (const Pose & scan : recording.scans) {
    const double at = (scan.stamp - recording.odom.front().stamp) * 1e-9;
    if (at < leg.start - kMargin || at > leg.end + kMargin) {continue;}
    const auto grade = recording.good.find(scan.stamp);
    t.push_back(at - leg.start);
    s.push_back(along(leg, scan.x, scan.y));
    good.push_back(grade != recording.good.end() && grade->second);
    graded += good.back();
  }
  const double span = leg.end - leg.start + 2 * kMargin;
  if (t.size() < 10 || t.size() < 5 * span) {
    return text("only %.0f rf2o positions in %.1f s", t.size(), span);
  }
  if (graded < 0.9 * t.size()) {
    return text("only %.0f of %.0f rf2o matches graded good", graded, t.size());
  }
  Fit cost(path, leg, t, s, good);
  constexpr double kStep = 0.002;
  double best = 0, least = std::numeric_limits<double>::infinity();
  for (int i = -std::lround(kSearch / kStep); i <= std::lround(kSearch / kStep); ++i) {
    const double value = cost(i * kStep);
    if (value < least) {least = value; best = i * kStep;}
  }
  if (std::abs(best) > kSearch - 2 * kStep) {return "no time shift within 0.2 s fits";}
  // Parabola through points wide enough to average /odom's 11 ms sampling.
  constexpr double kWidth = 0.01;
  const double before = cost(best - kWidth), after = cost(best + kWidth);
  const double curvature = (before - 2 * least + after) / (kWidth * kWidth);
  if (!(curvature > 0)) {return "the speed changes do not fix the timing; start and stop harder";}
  leg.delay = best + (before - after) / (2 * kWidth) / curvature;
  const double misfit = cost(leg.delay) / (t.size() - 4.0);
  leg.scale = cost.scale;
  leg.drift = cost.drift;
  leg.sigma = std::sqrt(2 * std::max(misfit, 1.0) / curvature);
  if (misfit > kMaxMisfit * kMaxMisfit) {
    return "rf2o and /odom disagree on the path by more than timing, scale or drift explain "
           "(wheel slip or a bad match?)";
  }
  if (std::abs(leg.scale - 1) > 0.2) {
    return text("/odom and rf2o disagree on the distance by %.0f%%", 100 * std::abs(leg.scale - 1));
  }
  if (leg.sigma > kMaxLegSigma) {
    return "too noisy to time within 5 ms; start and stop harder";
  }
  return "";
}

// Everything about a leg that does not need the fit.
std::string check(const Recording & recording, const Path & path, Leg & leg)
{
  if (leg.distance < kMinDistance) {
    return text("only %.1f m, need %.0f m", leg.distance, kMinDistance);
  }
  const auto origin = path.at(leg.start);
  const size_t first = path.after(leg.start - kMinRest), last = path.after(leg.end + kMinRest);
  double furthest = 0, reversed = 0, sideways = 0, twist = 0, cruise = 0;
  for (size_t i = first; i < last; ++i) {
    if (i > first && path.time(i) - path.time(i - 1) > 0.05) {
      return text("/odom stopped for %.0f ms", 1e3 * (path.time(i) - path.time(i - 1)));
    }
    const Pose & p = recording.odom[i];
    const double dx = p.x - origin[0], dy = p.y - origin[1], forward = along(leg, dx, dy);
    furthest = std::max(furthest, forward);
    reversed = std::max(reversed, furthest - forward);
    sideways = std::max(sideways, std::abs(leg.ux * dy - leg.uy * dx));
    const double speed = path.speed(path.time(i));
    if (speed > 0.8 * leg.peak) {
      cruise += speed;
      twist += along(leg, p.vx, p.vy);
    }
  }
  if (reversed > 0.1) {return text("reversed without a %.1f s stop", kMinRest);}
  if (sideways > 0.1 * leg.distance) {return text("not straight, %.2f m sideways", sideways);}
  if (leg.peak < kMinSpeed) {
    return text("peak speed %.1f m/s, need %.0f", leg.peak, kMinSpeed);
  }
  if (std::abs(twist) < 0.05 * cruise) {return "/odom twist reads zero while driving";}
  if (std::abs(twist / cruise - 1) > 0.2) {
    return text("/odom twist is %.2f times its position's speed", twist / cruise);
  }
  double low = 0, high = 0, reference = 0;
  bool any = false;
  for (const Head & head : recording.head) {
    const double at = (head.stamp - recording.odom.front().stamp) * 1e-9;
    if (at < leg.start - kMargin || at > leg.end + kMargin) {continue;}
    if (!any) {reference = head.yaw;}
    any = true;
    const double yaw = std::remainder(head.yaw - reference, 2 * M_PI);
    low = std::min(low, yaw);
    high = std::max(high, yaw);
  }
  if (high - low > kMaxHeadTurn) {
    return text("the head turned %.0f degrees", (high - low) * 180 / M_PI);
  }
  return "";
}

void add(std::vector<Pose> & poses, const Pose & pose, bool & clock_stepped)
{
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {return;}
  if (!poses.empty() && pose.stamp <= poses.back().stamp) {
    clock_stepped |= pose.stamp < poses.back().stamp;
    return;
  }
  poses.push_back(pose);
}

double mean(const std::vector<double> & values)
{
  double sum = 0;
  for (const double v : values) {sum += v;}
  return sum / values.size();
}
}  // namespace

void Recording::add_odom(const Pose & pose) {add(odom, pose, clock_stepped);}
void Recording::add_scan(const Pose & pose) {add(scans, pose, clock_stepped);}

std::vector<std::string> missing_topics(const Recording & recording, int64_t from, int64_t to)
{
  std::vector<std::string> out;
  const std::pair<const char *, double> needed[] = {  // lowest usable rate, Hz
    {"/scan", 5}, {"/scan_odom", 5}, {"/scan_odom/quality", 5}, {"/odom", 40},
    {"/localization/odom", 10}};
  for (const auto & [topic, rate] : needed) {
    const auto found = recording.arrivals.find(topic);
    size_t received = 0;
    if (found != recording.arrivals.end()) {
      const auto & times = found->second;
      received = std::upper_bound(times.begin(), times.end(), to) -
        std::lower_bound(times.begin(), times.end(), from);
    }
    const double measured = received / ((to - from) * 1e-9);
    if (measured < rate) {
      out.push_back(std::string(topic) + (received ?
        text(" (%.1f Hz, need %.0f)", measured, rate) : " (nothing received)"));
    }
  }
  return out;
}

std::vector<Leg> find_legs(const Recording & recording)
{
  std::vector<Leg> legs;
  if (recording.odom.size() < 2) {return legs;}
  const Path path(recording.odom);
  struct Rest {double from, to;};
  std::vector<Rest> rests;
  double still_since = -1;
  for (size_t i = 0; i < recording.odom.size(); ++i) {
    const double t = path.time(i);
    if (path.speed(t) > kMoving) {
      still_since = -1;
      continue;
    }
    if (still_since < 0) {still_since = t;}
    if (t - still_since < kMinRest) {continue;}
    if (rests.empty() || rests.back().from != still_since) {rests.push_back({still_since, t});}
    rests.back().to = t;
  }
  const double last_scan = recording.scans.empty() ? -1 :
    (recording.scans.back().stamp - recording.odom.front().stamp) * 1e-9;
  const Leg * reference = nullptr;
  legs.reserve(rests.size());
  for (size_t i = 1; i < rests.size(); ++i) {
    Leg leg{};
    leg.start = rests[i - 1].to;
    leg.end = rests[i].from;
    const auto a = path.at(leg.start), b = path.at(leg.end);
    double furthest = 0;
    for (size_t k = path.after(leg.start); k < path.after(leg.end); ++k) {
      const Pose & p = recording.odom[k];
      furthest = std::max(furthest, std::hypot(p.x - a[0], p.y - a[1]));
      leg.peak = std::max(leg.peak, path.speed(path.time(k)));
    }
    if (furthest < 0.3) {continue;}  // a nudge, not an attempt
    leg.distance = std::hypot(b[0] - a[0], b[1] - a[1]);
    leg.ux = (b[0] - a[0]) / std::max(leg.distance, 1e-9);
    leg.uy = (b[1] - a[1]) / std::max(leg.distance, 1e-9);
    leg.pending = last_scan < leg.end + kMargin;
    leg.problem = check(recording, path, leg);
    if (leg.problem.empty() && reference) {
      const double cosine = leg.ux * reference->ux + leg.uy * reference->uy;
      leg.forward = cosine > 0;
      if (std::abs(cosine) < 0.8) {leg.problem = "not along the first counted leg";}
    }
    if (leg.problem.empty()) {leg.problem = fit(recording, path, leg);}
    legs.push_back(leg);
    if (leg.problem.empty() && !reference) {reference = &legs.back();}
  }
  return legs;
}

int count(const std::vector<Leg> & legs, bool forward)
{
  return std::count_if(legs.begin(), legs.end(), [forward](const Leg & leg) {
             return leg.problem.empty() && leg.forward == forward;
           });
}

Verdict judge(const Recording & recording, const std::vector<Leg> & legs, int per_direction)
{
  Verdict out;
  // Simulated clocks start at zero; no wall clock reads before 2001.
  constexpr int64_t kFirstWallStamp = 1'000'000'000'000'000'000;
  for (const auto * poses : {&recording.odom, &recording.scans}) {
    if (!poses->empty() && poses->front().stamp < kFirstWallStamp) {
      out.problem = "the stamps are simulation time, which says nothing about the lidar";
      return out;
    }
  }
  if (recording.clock_stepped) {
    out.problem = "stamps went backwards: the clock stepped or a node restarted";
    return out;
  }
  if (count(legs, true) < per_direction || count(legs, false) < per_direction) {
    out.problem = text("%.0f legs one way and %.0f back counted", count(legs, true),
        count(legs, false)) + text(", need %.0f each", per_direction);
    std::map<std::string, int> problems;
    for (const Leg & leg : legs) {
      if (!leg.problem.empty()) {++problems[leg.problem];}
    }
    for (const auto & [problem, times] : problems) {
      out.problem += "; " + std::to_string(times) + " rejected: " + problem;
    }
    return out;
  }
  std::vector<double> ways[2], all;
  double formal = 0;
  for (const Leg & leg : legs) {
    if (!leg.problem.empty()) {continue;}
    ways[leg.forward].push_back(leg.delay);
    all.push_back(leg.delay);
    formal += leg.sigma * leg.sigma;
  }
  const auto [least, most] = std::minmax_element(all.begin(), all.end());
  if (*most - *least > kMaxSpread) {
    out.problem = text("legs disagree by %.0f ms, more than %.0f ms", 1e3 * (*most - *least),
        1e3 * kMaxSpread);
    return out;
  }
  const double n = all.size(), centre = mean(all);
  double squares = 0;
  for (const double delay : all) {squares += (delay - centre) * (delay - centre);}
  // Student's t at 95%, from 1 degree of freedom; large enough counts use the last.
  constexpr double kT[] = {12.71, 4.30, 3.18, 2.78, 2.57, 2.45, 2.36, 2.31, 2.26, 2.23};
  const size_t freedom = std::max<size_t>(all.size() - 1, 1);
  const double t = kT[std::min(freedom, std::size(kT)) - 1];
  const double scatter = t * std::sqrt(squares / std::max(n - 1, 1.0) / n);
  out.forward = mean(ways[1]);
  out.back = mean(ways[0]);
  out.offset = (out.forward + out.back) / 2;
  // A difference between directions is not scatter; carry half of it as well.
  out.uncertainty = std::max({scatter, 1.96 * std::sqrt(formal) / n,
        std::abs(out.forward - out.back) / 2});
  if (out.uncertainty > kMaxUncertainty) {
    out.problem = text("the result is only good to %.0f ms, need %.0f; drive more legs",
        1e3 * out.uncertainty, 1e3 * kMaxUncertainty);
  }
  return out;
}

double along_track_error(
  const Recording & recording, const Leg & leg, const std::vector<Pose> & fused)
{
  const Path path(recording.odom);
  std::vector<double> before, after;
  std::vector<std::array<double, 2>> cruise;  // time, difference
  for (const Pose & pose : fused) {
    const double t = (pose.stamp - recording.odom.front().stamp) * 1e-9;
    if (t < leg.start - kMargin || t > leg.end + kMinRest) {continue;}
    const auto wheel = path.at(t);
    const double difference = along(leg, pose.x, pose.y) -
      leg.scale * along(leg, wheel[0], wheel[1]) - leg.drift * (t - leg.start);
    if (t < leg.start) {
      before.push_back(difference);
    } else if (t > leg.end + kMargin) {  // the filter has settled again
      after.push_back(difference);
    } else if (path.speed(t) > 0.8 * leg.peak) {
      cruise.push_back({t, difference});
    }
  }
  if (before.empty() || after.empty() || cruise.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double sum = 0;
  for (const auto & [t, difference] : cruise) {
    const double f = (t - leg.start) / (leg.end - leg.start);
    sum += difference - mean(before) - f * (mean(after) - mean(before));
  }
  return sum / cruise.size();
}
}  // namespace sentry_localization::scan_timing
