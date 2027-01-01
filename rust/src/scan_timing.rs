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

use std::collections::BTreeMap;
use std::f64::consts::PI;

pub const MIN_DISTANCE: f64 = 2.0; // m
pub const MIN_SPEED: f64 = 2.0; // m/s
pub const MIN_REST: f64 = 0.5; // s
pub const MAX_HEAD_TURN: f64 = 0.035; // rad
pub const SEARCH: f64 = 0.2; // s
pub const MAX_LEG_SIGMA: f64 = 0.005; // s
pub const MAX_SPREAD: f64 = 0.010; // s
pub const MAX_UNCERTAINTY: f64 = 0.005; // s, 95%

const MOVING: f64 = 0.15; // m/s
const MARGIN: f64 = 0.25; // s
const WALK: f64 = 0.002; // m
const WHITE: f64 = 0.005; // m
const LOST_MATCH: f64 = 1.0; // m; a match not graded good says nothing about distance
const MAX_MISFIT: f64 = 4.0; // in nominal standard deviations

/// `stamp` in ns.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub stamp: i64,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
}

/// `stamp` in ns.
#[derive(Clone, Copy, Debug)]
pub struct Head {
    pub stamp: i64,
    pub yaw: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Recording {
    pub odom: Vec<Pose>,
    pub scans: Vec<Pose>,
    /// Scan stamp to whether its match was graded good.
    pub good: BTreeMap<i64, bool>,
    pub head: Vec<Head>,
    /// Receive times by topic, ns.
    pub arrivals: BTreeMap<String, Vec<i64>>,
    pub clock_stepped: bool,
}

impl Recording {
    pub fn add_odom(&mut self, pose: Pose) {
        add(&mut self.odom, pose, &mut self.clock_stepped);
    }

    pub fn add_scan(&mut self, pose: Pose) {
        add(&mut self.scans, pose, &mut self.clock_stepped);
    }
}

fn add(poses: &mut Vec<Pose>, pose: Pose, clock_stepped: &mut bool) {
    if !pose.x.is_finite() || !pose.y.is_finite() {
        return;
    }
    if let Some(last) = poses.last() {
        if pose.stamp <= last.stamp {
            *clock_stepped |= pose.stamp < last.stamp;
            return;
        }
    }
    poses.push(pose);
}

#[derive(Clone, Debug)]
pub struct Leg {
    /// s after the first /odom stamp, like `end`.
    pub start: f64,
    pub end: f64,
    pub ux: f64,
    pub uy: f64,
    /// m
    pub distance: f64,
    /// m/s
    pub peak: f64,
    /// Along the first counted leg.
    pub forward: bool,
    pub pending: bool,
    /// Empty when the leg counts.
    pub problem: String,
    /// s, like `sigma`.
    pub delay: f64,
    pub sigma: f64,
    pub scale: f64,
    /// m/s
    pub drift: f64,
}

impl Leg {
    pub fn counted(&self) -> bool {
        self.problem.is_empty()
    }

    fn along(&self, x: f64, y: f64) -> f64 {
        self.ux * x + self.uy * y
    }
}

#[derive(Clone, Debug, Default)]
pub struct Verdict {
    /// Empty on a pass.
    pub problem: String,
    /// s, as are the rest; `uncertainty` is 95%.
    pub offset: f64,
    pub uncertainty: f64,
    pub forward: f64,
    pub back: f64,
}

struct Path<'a>(&'a [Pose]);

impl Path<'_> {
    fn since_start(&self, stamp: i64) -> f64 {
        (stamp - self.0[0].stamp) as f64 * 1e-9
    }

    fn time(&self, i: usize) -> f64 {
        self.since_start(self.0[i].stamp)
    }

    fn after(&self, t: f64) -> usize {
        self.0.partition_point(|p| self.since_start(p.stamp) <= t)
    }

    fn at(&self, t: f64) -> [f64; 2] {
        let i = self.after(t);
        if i == 0 || i == self.0.len() {
            let p = self.0[i.saturating_sub(1)];
            return [p.x, p.y];
        }
        let (a, b) = (self.0[i - 1], self.0[i]);
        let f = (t - self.time(i - 1)) / (self.time(i) - self.time(i - 1));
        [a.x + f * (b.x - a.x), a.y + f * (b.y - a.y)]
    }

    /// From position: a dead twist must not hide a leg.
    fn speed(&self, t: f64) -> f64 {
        let from = (t - 0.05).max(0.0);
        let to = (t + 0.05).min(self.time(self.0.len() - 1));
        let (a, b) = (self.at(from), self.at(to));
        if to > from {
            (b[0] - a[0]).hypot(b[1] - a[1]) / (to - from)
        } else {
            0.0
        }
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).fold(0.0, |sum, (a, b)| sum + a * b)
}

fn subtract(from: &mut [f64], v: &[f64], factor: f64) {
    for (from, v) in from.iter_mut().zip(v) {
        *from -= factor * v;
    }
}

/// Solves the lower-triangular `factor` for `v`.
fn whiten(factor: &[f64], mut v: Vec<f64>) -> Vec<f64> {
    let n = v.len();
    for i in 0..n {
        for k in 0..i {
            v[i] -= factor[i * n + k] * v[k];
        }
        v[i] /= factor[i * n + i];
    }
    v
}

struct Fit<'a> {
    path: &'a Path<'a>,
    leg: &'a Leg,
    t: Vec<f64>, // s
    factor: Vec<f64>,
    ones: Vec<f64>,
    time: Vec<f64>,
    target: Vec<f64>,
}

struct Solution {
    cost: f64,
    scale: f64,
    drift: f64,
}

impl<'a> Fit<'a> {
    fn new(path: &'a Path, leg: &'a Leg, t: Vec<f64>, s: Vec<f64>, good: &[bool]) -> Self {
        let n = t.len();
        let mut walk = vec![0.0; n];
        for i in 1..n {
            let step = if good[i] { WALK } else { LOST_MATCH };
            walk[i] = walk[i - 1] + step * step;
        }
        let mut factor = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..=i {
                let mut sum = walk[j] + if i == j { WHITE * WHITE } else { 0.0 };
                for k in 0..j {
                    sum -= factor[i * n + k] * factor[j * n + k];
                }
                factor[i * n + j] = if i == j {
                    sum.sqrt()
                } else {
                    sum / factor[j * n + j]
                };
            }
        }
        Self {
            path,
            leg,
            ones: whiten(&factor, vec![1.0; n]),
            time: whiten(&factor, t.clone()),
            target: whiten(&factor, s),
            factor,
            t,
        }
    }

    fn solve(&self, d: f64) -> Solution {
        let x = self.t.iter().map(|t| {
            let p = self.path.at(self.leg.start + t + d);
            self.leg.along(p[0], p[1])
        });
        let mut basis = [
            self.ones.clone(),
            whiten(&self.factor, x.collect()),
            self.time.clone(),
        ];
        let mut rest = self.target.clone();
        let mut r = [[0.0; 3]; 3];
        let mut q = [0.0; 3];
        for a in 0..3 {
            let (done, current) = basis.split_at_mut(a);
            let current = &mut current[0];
            for (b, done) in done.iter().enumerate() {
                r[b][a] = dot(done, current);
                subtract(current, done, r[b][a]);
            }
            r[a][a] = dot(current, current).sqrt();
            for v in current.iter_mut() {
                *v /= r[a][a];
            }
            q[a] = dot(current, &rest);
            subtract(&mut rest, current, q[a]);
        }
        let drift = q[2] / r[2][2];
        Solution {
            cost: dot(&rest, &rest),
            scale: (q[1] - r[1][2] * drift) / r[1][1],
            drift,
        }
    }
}

struct Timing {
    delay: f64,
    sigma: f64,
    scale: f64,
    drift: f64,
}

/// The timing, if any, and why it doesn't count.
fn fit(recording: &Recording, path: &Path, leg: &Leg) -> (Option<Timing>, String) {
    let (mut t, mut s, mut good) = (Vec::new(), Vec::new(), Vec::new());
    for scan in &recording.scans {
        let at = path.since_start(scan.stamp);
        if at < leg.start - MARGIN || at > leg.end + MARGIN {
            continue;
        }
        t.push(at - leg.start);
        s.push(leg.along(scan.x, scan.y));
        good.push(recording.good.get(&scan.stamp) == Some(&true));
    }
    let count = t.len();
    let graded = good.iter().filter(|&&good| good).count();
    let span = leg.end - leg.start + 2.0 * MARGIN;
    if count < 10 || (count as f64) < 5.0 * span {
        return (None, format!("only {count} rf2o positions in {span:.1} s"));
    }
    if (graded as f64) < 0.9 * count as f64 {
        return (
            None,
            format!("only {graded} of {count} rf2o matches graded good"),
        );
    }
    let fit = Fit::new(path, leg, t, s, &good);
    const STEP: f64 = 0.002;
    let (mut best, mut least) = (0.0, f64::INFINITY);
    let steps = (SEARCH / STEP).round() as i32;
    for i in -steps..=steps {
        let value = fit.solve(f64::from(i) * STEP).cost;
        if value < least {
            least = value;
            best = f64::from(i) * STEP;
        }
    }
    if best.abs() > SEARCH - 2.0 * STEP {
        return (None, "no time shift within 0.2 s fits".into());
    }
    // Wide enough to average /odom's 11 ms sampling.
    const WIDTH: f64 = 0.01;
    let before = fit.solve(best - WIDTH).cost;
    let after = fit.solve(best + WIDTH).cost;
    let curvature = (before - 2.0 * least + after) / (WIDTH * WIDTH);
    if curvature.is_nan() || curvature <= 0.0 {
        return (
            None,
            "the speed changes do not fix the timing; start and stop harder".into(),
        );
    }
    let delay = best + (before - after) / (2.0 * WIDTH) / curvature;
    let solution = fit.solve(delay);
    let misfit = solution.cost / (count as f64 - 4.0);
    let timing = Timing {
        delay,
        sigma: (2.0 * misfit.max(1.0) / curvature).sqrt(),
        scale: solution.scale,
        drift: solution.drift,
    };
    let problem = if misfit > MAX_MISFIT * MAX_MISFIT {
        "rf2o and /odom disagree on the path by more than timing, scale or drift explain \
         (wheel slip or a bad match?)"
            .into()
    } else if (timing.scale - 1.0).abs() > 0.2 {
        format!(
            "/odom and rf2o disagree on the distance by {:.0}%",
            100.0 * (timing.scale - 1.0).abs()
        )
    } else if timing.sigma > MAX_LEG_SIGMA {
        "too noisy to time within 5 ms; start and stop harder".into()
    } else {
        String::new()
    };
    (Some(timing), problem)
}

/// IEEE remainder: the nearest multiple of `y` is taken off, exactly.
fn remainder(x: f64, y: f64) -> f64 {
    let r = x % y;
    if r.abs() > y / 2.0 {
        r - y.copysign(r)
    } else {
        r
    }
}

fn check(recording: &Recording, path: &Path, leg: &Leg) -> String {
    if leg.distance < MIN_DISTANCE {
        return format!("only {:.1} m, need {MIN_DISTANCE:.0} m", leg.distance);
    }
    let origin = path.at(leg.start);
    let first = path.after(leg.start - MIN_REST);
    let last = path.after(leg.end + MIN_REST);
    let (mut furthest, mut reversed, mut sideways) = (0f64, 0f64, 0f64);
    let (mut twist, mut cruise) = (0.0, 0.0);
    for i in first..last {
        if i > first && path.time(i) - path.time(i - 1) > 0.05 {
            return format!(
                "/odom stopped for {:.0} ms",
                1e3 * (path.time(i) - path.time(i - 1))
            );
        }
        let p = &recording.odom[i];
        let (dx, dy) = (p.x - origin[0], p.y - origin[1]);
        let forward = leg.along(dx, dy);
        furthest = furthest.max(forward);
        reversed = reversed.max(furthest - forward);
        sideways = sideways.max((leg.ux * dy - leg.uy * dx).abs());
        let speed = path.speed(path.time(i));
        if speed > 0.8 * leg.peak {
            cruise += speed;
            twist += leg.along(p.vx, p.vy);
        }
    }
    if reversed > 0.1 {
        return format!("reversed without a {MIN_REST:.1} s stop");
    }
    if sideways > 0.1 * leg.distance {
        return format!("not straight, {sideways:.2} m sideways");
    }
    if leg.peak < MIN_SPEED {
        return format!("peak speed {:.1} m/s, need {MIN_SPEED:.0}", leg.peak);
    }
    if twist.abs() < 0.05 * cruise {
        return "/odom twist reads zero while driving".into();
    }
    if (twist / cruise - 1.0).abs() > 0.2 {
        return format!(
            "/odom twist is {:.2} times its position's speed",
            twist / cruise
        );
    }
    let (mut low, mut high) = (0f64, 0f64);
    let mut reference = None;
    for head in &recording.head {
        let at = path.since_start(head.stamp);
        if at < leg.start - MARGIN || at > leg.end + MARGIN {
            continue;
        }
        let yaw = remainder(head.yaw - *reference.get_or_insert(head.yaw), 2.0 * PI);
        low = low.min(yaw);
        high = high.max(yaw);
    }
    if high - low > MAX_HEAD_TURN {
        return format!("the head turned {:.0} degrees", (high - low) * 180.0 / PI);
    }
    String::new()
}

fn mean(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |sum, v| sum + v) / values.len() as f64
}

/// Topics arriving too slowly between two receive times, ns.
pub fn missing_topics(recording: &Recording, from: i64, to: i64) -> Vec<String> {
    const NEEDED: [(&str, f64); 5] = [
        ("/scan", 5.0),
        ("/scan_odom", 5.0),
        ("/scan_odom/quality", 5.0),
        ("/odom", 40.0),
        ("/localization/odom", 10.0),
    ]; // Hz
    let mut out = Vec::new();
    for (topic, rate) in NEEDED {
        let received = recording.arrivals.get(topic).map_or(0, |times| {
            times
                .partition_point(|&t| t <= to)
                .saturating_sub(times.partition_point(|&t| t < from))
        });
        let measured = received as f64 / ((to - from) as f64 * 1e-9);
        if measured < rate {
            out.push(if received > 0 {
                format!("{topic} ({measured:.1} Hz, need {rate:.0})")
            } else {
                format!("{topic} (nothing received)")
            });
        }
    }
    out
}

pub fn find_legs(recording: &Recording) -> Vec<Leg> {
    let mut legs: Vec<Leg> = Vec::new();
    if recording.odom.len() < 2 {
        return legs;
    }
    let path = Path(&recording.odom);
    let mut rests: Vec<(f64, f64)> = Vec::new();
    let mut still_since = None;
    for i in 0..recording.odom.len() {
        let t = path.time(i);
        if path.speed(t) > MOVING {
            still_since = None;
            continue;
        }
        let since = *still_since.get_or_insert(t);
        if t - since < MIN_REST {
            continue;
        }
        match rests.last_mut() {
            Some(rest) if rest.0 == since => rest.1 = t,
            _ => rests.push((since, t)),
        }
    }
    let last_scan = recording
        .scans
        .last()
        .map_or(-1.0, |scan| path.since_start(scan.stamp));
    let mut reference: Option<(f64, f64)> = None;
    for pair in rests.windows(2) {
        let (start, end) = (pair[0].1, pair[1].0);
        let (a, b) = (path.at(start), path.at(end));
        let (mut furthest, mut peak) = (0f64, 0f64);
        for k in path.after(start)..path.after(end) {
            let p = &recording.odom[k];
            furthest = furthest.max((p.x - a[0]).hypot(p.y - a[1]));
            peak = peak.max(path.speed(path.time(k)));
        }
        if furthest < 0.3 {
            continue;
        }
        let distance = (b[0] - a[0]).hypot(b[1] - a[1]);
        let mut leg = Leg {
            start,
            end,
            ux: (b[0] - a[0]) / distance.max(1e-9),
            uy: (b[1] - a[1]) / distance.max(1e-9),
            distance,
            peak,
            forward: true,
            pending: last_scan < end + MARGIN,
            problem: String::new(),
            delay: 0.0,
            sigma: 0.0,
            scale: 1.0,
            drift: 0.0,
        };
        leg.problem = check(recording, &path, &leg);
        if let (true, Some((ux, uy))) = (leg.counted(), reference) {
            let cosine = leg.ux * ux + leg.uy * uy;
            leg.forward = cosine > 0.0;
            if cosine.abs() < 0.8 {
                leg.problem = "not along the first counted leg".into();
            }
        }
        if leg.counted() {
            let (timing, problem) = fit(recording, &path, &leg);
            if let Some(timing) = timing {
                leg.delay = timing.delay;
                leg.sigma = timing.sigma;
                leg.scale = timing.scale;
                leg.drift = timing.drift;
            }
            leg.problem = problem;
        }
        if leg.counted() && reference.is_none() {
            reference = Some((leg.ux, leg.uy));
        }
        legs.push(leg);
    }
    legs
}

pub fn count(legs: &[Leg], forward: bool) -> usize {
    legs.iter()
        .filter(|leg| leg.counted() && leg.forward == forward)
        .count()
}

pub fn judge(recording: &Recording, legs: &[Leg], per_direction: usize) -> Verdict {
    const FIRST_WALL_STAMP: i64 = 1_000_000_000_000_000_000;
    let failed = |problem: String| Verdict {
        problem,
        ..Verdict::default()
    };
    for poses in [&recording.odom, &recording.scans] {
        if poses.first().is_some_and(|p| p.stamp < FIRST_WALL_STAMP) {
            return failed(
                "the stamps are simulation time, which says nothing about the lidar".into(),
            );
        }
    }
    if recording.clock_stepped {
        return failed("stamps went backwards: the clock stepped or a node restarted".into());
    }
    let (forward, back) = (count(legs, true), count(legs, false));
    if forward < per_direction || back < per_direction {
        let mut problem =
            format!("{forward} legs one way and {back} back counted, need {per_direction} each");
        let mut problems: BTreeMap<&str, usize> = BTreeMap::new();
        for leg in legs.iter().filter(|leg| !leg.counted()) {
            *problems.entry(&leg.problem).or_default() += 1;
        }
        for (reason, times) in problems {
            problem += &format!("; {times} rejected: {reason}");
        }
        return failed(problem);
    }
    let counted = || legs.iter().filter(|leg| leg.counted());
    let all: Vec<f64> = counted().map(|leg| leg.delay).collect();
    let way = |forward| -> Vec<f64> {
        counted()
            .filter(|leg| leg.forward == forward)
            .map(|leg| leg.delay)
            .collect()
    };
    let formal = counted().fold(0.0, |sum, leg| sum + leg.sigma * leg.sigma);
    let least = all.iter().copied().fold(f64::INFINITY, f64::min);
    let most = all.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if most - least > MAX_SPREAD {
        return failed(format!(
            "legs disagree by {:.0} ms, more than {:.0} ms",
            1e3 * (most - least),
            1e3 * MAX_SPREAD
        ));
    }
    let n = all.len() as f64;
    let centre = mean(&all);
    let squares = all
        .iter()
        .fold(0.0, |sum, d| sum + (d - centre) * (d - centre));
    // Student's t, 95%, by degrees of freedom.
    const T: [f64; 10] = [12.71, 4.30, 3.18, 2.78, 2.57, 2.45, 2.36, 2.31, 2.26, 2.23];
    let freedom = all.len().saturating_sub(1).max(1);
    let t = T[freedom.min(T.len()) - 1];
    let scatter = t * (squares / (n - 1.0).max(1.0) / n).sqrt();
    let (forward, back) = (mean(&way(true)), mean(&way(false)));
    let uncertainty = scatter
        .max(1.96 * formal.sqrt() / n)
        .max((forward - back).abs() / 2.0);
    let problem = if uncertainty > MAX_UNCERTAINTY {
        format!(
            "the result is only good to {:.0} ms, need {:.0}; drive more legs",
            1e3 * uncertainty,
            1e3 * MAX_UNCERTAINTY
        )
    } else {
        String::new()
    };
    Verdict {
        problem,
        offset: (forward + back) / 2.0,
        uncertainty,
        forward,
        back,
    }
}

/// m; NaN when `fused` doesn't cover the leg.
pub fn along_track_error(recording: &Recording, leg: &Leg, fused: &[Pose]) -> f64 {
    if recording.odom.is_empty() {
        return f64::NAN;
    }
    let path = Path(&recording.odom);
    let (mut before, mut after, mut cruise) = (Vec::new(), Vec::new(), Vec::new());
    for pose in fused {
        let t = path.since_start(pose.stamp);
        if t < leg.start - MARGIN || t > leg.end + MIN_REST {
            continue;
        }
        let wheel = path.at(t);
        let difference = leg.along(pose.x, pose.y)
            - leg.scale * leg.along(wheel[0], wheel[1])
            - leg.drift * (t - leg.start);
        if t < leg.start {
            before.push(difference);
        } else if t > leg.end + MARGIN {
            after.push(difference);
        } else if path.speed(t) > 0.8 * leg.peak {
            cruise.push((t, difference));
        }
    }
    if before.is_empty() || after.is_empty() || cruise.is_empty() {
        return f64::NAN;
    }
    let (before, after) = (mean(&before), mean(&after));
    let sum = cruise.iter().fold(0.0, |sum, (t, difference)| {
        let f = (t - leg.start) / (leg.end - leg.start);
        sum + (difference - before - f * (after - before))
    });
    sum / cruise.len() as f64
}

#[cfg(test)]
mod tests;
