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

use super::*;

const EPOCH: i64 = 1_790_000_000_000_000_000;

fn stamp(t: f64) -> i64 {
    EPOCH + (t * 1e9).round() as i64
}

fn seconds(stamp: i64) -> f64 {
    (stamp - EPOCH) as f64 * 1e-9
}

/// `std::mt19937` and libstdc++'s `std::normal_distribution`, so the drives match the C++ tests'.
struct Random {
    state: [u32; 624],
    index: usize,
    saved: Option<f64>,
}

impl Random {
    fn new(seed: u32) -> Self {
        let mut state = [seed; 624];
        for i in 1..624 {
            let last = state[i - 1];
            state[i] = 1_812_433_253u32
                .wrapping_mul(last ^ (last >> 30))
                .wrapping_add(i as u32);
        }
        Self {
            state,
            index: 624,
            saved: None,
        }
    }

    fn next(&mut self) -> u32 {
        if self.index == 624 {
            for i in 0..624 {
                let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % 624] & 0x7fff_ffff);
                let odd = if y & 1 == 1 { 0x9908_b0df } else { 0 };
                self.state[i] = self.state[(i + 397) % 624] ^ (y >> 1) ^ odd;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    fn uniform(&mut self) -> f64 {
        let low = f64::from(self.next());
        let high = f64::from(self.next());
        (low + high * 4_294_967_296.0) / 18_446_744_073_709_551_616.0
    }

    fn normal(&mut self) -> f64 {
        if let Some(saved) = self.saved.take() {
            return saved;
        }
        loop {
            let x = 2.0 * self.uniform() - 1.0;
            let y = 2.0 * self.uniform() - 1.0;
            let r2 = x * x + y * y;
            if r2 <= 1.0 && r2 != 0.0 {
                let scale = (-2.0 * r2.ln() / r2).sqrt();
                self.saved = Some(x * scale);
                return y * scale;
            }
        }
    }
}

#[test]
fn random_numbers_match_the_cpp_library() {
    let mut random = Random::new(5489);
    for _ in 1..10_000 {
        random.next();
    }
    assert_eq!(random.next(), 4_123_659_995);
}

struct Drive {
    delay: f64,       // s
    wheel_scale: f64, // factor
    wheel_drift: f64, // m/s
    speed: f64,
    distance: f64,
    acceleration: f64,
    rest: f64,
    heading: f64,      // rad
    stamp_jitter: f64, // s
    legs: i32,
    one_way: bool,
    twist: bool,
    seed: u32,
    leg_delay: fn(i32) -> f64, // s by leg
    head: fn(f64) -> f64,      // rad at a time
}

impl Default for Drive {
    fn default() -> Self {
        Self {
            delay: 0.022,
            wheel_scale: 1.05,
            wheel_drift: 0.02,
            speed: 2.5,
            distance: 3.0,
            acceleration: 4.0,
            rest: 1.2,
            heading: 0.4,
            stamp_jitter: 0.003,
            legs: 6,
            one_way: false,
            twist: true,
            seed: 1,
            leg_delay: |_| 0.0,
            head: |_| 0.3,
        }
    }
}

impl Drive {
    fn length(&self) -> f64 {
        self.distance / self.speed + self.speed / self.acceleration + self.rest
    }

    fn duration(&self) -> f64 {
        2.0 + f64::from(self.legs) * self.length() + 1.0
    }

    fn leg(&self, t: f64) -> i32 {
        ((t - 2.0) / self.length()).floor() as i32
    }

    fn truth(&self, t: f64) -> f64 {
        let k = self.leg(t);
        let start = |n: i32| f64::from(if self.one_way { n } else { n % 2 }) * self.distance;
        if t < 2.0 {
            return 0.0;
        }
        if k >= self.legs {
            return start(self.legs);
        }
        let ramp = self.speed / self.acceleration;
        let cruise = self.distance / self.speed - ramp;
        let u = t - 2.0 - f64::from(k) * self.length();
        let s = if u < ramp {
            self.acceleration * u * u / 2.0
        } else if u < ramp + cruise {
            self.speed * (u - ramp / 2.0)
        } else if u < 2.0 * ramp + cruise {
            let left = 2.0 * ramp + cruise - u;
            self.distance - self.acceleration * left * left / 2.0
        } else {
            self.distance
        };
        start(k) + (start(k + 1) - start(k)) / self.distance * s
    }

    fn record(&self) -> Recording {
        let mut random = Random::new(self.seed);
        let mut out = Recording::default();
        let (cx, cy) = (self.heading.cos(), self.heading.sin());
        let mut t = 0.0;
        while t < self.duration() {
            let wheel = self.wheel_scale * self.truth(t) + self.wheel_drift * t;
            let v = if self.twist {
                self.wheel_scale * (self.truth(t + 0.001) - self.truth(t - 0.001)) / 0.002
                    + self.wheel_drift
            } else {
                0.0
            };
            out.add_odom(Pose {
                stamp: stamp(t),
                x: 5.0 + cx * wheel,
                y: -3.0 + cy * wheel,
                vx: cx * v,
                vy: cy * v,
            });
            out.head.push(Head {
                stamp: stamp(t),
                yaw: (self.head)(t),
            });
            arrive(&mut out, &["/odom", "/localization/odom"], stamp(t));
            t += 1.0 / 90.0;
        }
        let mut walk = 0.0;
        let mut t = 0.0;
        while t < self.duration() {
            walk += 0.0015 * random.normal();
            let at = t + self.stamp_jitter * random.normal();
            let s = self.truth(t + self.delay + (self.leg_delay)(self.leg(t)))
                + walk
                + 0.002 * random.normal();
            let stamped = stamp(at);
            out.add_scan(Pose {
                stamp: stamped,
                x: 5.0 + cx * s,
                y: -3.0 + cy * s,
                ..Pose::default()
            });
            out.good.insert(stamped, true);
            arrive(
                &mut out,
                &["/scan", "/scan_odom", "/scan_odom/quality"],
                stamp(t + 0.09),
            );
            t += 0.088;
        }
        out
    }
}

fn arrive(recording: &mut Recording, topics: &[&str], at: i64) {
    for &topic in topics {
        recording.arrivals.entry(topic.into()).or_default().push(at);
    }
}

fn measure(recording: &Recording) -> Verdict {
    judge(recording, &find_legs(recording), 3)
}

#[track_caller]
fn expect_rejected(recording: &Recording, reason: &str) {
    let problem = measure(recording).problem;
    assert!(problem.contains(reason), "got: {problem}");
}

#[track_caller]
fn assert_near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b} +- {tolerance}");
}

fn known_delay_is_recovered_despite_wheel_scale_error_and_drift(delay: f64) {
    for wheel_scale in [0.93, 1.0, 1.07] {
        for wheel_drift in [-0.03, 0.0, 0.03] {
            for seed in 1..=10 {
                let drive = Drive {
                    delay,
                    wheel_scale,
                    wheel_drift,
                    seed,
                    ..Drive::default()
                };
                let verdict = measure(&drive.record());
                assert_eq!(verdict.problem, "", "{wheel_scale} {wheel_drift} {seed}");
                assert_near(verdict.offset, delay, 0.005);
                assert_near(verdict.forward, delay, 0.005);
                assert_near(verdict.back, delay, 0.005);
                assert!(verdict.uncertainty <= 0.005);
            }
        }
    }
}

#[test]
fn recovers_minus_22_ms() {
    known_delay_is_recovered_despite_wheel_scale_error_and_drift(-0.022);
}

#[test]
fn recovers_0_ms() {
    known_delay_is_recovered_despite_wheel_scale_error_and_drift(0.0);
}

#[test]
fn recovers_22_ms() {
    known_delay_is_recovered_despite_wheel_scale_error_and_drift(0.022);
}

#[test]
fn recovers_44_ms() {
    known_delay_is_recovered_despite_wheel_scale_error_and_drift(0.044);
}

#[test]
fn uncertainty_covers_the_error() {
    const RUNS: u32 = 200;
    let mut covered = 0;
    for seed in 1..=RUNS {
        let drive = Drive {
            seed,
            ..Drive::default()
        };
        let verdict = measure(&drive.record());
        assert_eq!(verdict.problem, "", "{seed}");
        covered += u32::from((verdict.offset - drive.delay).abs() <= verdict.uncertainty);
    }
    assert!(f64::from(covered) >= 0.93 * f64::from(RUNS), "{covered}");
}

#[test]
fn failed_matches_do_not_bias_the_result() {
    let drive = Drive {
        delay: 0.044,
        ..Drive::default()
    };
    let mut recording = drive.record();
    let mut shift = 0.0;
    for (i, scan) in recording.scans.iter_mut().enumerate().skip(1) {
        scan.x += shift;
        if drive.leg(seconds(scan.stamp)) < 0 || i % 15 != 0 {
            continue;
        }
        recording.good.insert(scan.stamp, false);
        scan.x += 0.04;
        shift += 0.04;
    }
    let verdict = measure(&recording);
    assert_eq!(verdict.problem, "");
    assert_near(verdict.offset, drive.delay, 0.005);
}

#[test]
fn rejects_legs_that_cannot_be_timed() {
    let reject = |drive: Drive, reason| expect_rejected(&drive.record(), reason);
    let drive = Drive::default;
    reject(
        Drive {
            speed: 1.5,
            ..drive()
        },
        "peak speed 1.6 m/s, need 2",
    );
    reject(
        Drive {
            distance: 1.6,
            speed: 2.2,
            ..drive()
        },
        "only 1.7 m, need 2 m",
    );
    reject(
        Drive {
            one_way: true,
            ..drive()
        },
        "6 legs one way and 0 back counted, need 3 each",
    );
    reject(
        Drive { legs: 4, ..drive() },
        "2 legs one way and 2 back counted, need 3 each",
    );
    reject(
        Drive {
            rest: 0.1,
            ..drive()
        },
        "0 legs one way and 0 back counted",
    );
    reject(
        Drive {
            head: |t| 3.1 + 0.2 * t.sin(),
            ..drive()
        },
        "the head turned",
    );
    reject(
        Drive { legs: 0, ..drive() },
        "0 legs one way and 0 back counted",
    );
    expect_rejected(&Recording::default(), "0 legs one way and 0 back counted");
}

#[test]
fn rejects_bad_recordings() {
    let dead = Drive {
        twist: false,
        ..Drive::default()
    };
    expect_rejected(&dead.record(), "/odom twist reads zero while driving");
    let good = Drive::default().record();

    let mut ungraded = good.clone();
    ungraded.good.clear();
    expect_rejected(&ungraded, "graded good");

    let mut poor = good.clone();
    for scan in poor.scans.iter().step_by(3) {
        poor.good.insert(scan.stamp, false);
    }
    expect_rejected(&poor, "graded good");

    let mut gap = good.clone();
    gap.odom.retain(|p| seconds(p.stamp) % 1.0 >= 0.1);
    expect_rejected(&gap, "/odom stopped for");

    let mut sparse = good.clone();
    sparse.scans.truncate(sparse.scans.len() / 10);
    expect_rejected(&sparse, "rf2o positions in");

    let mut stepped = good.clone();
    stepped.add_odom(Pose {
        stamp: EPOCH,
        ..Pose::default()
    });
    expect_rejected(&stepped, "stamps went backwards");

    let mut simulated = Recording::default();
    let from_zero = |p: &Pose| Pose {
        stamp: p.stamp - EPOCH,
        ..*p
    };
    for p in &good.odom {
        simulated.add_odom(from_zero(p));
    }
    for p in &good.scans {
        simulated.add_scan(from_zero(p));
    }
    simulated.good = good.good.iter().map(|(at, ok)| (at - EPOCH, *ok)).collect();
    expect_rejected(&simulated, "simulation time");

    let noisy = Drive {
        stamp_jitter: 0.04,
        ..Drive::default()
    };
    assert_ne!(measure(&noisy.record()).problem, "");
}

#[test]
fn rejects_wheel_slip_inside_a_leg() {
    let drive = Drive::default();
    let mut recording = drive.record();
    let mut slip = 0.0;
    for p in &mut recording.odom {
        let t = seconds(p.stamp) - 2.0;
        if t > 0.0 {
            slip = 0.15 * (t / drive.length() + 0.6).floor();
        }
        p.x += drive.heading.cos() * slip;
        p.y += drive.heading.sin() * slip;
    }
    assert_ne!(measure(&recording).problem, "");
}

#[test]
fn rejects_legs_that_disagree_by_more_than_10_ms() {
    let with = |leg_delay| {
        Drive {
            stamp_jitter: 0.0,
            leg_delay,
            ..Drive::default()
        }
        .record()
    };
    let agreeing = with(|k| if k == 2 { 0.004 } else { 0.0 });
    assert_eq!(measure(&agreeing).problem, "");
    let jump = with(|k| if k == 2 { 0.020 } else { 0.0 });
    expect_rejected(&jump, "legs disagree by");
    let directional = with(|k| if k % 2 != 0 { 0.018 } else { 0.0 });
    expect_rejected(&directional, "legs disagree by");
}

#[test]
fn names_missing_topics() {
    let mut recording = Drive::default().record();
    let (from, to) = (stamp(2.0), stamp(7.0));
    assert!(missing_topics(&recording, from, to).is_empty());
    recording.arrivals.remove("/scan_odom/quality");
    let odom = recording.arrivals.get_mut("/odom").unwrap();
    odom.truncate(odom.len() / 8);
    let missing = missing_topics(&recording, from, to);
    assert_eq!(missing.len(), 2);
    assert_eq!(missing[0], "/scan_odom/quality (nothing received)");
    assert!(missing[1].contains("/odom ("));
}

#[test]
fn scores_a_fused_path_against_the_robot() {
    let drive = Drive::default();
    let recording = drive.record();
    let legs = find_legs(&recording);
    assert_eq!(count(&legs, true) + count(&legs, false), 6);
    for late in [0.0, 0.03] {
        let mut fused = Vec::new();
        let mut t = 0.0;
        while t < drive.duration() {
            let s = drive.truth(t - late);
            fused.push(Pose {
                stamp: stamp(t),
                x: 1.0 + drive.heading.cos() * s,
                y: 2.0 + drive.heading.sin() * s,
                ..Pose::default()
            });
            t += 1.0 / 30.0;
        }
        for leg in &legs {
            assert_near(
                along_track_error(&recording, leg, &fused),
                -late * drive.speed,
                0.015,
            );
        }
    }
    assert!(along_track_error(&recording, &legs[0], &[]).is_nan());
}

#[test]
fn remainder_matches_ieee() {
    for (x, expected) in [(3.2, 3.2 - 2.0 * PI), (-3.2, 2.0 * PI - 3.2), (0.5, 0.5)] {
        assert_near(remainder(x, 2.0 * PI), expected, 1e-15);
    }
    assert_near(remainder(13.0, 2.0 * PI), 13.0 - 4.0 * PI, 1e-14);
}
