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
//! Keeps scan odometry continuous with navigation when rf2o restarts.

use std::collections::VecDeque;

use ros_env::nav_msgs::msg::Odometry;
use thornbots_ros::node;

/// Publisher GID, one per rf2o process.
pub type Source = [u8; 16];

/// s. A starting rf2o sends its queued scans in a burst; old ones would pull a moving robot back.
pub const MAX_FIRST_AGE: f64 = 0.2;

/// ns
const HISTORY: i64 = 2_000_000_000;
const MAX_GAP: i64 = 200_000_000;

#[derive(Clone, Copy)]
struct Sample {
    t: i64,
    x: f64,
    y: f64,
}

#[derive(Default)]
pub struct ScanAnchor {
    navigation: VecDeque<Sample>,
    source: Option<Source>,
    offset: [f64; 2],
}

fn sample(odom: &Odometry) -> Option<Sample> {
    let p = &odom.pose.pose.position;
    (p.x.is_finite() && p.y.is_finite()).then(|| Sample {
        t: node::nanoseconds(&odom.header.stamp),
        x: p.x,
        y: p.y,
    })
}

impl ScanAnchor {
    pub fn add_navigation(&mut self, odom: &Odometry) {
        let Some(new) = sample(odom) else {
            return;
        };
        match self.navigation.back() {
            Some(last) if new.t == last.t => return,
            Some(last) if new.t < last.t => self.navigation.clear(),
            _ => {}
        }
        self.navigation.push_back(new);
        while self
            .navigation
            .front()
            .is_some_and(|s| s.t < new.t - HISTORY)
        {
            self.navigation.pop_front();
        }
    }

    pub fn apply(
        &mut self,
        mut scan: Odometry,
        source: Source,
        frame: &str,
        age_s: f64,
    ) -> Option<Odometry> {
        let at = sample(&scan)?;
        if self.source != Some(source) {
            self.source = None;
            // A NaN age is refused too.
            if !matches!(
                age_s.partial_cmp(&MAX_FIRST_AGE),
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
            ) {
                return None;
            }
            let navigation = self.navigation_at(at.t)?;
            self.offset = [navigation.x - at.x, navigation.y - at.y];
            self.source = Some(source);
        }
        scan.header.frame_id = frame.into();
        scan.pose.pose.position.x += self.offset[0];
        scan.pose.pose.position.y += self.offset[1];
        Some(scan)
    }

    pub fn offset(&self) -> [f64; 2] {
        self.offset
    }

    fn navigation_at(&self, t: i64) -> Option<Sample> {
        let i = self.navigation.partition_point(|s| s.t < t);
        let b = *self.navigation.get(i)?;
        if b.t == t {
            return Some(b);
        }
        let a = self.navigation[i.checked_sub(1)?];
        if b.t - a.t > MAX_GAP {
            return None;
        }
        let f = (t - a.t) as f64 / (b.t - a.t) as f64;
        Some(Sample {
            t,
            x: a.x + f * (b.x - a.x),
            y: a.y + f * (b.y - a.y),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FIRST: Source = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    const SECOND: Source = [2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

    fn odom(t: f64, x: f64, y: f64) -> Odometry {
        let mut odom = Odometry::default();
        odom.header.stamp = node::stamp((t * 1e9 + 0.5) as i64);
        odom.pose.pose.position.x = x;
        odom.pose.pose.position.y = y;
        odom
    }

    fn x(odom: Option<Odometry>) -> f64 {
        odom.unwrap().pose.pose.position.x
    }

    fn assert_near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} {b}");
    }

    #[test]
    fn withholds_scan_position_until_navigation_covers_it() {
        let mut anchor = ScanAnchor::default();
        let scan = odom(10.0, 0.0, 0.0);
        assert!(anchor.apply(scan.clone(), FIRST, "nav_odom", 0.1).is_none());
        anchor.add_navigation(&odom(9.95, -5.0, 0.0));
        assert!(anchor.apply(scan.clone(), FIRST, "nav_odom", 0.1).is_none());
        anchor.add_navigation(&odom(10.05, -4.8, 0.0));
        let out = anchor.apply(scan.clone(), FIRST, "nav_odom", 0.1).unwrap();
        assert_near(out.pose.pose.position.x, -4.9);
        assert_eq!(out.header.frame_id, "nav_odom");
        assert_eq!(out.header.stamp, scan.header.stamp);
    }

    #[test]
    fn holds_the_offset_without_navigation() {
        let mut anchor = ScanAnchor::default();
        anchor.add_navigation(&odom(10.0, -5.0, 1.0));
        assert!(anchor
            .apply(odom(10.0, 0.1, 0.2), FIRST, "nav_odom", 0.1)
            .is_some());
        let out = anchor
            .apply(odom(60.0, 3.1, 1.2), FIRST, "nav_odom", 0.1)
            .unwrap();
        assert_near(out.pose.pose.position.x, -2.0);
        assert_near(out.pose.pose.position.y, 2.0);
    }

    #[test]
    fn restarted_scan_odometry_continues_where_navigation_is() {
        let mut anchor = ScanAnchor::default();
        anchor.add_navigation(&odom(10.0, -5.0, 0.0));
        assert!(anchor
            .apply(odom(10.0, 0.0, 0.0), FIRST, "nav_odom", 0.1)
            .is_some());
        anchor.add_navigation(&odom(20.0, -1.0, 0.0));
        let out = anchor.apply(odom(20.0, 4.6, 0.0), SECOND, "nav_odom", 0.1);
        assert_near(x(out), -1.0);
    }

    #[test]
    fn restarted_scan_odometry_is_withheld_while_navigation_is_down() {
        let mut anchor = ScanAnchor::default();
        anchor.add_navigation(&odom(10.0, -5.0, 0.0));
        assert!(anchor
            .apply(odom(10.0, 0.0, 0.0), FIRST, "nav_odom", 0.1)
            .is_some());
        let second = |anchor: &mut ScanAnchor, t| {
            anchor
                .apply(odom(t, 4.6, 0.0), SECOND, "nav_odom", 0.1)
                .is_some()
        };
        assert!(!second(&mut anchor, 20.0));
        anchor.add_navigation(&odom(21.0, -1.0, 0.0));
        assert!(!second(&mut anchor, 20.9));
        anchor.add_navigation(&odom(21.03, -1.0, 0.0));
        assert!(second(&mut anchor, 21.02));
    }

    #[test]
    fn skips_the_backlog_of_a_starting_scan_source() {
        let mut anchor = ScanAnchor::default();
        for i in 0..=20 {
            let i = f64::from(i);
            anchor.add_navigation(&odom(10.0 + 0.05 * i, 0.075 * i, 0.0));
        }
        let mut apply = |t, x, age| anchor.apply(odom(t, x, 0.0), FIRST, "nav_odom", age);
        assert!(apply(10.4, 0.0, 0.6).is_none());
        assert!(apply(10.7, 0.45, 0.3).is_none());
        assert!(apply(10.9, 0.75, f64::NAN).is_none());
        assert_near(x(apply(10.9, 0.75, 0.1)), 1.35);
        assert!(apply(10.95, 0.825, 0.6).is_some());
    }

    #[test]
    fn ignores_nonfinite_positions() {
        let mut anchor = ScanAnchor::default();
        anchor.add_navigation(&odom(10.0, f64::NAN, 0.0));
        assert!(anchor
            .apply(odom(10.0, 0.0, 0.0), FIRST, "nav_odom", 0.1)
            .is_none());
        anchor.add_navigation(&odom(10.1, 1.0, 0.0));
        assert!(anchor
            .apply(odom(10.1, f64::NAN, 0.0), FIRST, "nav_odom", 0.1)
            .is_none());
    }
}
