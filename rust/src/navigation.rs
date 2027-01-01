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
//! Raw odometry in navigation axes: what the EKF reads, and the team start offset.

use ros_env::nav_msgs::msg::Odometry;

/// Twist and stamp only: the raw position is never fused, and heading is fixed by definition.
pub fn ekf_input(raw: Odometry, navigation_frame: &str) -> Odometry {
    let mut out = Odometry {
        header: raw.header,
        child_frame_id: raw.child_frame_id,
        twist: raw.twist,
        ..Default::default()
    };
    out.header.frame_id = navigation_frame.into();
    out.pose.pose.orientation.w = 1.0;
    out.pose.covariance[35] = raw.pose.covariance[35];
    out
}

/// m, field coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TeamStarts {
    pub red: [f64; 2],
    pub blue: [f64; 2],
}

impl TeamStarts {
    pub fn of(&self, blue: bool) -> [f64; 2] {
        if blue {
            self.blue
        } else {
            self.red
        }
    }

    pub fn is_finite(&self) -> bool {
        self.red.iter().chain(&self.blue).all(|v| v.is_finite())
    }
}

/// m; a boot further from zero than this leaves the field position unknown.
const MAX_START: f64 = 0.3;

pub struct NavigationOffset {
    starts: TeamStarts,
    require_zero_start: bool,
    started: bool,
    displaced: bool,
    start: Option<[f64; 2]>,
}

impl NavigationOffset {
    pub fn new(
        starts: TeamStarts,
        require_team: bool,
        explicit_team: &str,
    ) -> Result<Self, &'static str> {
        if !starts.is_finite() {
            return Err("Team starts must be finite field coordinates");
        }
        let start = match (require_team, explicit_team) {
            (true, _) => None,
            (false, "") => Some([0.0, 0.0]),
            (false, team) => Some(starts.of(team == "blue")),
        };
        Ok(Self {
            starts,
            require_zero_start: require_team || !explicit_team.is_empty(),
            started: false,
            displaced: false,
            start,
        })
    }

    /// The first nonzero robot id decides the team for good.
    pub fn observe(&mut self, robot_id: u8, blue: bool) {
        if robot_id != 0 {
            self.start.get_or_insert(self.starts.of(blue));
        }
    }

    pub fn apply(&mut self, mut raw: Odometry, frame: &str) -> Option<Odometry> {
        let start = self.start?;
        let position = &mut raw.pose.pose.position;
        if !position.x.is_finite() || !position.y.is_finite() {
            return None;
        }
        self.displaced =
            !self.started && self.require_zero_start && position.x.hypot(position.y) > MAX_START;
        if self.displaced {
            return None;
        }
        self.started = true;
        position.x += start[0];
        position.y += start[1];
        raw.header.frame_id = frame.into();
        Some(raw)
    }

    pub fn displaced(&self) -> bool {
        self.displaced
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STARTS: TeamStarts = TeamStarts {
        red: [-2.7, 0.6],
        blue: [4.1, -1.2],
    };

    #[test]
    fn carries_twist_and_stamp_without_fusing_the_raw_position() {
        let mut raw = Odometry::default();
        raw.header.stamp.sec = 12;
        raw.header.stamp.nanosec = 345;
        raw.header.frame_id = "odom".into();
        raw.child_frame_id = "root".into();
        raw.pose.pose.position.x = -3.53;
        raw.pose.pose.position.y = 1.25;
        raw.twist.twist.linear.x = 2.0;
        raw.twist.twist.linear.y = -1.0;
        raw.twist.covariance[0] = 0.0001;
        let input = ekf_input(raw.clone(), "nav_odom");
        assert_eq!(input.header.stamp, raw.header.stamp);
        assert_eq!(input.header.frame_id, "nav_odom");
        assert_eq!(input.child_frame_id, "root");
        assert_eq!(input.twist, raw.twist);
        assert_eq!(input.pose.pose.position.x, 0.0);
        assert_eq!(input.pose.pose.position.y, 0.0);
    }

    #[test]
    fn heading_is_defined_in_navigation_axes_without_an_output_tf_dependency() {
        let mut raw = Odometry::default();
        raw.pose.pose.orientation.z = 0.2;
        raw.pose.pose.orientation.w = 0.98;
        raw.pose.covariance[35] = 0.00001;
        let input = ekf_input(raw, "custom_navigation");
        assert_eq!(input.header.frame_id, "custom_navigation");
        let q = &input.pose.pose.orientation;
        assert_eq!([q.x, q.y, q.z, q.w], [0.0, 0.0, 0.0, 1.0]);
        assert_eq!(input.pose.covariance[35], 0.00001);
    }

    #[test]
    fn waits_for_valid_team_then_offsets_both_raw_and_scan_positions() {
        for blue in [false, true] {
            let [x, y] = STARTS.of(blue);
            let mut offset = NavigationOffset::new(STARTS, true, "").unwrap();
            let mut raw = Odometry::default();
            raw.header.stamp.sec = 12;
            raw.child_frame_id = "root".into();
            raw.pose.pose.orientation.w = 1.0;
            raw.twist.twist.linear.y = 0.2;
            raw.pose.covariance[0] = 0.01;
            assert!(offset.apply(raw.clone(), "nav_odom").is_none());
            offset.observe(0, blue);
            assert!(offset.apply(raw.clone(), "nav_odom").is_none());
            offset.observe(7, blue);
            let navigation = offset.apply(raw.clone(), "nav_odom").unwrap();
            assert_eq!(navigation.pose.pose.position.x, x);
            assert_eq!(navigation.pose.pose.position.y, y);
            raw.pose.pose.position.x = 0.25;
            raw.pose.pose.position.y = -0.15;
            offset.observe(7, !blue);
            let navigation = offset.apply(raw.clone(), "nav_odom").unwrap();
            let mut expected = raw;
            expected.header.frame_id = "nav_odom".into();
            expected.pose.pose.position.x = 0.25 + x;
            expected.pose.pose.position.y = -0.15 + y;
            assert_eq!(navigation, expected);
        }
    }

    #[test]
    fn rejects_nonzero_boot_but_allows_travel_after_zero_boot() {
        let mut offset = NavigationOffset::new(STARTS, true, "").unwrap();
        offset.observe(7, true);
        let mut raw = Odometry::default();
        raw.pose.pose.position.x = 3.53;
        assert!(offset.apply(raw.clone(), "nav_odom").is_none());
        assert!(offset.displaced());
        raw.pose.pose.position.x = 0.0;
        assert!(offset.apply(raw.clone(), "nav_odom").is_some());
        assert!(!offset.displaced());
        raw.pose.pose.position.x = 2.0;
        let x = offset.apply(raw, "nav_odom").unwrap().pose.pose.position.x;
        assert!((x - 6.1).abs() < 1e-15 * 6.1 * 4.0);
        assert!(!offset.displaced());
    }

    #[test]
    fn room_workflow_keeps_zero_offset_without_referee() {
        let mut offset = NavigationOffset::new(STARTS, false, "").unwrap();
        let mut raw = Odometry::default();
        raw.pose.pose.position.x = 0.6;
        for _ in 0..2 {
            let navigation = offset.apply(raw.clone(), "nav_odom").unwrap();
            assert_eq!(navigation.pose.pose.position.x, 0.6);
            offset.observe(7, true);
        }
    }

    #[test]
    fn explicit_team_starts_there_and_starts_must_be_finite() {
        let mut offset = NavigationOffset::new(STARTS, false, "blue").unwrap();
        let navigation = offset.apply(Odometry::default(), "nav_odom").unwrap();
        assert_eq!(navigation.pose.pose.position.x, 4.1);
        let starts = TeamStarts {
            red: [f64::NAN, 0.0],
            ..STARTS
        };
        assert!(NavigationOffset::new(starts, true, "").is_err());
    }
}
