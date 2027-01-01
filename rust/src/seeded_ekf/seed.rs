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
//! Waits for a team and a fresh raw position near zero.

use super::arguments::{Backend, Options};
use crate::navigation::TeamStarts;

/// s
pub const WAIT: f64 = 15.0;

/// ns
const MAX_AGE: i64 = 500_000_000;

/// m
const MAX_START: f64 = 0.3;

/// A position and when it was true, ns.
#[derive(Clone, Copy, Debug)]
pub struct Reading {
    pub stamp: i64,
    pub x: f64,
    pub y: f64,
}

/// x and y of a fresh, finite reading.
pub fn initial_state(reading: &Reading, now: i64) -> Option<[f64; 2]> {
    let fresh = reading.stamp > 0 && (0..=MAX_AGE).contains(&(now - reading.stamp));
    (fresh && reading.x.is_finite() && reading.y.is_finite()).then_some([reading.x, reading.y])
}

#[derive(Debug, PartialEq)]
pub enum Step {
    /// At most this long, s.
    Wait(f64),
    Complain(String),
    GiveUp(String),
}

/// `now` is the ROS clock in ns; `clock` is a monotonic one in s.
pub struct SeedGate {
    starts: TeamStarts,
    require_team: bool,
    team_only: bool,
    /// The seed includes the team start, so raw odometry must be near zero.
    add_start: bool,
    /// Complain and keep waiting instead of giving up.
    resident: bool,
    /// True for blue.
    team: Option<bool>,
    team_since: i64,
    next_displaced_error: Option<f64>,
    deadline: f64,
    seed: Option<[f64; 2]>,
}

impl SeedGate {
    pub fn new(options: &Options, resident: bool, clock: f64) -> Self {
        let team_only = options.backend.is_some();
        let require_team = team_only || options.require_team;
        Self {
            starts: options.starts,
            require_team,
            team_only,
            add_start: require_team || options.team.is_some(),
            resident,
            team: options.team.filter(|_| !require_team),
            team_since: 0,
            next_displaced_error: None,
            deadline: clock + WAIT,
            seed: None,
        }
    }

    pub fn requires_team(&self) -> bool {
        self.require_team
    }

    pub fn requirement(&self) -> &'static str {
        match (self.team_only, self.require_team) {
            (true, _) => "referee team",
            (false, true) => "referee team and subsequent fresh raw /odom",
            (false, false) => "fresh raw /odom",
        }
    }

    pub fn seed(&self) -> Option<[f64; 2]> {
        self.seed
    }

    pub fn on_team(&mut self, robot_id: u8, blue: bool, now: i64) {
        if self.team.is_none() && robot_id != 0 {
            self.team = Some(blue);
            self.team_since = now;
            if self.team_only {
                self.seed = Some(self.starts.of(blue));
            }
        }
    }

    /// Returns an error to log.
    pub fn on_odom(&mut self, reading: &Reading, now: i64, clock: f64) -> Option<String> {
        if self.seed.is_some() {
            return None;
        }
        let [x, y] = initial_state(reading, now)?;
        if !self.add_start {
            self.seed = Some([x, y]);
            return None;
        }
        let team = self.team?;
        if self.require_team && reading.stamp <= self.team_since {
            return None;
        }
        let distance = x.hypot(y);
        if distance > MAX_START {
            return self.displaced(distance, clock);
        }
        let start = self.starts.of(team);
        self.seed = Some([x + start[0], y + start[1]]);
        None
    }

    fn displaced(&mut self, distance: f64, clock: f64) -> Option<String> {
        if self.next_displaced_error.is_some_and(|next| clock < next) {
            return None;
        }
        self.next_displaced_error = Some(clock + WAIT);
        Some(format!(
            "NAVIGATION UNAVAILABLE: raw /odom is {distance:.2} m from zero (limit {MAX_START} m), \
             so the field position is unknown. The rest of the stack keeps running. Return the \
             robot to where the MCB booted, or reboot the MCB at the team start"
        ))
    }

    pub fn step(&mut self, clock: f64) -> Step {
        if (self.require_team && self.team.is_none()) || self.next_displaced_error.is_some() {
            self.deadline = clock + WAIT;
        }
        let remaining = self.deadline - clock;
        if remaining > 0.0 {
            return Step::Wait(remaining);
        }
        let requirement = self.requirement();
        if self.resident {
            self.deadline = clock + WAIT;
            return Step::Complain(format!("NAVIGATION UNAVAILABLE: no {requirement} for 15 s"));
        }
        Step::GiveUp(format!("No {requirement} within 15 s; EKF was not started"))
    }
}

/// The file whose presence means this process already published in this run.
pub fn marker(options: &Options) -> Option<String> {
    let name = options.backend.map_or("ekf", Backend::name);
    let directory = &options.run_directory;
    let slash = if directory.ends_with('/') { "" } else { "/" };
    (!directory.is_empty()).then(|| format!("{directory}{slash}{name}_seeded"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::seeded_ekf::arguments::parse;
    use crate::seeded_ekf::testing::{STARTS, START_ARGUMENTS};

    const S: i64 = 1_000_000_000;

    fn options(arguments: &[&str]) -> Options {
        let all: Vec<String> = START_ARGUMENTS
            .iter()
            .chain(&["--seed-use-sim-time", "false"])
            .chain(arguments)
            .map(|a| a.to_string())
            .collect();
        parse(&all).unwrap()
    }

    fn gate(arguments: &[&str]) -> SeedGate {
        SeedGate::new(&options(arguments), false, 0.0)
    }

    fn at(stamp: i64, x: f64, y: f64) -> Reading {
        Reading { stamp, x, y }
    }

    #[test]
    fn rejects_an_unusable_seed() {
        for (reading, now) in [
            (at(0, -4.067, 0.002), 0),
            (at(10 * S, -4.067, 0.002), 10_500_000_001),
            (at(11 * S, -4.067, 0.002), 10 * S),
            (at(10 * S, f64::NAN, 0.002), 10 * S),
            (at(10 * S, -4.067, f64::INFINITY), 10 * S),
        ] {
            assert_eq!(initial_state(&reading, now), None);
        }
        let reading = at(10 * S, -4.067, 0.002);
        assert_eq!(
            initial_state(&reading, 10_500_000_000),
            Some([-4.067, 0.002])
        );
    }

    #[test]
    fn skips_bad_messages_then_seeds_with_raw_zero_origin() {
        let mut gate = gate(&[]);
        for bad in [at(0, 1.0, 0.0), at(S, 1.0, 0.0), at(10 * S, f64::NAN, 0.0)] {
            assert_eq!(gate.on_odom(&bad, 10 * S, 0.0), None);
            assert_eq!(gate.seed(), None);
        }
        gate.on_odom(&at(10 * S, -4.067, 0.002), 10 * S, 0.0);
        assert_eq!(gate.seed(), Some([-4.067, 0.002]));
    }

    #[test]
    fn team_gate_adds_start_to_raw_displacement_after_assignment() {
        for blue in [false, true] {
            let start = STARTS.of(blue);
            // A required referee outranks the practice team.
            let practice = if blue { "red" } else { "blue" };
            let mut gate = gate(&["--require-team", "--team", practice]);
            gate.on_odom(&at(10 * S, 0.0, 0.0), 10 * S, 0.0);
            gate.on_team(0, !blue, 10 * S);
            gate.on_odom(&at(10 * S, 0.0, 0.0), 10 * S, 0.0);
            let assigned = 10_100_000_000;
            gate.on_team(7, blue, assigned);
            gate.on_team(7, !blue, assigned);
            gate.on_odom(&at(10 * S, 0.0, 0.0), assigned, 0.0);
            gate.on_odom(&at(assigned, 0.0, 0.0), assigned, 0.0);
            let later = 10_200_000_000;
            assert!(gate
                .on_odom(&at(later, start[0], 0.0), later, 0.0)
                .is_some());
            gate.on_odom(&at(later, 0.0, 0.301), later, 0.0);
            assert_eq!(gate.seed(), None);
            gate.on_odom(&at(later, 0.2, -0.1), later, 0.0);
            assert_eq!(gate.seed(), Some([0.2 + start[0], -0.1 + start[1]]));
        }
    }

    #[test]
    fn explicit_practice_team_adds_its_start() {
        let mut gate = gate(&["--team", "blue"]);
        assert!(!gate.requires_team());
        gate.on_odom(&at(10 * S, 0.25, 0.002), 10 * S, 0.0);
        assert_eq!(gate.seed(), Some([0.25 + 4.1, 0.002 - 1.2]));
    }

    #[test]
    fn a_map_backend_needs_only_the_first_valid_team() {
        for (backend, blue) in [
            ("amcl", false),
            ("amcl", true),
            ("slam", false),
            ("slam", true),
        ] {
            let mut gate = gate(&["--backend", backend]);
            gate.on_odom(&at(10 * S, 0.0, 0.0), 10 * S, 0.0);
            gate.on_team(0, !blue, 10 * S);
            assert_eq!(gate.seed(), None);
            gate.on_team(7, blue, 10 * S);
            assert_eq!(gate.seed(), Some(STARTS.of(blue)));
        }
    }

    #[test]
    fn no_referee_waits_forever() {
        for arguments in [&["--require-team"][..], &["--backend", "amcl"]] {
            let mut gate = gate(arguments);
            for clock in [0.0, 30.0, 60.0] {
                assert_eq!(gate.step(clock), Step::Wait(WAIT));
            }
        }
    }

    #[test]
    fn missing_odometry_gives_up_unless_resident() {
        let mut once = gate(&[]);
        assert_eq!(once.step(0.0), Step::Wait(15.0));
        let text = "No fresh raw /odom within 15 s; EKF was not started";
        assert_eq!(once.step(15.0), Step::GiveUp(text.into()));

        let mut assigned = gate(&["--require-team"]);
        assigned.step(0.0);
        assigned.on_team(7, true, 10 * S);
        assigned.on_odom(&at(S, 0.0, 0.0), 10 * S, 0.0);
        assert_eq!(assigned.step(1.0), Step::Wait(14.0));
        assert!(matches!(assigned.step(15.0), Step::GiveUp(text) if text.contains("within 15 s")));

        let mut resident = SeedGate::new(&options(&[]), true, 0.0);
        let complaint = "NAVIGATION UNAVAILABLE: no fresh raw /odom for 15 s";
        assert_eq!(resident.step(15.0), Step::Complain(complaint.into()));
        assert_eq!(resident.step(15.0), Step::Wait(15.0));
        resident.on_odom(&at(10 * S, 0.1, 0.0), 10 * S, 16.0);
        assert!(resident.seed().is_some());
    }

    #[test]
    fn a_displaced_robot_complains_every_15_s_and_seeds_back_at_zero() {
        let mut gate = gate(&["--require-team"]);
        for x in [0.0, 1.0, 2.0] {
            gate.on_odom(&at(10 * S, x, 0.0), 10 * S, 0.0);
        }
        gate.on_team(7, false, 10 * S);
        let mut errors = Vec::new();
        for i in 1..8 {
            let (now, clock) = (10 * S + i * S / 10, 10.0 * i as f64);
            errors.extend(gate.on_odom(&at(now, 2.0, 0.0), now, clock));
            assert_eq!(gate.step(clock), Step::Wait(WAIT));
        }
        assert_eq!(errors.len(), 4);
        let prefix = "NAVIGATION UNAVAILABLE: raw /odom is 2.00 m from zero (limit 0.3 m), so";
        assert!(errors.iter().all(|e| e.starts_with(prefix)));
        assert_eq!(gate.seed(), None);
        gate.on_odom(&at(11 * S, 0.2, 0.002), 11 * S, 80.0);
        assert_eq!(gate.seed(), Some([0.2 - 2.7, 0.002 + 0.6]));
    }

    #[test]
    fn the_marker_is_per_process_and_optional() {
        assert_eq!(marker(&options(&[])), None);
        let run = ["--run-directory", "/run/x"];
        assert_eq!(marker(&options(&run)).unwrap(), "/run/x/ekf_seeded");
        let amcl = [run[0], "/run/x/", "--backend", "amcl"];
        assert_eq!(marker(&options(&amcl)).unwrap(), "/run/x/amcl_seeded");
    }
}
