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
//! The child's command line.

use std::env;
use std::path::Path;

use super::arguments::{Backend, Options};
use crate::format::{python_float, python_list};

/// Where the child's estimate begins.
pub enum Start {
    /// x and y, m.
    At([f64; 2]),
    /// A restarted EKF, disabled until it is given the current position.
    Disabled,
    /// A restarted AMCL, with the last map correction if there was one.
    Resume(Option<Correction>),
}

pub struct Correction {
    /// x, y, yaw.
    pub pose: [f64; 3],
    /// Row-major x, y, yaw.
    pub covariance: [f64; 9],
    /// ns
    pub stamp: i64,
}

impl Correction {
    pub fn is_finite(&self) -> bool {
        self.pose
            .iter()
            .chain(&self.covariance)
            .all(|v| v.is_finite())
    }
}

/// Always with a decimal point: ROS types 1e-05 by its spelling.
fn fixed_list(values: &[f64]) -> String {
    let values: Vec<_> = values.iter().map(|v| format!("{v:.12}")).collect();
    format!("[{}]", values.join(", "))
}

fn package_prefix(package: &str) -> Result<String, String> {
    let paths = env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    if paths.is_empty() {
        return Err("Environment variable 'AMENT_PREFIX_PATH' is not set or empty".into());
    }
    let marker = |path: &str| {
        Path::new(path)
            .join("share/ament_index/resource_index/packages")
            .join(package)
    };
    paths
        .split(':')
        .find(|path| !path.is_empty() && marker(path).is_file())
        .map(Into::into)
        .ok_or_else(|| format!("package '{package}' not found, searching: {paths}"))
}

pub fn executable(backend: Option<Backend>) -> Result<String, String> {
    let (package, name) = match backend {
        Some(_) => ("sentry_localization", "localization_backend"),
        None => ("robot_localization", "ekf_node"),
    };
    let prefix = package_prefix(package)?;
    let slash = if prefix.ends_with('/') { "" } else { "/" };
    Ok(format!("{prefix}{slash}lib/{package}/{name}"))
}

pub fn arguments(options: &Options, start: &Start) -> Vec<String> {
    let backend = options.backend.map(|b| b.name().into());
    let mut command: Vec<String> = backend.into_iter().collect();
    command.extend_from_slice(&options.ros_arguments);
    if !options.ros_arguments.iter().any(|a| a == "--ros-args") {
        command.push("--ros-args".into());
    }
    let mut set = |name: &str, value: &str| {
        command.extend(["-p".into(), format!("{name}:={value}")]);
    };
    let initial_state = |x, y| {
        let mut state = [0.0; 15];
        [state[0], state[1]] = [x, y];
        python_list(&state)
    };
    match (start, options.backend) {
        (Start::At([x, y]), Some(Backend::Amcl)) => {
            set("set_initial_pose", "true");
            set("initial_pose.x", &python_float(*x));
            set("initial_pose.y", &python_float(*y));
            set("initial_pose.yaw", "0.0");
        }
        (Start::At([x, y]), Some(Backend::Slam)) => {
            set("map_start_pose", &python_list(&[*x, *y, 0.0]));
        }
        (Start::At([x, y]), None) => set("initial_state", &initial_state(*x, *y)),
        (Start::Disabled, _) => {
            set("initial_state", &initial_state(0.0, 0.0));
            set("disabled_at_startup", "true");
        }
        (Start::Resume(correction), _) => {
            set("resume", "true");
            if let Some(correction) = correction {
                set("resume_correction", &fixed_list(&correction.pose));
                set("resume_covariance", &fixed_list(&correction.covariance));
                set("resume_stamp_ns", &correction.stamp.to_string());
            }
        }
    }
    command
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::seeded_ekf::arguments::parse;
    use crate::seeded_ekf::testing::START_ARGUMENTS;

    fn command(arguments_: &[&str], start: Start) -> String {
        let all: Vec<String> = START_ARGUMENTS
            .iter()
            .chain(&["--seed-use-sim-time", "false"])
            .chain(arguments_)
            .map(|a| a.to_string())
            .collect();
        arguments(&parse(&all).unwrap(), &start).join(" ")
    }

    const ZEROS: &str = "0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0";

    #[test]
    fn the_ekf_keeps_its_launch_configuration_and_gets_only_a_seed() {
        let forwarded = [
            "--ros-args",
            "--params-file",
            "/tmp/ekf.yaml",
            "-r",
            "__node:=ekf_filter_node",
        ];
        assert_eq!(
            command(&forwarded, Start::At([-4.067, 0.002])),
            format!(
                "{} -p initial_state:=[-4.067, 0.002, {ZEROS}]",
                forwarded.join(" ")
            )
        );
        assert_eq!(
            command(&[], Start::Disabled),
            format!(
                "--ros-args -p initial_state:=[0.0, 0.0, {ZEROS}] -p disabled_at_startup:=true"
            )
        );
    }

    #[test]
    fn a_map_backend_gets_only_a_team_prior() {
        assert_eq!(
            command(&["--backend", "amcl", "--ros-args"], Start::At([4.1, -1.2])),
            "amcl --ros-args -p set_initial_pose:=true -p initial_pose.x:=4.1 \
             -p initial_pose.y:=-1.2 -p initial_pose.yaw:=0.0"
        );
        assert_eq!(
            command(&["--backend", "slam"], Start::At([4.1, -1.2])),
            "slam --ros-args -p map_start_pose:=[4.1, -1.2, 0.0]"
        );
    }

    #[test]
    fn a_resumed_amcl_never_gets_the_team_start() {
        let amcl = ["--backend", "amcl"];
        let bare = "amcl --ros-args -p resume:=true";
        assert_eq!(command(&amcl, Start::Resume(None)), bare);
        let correction = Correction {
            pose: [1e-5, -2.0, 0.5],
            covariance: [0.0; 9],
            stamp: 12_000_000_345,
        };
        assert!(correction.is_finite());
        let zeros = ["0.000000000000"; 9].join(", ");
        assert_eq!(
            command(&amcl, Start::Resume(Some(correction))),
            format!(
                "{bare} -p resume_correction:=[0.000010000000, -2.000000000000, 0.500000000000] \
                 -p resume_covariance:=[{zeros}] -p resume_stamp_ns:=12000000345"
            )
        );
    }

    #[test]
    fn fixed_ties_round_to_even_as_in_python() {
        assert_eq!(fixed_list(&[2f64.powi(-13)]), "[0.000122070312]");
    }
}
