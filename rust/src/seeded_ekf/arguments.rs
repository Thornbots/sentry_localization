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
//! The command line, by argparse's rules: what it does not know goes to the child, in order.

use crate::navigation::TeamStarts;

pub const HELP: &str = include_str!("help.txt");

const FLAGS: [&str; 2] = ["--help", "--require-team"];
const VALUED: [&str; 9] = [
    "--seed-use-sim-time",
    "--team",
    "--backend",
    "--known-team",
    "--run-directory",
    "--red-start-x",
    "--red-start-y",
    "--blue-start-x",
    "--blue-start-y",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    Amcl,
    Slam,
}

impl Backend {
    pub fn name(self) -> &'static str {
        match self {
            Self::Amcl => "amcl",
            Self::Slam => "slam",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    pub use_sim_time: bool,
    pub require_team: bool,
    /// True for blue.
    pub team: Option<bool>,
    pub backend: Option<Backend>,
    /// True for blue.
    pub known_team: Option<bool>,
    pub run_directory: String,
    pub starts: TeamStarts,
    pub ros_arguments: Vec<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Refused {
    Help,
    Usage(String),
}

impl Refused {
    fn argument(name: &str, text: &str) -> Self {
        Self::Usage(format!("argument {name}: {text}"))
    }
}

enum Argument<'a> {
    Option(&'static str, Option<&'a str>),
    Unknown,
    Value,
}

fn is_negative_number(text: &str) -> bool {
    let digits = |s: &str| s.bytes().all(|b| b.is_ascii_digit());
    let Some(number) = text.strip_prefix('-') else {
        return false;
    };
    match number.split_once('.') {
        Some((whole, fraction)) => digits(whole) && digits(fraction) && !fraction.is_empty(),
        None => digits(number) && !number.is_empty(),
    }
}

fn classify(text: &str) -> Result<Argument<'_>, Refused> {
    if !text.starts_with('-') || text == "-" {
        return Ok(Argument::Value);
    }
    if text == "-h" {
        return Ok(Argument::Option("--help", None));
    }
    let (name, value) = match text.split_once('=') {
        Some((name, value)) => (name, Some(value)),
        None => (text, None),
    };
    if name.starts_with("--") {
        let options = || FLAGS.into_iter().chain(VALUED);
        if let Some(exact) = options().find(|option| *option == name) {
            return Ok(Argument::Option(exact, value));
        }
        let matches: Vec<_> = options().filter(|o| o.starts_with(name)).collect();
        match matches[..] {
            [] => {}
            [option] => return Ok(Argument::Option(option, value)),
            _ => {
                let all = matches.join(", ");
                return Err(Refused::Usage(format!(
                    "ambiguous option: {text} could match {all}"
                )));
            }
        }
    }
    if is_negative_number(text) || text.contains(' ') {
        return Ok(Argument::Value);
    }
    Ok(Argument::Unknown)
}

fn choice<T: Copy>(name: &str, value: &str, choices: &[(&str, T)]) -> Result<T, Refused> {
    if let Some((_, chosen)) = choices.iter().find(|(text, _)| *text == value) {
        return Ok(*chosen);
    }
    let all: Vec<_> = choices
        .iter()
        .map(|(text, _)| format!("'{text}'"))
        .collect();
    Err(Refused::argument(
        name,
        &format!("invalid choice: '{value}' (choose from {})", all.join(", ")),
    ))
}

const TEAMS: [(&str, bool); 2] = [("red", false), ("blue", true)];

pub fn parse(arguments: &[String]) -> Result<Options, Refused> {
    let end = arguments
        .iter()
        .position(|a| a == "--")
        .unwrap_or(arguments.len());
    let (ours, rest) = arguments.split_at(end);
    let kinds = ours
        .iter()
        .map(|a| classify(a))
        .collect::<Result<Vec<_>, _>>()?;

    let mut use_sim_time = None;
    let mut starts = [None; 4];
    let mut options = Options {
        use_sim_time: false,
        require_team: false,
        team: None,
        backend: None,
        known_team: None,
        run_directory: String::new(),
        starts: TeamStarts {
            red: [0.0; 2],
            blue: [0.0; 2],
        },
        ros_arguments: Vec::new(),
    };
    let mut items = ours.iter().zip(&kinds).peekable();
    while let Some((text, kind)) = items.next() {
        let Argument::Option(name, attached) = kind else {
            options.ros_arguments.push(text.clone());
            continue;
        };
        if FLAGS.contains(name) {
            if let Some(value) = attached {
                let label = if *name == "--help" { "-h/--help" } else { name };
                let text = format!("ignored explicit argument '{value}'");
                return Err(Refused::argument(label, &text));
            }
            if *name == "--help" {
                return Err(Refused::Help);
            }
            options.require_team = true;
            continue;
        }
        let value = match attached {
            Some(value) => *value,
            None => items
                .next_if(|(_, kind)| matches!(kind, Argument::Value))
                .map(|(text, _)| text.as_str())
                .ok_or_else(|| Refused::argument(name, "expected one argument"))?,
        };
        match *name {
            "--seed-use-sim-time" => {
                let choices = [("true", true), ("false", false)];
                use_sim_time = Some(choice(name, value, &choices)?);
            }
            "--team" => options.team = Some(choice(name, value, &TEAMS)?),
            "--backend" => {
                let choices = [("amcl", Backend::Amcl), ("slam", Backend::Slam)];
                options.backend = Some(choice(name, value, &choices)?);
            }
            "--known-team" => {
                let choices = [("none", None), ("red", Some(false)), ("blue", Some(true))];
                options.known_team = choice(name, value, &choices)?;
            }
            "--run-directory" => options.run_directory = value.into(),
            start => {
                let parsed = value.trim().parse::<f64>().map_err(|_| {
                    Refused::argument(name, &format!("invalid float value: '{value}'"))
                })?;
                let first = VALUED.len() - starts.len();
                if let Some(i) = VALUED[first..].iter().position(|name| *name == start) {
                    starts[i] = Some(parsed);
                }
            }
        }
    }
    options.ros_arguments.extend_from_slice(rest);

    let missing: Vec<_> = std::iter::once((VALUED[0], use_sim_time.is_none()))
        .chain(VALUED[5..].iter().copied().zip(starts.map(|s| s.is_none())))
        .filter_map(|(name, missing)| missing.then_some(name))
        .collect();
    let (Some(use_sim_time), [Some(red_x), Some(red_y), Some(blue_x), Some(blue_y)]) =
        (use_sim_time, starts)
    else {
        let all = missing.join(", ");
        return Err(Refused::Usage(format!(
            "the following arguments are required: {all}"
        )));
    };
    options.use_sim_time = use_sim_time;
    options.starts = TeamStarts {
        red: [red_x, red_y],
        blue: [blue_x, blue_y],
    };
    if !options.starts.is_finite() {
        return Err(Refused::Usage(
            "Team starts must be finite field coordinates".into(),
        ));
    }
    Ok(options)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::seeded_ekf::testing::{STARTS, START_ARGUMENTS};

    fn parse_with_starts(arguments: &[&str]) -> Result<Options, Refused> {
        let all: Vec<String> = START_ARGUMENTS
            .iter()
            .chain(arguments)
            .map(|a| a.to_string())
            .collect();
        parse(&all)
    }

    fn usage(arguments: &[&str]) -> String {
        match parse_with_starts(arguments) {
            Err(Refused::Usage(text)) => text,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn keeps_what_it_does_not_know_in_order() {
        let options = parse_with_starts(&[
            "--seed-use-sim-time",
            "false",
            "--run-directory=/tmp/run",
            "--ros-args",
            "-r",
            "__node:=x",
            "--require-team",
            "--params-file",
            "/tmp/ekf.yaml",
            "--backend",
            "slam",
            "--",
            "--team",
        ])
        .unwrap();
        assert!(!options.use_sim_time && options.require_team);
        assert_eq!(options.starts, STARTS);
        assert_eq!(options.run_directory, "/tmp/run");
        assert_eq!(options.backend, Some(Backend::Slam));
        assert_eq!((options.team, options.known_team), (None, None));
        let rest = "--ros-args -r __node:=x --params-file /tmp/ekf.yaml -- --team";
        assert_eq!(options.ros_arguments.join(" "), rest);
    }

    #[test]
    fn accepts_unique_abbreviations_and_an_empty_run_directory() {
        let options = parse_with_starts(&["--seed", "true", "--run=", "--known", "blue"]).unwrap();
        assert!(options.use_sim_time);
        assert_eq!(options.run_directory, "");
        assert_eq!(options.known_team, Some(true));
        let text = usage(&["--seed", "true", "--re"]);
        assert!(text.starts_with("ambiguous option: --re could match --require-team, --red"));
    }

    #[test]
    fn refuses_a_bad_command_line() {
        assert_eq!(
            usage(&["--team", "green"]),
            "argument --team: invalid choice: 'green' (choose from 'red', 'blue')"
        );
        assert_eq!(
            usage(&["--team", "--ros-args"]),
            "argument --team: expected one argument"
        );
        assert_eq!(
            usage(&["--require-team=1"]),
            "argument --require-team: ignored explicit argument '1'"
        );
        assert_eq!(
            usage(&[]),
            "the following arguments are required: --seed-use-sim-time"
        );
        assert_eq!(
            usage(&["--seed-use-sim-time", "true", "--red-start-x", "nan"]),
            "Team starts must be finite field coordinates"
        );
        assert_eq!(
            usage(&["--red-start-x", "one"]),
            "argument --red-start-x: invalid float value: 'one'"
        );
        assert_eq!(parse_with_starts(&["-h"]), Err(Refused::Help));
    }
}
