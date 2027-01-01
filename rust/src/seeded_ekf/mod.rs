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
//! What seeded_ekf decides, apart from its ROS nodes: when a process may start, and from where.

pub mod arguments;
pub mod command;
pub mod seed;
pub mod supervise;

#[cfg(test)]
pub(crate) mod testing {
    use crate::navigation::TeamStarts;

    pub const STARTS: TeamStarts = TeamStarts {
        red: [-2.7, 0.6],
        blue: [4.1, -1.2],
    };

    pub const START_ARGUMENTS: [&str; 8] = [
        "--red-start-x",
        "-2.7",
        "--red-start-y",
        "0.6",
        "--blue-start-x",
        "4.1",
        "--blue-start-y",
        "-1.2",
    ];
}
