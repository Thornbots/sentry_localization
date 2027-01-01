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
use std::sync::Arc;

use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use sentry_nodes::navigation::ekf_input;
use thornbots_ros::node::{self, Result};

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "ekf_input_publisher")?;
    let navigation_frame = node::string_param(&node, "navigation_frame", "nav_odom")?;
    let publisher = node.create_publisher::<Odometry>("/localization/ekf_input".keep_last(10))?;
    let worker = node.create_worker(());
    let log = Arc::clone(&node);
    let _raw = worker.create_subscription("/odom".keep_last(10), move |raw: Odometry| {
        node::publish(&log, &publisher, ekf_input(raw, &navigation_frame));
    })?;
    node::spin(executor)
}
