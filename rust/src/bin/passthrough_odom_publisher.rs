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
use std::time::Duration;

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use ros_env::nav_msgs::msg::Odometry;
use sentry_nodes::navigation::{NavigationOffset, TeamStarts};
use sentry_nodes::scan_anchor::{ScanAnchor, Source, MAX_FIRST_AGE};
use thornbots_ros::node::{self, Result};

const LOG_PERIOD: Duration = Duration::from_secs(15);

struct Passthrough {
    node: Node,
    clock: Clock,
    offset: NavigationOffset,
    anchor: ScanAnchor,
    logged_source: Source,
    /// ns
    stamp_offset: i64,
    navigation_frame: String,
    odom_topic: String,
    anchor_topic: String,
    navigation: Publisher<Odometry>,
}

impl Passthrough {
    fn on_odom(&mut self, odom: Odometry) {
        if let Some(mut navigation) = self.offset.apply(odom, &self.navigation_frame) {
            let t = node::nanoseconds(&navigation.header.stamp);
            navigation.header.stamp = node::stamp(t + self.stamp_offset);
            node::publish(&self.node, &self.navigation, navigation);
        } else if self.offset.displaced() {
            log_error!(
                (&*self.node)
                    .throttle(LOG_PERIOD)
                    .throttle_clock(ThrottleClock::Clock(&self.clock)),
                "NAVIGATION UNAVAILABLE: {} is more than 0.3 m from zero, so the field position is \
                 unknown",
                self.odom_topic
            );
        }
    }

    fn on_scan_odom(&mut self, mut odom: Odometry, info: &MessageInfo) {
        // Age counts from the scan; the anchor looks up navigation when the pose was true.
        let t = node::nanoseconds(&odom.header.stamp);
        let age = (self.clock.now().nsec - t) as f64 / 1e9;
        odom.header.stamp = node::stamp(t + self.stamp_offset);
        let mut source = Source::default();
        for (to, from) in source.iter_mut().zip(info.publisher_gid.data) {
            *to = from;
        }
        let applied = self.anchor.apply(odom, source, &self.navigation_frame, age);
        let Some(navigation) = applied else {
            log_warn!(
                (&*self.node)
                    .throttle(LOG_PERIOD)
                    .throttle_clock(ThrottleClock::Clock(&self.clock)),
                "Withholding {} ({age:.2} s old): it needs to be under {MAX_FIRST_AGE:.1} s old, \
                 with {} at its stamp to continue from",
                self.odom_topic,
                self.anchor_topic
            );
            return;
        };
        if source != self.logged_source {
            self.logged_source = source;
            let [x, y] = self.anchor.offset();
            log_info!(
                &*self.node,
                "Continuing navigation with {} offset by ({x:.3}, {y:.3})",
                self.odom_topic
            );
        }
        node::publish(&self.node, &self.navigation, navigation);
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "passthrough_odom_publisher")?;
    let start = |name: &str| -> Result<f64> {
        let parameter = node
            .declare_parameter::<f64>(name)
            .mandatory()
            .map_err(|e| format!("parameter {name}: {e}"))?;
        let value = parameter.get();
        // Dropping the handle undeclares the parameter.
        std::mem::forget(parameter);
        Ok(value)
    };
    let starts = TeamStarts {
        red: [start("red_start_x")?, start("red_start_y")?],
        blue: [start("blue_start_x")?, start("blue_start_y")?],
    };
    let require_team = node::param(&node, "require_team", true)?;
    let explicit_team = node::string_param(&node, "explicit_team", "")?;
    let offset = NavigationOffset::new(starts, require_team, &explicit_team)?;
    let stamp_offset = (node::param(&node, "stamp_offset_s", 0.0)? * 1e9) as i64;
    let worker = node.create_worker(Passthrough {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        offset,
        anchor: ScanAnchor::default(),
        logged_source: Source::default(),
        stamp_offset,
        navigation_frame: node::string_param(&node, "navigation_frame", "nav_odom")?,
        odom_topic: String::new(),
        anchor_topic: String::new(),
        navigation: node.create_publisher("/localization/odom".keep_last(10))?,
    });
    let _team = worker.create_subscription(
        "/dji_serial_bridge/ref_sys".sensor_data_qos(),
        |state: &mut Passthrough, message: RefSysStatus| {
            state
                .offset
                .observe(message.robot_id, message.is_on_blue_team);
        },
    )?;
    let (odom, _anchor);
    if node::param(&node, "continue_navigation", false)? {
        // Not /localization/odom: launch remaps that name to this node's output.
        let anchor = worker.create_subscription(
            "/localization/anchor_odom".keep_last(50),
            |state: &mut Passthrough, message: Odometry| state.anchor.add_navigation(&message),
        )?;
        odom = worker.create_subscription(
            "/odom".keep_last(10),
            |state: &mut Passthrough, message: Odometry, info: MessageInfo| {
                state.on_scan_odom(message, &info);
            },
        )?;
        let topic = anchor.topic_name();
        drop(worker.run(move |state| state.anchor_topic = topic));
        _anchor = Some(anchor);
    } else {
        odom = worker.create_subscription(
            "/odom".keep_last(10),
            |state: &mut Passthrough, message: Odometry| state.on_odom(message),
        )?;
        _anchor = None;
    }
    let topic = odom.topic_name();
    drop(worker.run(move |state| state.odom_topic = topic));
    node::spin(executor)
}
