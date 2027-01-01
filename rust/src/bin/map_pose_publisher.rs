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
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Duration;

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::geometry_msgs::msg::{PoseWithCovarianceStamped, Quaternion};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::std_msgs::msg::Header;
use ros_env::std_srvs::srv::{Empty, Empty_Request, Empty_Response};
use sentry_nodes::map_pose::{
    compose, map_correction, root_from_tracked, rotate_pose_cov, usable_backend_covariance, Cov2,
    Pose2, PoseCov,
};
use thornbots_ros::node::{self, Result};
use thornbots_ros::tf::{rotation, yaw, At, TfListener};

/// rclcpp's Time::seconds, whose division rounds differently from `node::seconds`.
fn seconds(stamp: &Stamp) -> f64 {
    node::nanoseconds(stamp) as f64 / 1e9
}

fn yaw_of(q: &Quaternion) -> f64 {
    yaw(rotation(q))
}

/// Times are in s.
#[derive(Clone, Copy)]
struct Backend {
    t: f64,
    /// ns
    stamp: i64,
    /// map->backend_frame until `to_root`, then map->root like `cov`.
    pose: Pose2,
    cov: Cov2,
    yaw_var: f64,
    /// x-yaw and y-yaw covariance.
    yaw_xy: [f64; 2],
    is_root: bool,
}

struct Local {
    t: f64,
    pose: Pose2,
}

struct Tracked {
    tf: TfListener,
    base_frame: String,
    backend_frame: String,
}

/// In simulation every tick waits for the backend's answer to the scans before it.
struct Lockstep {
    results_topic: String,
    scan_seen: Publisher<Header>,
    seen: VecDeque<f64>,
    answered: Option<f64>,
    deferred: usize,
    answers: usize,
}

struct MapPose {
    node: Node,
    clock: Clock,
    map_frame: String,
    tracked: Option<Tracked>,
    max_backend_age_s: f64,
    backend_delay_s: f64,
    output: Publisher<Odometry>,
    correction: Option<Publisher<PoseWithCovarianceStamped>>,
    correction_t: f64,
    refresh: Option<Client<Empty>>,
    last_refresh: Option<f64>,
    lockstep: Option<Lockstep>,
    local: VecDeque<Local>,
    local_frame: Option<String>,
    backend: VecDeque<Backend>,
    last_tick: Option<f64>,
    pending: VecDeque<Odometry>,
}

impl MapPose {
    fn keep(&mut self, message: &PoseWithCovarianceStamped) {
        let pose = &message.pose.pose;
        let (p, q) = (&pose.position, &pose.orientation);
        if message.header.frame_id != self.map_frame
            || [p.x, p.y, q.x, q.y, q.z, q.w]
                .iter()
                .any(|v| !v.is_finite())
        {
            return;
        }
        let c = &message.pose.covariance;
        let t = seconds(&message.header.stamp);
        if self.backend.back().is_some_and(|last| t < last.t) {
            self.backend.clear();
        }
        self.backend.push_back(Backend {
            t,
            stamp: node::nanoseconds(&message.header.stamp),
            pose: Pose2 {
                x: p.x,
                y: p.y,
                yaw: yaw_of(q),
            },
            cov: [[c[0], c[1]], [c[6], c[7]]],
            yaw_var: c[35],
            yaw_xy: [c[5], c[11]],
            is_root: self.tracked.is_none(),
        });
        if self.backend.len() > 100 {
            self.backend.pop_front();
        }
    }

    fn on_result(&mut self, message: &PoseWithCovarianceStamped) {
        self.keep(message);
        let t = seconds(&message.header.stamp);
        if let Some(lockstep) = &mut self.lockstep {
            lockstep.answered = Some(lockstep.answered.map_or(t, |a| if a < t { t } else { a }));
            lockstep.answers += 1;
        }
        self.drain();
    }

    fn on_scan(&mut self, scan: LaserScan) {
        if let Some(lockstep) = &mut self.lockstep {
            lockstep.seen.push_back(seconds(&scan.header.stamp));
            if lockstep.seen.len() > 1000 {
                lockstep.seen.pop_front();
            }
            node::publish(&self.node, &lockstep.scan_seen, scan.header);
        }
    }

    fn on_odom(&mut self, message: Odometry) {
        self.pending.push_back(message);
        self.drain();
        if let Some(lockstep) = &mut self.lockstep {
            lockstep.deferred += usize::from(!self.pending.is_empty());
        }
    }

    /// The tolerance keeps whole-ms stamps exact.
    fn due(&self, t: f64) -> f64 {
        if self.backend_delay_s > 0.0 {
            t - self.backend_delay_s + 1e-9
        } else {
            t
        }
    }

    fn backend_ready(&self, t: f64) -> bool {
        let Some(lockstep) = &self.lockstep else {
            return true;
        };
        let publishers = self.node.count_publishers(&lockstep.results_topic);
        if publishers.unwrap_or(0) == 0 {
            return true;
        }
        let due = self.due(t);
        match lockstep.seen.iter().rev().find(|scan| **scan <= due) {
            Some(scan) => lockstep.answered.is_some_and(|answered| *scan <= answered),
            None => true,
        }
    }

    fn drain(&mut self) {
        while let Some(first) = self.pending.front() {
            if !self.backend_ready(seconds(&first.header.stamp)) {
                return;
            }
            if let Some(message) = self.pending.pop_front() {
                self.tick(&message);
            }
        }
    }

    fn local_at(&self, t: f64) -> Option<Pose2> {
        if t < self.local.front()?.t || t > self.local.back()?.t {
            return None;
        }
        let i = self.local.partition_point(|l| l.t < t);
        let b = self.local.get(i)?;
        if i == 0 || b.t == t {
            return Some(b.pose);
        }
        let a = &self.local[i - 1];
        let f = (t - a.t) / (b.t - a.t);
        let dyaw = b.pose.yaw - a.pose.yaw;
        Some(Pose2 {
            x: a.pose.x + f * (b.pose.x - a.pose.x),
            y: a.pose.y + f * (b.pose.y - a.pose.y),
            yaw: a.pose.yaw + f * dyaw.sin().atan2(dyaw.cos()),
        })
    }

    fn to_root(&self, mut b: Backend) -> Option<Backend> {
        let Some(tracked) = self.tracked.as_ref().filter(|_| !b.is_root) else {
            return Some(b);
        };
        // To tf2 a zero stamp means the latest transform.
        let at = match b.stamp {
            0 => At::Latest,
            t => At::Time(t),
        };
        let (mount, _) = tracked
            .tf
            .lookup(&tracked.base_frame, &tracked.backend_frame, at)
            .ok()?;
        let [xy, yx] = b.yaw_xy;
        let lidar = PoseCov {
            pose: b.pose,
            cov: [
                [b.cov[0][0], b.cov[0][1], xy],
                [b.cov[1][0], b.cov[1][1], yx],
                [xy, yx, b.yaw_var],
            ],
        };
        let [x, y, _] = mount.translation;
        let yaw = mount.yaw();
        let root = root_from_tracked(&lidar, Pose2 { x, y, yaw });
        b.pose = root.pose;
        b.cov = [
            [root.cov[0][0], root.cov[0][1]],
            [root.cov[1][0], root.cov[1][1]],
        ];
        b.is_root = true;
        Some(b)
    }

    fn newest_backend(&mut self, t: f64) -> Option<Backend> {
        let due = self.due(t);
        for i in (0..self.backend.len()).rev() {
            if self.backend[i].t <= due {
                if let Some(root) = self.to_root(self.backend[i]) {
                    self.backend[i] = root;
                    return Some(root);
                }
            }
        }
        None
    }

    fn remember_local(&mut self, t: f64, frame: &str, pose: Pose2) {
        if self.last_tick.is_some_and(|last| t < last) {
            self.backend.clear();
            self.local.clear();
            self.last_refresh = None;
        }
        if self.local_frame.as_deref() != Some(frame) {
            // The first tick changes no frame: keep a backend pose that arrived before it.
            if self.local_frame.is_some() {
                self.backend.clear();
            }
            self.local.clear();
            self.local_frame = Some(frame.into());
        }
        if self.local.back().is_some_and(|last| last.t == t) {
            self.local.pop_back();
        }
        if pose.is_finite() {
            self.local.push_back(Local { t, pose });
        }
        while self.local.front().is_some_and(|first| first.t < t - 2.0) {
            self.local.pop_front();
        }
        self.last_tick = Some(t);
    }

    fn request_refresh(&mut self, t: f64, backend: Option<&Backend>) {
        let Some(client) = &self.refresh else {
            return;
        };
        if backend.is_none_or(|b| t - b.t >= 0.5)
            && self.last_refresh.is_none_or(|last| t - last >= 0.5)
            && client.service_is_ready().unwrap_or(false)
        {
            let sent: std::result::Result<Promise<Empty_Response>, _> =
                client.call(Empty_Request::default());
            if let Err(e) = sent {
                log_error!(&*self.node, "{}: {e}", client.service_name());
            }
            self.last_refresh = Some(t);
        }
    }

    fn tick(&mut self, message: &Odometry) {
        let t = seconds(&message.header.stamp);
        let input = &message.pose.pose;
        let local = Pose2 {
            x: input.position.x,
            y: input.position.y,
            yaw: yaw_of(&input.orientation),
        };
        self.remember_local(t, &message.header.frame_id, local);
        let backend = self.newest_backend(t);
        self.request_refresh(t, backend.as_ref());

        let usable = backend.is_some_and(|b| {
            usable_backend_covariance(&b.cov, b.yaw_var, b.t, t, self.max_backend_age_s)
        });
        let at_backend = backend.and_then(|b| self.local_at(b.t));
        if let (Some(backend), Some(at_backend), true) = (backend, at_backend, usable) {
            let correction = map_correction(backend.pose, at_backend);
            let pose = compose(correction, local);
            if local.is_finite() && pose.is_finite() {
                if backend.t != self.correction_t {
                    self.publish_correction(&backend, at_backend);
                }
                self.publish_pose(message, &backend, correction.yaw, pose);
                return;
            }
        }
        log_info!(
            (&*self.node)
                .throttle(Duration::from_secs(5))
                .throttle_clock(ThrottleClock::Clock(&self.clock)),
            "Global pose unavailable: backend={} paired_local={} backend_age={:.3} \
             covariance_valid={}",
            u8::from(backend.is_some()),
            u8::from(at_backend.is_some()),
            backend.map_or(-1.0, |b| t - b.t),
            u8::from(usable)
        );
        let mut invalid = Odometry {
            header: message.header.clone(),
            child_frame_id: message.child_frame_id.clone(),
            ..Default::default()
        };
        invalid.header.frame_id = self.map_frame.clone();
        invalid.pose.pose.position.x = f64::NAN;
        invalid.pose.pose.position.y = f64::NAN;
        for i in [0, 7, 35] {
            invalid.pose.covariance[i] = f64::INFINITY;
        }
        node::publish(&self.node, &self.output, invalid);
    }

    fn publish_pose(&self, message: &Odometry, backend: &Backend, turn: f64, pose: Pose2) {
        let c = &message.pose.covariance;
        let mut out = Odometry {
            header: message.header.clone(),
            child_frame_id: message.child_frame_id.clone(),
            twist: message.twist.clone(),
            ..Default::default()
        };
        out.header.frame_id = self.map_frame.clone();
        out.pose.pose.position.x = pose.x;
        out.pose.pose.position.y = pose.y;
        out.pose.pose.position.z = message.pose.pose.position.z;
        out.pose.pose.orientation.z = (pose.yaw / 2.0).sin();
        out.pose.pose.orientation.w = (pose.yaw / 2.0).cos();
        let mut cov = rotate_pose_cov(c, turn);
        cov[0] += backend.cov[0][0];
        cov[1] += backend.cov[0][1];
        cov[6] = cov[1];
        cov[7] += backend.cov[1][1];
        let yaw_var = c[35] + backend.yaw_var;
        cov[35] = if yaw_var > 0.0 { yaw_var } else { 0.0 };
        out.pose.covariance = cov;
        node::publish(&self.node, &self.output, out);
    }

    fn publish_correction(&mut self, b: &Backend, nav_root: Pose2) {
        let Some(publisher) = &self.correction else {
            return;
        };
        let root = PoseCov {
            pose: b.pose,
            cov: [
                [b.cov[0][0], b.cov[0][1], 0.0],
                [b.cov[1][0], b.cov[1][1], 0.0],
                [0.0, 0.0, b.yaw_var],
            ],
        };
        let nav = root_from_tracked(&root, nav_root);
        let mut out = PoseWithCovarianceStamped::default();
        out.header.stamp = node::stamp(b.stamp);
        out.header.frame_id = self.map_frame.clone();
        out.pose.pose.position.x = nav.pose.x;
        out.pose.pose.position.y = nav.pose.y;
        out.pose.pose.orientation.z = (nav.pose.yaw / 2.0).sin();
        out.pose.pose.orientation.w = (nav.pose.yaw / 2.0).cos();
        const AXES: [usize; 3] = [0, 1, 5];
        for (i, row) in AXES.into_iter().zip(nav.cov) {
            for (j, value) in AXES.into_iter().zip(row) {
                out.pose.covariance[6 * i + j] = value;
            }
        }
        node::publish(&self.node, publisher, out);
        self.correction_t = b.t;
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "map_pose_publisher")?;
    let text = |name, default| node::string_param(&node, name, default);

    let input_topic = text("input_topic", "/localization/odom")?;
    let output_topic = text("output_topic", "/localization/map_odom")?;
    let backend_topic = text("backend_pose_topic", "/amcl_pose")?;
    let map_frame = text("map_frame", "map")?;
    let base_frame = text("base_frame", "root")?;
    let backend_frame = text("backend_frame", "")?;
    let tracked = if backend_frame.is_empty() || backend_frame == base_frame {
        None
    } else {
        Some(Tracked {
            tf: TfListener::new(&node)?,
            base_frame,
            backend_frame,
        })
    };
    let max_backend_age_s = node::param(&node, "max_backend_age_s", 1.0)?;
    let refresh_service = text("nomotion_update_service", "")?;
    let correction_topic = text("correction_topic", "")?;
    let result_topic = text("backend_result_topic", "")?;
    let backend_delay_s = node::param(&node, "backend_delay_s", 0.0)?;
    let (lockstep, scan_topic) = if result_topic.is_empty() {
        (None, String::new())
    } else {
        let scan_seen = text("scan_seen_topic", "~/scan_seen")?;
        let lockstep = Lockstep {
            results_topic: String::new(),
            scan_seen: node.create_publisher(scan_seen.keep_last(100))?,
            seen: VecDeque::new(),
            answered: None,
            deferred: 0,
            answers: 0,
        };
        (Some(lockstep), text("scan_topic", "/scan")?)
    };
    let waits = lockstep.is_some();
    let worker = node.create_worker(MapPose {
        node: Arc::clone(&node),
        clock: node.get_clock(),
        map_frame,
        tracked,
        max_backend_age_s,
        backend_delay_s,
        output: node.create_publisher(output_topic.keep_last(10))?,
        correction: if correction_topic.is_empty() {
            None
        } else {
            let qos = correction_topic.keep_last(1).reliable().transient_local();
            Some(node.create_publisher(qos)?)
        },
        correction_t: -1.0,
        refresh: if refresh_service.is_empty() || waits {
            None
        } else {
            Some(node.create_client(refresh_service.as_str())?)
        },
        last_refresh: None,
        lockstep,
        local: VecDeque::new(),
        local_frame: None,
        backend: VecDeque::new(),
        last_tick: None,
        pending: VecDeque::new(),
    });

    let mut subscriptions = Vec::new();
    let mut timers = Vec::new();
    let _scan;
    if waits {
        let results = worker.create_subscription(
            result_topic.keep_last(100).reliable().transient_local(),
            |state: &mut MapPose, message: PoseWithCovarianceStamped| state.on_result(&message),
        )?;
        let topic = results.topic_name();
        drop(worker.run(move |state| {
            if let Some(lockstep) = &mut state.lockstep {
                lockstep.results_topic = topic;
            }
        }));
        subscriptions.push(results);
        _scan = Some(worker.create_subscription(
            scan_topic.keep_last(100).reliable().transient_local(),
            |state: &mut MapPose, scan: LaserScan| state.on_scan(scan),
        )?);
        // Only notices a backend that has gone away; data events drain otherwise.
        timers.push(worker.create_timer_repeating(
            Duration::from_millis(50).steady_time(),
            |state: &mut MapPose| state.drain(),
        )?);
        timers.push(worker.create_timer_repeating(
            Duration::from_secs(5).node_time(),
            |state: &mut MapPose| {
                if let Some(lockstep) = &state.lockstep {
                    log_info!(
                        &*state.node,
                        "backend results: {} ticks waited for one; {} answers",
                        lockstep.deferred,
                        lockstep.answers
                    );
                }
            },
        )?);
    } else {
        _scan = None;
        subscriptions.push(worker.create_subscription(
            backend_topic.keep_last(10),
            |state: &mut MapPose, message: PoseWithCovarianceStamped| state.keep(&message),
        )?);
    }
    let _odom = worker.create_subscription(
        input_topic.keep_last(10),
        |state: &mut MapPose, message: Odometry| state.on_odom(message),
    )?;
    node::spin(executor)
}
