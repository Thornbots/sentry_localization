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

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Write;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use nix::sys::signal::Signal;
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::rcl_interfaces::msg::ParameterType;
use ros_env::rcl_interfaces::srv::{GetParameters, GetParameters_Request, GetParameters_Response};
use ros_env::sensor_msgs::msg::{JointState, LaserScan};
use ros_env::tf2_msgs::msg::TFMessage;
use rosbag_tools::process::{Child, Interrupt, Spinner};
use rosbag_tools::{ament, args, bag, cdr, Result};
use sentry_nodes::scan_timing::{self as timing, Head, Leg, Pose, Recording};
use thornbots_ros::node::{nanoseconds, stamp};

const MODE_KEY: &str = "lidar_stamp_mode";
const NOW: &str = "now";
const FIRST_SAMPLE: &str = "first_sample";
const USAGE: &str = "\
usage: scan_timing_test [--bag DIR]
Without --bag: guide and record a drive by remote, then measure. With it: measure a saved bag.
  --out DIR          where to write the bag, result and logs (default scan_timing_<time>)
  --legs N           legs needed each way (default 3, at least 2)
  --timeout S        stop recording after this long (default 300)
  --stamp-mode MODE  now or first_sample, if neither the lidar node nor the bag says which
  --domain N         empty ROS domain for the replay (default 98)
";

struct Options {
    bag: String,
    out: PathBuf,
    mode: String,
    legs: usize,
    domain: u32,
    timeout: f64, // s
}

/// None on a usage error.
fn parse(mut arguments: impl Iterator<Item = String>) -> Option<Options> {
    let (mut bag, mut out, mut mode) = (String::new(), String::new(), String::new());
    let (mut legs, mut domain, mut timeout) = (3, 98, 300.0);
    while let Some(key) = arguments.next() {
        let value = arguments.next()?;
        match key.as_str() {
            "--bag" => bag = value,
            "--out" => out = value,
            "--legs" => legs = args::integer(&value).ok()?,
            "--timeout" => timeout = args::real(&value).ok()?,
            "--stamp-mode" => mode = value,
            "--domain" => domain = args::integer(&value).ok()?,
            _ => return None,
        }
    }
    if legs < 2
        || timeout.is_nan()
        || timeout <= 0.0
        || !(0..=232).contains(&domain)
        || !["", NOW, FIRST_SAMPLE].contains(&mode.as_str())
    {
        return None;
    }
    if out.is_empty() {
        out = chrono::Local::now()
            .format("scan_timing_%Y%m%d_%H%M%S")
            .to_string();
    }
    Some(Options {
        bag,
        out: out.into(),
        mode,
        legs: usize::try_from(legs).ok()?,
        domain: u32::try_from(domain).ok()?,
        timeout,
    })
}

fn system_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |since| since.as_nanos() as i64)
}

fn pose(m: &Odometry) -> Pose {
    Pose {
        stamp: nanoseconds(&m.header.stamp),
        x: m.pose.pose.position.x,
        y: m.pose.pose.position.y,
        vx: m.twist.twist.linear.x,
        vy: m.twist.twist.linear.y,
    }
}

/// Returns the message if it is one the replay publishes.
fn ingest(
    recording: &mut Recording,
    topic: &str,
    data: &[u8],
    received: i64,
) -> Result<Option<Odometry>> {
    let arrivals = recording.arrivals.entry(topic.into()).or_default();
    arrivals.push(received);
    match topic {
        "/odom" | "/scan_odom" => {
            let m: Odometry = cdr::deserialize(data)?;
            if topic == "/odom" {
                recording.add_odom(pose(&m));
            } else {
                recording.add_scan(pose(&m));
            }
            return Ok(Some(m));
        }
        "/scan_odom/quality" => {
            let m: DiagnosticArray = cdr::deserialize(data)?;
            let good = m
                .status
                .first()
                .is_some_and(|status| status.level == DiagnosticStatus::OK);
            recording.good.insert(nanoseconds(&m.header.stamp), good);
        }
        "/joint_states" => {
            let m: JointState = cdr::deserialize(data)?;
            let head = m.name.iter().position(|name| name == "headlink");
            if let Some(&yaw) = head.and_then(|i| m.position.get(i)) {
                recording.head.push(Head {
                    stamp: nanoseconds(&m.header.stamp),
                    yaw,
                });
            }
        }
        _ => {}
    }
    Ok(None)
}

fn describe(leg: &Leg) -> String {
    format!(
        "{}, {:.1} m, peak {:.1} m/s: {}",
        if leg.forward { "forward" } else { "back" },
        leg.distance,
        leg.peak,
        if leg.counted() {
            "counted".into()
        } else {
            format!("not counted, {}", leg.problem)
        }
    )
}

fn describe_mode(mode: &str) -> &'static str {
    if mode == NOW {
        "now() before the read (stamp_from_first_sample false)"
    } else {
        "the sweep's first sample (stamp_from_first_sample true)"
    }
}

fn stamp_mode(node: &Node, interrupt: &Interrupt, options: &Options) -> Result<String> {
    let client = node.create_client::<GetParameters>("/sllidar_node/get_parameters")?;
    let wait = |ready: &mut dyn FnMut() -> Result<bool>| -> Result<bool> {
        let begin = Instant::now();
        while begin.elapsed() < Duration::from_secs(3) && !interrupt.is_set() {
            if ready()? {
                return Ok(true);
            }
            thread::sleep(Duration::from_millis(10));
        }
        Ok(false)
    };
    let mut read = None;
    if wait(&mut || Ok(client.service_is_ready()?))? {
        let mut response: Promise<GetParameters_Response> = client.call(GetParameters_Request {
            names: vec!["stamp_from_first_sample".into()],
        })?;
        wait(&mut || {
            if let Some(response) = response.try_recv()? {
                let first_sample = response
                    .values
                    .first()
                    .is_some_and(|v| v.type_ == ParameterType::PARAMETER_BOOL && v.bool_value);
                read = Some(if first_sample { FIRST_SAMPLE } else { NOW });
            }
            Ok(read.is_some())
        })?;
    }
    match read {
        None if options.mode.is_empty() => Err(
            "cannot read stamp_from_first_sample from /sllidar_node, and the \
             offset only holds for one stamp mode; is the lidar driver running?"
                .into(),
        ),
        Some(read) if !options.mode.is_empty() && read != options.mode => Err(format!(
            "--stamp-mode {}, but /sllidar_node uses {read}",
            options.mode
        )
        .into()),
        read => Ok(read.unwrap_or(&options.mode).into()),
    }
}

struct Arrival {
    topic: &'static str,
    data: std::result::Result<Vec<u8>, String>,
    received: i64, // ns
    write: fn(&mut bag::Writer, &str, &[u8], i64) -> Result,
}

fn forward<T: rosidl_runtime_rs::Message>(
    worker: &Worker<Sender<Arrival>>,
    topic: &'static str,
    qos: QoSProfile,
) -> Result<WorkerSubscription<T, Sender<Arrival>>> {
    Ok(worker.create_subscription(
        topic.qos(qos),
        move |arrivals: &mut Sender<Arrival>, message: T| {
            let arrival = Arrival {
                topic,
                received: system_ns(),
                data: cdr::serialize(&message).map_err(|e| e.to_string()),
                write: bag::Writer::write_raw::<T>,
            };
            arrivals.send(arrival).ok();
        },
    )?)
}

fn record(node: &Node, interrupt: &Interrupt, options: &Options, path: &str, mode: &str) -> Result {
    let custom_data = BTreeMap::from([(MODE_KEY.into(), mode.into())]);
    let mut writer = bag::Writer::create(path, custom_data)?;
    let (sender, arrivals) = channel();
    let worker = node.create_worker(sender);
    let qos = QoSProfile::topics_default().keep_last(200).best_effort();
    let latched = QoSProfile::topics_default()
        .keep_last(100)
        .transient_local();
    // /scan, TF and joints are for matching the bag's scans again later.
    let _subscriptions = (
        forward::<LaserScan>(&worker, "/scan", qos)?,
        forward::<Odometry>(&worker, "/scan_odom", qos)?,
        forward::<DiagnosticArray>(&worker, "/scan_odom/quality", qos)?,
        forward::<Odometry>(&worker, "/odom", qos)?,
        forward::<Odometry>(&worker, "/localization/odom", qos)?,
        forward::<JointState>(&worker, "/joint_states", qos)?,
        forward::<TFMessage>(&worker, "/tf", qos)?,
        forward::<TFMessage>(&worker, "/tf_static", latched)?,
    );

    println!("Recording to {path}. Waiting for topics; keep the robot parked.");
    let mut recording = Recording::default();
    let begin = Instant::now();
    let elapsed = || begin.elapsed().as_secs_f64();
    let mut shown = String::new();
    let mut announced = 0;
    let mut ready = false;
    let (mut looked, mut warned) = (0.0, None);
    while !interrupt.is_set() && elapsed() < options.timeout {
        if let Ok(arrival) = arrivals.recv_timeout(Duration::from_millis(100)) {
            let data = arrival.data?;
            (arrival.write)(&mut writer, arrival.topic, &data, arrival.received)?;
            ingest(&mut recording, arrival.topic, &data, arrival.received)?;
        }
        if elapsed() - looked < 0.5 || elapsed() < 2.0 {
            continue;
        }
        looked = elapsed();
        let to = system_ns();
        let missing = timing::missing_topics(&recording, to - 2_000_000_000, to);
        if !missing.is_empty() {
            if warned.is_none_or(|at| elapsed() - at > 5.0) {
                warned = Some(elapsed());
                println!("WAITING for {}", missing.join(", "));
            }
            shown.clear();
            continue;
        }
        warned = None;
        if !ready {
            ready = true;
            println!(
                "All topics arriving. Keep the head still. By remote, drive straight legs of \
                 at least 2 m at 2 m/s or more, forward then back along one line, starting and \
                 stopping hard. Stand still 1 s between legs."
            );
            if recording.head.is_empty() {
                println!("No headlink on /joint_states: head motion is NOT checked.");
            }
        }
        let legs = timing::find_legs(&recording);
        while let Some(leg) = legs.get(announced).filter(|leg| !leg.pending) {
            announced += 1;
            println!("Leg {announced}: {}", describe(leg));
        }
        let needed = |way| options.legs.saturating_sub(timing::count(&legs, way));
        let (forward, back) = (needed(true), needed(false));
        let status = format!("Still needed: {forward} forward, {back} back");
        if status != shown {
            println!("{status}");
        }
        shown = status;
        if forward == 0 && back == 0 && announced == legs.len() {
            return writer.finish();
        }
    }
    println!(
        "{}",
        if interrupt.is_set() {
            "Stopped."
        } else {
            "Time is up."
        }
    );
    writer.finish()
}

#[derive(Clone)]
struct Event {
    received: i64, // ns
    scan: bool,
    message: Odometry,
}

struct Bag {
    recording: Recording,
    events: Vec<Event>,
    mode: String,
}

fn load(path: &str) -> Result<Bag> {
    let topics = [
        "/scan",
        "/scan_odom",
        "/scan_odom/quality",
        "/odom",
        "/localization/odom",
        "/joint_states",
    ];
    let mut raw = bag::read(path, &topics)?;
    let mut recording = Recording::default();
    let mut events = Vec::new();
    for m in raw.messages {
        if let Some(message) = ingest(&mut recording, &m.topic, &m.data, m.received)? {
            events.push(Event {
                received: m.received,
                scan: m.topic == "/scan_odom",
                message,
            });
        }
    }
    events.sort_by_key(|event| event.received);
    Ok(Bag {
        recording,
        events,
        mode: raw.custom_data.remove(MODE_KEY).unwrap_or_default(),
    })
}

struct Replay {
    node: Node,
    interrupt: Interrupt,
    odom: Publisher<Odometry>,
    scan: Publisher<Odometry>,
    fused: Receiver<Pose>,
    _subscription: WorkerSubscription<Odometry, Sender<Pose>>,
    _spinner: Spinner,
}

impl Replay {
    fn new() -> Result<Self> {
        let interrupt = Interrupt::install()?;
        let executor = Context::new([], InitOptions::new())?.create_basic_executor();
        let node = executor.create_node("scan_timing_replay")?;
        let (sender, fused) = channel();
        let subscription = node.create_worker(sender).create_subscription(
            "/localization/odom".keep_last(1000),
            |poses: &mut Sender<Pose>, m: Odometry| {
                poses.send(pose(&m)).ok();
            },
        )?;
        Ok(Self {
            odom: node.create_publisher("/odom".keep_last(10))?,
            scan: node.create_publisher("/scan_odom".keep_last(10))?,
            node,
            interrupt,
            fused,
            _subscription: subscription,
            _spinner: Spinner::start(executor),
        })
    }

    fn require_empty_domain(&self, domain: u32) -> Result {
        thread::sleep(Duration::from_secs(1));
        for other in self.node.get_node_names()? {
            let name = format!("{}/{}", other.namespace.trim_end_matches('/'), other.name);
            if name != self.node.fully_qualified_name() && !name.starts_with("/_") {
                return Err(format!(
                    "ROS domain {domain} is in use by {name}; pick an empty one with --domain"
                )
                .into());
            }
        }
        Ok(())
    }

    /// Must turn the fix on exactly as localization.launch.py does.
    fn start_nodes(&self, seed: &Odometry, offset: Option<f64>, logs: &Path) -> Result<[Child; 3]> {
        let own = ament::prefix("sentry_localization")?.join("lib/sentry_localization");
        let config = ament::share("sentry_localization")?.join("config");
        let mut adapter = Command::new(own.join("passthrough_odom_publisher"));
        adapter.args(["--ros-args", "-r", "__node:=scan_navigation_publisher"]);
        adapter.args(["-p", "continue_navigation:=true"]);
        for remap in [
            "/odom:=/scan_odom",
            "/localization/odom:=/localization/scan_odom",
            "/localization/anchor_odom:=/localization/odom",
        ] {
            adapter.args(["-r", remap]);
        }
        for name in ["red_start_x", "red_start_y", "blue_start_x", "blue_start_y"] {
            adapter.args(["-p", &format!("{name}:=0.0")]);
        }
        let start = &seed.pose.pose.position;
        let state = format!("{:.6}, {:.6}{}", start.x, start.y, ", 0.0".repeat(13));
        let filter = ament::prefix("robot_localization")?.join("lib/robot_localization/ekf_node");
        let mut ekf = Command::new(filter);
        ekf.args(["--ros-args", "-r", "__node:=ekf_filter_node"]);
        ekf.arg("--params-file").arg(config.join("ekf.yaml"));
        ekf.args(["-r", "odometry/filtered:=/localization/odom"]);
        ekf.args(["-p", &format!("initial_state:=[{state}]")]);
        if let Some(offset) = offset {
            adapter.args(["-p", &format!("stamp_offset_s:={offset:.6}")]);
            ekf.arg("--params-file")
                .arg(config.join("ekf_late_scan.yaml"));
        }
        let suffix = if offset.is_some() { "on" } else { "off" };
        let child = |name, log, command: &mut Command| {
            Child::start(
                name,
                command,
                &logs.join(format!("{log}_{suffix}.log")),
                Signal::SIGKILL,
                Duration::from_secs(3),
            )
        };
        Ok([
            child("passthrough_odom_publisher", "adapter", &mut adapter)?,
            child(
                "ekf_input_publisher",
                "ekf_input",
                &mut Command::new(own.join("ekf_input_publisher")),
            )?,
            child("ekf_node", "ekf", &mut ekf)?,
        ])
    }

    fn check(&self, children: &mut [Child]) -> Result {
        self.interrupt.check()?;
        for child in children {
            if !child.running() {
                return Err(format!("replay: {} exited", child.name()).into());
            }
        }
        Ok(())
    }

    fn connected(&self) -> Result<bool> {
        Ok(self.odom.get_subscription_count()? > 0
            && self.scan.get_subscription_count()? > 0
            && self.node.count_publishers("/localization/odom")? > 0
            && self.node.count_subscriptions("/localization/ekf_input")? >= 1
            && self.node.count_subscriptions("/localization/scan_odom")? >= 1
            && self.node.count_subscriptions("/localization/odom")? >= 2)
    }

    fn run(&self, events: &[Event], offset: Option<f64>, logs: &Path) -> Result<Vec<Pose>> {
        const STEP: Duration = Duration::from_millis(50);
        let first = events.first().ok_or("replay: no events")?;
        // Leftover nodes would count as this run's; DDS drops them after its 20 s lease.
        let begin = Instant::now();
        while self.odom.get_subscription_count()? > 0
            || self.scan.get_subscription_count()? > 0
            || self.node.count_publishers("/localization/odom")? > 0
        {
            if self.interrupt.is_set() || begin.elapsed() > Duration::from_secs(25) {
                return Err("replay: the previous run's nodes are still there".into());
            }
            thread::sleep(STEP);
        }
        let mut children = self.start_nodes(&first.message, offset, logs)?;
        let begin = Instant::now();
        while !self.connected()? {
            self.check(&mut children)?;
            if begin.elapsed() > Duration::from_secs(20) {
                return Err("replay: the scan adapter and EKF did not connect in 20 s".into());
            }
            thread::sleep(STEP);
        }
        self.fused.try_iter().for_each(drop);
        let shift = system_ns() + 200_000_000 - first.received;
        for event in events {
            let early = event.received + shift - system_ns();
            thread::sleep(Duration::from_nanos(u64::try_from(early).unwrap_or(0)));
            self.check(&mut children)?;
            let mut m = event.message.clone();
            m.header.stamp = stamp(nanoseconds(&m.header.stamp) + shift);
            let publisher = if event.scan { &self.scan } else { &self.odom };
            publisher.publish(m)?;
        }
        thread::sleep(Duration::from_millis(500));
        self.check(&mut children)?;
        Ok(self
            .fused
            .try_iter()
            .map(|p| Pose {
                stamp: p.stamp - shift,
                ..p
            })
            .collect())
    }
}

/// The counted legs' events, after 3 s parked for the filter to settle.
fn stretch(bag: &Bag, legs: &[Leg]) -> Option<Vec<Event>> {
    let base = bag.recording.odom.first()?.stamp;
    let first = legs.iter().find(|leg| leg.counted())?;
    let last = legs.iter().rfind(|leg| leg.counted())?;
    let from = base + ((first.start - 0.4) * 1e9).round() as i64;
    let to = base + ((last.end + 0.7) * 1e9).round() as i64;
    let driven: Vec<&Event> = bag
        .events
        .iter()
        .filter(|event| (from..=to).contains(&nanoseconds(&event.message.header.stamp)))
        .collect();
    let mut out = Vec::new();
    for (scan, period) in [(false, 11_111_111), (true, 88_000_000)] {
        let earliest = driven.iter().find(|event| event.scan == scan)?;
        for back in (1..=3_000_000_000 / period).rev() {
            let mut copy = (*earliest).clone();
            copy.received -= back * period;
            let header = &mut copy.message.header;
            header.stamp = stamp(nanoseconds(&header.stamp) - back * period);
            copy.message.twist.twist.linear.x = 0.0;
            copy.message.twist.twist.linear.y = 0.0;
            out.push(copy);
        }
    }
    out.extend(driven.into_iter().cloned());
    out.sort_by_key(|event| event.received);
    // Its position seeds the filter.
    let odom = out.iter().position(|event| !event.scan)?;
    out.drain(..odom);
    Some(out)
}

#[derive(Default)]
struct Score {
    forward: f64, // m
    back: f64,    // m
    worst: f64,   // m
    speed: f64,   // m/s
}

fn score(bag: &Bag, legs: &[Leg], fused: &[Pose]) -> Result<Score> {
    let mut out = Score::default();
    let mut counted = 0.0;
    for leg in legs.iter().filter(|leg| leg.counted()) {
        let error = timing::along_track_error(&bag.recording, leg, fused);
        if !error.is_finite() {
            return Err("replay: the EKF gave no position for a counted leg".into());
        }
        let way = if leg.forward {
            &mut out.forward
        } else {
            &mut out.back
        };
        *way += error / timing::count(legs, leg.forward) as f64;
        out.worst = out.worst.max(error.abs());
        out.speed += leg.peak;
        counted += 1.0;
    }
    out.speed /= counted;
    Ok(out)
}

struct Report(Option<File>);

impl Report {
    fn create(directory: &Path) -> Self {
        Self(File::create(directory.join("result.txt")).ok())
    }

    fn line(&mut self, text: &str) {
        println!("{text}");
        if let Some(file) = &mut self.0 {
            writeln!(file, "{text}").ok();
        }
    }

    fn fail(&mut self, reason: &str) -> ExitCode {
        self.line(&format!("FAIL: {reason}"));
        self.line("No offset was measured. Leave scan_pose_time_offset_s unset.");
        ExitCode::from(1)
    }
}

/// An error is the reason no offset was measured.
fn measure(options: &Options, report: &mut Report) -> Result {
    let path = &options.bag;
    let bag = load(path).map_err(|e| format!("cannot read {path}: {e}"))?;
    if !options.mode.is_empty() && !bag.mode.is_empty() && options.mode != bag.mode {
        return Err(format!(
            "--stamp-mode {}, but the bag was recorded with {}",
            options.mode, bag.mode
        )
        .into());
    }
    let mode = if bag.mode.is_empty() {
        &options.mode
    } else {
        &bag.mode
    };
    let recording = &bag.recording;
    let times = || recording.arrivals.values();
    let from = times().filter_map(|times| times.first()).min();
    let to = times().filter_map(|times| times.last()).max();
    let (Some(&from), Some(&to)) = (from, to) else {
        return Err("the bag holds none of the topics".into());
    };
    let missing = timing::missing_topics(recording, from, to.max(from + 1));
    if !missing.is_empty() {
        return Err(format!("missing or too slow in the bag: {}", missing.join(", ")).into());
    }
    if mode.is_empty() {
        return Err(
            "the bag does not say how the lidar stamped its scans; pass --stamp-mode \
             now or first_sample if you know"
                .into(),
        );
    }
    report.line(&format!("Lidar stamp: {}", describe_mode(mode)));
    if recording.head.is_empty() {
        report.line("Head motion was not checked: no headlink joint.");
    }
    let legs = timing::find_legs(recording);
    for (i, leg) in legs.iter().enumerate() {
        report.line(&format!("Leg {}: {}", i + 1, describe(leg)));
    }
    let verdict = timing::judge(recording, &legs, options.legs);
    if !verdict.problem.is_empty() {
        return Err(verdict.problem.into());
    }

    let offset = (verdict.offset * 1e3).round() / 1e3;
    let events = stretch(&bag, &legs).ok_or("replay: no events")?;
    let span = events[events.len() - 1].received - events[0].received;
    println!(
        "Replaying the legs with the fix off, then on ({:.0} s)",
        2e-9 * span as f64
    );
    let replay = Replay::new()?;
    replay.require_empty_domain(options.domain)?;
    let off = score(&bag, &legs, &replay.run(&events, None, &options.out)?)?;
    let on = score(
        &bag,
        &legs,
        &replay.run(&events, Some(offset), &options.out)?,
    )?;
    // Below 2 cm the replay's own noise decides which is smaller.
    if on.worst > off.worst.max(0.02) {
        return Err(format!(
            "the replay is no better with the fix on (worst leg {:.3} m) than off ({:.3} m)",
            on.worst, off.worst
        )
        .into());
    }

    report.line(&format!(
        "PASS: rf2o positions are true {:.1} +- {:.1} ms (95%) after their scan stamp; \
         forward {:.1} ms, back {:.1} ms",
        1e3 * verdict.offset,
        1e3 * verdict.uncertainty,
        1e3 * verdict.forward,
        1e3 * verdict.back
    ));
    report.line(&format!(
        "Replay, mean distance the EKF runs ahead (+) or behind (-) at {:.1} m/s:",
        on.speed
    ));
    for (name, value) in [("off", &off), ("on ", &on)] {
        report.line(&format!(
            "  fix {name}  forward {:.3} m, back {:.3} m, worst leg {:.3} m",
            value.forward, value.back, value.worst
        ));
    }
    report.line(
        "CHECK FIRST: wheels that slip at each start and slip back at each stop look like a \
         delay (1 cm at 2.5 m/s reads as 4 ms). Neither the uncertainty nor the replay shows it. \
         Repeat the test at another speed or on another surface; use the number only if both \
         agree.",
    );
    report.line(
        "ONE HEADING: DO NOT USE this number alone. rf2o's timing depends on which way the lidar \
         faces the walls, so one heading can be about 8 ms from the mean. Repeat with the robot \
         turned 90, 180 and 270 degrees, and use only the mean of the four results.",
    );
    report.line(&format!(
        "This heading's result (not applied): scan_pose_time_offset_s:={offset:.3}"
    ));
    report.line(&format!(
        "It holds only while the lidar is stamped by {}. Once four headings are averaged, add \
         the mean to AUTO_LAUNCH_ARGS in /etc/thornbots/launch.env and restart the stack.",
        describe_mode(mode)
    ));
    Ok(())
}

fn record_drive(options: &Options, path: &str) -> Result<String> {
    let interrupt = Interrupt::install()?;
    let executor = Context::new([], InitOptions::new())?.create_basic_executor();
    let node = executor.create_node("scan_timing_test")?;
    let _spinner = Spinner::start(executor);
    let mode = stamp_mode(&node, &interrupt, options)?;
    println!("Lidar stamp: {}", describe_mode(&mode));
    record(&node, &interrupt, options, path, &mode)?;
    Ok(mode)
}

/// Ends in exec, not a call: Fast DDS reads its profile once per process, and the replay needs
/// its own.
fn live(options: &Options, program: &str) -> Result<ExitCode> {
    let path = options.out.join("bag").display().to_string();
    let mode = match record_drive(options, &path) {
        Ok(mode) => mode,
        Err(error) => return Ok(Report::create(&options.out).fail(&error.to_string())),
    };
    let error = Command::new("/proc/self/exe")
        .arg0(program)
        .args(["--bag", &path])
        .arg("--out")
        .arg(&options.out)
        .args(["--legs", &options.legs.to_string()])
        .args(["--stamp-mode", &mode])
        .args(["--domain", &options.domain.to_string()])
        .exec();
    Err(format!("cannot restart to measure; run it with --bag {path}: {error}").into())
}

fn offline(options: &Options) -> Result<ExitCode> {
    // Nothing the replay publishes may reach a robot: its own domain, this machine only.
    let share = ament::share("sentry_localization")?;
    std::env::set_var("ROS_DOMAIN_ID", options.domain.to_string());
    std::env::set_var(
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        share.join("config/fastdds_no_shm_local.xml"),
    );
    std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", "SYSTEM_DEFAULT");
    std::env::remove_var("ROS_LOCALHOST_ONLY"); // it would override the range above
    let mut report = Report::create(&options.out);
    Ok(match measure(options, &mut report) {
        Ok(()) => ExitCode::SUCCESS,
        Err(reason) => report.fail(&reason.to_string()),
    })
}

fn run(options: &Options, program: &str) -> Result<ExitCode> {
    fs::create_dir_all(&options.out)?;
    let code = if options.bag.is_empty() {
        live(options, program)?
    } else {
        offline(options)?
    };
    println!("Files: {}", std::path::absolute(&options.out)?.display());
    Ok(code)
}

fn main() -> ExitCode {
    let mut arguments = std::env::args();
    let program = arguments.next().unwrap_or_default();
    let Some(options) = parse(arguments) else {
        eprint!("{USAGE}");
        return ExitCode::from(2);
    };
    run(&options, &program).unwrap_or_else(|error| {
        eprintln!("scan_timing_test: {error}");
        ExitCode::from(2)
    })
}
