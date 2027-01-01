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
//! Gates navigation and localization processes on referee team assignment.

use std::fs::File;
use std::path::Path;
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rclrs::*;
use ros_env::dji_serial_bridge::msg::RefSysStatus;
use ros_env::geometry_msgs::msg::PoseWithCovarianceStamped;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::robot_localization::srv::{SetPose, SetPose_Request, SetPose_Response};
use ros_env::std_srvs::srv::{Empty, Empty_Request, Empty_Response};
use sentry_nodes::map_image::os_message;
use sentry_nodes::seeded_ekf::arguments::{self, Backend, Options, Refused, HELP};
use sentry_nodes::seeded_ekf::command::{self, Correction, Start};
use sentry_nodes::seeded_ekf::seed::{self, initial_state, Reading, SeedGate, Step, WAIT};
use sentry_nodes::seeded_ekf::supervise::{end, End, Supervised};
use signal_hook::consts::{SIGCHLD, SIGINT, SIGKILL, SIGTERM};
use signal_hook::iterator::Signals;
use thornbots_ros::node::{self, Result};

/// m^2; above mcb_relay's limit (0.35 m std-dev), so this lagging position corrects nothing.
const RESTART_VARIANCE: f64 = 0.25;
const STOPPED: &str = "stopped before the EKF started";
const POLL: Duration = Duration::from_millis(100);

enum Event {
    Signal(i32),
    /// `now` is ROS time in ns, taken on arrival.
    Team {
        robot_id: u8,
        blue: bool,
        now: i64,
    },
    Odom {
        odom: Box<Odometry>,
        now: i64,
    },
    Velocity(Box<Odometry>),
    Published,
    Correction(Box<PoseWithCovarianceStamped>),
    Answered(u64),
}

fn reading(odom: &Odometry) -> Reading {
    Reading {
        stamp: node::nanoseconds(&odom.header.stamp),
        x: odom.pose.pose.position.x,
        y: odom.pose.pose.position.y,
    }
}

/// The next event, or None after `timeout`.
fn next(events: &Receiver<Event>, timeout: Duration) -> Option<Event> {
    match events.recv_timeout(timeout) {
        Ok(event) => Some(event),
        Err(RecvTimeoutError::Timeout) => None,
        Err(RecvTimeoutError::Disconnected) => {
            thread::sleep(timeout);
            None
        }
    }
}

/// A node that takes none of our command line, which is the child's.
fn create_node(name: &str, use_sim_time: bool) -> Result<(Executor, Node)> {
    let executor = Context::new([], InitOptions::default())?.create_basic_executor();
    let clock = format!("use_sim_time:={use_sim_time}");
    let node = executor.create_node(name.arguments(["--ros-args", "-p", clock.as_str()]))?;
    Ok((executor, node))
}

/// Spins an executor until dropped.
struct Spinning {
    commands: Arc<ExecutorCommands>,
    thread: Option<JoinHandle<()>>,
}

impl Spinning {
    fn start(mut executor: Executor) -> Self {
        let commands = Arc::clone(executor.commands());
        let thread = thread::spawn(move || {
            for error in executor.spin(SpinOptions::default()) {
                eprintln!("seeded_ekf: {error}");
            }
        });
        Self {
            commands,
            thread: Some(thread),
        }
    }
}

impl Drop for Spinning {
    fn drop(&mut self) {
        let Some(thread) = self.thread.take() else {
            return;
        };
        // A halt sent before the spin begins is lost.
        while !thread.is_finished() {
            self.commands.halt_spinning();
            thread::sleep(Duration::from_millis(5));
        }
        let _ = thread.join();
    }
}

struct Wrapper {
    options: Options,
    events: Receiver<Event>,
    sender: Sender<Event>,
    started: Instant,
}

impl Wrapper {
    fn clock(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    /// None if asked to stop.
    fn wait_for_seed(&self, resident: bool) -> Result<Option<[f64; 2]>> {
        let (executor, node) = create_node("ekf_seed_waiter", self.options.use_sim_time)?;
        let mut gate = SeedGate::new(&self.options, resident, self.clock());
        let (sender, clock) = (self.sender.clone(), node.get_clock());
        let _odom =
            node.create_subscription("/odom".sensor_data_qos(), move |odom: Odometry| {
                let now = clock.now().nsec;
                let odom = Box::new(odom);
                let _ = sender.send(Event::Odom { odom, now });
            })?;
        let _team = if gate.requires_team() {
            let (sender, clock) = (self.sender.clone(), node.get_clock());
            Some(node.create_subscription(
                "/dji_serial_bridge/ref_sys".sensor_data_qos(),
                move |message: RefSysStatus| {
                    let _ = sender.send(Event::Team {
                        robot_id: message.robot_id,
                        blue: message.is_on_blue_team,
                        now: clock.now().nsec,
                    });
                },
            )?)
        } else {
            None
        };
        log_info!(
            &*node,
            "Waiting for {} before starting process",
            gate.requirement()
        );
        let _spinning = Spinning::start(executor);
        loop {
            if let Some(seed) = gate.seed() {
                return Ok(Some(seed));
            }
            let remaining = match gate.step(self.clock()) {
                Step::Wait(remaining) => Duration::from_secs_f64(remaining),
                Step::Complain(text) => {
                    log_error!(&*node, "{text}");
                    continue;
                }
                Step::GiveUp(text) => {
                    log_error!(&*node, "{text}");
                    return Err(text.into());
                }
            };
            match next(&self.events, POLL.min(remaining)) {
                Some(Event::Signal(signal @ (SIGINT | SIGTERM))) => return stopped(signal),
                Some(Event::Team {
                    robot_id,
                    blue,
                    now,
                }) => gate.on_team(robot_id, blue, now),
                Some(Event::Odom { odom, now }) => {
                    if let Some(text) = gate.on_odom(&reading(&odom), now, self.clock()) {
                        log_error!(&*node, "{text}");
                    }
                }
                _ => {}
            }
        }
    }

    /// None if asked to stop.
    fn last_correction(&self) -> Result<Option<Start>> {
        let (executor, node) = create_node("amcl_resume_gate", self.options.use_sim_time)?;
        let sender = self.sender.clone();
        let _correction = node.create_subscription(
            "/localization/map_correction"
                .keep_last(1)
                .reliable()
                .transient_local(),
            move |message: PoseWithCovarianceStamped| {
                let _ = sender.send(Event::Correction(Box::new(message)));
            },
        )?;
        let _spinning = Spinning::start(executor);
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            if Instant::now() >= deadline {
                return Ok(Some(Start::Resume(None)));
            }
            match next(&self.events, POLL) {
                Some(Event::Signal(signal @ (SIGINT | SIGTERM))) => return stopped(signal),
                Some(Event::Correction(message)) => {
                    let (pose, c) = (&message.pose.pose, &message.pose.covariance);
                    let yaw = 2.0 * pose.orientation.z.atan2(pose.orientation.w);
                    let correction = Correction {
                        pose: [pose.position.x, pose.position.y, yaw],
                        covariance: [0, 1, 5, 6, 7, 11, 30, 31, 35].map(|i| c[i]),
                        stamp: node::nanoseconds(&message.header.stamp),
                    };
                    let correction = Some(correction).filter(Correction::is_finite);
                    return Ok(Some(Start::Resume(correction)));
                }
                _ => {}
            }
        }
    }

    /// Passes a signal on to the child.
    fn forward(child: &mut Supervised, event: &Option<Event>) {
        if let Some(Event::Signal(signal @ (SIGINT | SIGTERM))) = event {
            child.forward(*signal);
        }
    }

    /// Gives a restarted EKF the scan odometry's position, then enables it.
    fn resume_navigation(&self, child: &mut Supervised) -> Result {
        let (executor, node) = create_node("ekf_restart_gate", self.options.use_sim_time)?;
        let set_pose = node.create_client::<SetPose>("/set_pose")?;
        let enable = node.create_client::<Empty>("/enable")?;
        let sender = self.sender.clone();
        let _velocity = node.create_subscription(
            "/localization/ekf_input".keep_last(10),
            move |odom: Odometry| {
                let _ = sender.send(Event::Velocity(Box::new(odom)));
            },
        )?;
        let (sender, clock) = (self.sender.clone(), node.get_clock());
        let _scan = node.create_subscription(
            "/localization/scan_odom".keep_last(10),
            move |odom: Odometry| {
                let now = clock.now().nsec;
                let odom = Box::new(odom);
                let _ = sender.send(Event::Odom { odom, now });
            },
        )?;
        let sender = self.sender.clone();
        let _output =
            node.create_subscription("/localization/odom".keep_last(10), move |_: Odometry| {
                let _ = sender.send(Event::Published);
            })?;
        log_warn!(
            &*node,
            "EKF restarted: continuing from /localization/scan_odom"
        );
        let _spinning = Spinning::start(executor);
        let wait = Duration::from_secs_f64(WAIT);
        let timeout = Duration::from_secs(1);
        let mut deadline = Instant::now() + wait;
        let mut velocity = None;
        let mut calls = 0;
        // The unanswered call and when it was made.
        let mut request: Option<(u64, Instant)> = None;
        let (mut enabling, mut enabled, mut publishing) = (false, false, false);
        while child.status()?.is_none() && !child.is_stopping() {
            let event = next(&self.events, POLL);
            Self::forward(child, &event);
            let mut answered = false;
            match event {
                Some(Event::Velocity(odom)) => velocity = Some(odom),
                // An earlier one is the old EKF exiting.
                Some(Event::Published) => publishing = enabled,
                Some(Event::Answered(call)) => {
                    answered = request.is_some_and(|(waiting, _)| waiting == call);
                }
                Some(Event::Odom { odom, now }) if request.is_none() => {
                    let pose = velocity
                        .as_deref()
                        .and_then(|velocity| current_pose(&odom, velocity, now));
                    if let Some(pose) = pose.filter(|_| set_pose.service_is_ready() == Ok(true)) {
                        calls += 1;
                        let (sender, call) = (self.sender.clone(), calls);
                        drop(set_pose.call_then(pose, move |_: SetPose_Response| {
                            let _ = sender.send(Event::Answered(call));
                        })?);
                        request = Some((call, Instant::now()));
                    }
                }
                _ => {}
            }
            if enabled && publishing {
                log_info!(&*node, "Navigation continues after the EKF restart");
                return Ok(());
            }
            if answered {
                enabled = enabled || enabling;
                enabling = !enabled;
                request = None;
                if enabling {
                    calls += 1;
                    let (sender, call) = (self.sender.clone(), calls);
                    drop(enable.call_then(
                        Empty_Request::default(),
                        move |_: Empty_Response| {
                            let _ = sender.send(Event::Answered(call));
                        },
                    )?);
                    request = Some((call, Instant::now()));
                }
            } else if request.is_some_and(|(_, sent)| sent.elapsed() > timeout) {
                request = None;
                enabling = false;
            }
            if Instant::now() >= deadline {
                deadline = Instant::now() + wait;
                log_error!(
                    &*node,
                    "NAVIGATION UNAVAILABLE: the EKF restarted and no /localization/scan_odom \
                     continues the old position. The rest of the stack keeps running. Restart the \
                     stack with the robot at the team start and the MCB rebooted there"
                );
            }
        }
        Ok(())
    }

    /// Records the child's first output, so that a respawn resumes instead of starting over.
    fn mark_once_published(&self, child: &mut Supervised, marker: &str) -> Result {
        let (executor, node) = create_node("seed_marker_gate", self.options.use_sim_time)?;
        let sender = self.sender.clone();
        let (_amcl, _ekf);
        if self.options.backend == Some(Backend::Amcl) {
            _amcl = node.create_subscription(
                "/amcl_pose".keep_last(1).reliable().transient_local(),
                move |_: PoseWithCovarianceStamped| {
                    let _ = sender.send(Event::Published);
                },
            )?;
        } else {
            _ekf = node.create_subscription(
                "/localization/odom".keep_last(10),
                move |_: Odometry| {
                    let _ = sender.send(Event::Published);
                },
            )?;
        }
        let _spinning = Spinning::start(executor);
        let mut exited_at: Option<Instant> = None;
        while !child.is_stopping() {
            // Once more after an exit, for queued output.
            if exited_at.is_some_and(|t| t.elapsed() >= POLL) {
                break;
            }
            if exited_at.is_none() && child.status()?.is_some() {
                exited_at = Some(Instant::now());
            }
            let event = next(&self.events, POLL);
            Self::forward(child, &event);
            if matches!(event, Some(Event::Published)) {
                create_marker(marker)?;
                break;
            }
        }
        Ok(())
    }

    fn run(&self) -> Result<End> {
        let options = &self.options;
        let executable = command::executable(options.backend)?;
        if options.known_team.is_some() && options.backend.is_some() {
            refuse("--known-team is for the EKF; the map backend waits for the referee");
        }
        let marker = seed::marker(options);
        let restarted = marker.as_ref().is_some_and(|m| Path::new(m).exists());
        let start = match (restarted, options.backend, options.known_team) {
            (true, Some(Backend::Amcl), _) => self.last_correction()?,
            (true, Some(_), _) => refuse("only AMCL can resume; leave another backend dead"),
            (true, None, _) => Some(Start::Disabled),
            (false, _, Some(blue)) => Some(Start::At(options.starts.of(blue))),
            (false, backend, None) => {
                let resident = backend.is_none() && marker.is_some();
                self.wait_for_seed(resident)?.map(Start::At)
            }
        };
        let Some(start) = start else {
            eprintln!("seeded_ekf: {STOPPED}");
            return Ok(End::Exit(0));
        };
        let mut child = Supervised::spawn(&executable, &command::arguments(options, &start))
            .map_err(|e| python_error(&e, &executable))?;
        match (&start, marker) {
            (Start::Disabled, _) => self.resume_navigation(&mut child)?,
            (Start::At(_), Some(marker)) if options.backend != Some(Backend::Slam) => {
                self.mark_once_published(&mut child, &marker)?;
            }
            _ => {}
        }
        loop {
            if let Some(status) = child.status()? {
                return Ok(end(status, child.is_stopping()));
            }
            // SIGCHLD wakes us; the timeout is only a fallback.
            let event = next(&self.events, Duration::from_secs(1));
            Self::forward(&mut child, &event);
        }
    }
}

/// An interrupt before the child starts is a clean end; SIGTERM has always been a failure.
fn stopped<T>(signal: i32) -> Result<Option<T>> {
    if signal == SIGTERM {
        return Err(STOPPED.into());
    }
    Ok(None)
}

/// Where the robot is now: the scan's position carried forward by the wheels.
fn current_pose(scan: &Odometry, velocity: &Odometry, now: i64) -> Option<SetPose_Request> {
    let [x, y] = initial_state(&reading(scan), now)?;
    initial_state(&reading(velocity), now)?;
    let stamp = &scan.header.stamp;
    let age = now as f64 * 1e-9 - f64::from(stamp.sec) - f64::from(stamp.nanosec) * 1e-9;
    let mut request = SetPose_Request::default();
    let out = &mut request.pose;
    out.header.stamp = node::stamp(now);
    out.header.frame_id = scan.header.frame_id.clone();
    out.pose.pose.position.x = x + age * velocity.twist.twist.linear.x;
    out.pose.pose.position.y = y + age * velocity.twist.twist.linear.y;
    out.pose.pose.orientation.w = 1.0;
    for i in [0, 7] {
        out.pose.covariance[i] = RESTART_VARIANCE;
    }
    for i in [14, 21, 28, 35] {
        out.pose.covariance[i] = 1e-6;
    }
    Some(request)
}

/// An OSError as Python prints it.
fn python_error(error: &std::io::Error, path: &str) -> String {
    let code = error.raw_os_error().unwrap_or(0);
    format!("[Errno {code}] {}: '{path}'", os_message(error))
}

fn create_marker(path: &str) -> Result {
    File::create(path).map_err(|e| python_error(&e, path))?;
    Ok(())
}

/// Ends as argparse does.
fn refuse(text: &str) -> ! {
    let usage = HELP.split("\n\n").next().unwrap_or_default();
    eprintln!("{usage}\nseeded_ekf: error: {text}");
    std::process::exit(2);
}

fn watch_signals(sender: Sender<Event>) -> Result {
    let mut signals = Signals::new([SIGINT, SIGTERM, SIGCHLD])?;
    thread::spawn(move || {
        for signal in signals.forever() {
            if sender.send(Event::Signal(signal)).is_err() {
                return;
            }
        }
    });
    Ok(())
}

fn run() -> Result<End> {
    let all: Vec<String> = std::env::args_os()
        .skip(1)
        .map(|a| a.to_string_lossy().into_owned())
        .collect();
    let options = match arguments::parse(&all) {
        Ok(options) => options,
        Err(Refused::Usage(text)) => refuse(&text),
        Err(Refused::Help) => {
            print!("{HELP}");
            return Ok(End::Exit(0));
        }
    };
    let (sender, events) = channel();
    watch_signals(sender.clone())?;
    Wrapper {
        options,
        events,
        sender,
        started: Instant::now(),
    }
    .run()
}

fn main() {
    let code = match run() {
        Ok(End::Exit(code)) => code,
        Ok(End::AbortedWhileStopping) => {
            eprintln!(
                "seeded_ekf: the child aborted while being stopped before its clock started \
                 (robot_localization startup race); treating the stop as clean"
            );
            0
        }
        // No handler can be reset for SIGKILL, so a killed child has always ended us with 1.
        Ok(End::Signal(SIGKILL)) => {
            eprintln!("seeded_ekf: [Errno 22] Invalid argument");
            1
        }
        Ok(End::Signal(signal)) => {
            let _ = signal_hook::low_level::emulate_default_handler(signal);
            -signal
        }
        Err(error) => {
            eprintln!("seeded_ekf: {error}");
            1
        }
    };
    std::process::exit(code);
}
