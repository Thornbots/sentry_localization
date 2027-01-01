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
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use futures::channel::oneshot;
use rclrs::*;
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::sentry_localization::srv::{SaveMap, SaveMap_Request, SaveMap_Response};
use ros_env::slam_toolbox::srv::{
    SerializePoseGraph, SerializePoseGraph_Request, SerializePoseGraph_Response,
};
use sentry_nodes::snapshot::{self, GraphStore, Staged};
use thornbots_ros::node::{self, Result};

type Reply = oneshot::Sender<SaveMap_Response>;

fn reply(to: Reply, outcome: std::result::Result<String, String>) {
    let success = outcome.is_ok();
    let message = outcome.unwrap_or_else(|e| e);
    // Fails only when the node is going away.
    let _ = to.send(SaveMap_Response { success, message });
}

/// Sends requests to slam_toolbox and brings its answers back to the saver.
struct Backend {
    client: Client<SerializePoseGraph>,
    worker: Worker<Saver>,
}

impl Backend {
    fn is_ready(&self) -> bool {
        self.client.service_is_ready().unwrap_or(false)
    }

    fn serialize(
        &self,
        base: &Path,
        done: impl FnOnce(&mut Saver, u8) + Send + 'static,
    ) -> std::result::Result<(), String> {
        let request = SerializePoseGraph_Request {
            filename: base.display().to_string(),
        };
        let worker = Arc::clone(&self.worker);
        let answered = move |response: SerializePoseGraph_Response| {
            drop(worker.run(move |saver| done(saver, response.result)));
        };
        match self.client.call_then(request, answered) {
            Ok(_) => Ok(()),
            Err(e) => Err(e.to_string()),
        }
    }
}

/// A requested snapshot while slam_toolbox serializes its graph.
struct Explicit {
    started: Instant,
    /// None once the caller was told about a timeout.
    reply: Option<Reply>,
    staged: Staged,
    map: Arc<OccupancyGrid>,
    /// ns
    minimum_stamp: i64,
    validated: bool,
}

struct Saver {
    node: Node,
    clock: Clock,
    timeout_s: f64,
    max_age_s: f64,
    /// ns
    started_stamp: i64,
    map: Option<Arc<OccupancyGrid>>,
    explicit: Option<Explicit>,
    graphs: Option<GraphStore>,
    saved: Option<Arc<OccupancyGrid>>,
    serialize_pending: bool,
}

impl Saver {
    fn save_now(&mut self, backend: &Backend, request: SaveMap_Request, to: Reply) {
        if self.explicit.is_some() || self.serialize_pending {
            reply(to, Err("map saver busy".into()));
            return;
        }
        match self.begin_explicit(backend, &request) {
            Ok(mut explicit) => {
                explicit.reply = Some(to);
                self.explicit = Some(explicit);
            }
            Err(message) => reply(to, Err(message)),
        }
    }

    fn begin_explicit(
        &self,
        backend: &Backend,
        request: &SaveMap_Request,
    ) -> std::result::Result<Explicit, String> {
        let started = Instant::now();
        let minimum = snapshot::time(&request.minimum_stamp)?;
        if minimum <= 0 {
            return Err("minimum_stamp must identify session start/latest SLAM reset".into());
        }
        let minimum_stamp = minimum.max(self.started_stamp);
        let map = match &self.map {
            Some(map) if backend.is_ready() => Arc::clone(map),
            _ => return Err("map or serialize_map service unavailable".into()),
        };
        self.validate(&map, minimum_stamp)?;
        let staged = Staged::new(&request.directory)?;
        backend.serialize(&staged.base(), Saver::finish_explicit)?;
        Ok(Explicit {
            started,
            reply: None,
            staged,
            map,
            minimum_stamp,
            validated: request.validated,
        })
    }

    fn validate(&self, map: &OccupancyGrid, minimum: i64) -> std::result::Result<(), String> {
        snapshot::validate_map(map, minimum, self.clock.now().nsec, self.max_age_s)
    }

    fn finish_explicit(&mut self, result: u8) {
        let Some(explicit) = self.explicit.take() else {
            return;
        };
        // After a timeout the snapshot is only cleaned up.
        let Some(to) = explicit.reply else {
            return;
        };
        let outcome = if result != 0 || explicit.started.elapsed().as_secs_f64() >= self.timeout_s {
            Err("serialize_map failed or exceeded timeout".into())
        } else {
            self.validate(&explicit.map, explicit.minimum_stamp)
        };
        // Removes what is left of the stage before the caller hears about it.
        let outcome = match outcome {
            Ok(()) => explicit.staged.publish(&explicit.map, explicit.validated),
            Err(message) => {
                drop(explicit.staged);
                Err(message)
            }
        };
        reply(to, outcome);
    }

    fn check_timeout(&mut self) {
        let Some(explicit) = &mut self.explicit else {
            return;
        };
        if explicit.started.elapsed().as_secs_f64() < self.timeout_s {
            return;
        }
        if let Some(to) = explicit.reply.take() {
            let message = "serialization timed out; saver busy until backend finishes";
            reply(to, Err(message.into()));
        }
    }

    fn save_periodically(&mut self, backend: &Backend) {
        if self.explicit.is_none() && !self.serialize_pending {
            self.save_image();
            self.serialize_graph(backend);
        }
    }

    fn save_image(&mut self) {
        let (Some(map), Some(graphs)) = (&self.map, &self.graphs) else {
            return;
        };
        if self
            .saved
            .as_ref()
            .is_some_and(|saved| Arc::ptr_eq(saved, map))
        {
            return;
        }
        let started = Instant::now();
        if let Err(e) = snapshot::write_image(graphs.directory(), map) {
            log_warn!(&*self.node, "map.pgm failed: {e}");
            return;
        }
        log_info!(
            &*self.node,
            "map.pgm ok ({}x{}) in {:.2} s",
            map.info.width,
            map.info.height,
            started.elapsed().as_secs_f64()
        );
        self.saved = Some(Arc::clone(map));
    }

    fn serialize_graph(&mut self, backend: &Backend) {
        let Some(graphs) = &mut self.graphs else {
            return;
        };
        if !backend.is_ready() {
            return;
        }
        let started = Instant::now();
        let stage = match graphs.create_stage() {
            Ok(stage) => stage,
            Err(e) => {
                log_warn!(&*self.node, "cannot stage the pose graph: {e}");
                return;
            }
        };
        let base = stage.join("map");
        let done = move |saver: &mut Saver, result| saver.finish_graph(stage, started, result);
        match backend.serialize(&base, done) {
            Ok(()) => self.serialize_pending = true,
            Err(e) => log_warn!(&*self.node, "cannot call serialize_map: {e}"),
        }
    }

    fn finish_graph(&mut self, stage: PathBuf, started: Instant, result: u8) {
        self.serialize_pending = false;
        let took = started.elapsed().as_secs_f64();
        let Some(graphs) = &mut self.graphs else {
            return;
        };
        if result == 0 {
            match graphs.publish(stage.clone()) {
                Ok(()) => {
                    log_info!(&*self.node, "serialize_map ok in {took:.1} s");
                    return;
                }
                Err(e) => log_warn!(&*self.node, "pose graph not saved, keeping the last: {e}"),
            }
        } else {
            log_warn!(
                &*self.node,
                "serialize_map failed ({result}) after {took:.1} s"
            );
        }
        let _ = std::fs::remove_dir_all(stage);
    }
}

fn main() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "map_autosaver")?;
    let save_dir = node::string_param(&node, "save_dir", "/workspaces/isaac_ros-dev/maps")?;
    let period_s = node::param(&node, "period_s", 30.0)?;
    let periodic = node::param(&node, "periodic_enabled", true)?;
    let timeout_s = node::param(&node, "serialize_timeout_s", 60.0)?;
    let max_age_s = node::param(&node, "max_map_age_s", 30.0)?;
    if [timeout_s, max_age_s]
        .iter()
        .any(|v| !v.is_finite() || *v <= 0.0)
    {
        return Err("save timeouts must be finite and positive".into());
    }
    let clock = node.get_clock();
    let graphs = if periodic {
        if period_s < 0.0 {
            return Err("timer period cannot be negative".into());
        }
        let started = chrono::Local::now().format("%Y%m%d-%H%M%S").to_string();
        Some(GraphStore::create(Path::new(&save_dir).join(started))?)
    } else {
        None
    };
    let directory = graphs.as_ref().map(|g| g.directory().to_path_buf());
    let worker = node.create_worker(Saver {
        node: Arc::clone(&node),
        started_stamp: clock.now().nsec,
        clock,
        timeout_s,
        max_age_s,
        map: None,
        explicit: None,
        graphs,
        saved: None,
        serialize_pending: false,
    });
    let backend = Arc::new(Backend {
        client: node.create_client("/slam_toolbox/serialize_map")?,
        worker: Arc::clone(&worker),
    });
    let service = Arc::clone(&backend);
    let _save_now = node.create_async_service::<SaveMap, _>(
        "/map_autosaver/save_now",
        move |request: SaveMap_Request| {
            let (to, answer) = oneshot::channel();
            let backend = Arc::clone(&service);
            drop(
                service
                    .worker
                    .run(move |saver| saver.save_now(&backend, request, to)),
            );
            async move { answer.await.unwrap_or_default() }
        },
    )?;
    let _watchdog = worker.create_timer_repeating(
        Duration::from_millis(100).steady_time(),
        |saver: &mut Saver| saver.check_timeout(),
    )?;
    let _map = worker.create_subscription(
        "/map".keep_last(1).reliable().transient_local(),
        |saver: &mut Saver, map: OccupancyGrid| saver.map = Some(Arc::new(map)),
    )?;
    let _periodic = match directory {
        Some(directory) => {
            let period = Duration::from_nanos((period_s * 1e9) as u64);
            let timer =
                worker.create_timer_repeating(period.node_time(), move |saver: &mut Saver| {
                    saver.save_periodically(&backend);
                })?;
            log_info!(&*node, "saving the map to {}/map.*", directory.display());
            Some(timer)
        }
        None => None,
    };
    node::spin(executor)
}
