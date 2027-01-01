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
//! Map snapshots on disk: a reader sees a complete one or none.

use std::collections::hash_map::RandomState;
use std::fs;
use std::hash::{BuildHasher, Hasher};
use std::io::{self, ErrorKind};
use std::os::unix::fs::{symlink, DirBuilderExt};
use std::path::{Path, PathBuf};

use ros_env::builtin_interfaces::msg::Time;
use ros_env::nav_msgs::msg::OccupancyGrid;
use rustix::fs::{renameat_with, RenameFlags, CWD};
use thornbots_ros::node;

use crate::map_image::{os_message, sync_path, to_pgm, to_yaml, write_atomic};

type Result<T = ()> = std::result::Result<T, String>;

const GRAPH: [&str; 2] = ["map.posegraph", "map.data"];

/// ns
pub fn time(stamp: &Time) -> Result<i64> {
    if stamp.sec < 0 {
        return Err("cannot store a negative time point in rclcpp::Time".into());
    }
    Ok(node::nanoseconds(stamp))
}

/// `minimum` and `now` are in ns, `max_age` in s.
pub fn validate_map(map: &OccupancyGrid, minimum: i64, now: i64, max_age: f64) -> Result {
    let stamp = time(&map.header.stamp)?;
    let age = (now - stamp) as f64 / 1e9;
    if map.header.frame_id != "map" || stamp < minimum || age < 0.0 || age > max_age {
        return Err("map is stale, predates start/reset, future-dated or outside map frame".into());
    }
    let info = &map.info;
    let (p, q) = (&info.origin.position, &info.origin.orientation);
    let cells = u64::from(info.width) * u64::from(info.height);
    let valid = cells != 0
        && map.data.len() as u64 == cells
        && info.resolution > 0.0
        && info.resolution.is_finite()
        && [p.x, p.y, p.z, q.z, q.w].iter().all(|v| v.is_finite())
        && q.x == 0.0
        && q.y == 0.0
        && (q.z * q.z + q.w * q.w - 1.0).abs() <= 1e-3
        && map.data.iter().all(|v| (-1..=100).contains(v))
        && map.data.iter().any(|v| *v >= 0);
    if valid {
        Ok(())
    } else {
        Err("invalid or entirely unknown occupancy grid".into())
    }
}

fn pgm_and_yaml(map: &OccupancyGrid) -> Result<[(&'static str, Vec<u8>); 2]> {
    let info = &map.info;
    let (p, q) = (&info.origin.position, &info.origin.orientation);
    let yaml = to_yaml("map.pgm", info.resolution.into(), p.x, p.y, q.z, q.w);
    Ok([
        ("map.pgm", to_pgm(&map.data, info.width, info.height)?),
        ("map.yaml", yaml.into_bytes()),
    ])
}

/// Replaces map.pgm and map.yaml in `dir`.
pub fn write_image(dir: &Path, map: &OccupancyGrid) -> Result {
    for (name, content) in pgm_and_yaml(map)? {
        write_atomic(&dir.join(name), &content)?;
    }
    Ok(())
}

fn filesystem_error(step: &str, error: &io::Error, path: &Path) -> String {
    let message = os_message(error);
    format!("filesystem error: {step}: {message} [{}]", path.display())
}

fn create_directories(path: &Path) -> Result {
    fs::create_dir_all(path).map_err(|e| {
        let e = match e.kind() {
            ErrorKind::AlreadyExists => rustix::io::Errno::NOTDIR.into(),
            _ => e,
        };
        filesystem_error("cannot create directories", &e, path)
    })
}

fn is_nonempty_file(path: &Path) -> bool {
    fs::metadata(path).is_ok_and(|m| m.is_file() && m.len() > 0)
}

/// Absolute, without `.`, `..` or repeated slashes. Like C++'s lexically_normal it keeps a trailing
/// slash, and then the parent is the directory itself.
fn normalize(directory: &str) -> io::Result<(PathBuf, PathBuf)> {
    let absolute = if directory.starts_with('/') {
        directory.into()
    } else {
        format!("{}/{directory}", std::env::current_dir()?.display())
    };
    let mut parts = Vec::new();
    for part in absolute.split('/') {
        match part {
            "" | "." => {}
            ".." => drop(parts.pop()),
            part => parts.push(part),
        }
    }
    let path = format!("/{}", parts.join("/"));
    let is_directory = matches!(absolute.rsplit('/').next(), Some("" | "." | ".."));
    if is_directory && path != "/" {
        return Ok((format!("{path}/").into(), path.into()));
    }
    let parent = Path::new(&path).parent().unwrap_or(Path::new("/")).into();
    Ok((path.into(), parent))
}

/// As mkdtemp: a new directory only we can read.
fn create_private_directory(parent: &Path) -> Result<PathBuf> {
    const LETTERS: &[u8] = b"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    for _ in 0..100 {
        let mut random = RandomState::new().build_hasher().finish();
        let mut name = String::from(".mapping-");
        for _ in 0..6 {
            name.push(LETTERS[(random % LETTERS.len() as u64) as usize].into());
            random /= LETTERS.len() as u64;
        }
        let path = parent.join(name);
        match fs::DirBuilder::new().mode(0o700).create(&path) {
            Ok(()) => return Ok(path),
            Err(e) if e.kind() == ErrorKind::AlreadyExists => {}
            Err(_) => break,
        }
    }
    Err("cannot create private staging directory".into())
}

/// A snapshot under construction beside its destination. Dropping it unpublished removes it.
pub struct Staged {
    target: PathBuf,
    stage: PathBuf,
}

impl Staged {
    pub fn new(directory: &str) -> Result<Self> {
        if directory.is_empty() {
            return Err("directory cannot be empty".into());
        }
        let (target, parent) = normalize(directory)
            .map_err(|e| filesystem_error("cannot make absolute path", &e, Path::new(directory)))?;
        match fs::symlink_metadata(&target) {
            Ok(_) => return Err("destination already exists".into()),
            Err(e) if matches!(e.kind(), ErrorKind::NotFound | ErrorKind::NotADirectory) => {}
            Err(e) => return Err(filesystem_error("symlink_status", &e, &target)),
        }
        create_directories(&parent)?;
        let stage = create_private_directory(&parent)?;
        Ok(Self { target, stage })
    }

    /// Where slam_toolbox writes the graph, without an extension.
    pub fn base(&self) -> PathBuf {
        self.stage.join("map")
    }

    /// Adds the map to the serialized graph and moves the whole snapshot into place.
    pub fn publish(self, map: &OccupancyGrid, validated: bool) -> Result<String> {
        let images = pgm_and_yaml(map)?;
        for (name, content) in &images {
            write_atomic(&self.stage.join(name), content)?;
        }
        for name in GRAPH.into_iter().chain(["map.pgm", "map.yaml"]) {
            let file = self.stage.join(name);
            if !is_nonempty_file(&file) {
                return Err(format!(
                    "missing or empty serialized map file: {}",
                    file.display()
                ));
            }
        }
        for (name, content) in &images {
            if fs::read(self.stage.join(name)).ok().as_ref() != Some(content) {
                return Err("occupancy output verification failed".into());
            }
        }
        let record = format!("{{\"validated\":{validated}}}\n");
        write_atomic(&self.stage.join("save.json"), record.as_bytes())?;
        renameat_with(CWD, &self.stage, CWD, &self.target, RenameFlags::NOREPLACE)
            .map_err(|_| "cannot publish snapshot: destination exists or rename failed")?;
        Ok(format!("saved {}", self.target.display()))
    }
}

impl Drop for Staged {
    fn drop(&mut self) {
        // Already gone after a publish.
        let _ = fs::remove_dir_all(&self.stage);
    }
}

/// The periodic save's pose graph. `graph` links to the current pair, and map.posegraph and
/// map.data link through it, so one rename switches both.
pub struct GraphStore {
    directory: PathBuf,
    count: u64,
    current: Option<PathBuf>,
}

impl GraphStore {
    pub fn create(directory: PathBuf) -> Result<Self> {
        create_directories(&directory)?;
        Ok(Self {
            directory,
            count: 0,
            current: None,
        })
    }

    pub fn directory(&self) -> &Path {
        &self.directory
    }

    pub fn create_stage(&mut self) -> Result<PathBuf> {
        self.count += 1;
        let stage = self.directory.join(format!(".graph-{}", self.count));
        match fs::create_dir(&stage) {
            Err(e) if !stage.is_dir() => Err(os_message(&e)),
            _ => Ok(stage),
        }
    }

    pub fn publish(&mut self, stage: PathBuf) -> Result {
        for name in GRAPH {
            let file = stage.join(name);
            if !is_nonempty_file(&file) {
                return Err(format!("missing or empty {}", file.display()));
            }
            sync_path(&file)?;
        }
        sync_path(&stage)?;
        let link = |target: &Path, link: &Path| {
            symlink(target, link).map_err(|e| filesystem_error("cannot create symlink", &e, link))
        };
        for name in GRAPH {
            let path = self.directory.join(name);
            if !path.is_symlink() {
                link(&Path::new("graph").join(name), &path)?;
            }
        }
        let next = self.directory.join(".graph-next");
        match fs::remove_file(&next) {
            Err(e) if e.kind() != ErrorKind::NotFound => {
                return Err(filesystem_error("cannot remove", &e, &next));
            }
            _ => {}
        }
        link(Path::new(stage.file_name().unwrap_or_default()), &next)?;
        fs::rename(&next, self.directory.join("graph"))
            .map_err(|e| filesystem_error("cannot rename", &e, &next))?;
        // The old pair goes only after the switch itself is on disk.
        sync_path(&self.directory)?;
        if let Some(old) = self.current.replace(stage) {
            let _ = fs::remove_dir_all(old);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temporary(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("sentry_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn map() -> OccupancyGrid {
        let mut map = OccupancyGrid::default();
        map.header.frame_id = "map".into();
        map.header.stamp.sec = 10;
        (map.info.width, map.info.height, map.info.resolution) = (2, 2, 0.05);
        map.info.origin.orientation.w = 1.0;
        map.data = vec![0, 100, -1, 0];
        map
    }

    const S: i64 = 1_000_000_000;

    #[test]
    fn a_map_must_be_current_and_usable() {
        let check = |map: &OccupancyGrid| validate_map(map, 10 * S, 20 * S, 30.0).is_ok();
        assert!(check(&map()));
        assert!(validate_map(&map(), 10 * S + 1, 20 * S, 30.0).is_err());
        assert!(validate_map(&map(), 0, 9 * S, 30.0).is_err());
        assert!(validate_map(&map(), 0, 41 * S, 30.0).is_err());
        let broken: [fn(&mut OccupancyGrid); 8] = [
            |m| m.header.frame_id = "odom".into(),
            |m| m.header.stamp.sec = -1,
            |m| m.info.width = 0,
            |m| m.info.resolution = f32::NAN,
            |m| m.info.origin.orientation.w = 0.9,
            |m| m.info.origin.position.z = f64::INFINITY,
            |m| m.data = vec![-1; 4],
            |m| m.data[0] = 101,
        ];
        for (i, change) in broken.iter().enumerate() {
            let mut map = map();
            change(&mut map);
            assert!(!check(&map), "{i}");
        }
    }

    #[test]
    fn normalizes_as_cpp_does() {
        for (input, path, parent) in [
            ("/a/b", "/a/b", "/a"),
            ("/a//./b/../c", "/a/c", "/a"),
            ("/a/b/", "/a/b/", "/a/b"),
            ("/a/b/..", "/a/", "/a"),
            ("/../a", "/a", "/"),
        ] {
            let expected = (PathBuf::from(path), PathBuf::from(parent));
            let (actual, actual_parent) = normalize(input).unwrap();
            assert_eq!(actual.as_os_str(), expected.0.as_os_str());
            assert_eq!(actual_parent.as_os_str(), expected.1.as_os_str());
        }
    }

    #[test]
    fn a_snapshot_appears_whole_and_never_replaces_anything() {
        let dir = temporary("snapshot");
        let target = dir.join("deep/snapshot");
        let directory = target.to_str().unwrap();
        let fill = |staged: &Staged| {
            for suffix in ["posegraph", "data"] {
                fs::write(staged.base().with_extension(suffix), "graph").unwrap();
            }
        };
        let incomplete = Staged::new(directory).unwrap();
        assert!(incomplete.publish(&map(), true).is_err());
        let (first, second) = (Staged::new(directory), Staged::new(directory));
        let (first, second) = (first.unwrap(), second.unwrap());
        fill(&first);
        fill(&second);
        assert!(!target.exists());
        first.publish(&map(), true).unwrap();
        assert!(second.publish(&map(), false).is_err());
        assert!(Staged::new(directory).is_err());
        let record = fs::read(target.join("save.json")).unwrap();
        assert_eq!(record, b"{\"validated\":true}\n");
        let pgm = fs::read(target.join("map.pgm")).unwrap();
        assert_eq!(pgm, b"P5\n2 2\n255\n\xcd\xfe\xfe\x00");
        assert_eq!(fs::read_dir(dir.join("deep")).unwrap().count(), 1);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_new_graph_replaces_the_pair_and_a_bad_one_does_not() {
        let dir = temporary("graph");
        let mut store = GraphStore::create(dir.join("run")).unwrap();
        for i in ["1", "2"] {
            let stage = store.create_stage().unwrap();
            for name in GRAPH {
                fs::write(stage.join(name), i).unwrap();
            }
            store.publish(stage).unwrap();
        }
        let bad = store.create_stage().unwrap();
        fs::write(bad.join("map.posegraph"), "3").unwrap();
        assert!(store.publish(bad).is_err());
        for name in GRAPH {
            assert_eq!(fs::read_to_string(dir.join("run").join(name)).unwrap(), "2");
        }
        assert!(!dir.join("run/.graph-1").exists());
        fs::remove_dir_all(dir).unwrap();
    }
}
