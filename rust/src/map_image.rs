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
//! Map files as nav2's map_saver writes them, at its Jazzy thresholds.

use std::ffi::OsString;
use std::fs::File;
use std::io::{self, Write};
use std::path::Path;

use crate::format::general;

const FREE_MAX: i8 = 20;
const OCCUPIED_MIN: i8 = 65;

/// The top image row is the highest y.
pub fn to_pgm(data: &[i8], width: u32, height: u32) -> Result<Vec<u8>, String> {
    if data.len() as u64 != u64::from(width) * u64::from(height) {
        return Err("map data size does not match width x height".into());
    }
    let mut out = format!("P5\n{width} {height}\n255\n").into_bytes();
    out.reserve(data.len());
    for row in data.chunks_exact((width as usize).max(1)).rev() {
        out.extend(row.iter().map(|v| match v {
            0..=FREE_MAX => 254,
            OCCUPIED_MIN..=100 => 0,
            _ => 205,
        }));
    }
    Ok(out)
}

pub fn to_yaml(image: &str, resolution: f64, x: f64, y: f64, qz: f64, qw: f64) -> String {
    let yaw = 2.0 * qz.atan2(qw);
    format!(
        "image: {image}\nmode: trinary\nresolution: {}\norigin: [{}, {}, {}]\nnegate: 0\n\
         occupied_thresh: 0.65\nfree_thresh: 0.196\n",
        general(resolution),
        general(x),
        general(y),
        general(yaw)
    )
}

/// What `strerror` says, without Rust's error number.
pub fn os_message(error: &io::Error) -> String {
    let text = error.to_string();
    match text.rfind(" (os error ") {
        Some(end) => text[..end].into(),
        None => text,
    }
}

/// After a crash `path` holds the old content or the new, never a mix.
pub fn write_atomic(path: &Path, content: &[u8]) -> Result<(), String> {
    let mut tmp = OsString::from(path);
    tmp.push(".tmp");
    let tmp = Path::new(&tmp);
    let failed = |step, e: io::Error| format!("{step} {}: {}", tmp.display(), os_message(&e));
    let mut file = File::create(tmp).map_err(|e| failed("open", e))?;
    file.write_all(content).map_err(|e| failed("write", e))?;
    file.sync_all().map_err(|e| failed("fsync", e))?;
    drop(file);
    std::fs::rename(tmp, path).map_err(|e| failed("rename", e))
}

/// For a directory, puts its renames on disk.
pub fn sync_path(path: &Path) -> Result<(), String> {
    let failed = |step, e: io::Error| format!("{step} {}: {}", path.display(), os_message(&e));
    File::open(path)
        .map_err(|e| failed("open", e))?
        .sync_all()
        .map_err(|e| failed("fsync", e))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pgm_trinary_values_and_row_order() {
        let data = [-1, 0, 20, 21, 64, 65, 100, 101];
        let pgm = to_pgm(&data, 4, 2).unwrap();
        let pixels = pgm.strip_prefix(b"P5\n4 2\n255\n").unwrap();
        assert_eq!(pixels, [205, 0, 0, 205, 205, 254, 254, 205]);
    }

    #[test]
    fn pgm_rejects_size_mismatch() {
        assert!(to_pgm(&[0, 0, 0], 2, 2).is_err());
    }

    #[test]
    fn empty_pgm_is_only_a_header() {
        assert_eq!(to_pgm(&[], 0, 3).unwrap(), b"P5\n0 3\n255\n");
    }

    #[test]
    fn yaml_origin_yaw_from_quaternion() {
        let (qz, qw) = 0.25f64.sin_cos();
        assert_eq!(
            to_yaml("map.pgm", 0.05, -1.5, 2.0, qz, qw),
            "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.5, 2, 0.5]\nnegate: 0\n\
             occupied_thresh: 0.65\nfree_thresh: 0.196\n"
        );
    }

    #[test]
    fn write_atomic_replaces_and_leaves_no_tmp() {
        let dir = std::env::temp_dir().join(format!("sentry_map_image_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("map.yaml");
        write_atomic(&path, b"old").unwrap();
        write_atomic(&path, b"new").unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"new");
        let names: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|entry| entry.unwrap().file_name())
            .collect();
        assert_eq!(names, ["map.yaml"]);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
