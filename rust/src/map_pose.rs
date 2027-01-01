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
//! Planar poses and covariances between the map, navigation and tracked frames.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose2 {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

pub type Cov2 = [[f64; 2]; 2];

/// x, y, yaw.
pub type Cov3 = [[f64; 3]; 3];

/// Row-major x, y, z, roll, pitch, yaw.
pub type Cov6 = [f64; 36];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseCov {
    pub pose: Pose2,
    pub cov: Cov3,
}

impl Pose2 {
    pub fn is_finite(&self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.yaw.is_finite()
    }
}

/// `b` after `a`.
pub fn compose(a: Pose2, b: Pose2) -> Pose2 {
    let (s, c) = a.yaw.sin_cos();
    let sum = a.yaw + b.yaw;
    Pose2 {
        x: a.x + c * b.x - s * b.y,
        y: a.y + s * b.x + c * b.y,
        yaw: sum.sin().atan2(sum.cos()),
    }
}

/// The map->nav transform that puts `nav_root` at `map_root`.
pub fn map_correction(map_root: Pose2, nav_root: Pose2) -> Pose2 {
    let (s, c) = nav_root.yaw.sin_cos();
    let inverse = Pose2 {
        x: -c * nav_root.x - s * nav_root.y,
        y: s * nav_root.x - c * nav_root.y,
        yaw: -nav_root.yaw,
    };
    compose(map_root, inverse)
}

pub fn root_from_tracked(map_tracked: &PoseCov, root_tracked: Pose2) -> PoseCov {
    let pose = map_correction(map_tracked.pose, root_tracked);
    // d(root)/d(tracked yaw): the map-frame arm from tracked to root, turned by +90 deg.
    let jx = -(pose.y - map_tracked.pose.y);
    let jy = pose.x - map_tracked.pose.x;
    let j = [[1.0, 0.0, jx], [0.0, 1.0, jy], [0.0, 0.0, 1.0]];
    let mut cov = [[0.0; 3]; 3];
    for (r, row) in cov.iter_mut().enumerate() {
        for (c, out) in row.iter_mut().enumerate() {
            for i in 0..3 {
                for k in 0..3 {
                    *out += j[r][i] * map_tracked.cov[i][k] * j[c][k];
                }
            }
        }
    }
    PoseCov { pose, cov }
}

/// Current, finite and positive semidefinite. Times are in s.
pub fn usable_backend_covariance(
    cov: &Cov2,
    yaw_var: f64,
    backend_t: f64,
    pose_t: f64,
    max_age_s: f64,
) -> bool {
    let [[a, b], [b2, d]] = *cov;
    backend_t.is_finite()
        && pose_t.is_finite()
        && pose_t >= backend_t
        && pose_t - backend_t <= max_age_s
        && [a, b, b2, d].iter().all(|v| v.is_finite())
        && (b - b2).abs() < 1e-9
        // AMCL's zero-spread prior rounds to about -1e-12 m^2.
        && 0.5 * (a + d - (a - d).hypot(2.0 * b)) >= -1e-9
        && yaw_var.is_finite()
        && yaw_var >= -1e-9
}

pub fn rotate_pose_cov(cov: &Cov6, yaw: f64) -> Cov6 {
    let (s, c) = yaw.sin_cos();
    let mut out = *cov;
    let mut turn = |i: usize, j: usize| {
        let (u, v) = (out[i], out[j]);
        out[i] = c * u - s * v;
        out[j] = s * u + c * v;
    };
    for a in [0, 3] {
        for col in 0..6 {
            turn(6 * a + col, 6 * (a + 1) + col);
        }
    }
    for a in [0, 3] {
        for row in 0..6 {
            turn(6 * row + a, 6 * row + a + 1);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    fn pose(x: f64, y: f64, yaw: f64) -> Pose2 {
        Pose2 { x, y, yaw }
    }

    fn assert_near(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "{actual} {expected}"
        );
    }

    fn assert_approx(actual: f64, expected: f64) {
        assert_near(actual, expected, (1e-6 * expected.abs()).max(1e-12));
    }

    #[test]
    fn identity_map_odom_passes_pose_through() {
        let p = compose(pose(0.0, 0.0, 0.0), pose(1.0, -2.0, 0.3));
        assert_approx(p.x, 1.0);
        assert_approx(p.y, -2.0);
        assert_approx(p.yaw, 0.3);
    }

    #[test]
    fn translation_adds() {
        let p = compose(pose(0.5, 0.25, 0.0), pose(1.0, 1.0, 0.0));
        assert_approx(p.x, 1.5);
        assert_approx(p.y, 1.25);
        assert_approx(p.yaw, 0.0);
    }

    #[test]
    fn rotation_turns_odom_position_then_translates() {
        let p = compose(pose(1.0, 0.0, FRAC_PI_2), pose(2.0, 0.0, 0.0));
        assert_approx(p.x, 1.0);
        assert_approx(p.y, 2.0);
        assert_approx(p.yaw, FRAC_PI_2);
    }

    #[test]
    fn yaw_wraps() {
        let p = compose(pose(0.0, 0.0, 3.0), pose(0.0, 0.0, 3.0));
        assert_approx(p.yaw, 6.0 - 2.0 * PI);
    }

    fn x_yaw_fixture() -> Cov6 {
        let mut c = [0.0; 36];
        (c[0], c[5], c[30], c[7], c[35]) = (4.0, 1.5, 1.5, 1.0, 1.0);
        c
    }

    fn assert_symmetric_psd(c: &Cov6) {
        for i in 0..6 {
            for j in 0..6 {
                assert_near(c[6 * i + j], c[6 * j + i], 1e-12);
            }
        }
        let mut a = *c;
        for k in 0..6 {
            let pivot = a[7 * k];
            assert!(pivot >= -1e-9);
            for i in k + 1..6 {
                if pivot <= 1e-9 {
                    assert_near(a[6 * i + k], 0.0, 1e-9);
                    continue;
                }
                for j in k + 1..6 {
                    a[6 * i + j] -= a[6 * i + k] * a[6 * k + j] / pivot;
                }
            }
        }
    }

    fn assert_cov(actual: &Cov6, expected: &Cov6) {
        for (a, e) in actual.iter().zip(expected) {
            assert_near(*a, *e, 1e-12);
        }
    }

    #[test]
    fn cov_rotation_quarter_turn_moves_axes_and_yaw_correlation() {
        let r = rotate_pose_cov(&x_yaw_fixture(), FRAC_PI_2);
        let mut expected = [0.0; 36];
        (expected[0], expected[7], expected[35]) = (1.0, 4.0, 1.0);
        (expected[11], expected[31]) = (1.5, 1.5);
        assert_cov(&r, &expected);
        assert_symmetric_psd(&r);
    }

    #[test]
    fn cov_rotation_inverse_and_identity() {
        let cov = x_yaw_fixture();
        assert_cov(&rotate_pose_cov(&cov, 0.0), &cov);
        let back = rotate_pose_cov(&cov, -FRAC_PI_2);
        let mut expected = [0.0; 36];
        (expected[0], expected[7], expected[35]) = (1.0, 4.0, 1.0);
        (expected[11], expected[31]) = (-1.5, -1.5);
        assert_cov(&back, &expected);
        assert_symmetric_psd(&back);
        assert_cov(&rotate_pose_cov(&rotate_pose_cov(&cov, 0.7), -0.7), &cov);
    }

    #[test]
    fn cov_rotation_keeps_a_full_matrix_symmetric_and_psd() {
        let mut cov = [0.0; 36];
        for i in 0..6 {
            for j in 0..6 {
                for k in 0..6 {
                    let wave = |n: usize| (1.0 + n as f64 + 7.0 * k as f64).sin();
                    cov[6 * i + j] += wave(i) * wave(j);
                }
            }
        }
        assert_symmetric_psd(&rotate_pose_cov(&cov, 0.7));
        assert_cov(&rotate_pose_cov(&rotate_pose_cov(&cov, 0.7), -0.7), &cov);
    }

    #[test]
    fn backend_covariance_must_be_current_finite_and_positive_semidefinite() {
        let usable = usable_backend_covariance;
        let cov = [[0.04, 0.01], [0.01, 0.09]];
        let x_only = |v| [[v, 0.0], [0.0, 0.0]];
        assert!(usable(&cov, 0.01, 1.0, 1.5, 1.0));
        assert!(usable(&x_only(-1e-12), 0.0, 1.0, 1.5, 1.0));
        assert!(!usable(&x_only(-0.001), 0.0, 1.0, 1.5, 1.0));
        assert!(!usable(&cov, 0.01, 1.0, 2.01, 1.0));
        assert!(!usable(&cov, 0.01, 2.0, 1.5, 1.0));
        assert!(!usable(&cov, f64::NAN, 1.0, 1.5, 1.0));
        let indefinite = [[0.01, 0.1], [0.1, 0.01]];
        assert!(!usable(&indefinite, 0.01, 1.0, 1.5, 1.0));
        let nan = [[f64::NAN, 0.0], [0.0, 0.04]];
        assert!(!usable(&nan, 0.01, 1.0, 1.5, 1.0));
    }

    #[test]
    fn correction_pairs_poses_at_the_same_capture_stamp() {
        let (nav, map) = (pose(2.0, 3.0, 0.3), pose(5.0, -4.0, 0.7));
        let recovered = compose(map_correction(map, nav), nav);
        assert_near(recovered.x, map.x, 1e-9);
        assert_near(recovered.y, map.y, 1e-9);
        assert_near(recovered.yaw, map.yaw, 1e-9);
    }

    #[test]
    fn tracked_lidar_pose_becomes_root_with_its_lever_arm_covariance() {
        let root = pose(5.25, -3.0, 0.0);
        let mount = compose(pose(0.0, 0.0, 0.8), pose(-0.105, -0.193, 0.5907));
        let lidar = compose(root, mount);
        let yaw_var = 0.01;
        let tracked = PoseCov {
            pose: lidar,
            cov: [[0.04, 0.0, 0.0], [0.0, 0.09, 0.0], [0.0, 0.0, yaw_var]],
        };
        let out = root_from_tracked(&tracked, mount);
        assert_approx(out.pose.x, root.x);
        assert_approx(out.pose.y, root.y);
        assert_approx(out.pose.yaw, 0.0);
        let (dx, dy) = (root.x - lidar.x, root.y - lidar.y);
        assert_approx(out.cov[0][0], 0.04 + yaw_var * dy * dy);
        assert_approx(out.cov[1][1], 0.09 + yaw_var * dx * dx);
        assert_approx(out.cov[0][1], -yaw_var * dx * dy);
        assert_approx(out.cov[1][0], out.cov[0][1]);
        assert_approx(out.cov[0][2], -yaw_var * dy);
        assert_approx(out.cov[1][2], yaw_var * dx);
        assert_approx(out.cov[2][2], yaw_var);
    }
}
