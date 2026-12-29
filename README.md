# sentry_localization

Localization backends (SLAM, AMCL, EKF) for the Thornbots ARC 2026 Sentry.
It consumes `/odom` and `/scan` and has no hardware dependency; drivers and
the robot description are in `thornbots_pkg`. See `thornbots_pkg/README.md`
for how the two fit, and `../docs/ARCC_2026_SENTRY_CONTEXT.md` for game rules.

## Contract with thornbots_pkg

- In: `/odom` (raw wheel odometry from `pose_translator`) and `/scan`
  (`thornbots_pkg`'s `lidar_self_filter`).
- Out: `/localization/odom` in `nav_odom` in every mode. The broadcaster
  compares it with same-stamp raw `/odom` to publish translation-only
  `nav_odom->odom`; raw `odom->root` remains independent.
- `slam_toolbox` or `amcl` broadcasts `map->nav_odom` directly. Frame roles
  and deviations are owned by [thornbots_pkg](../thornbots_pkg/README.md#pose_translator).
- Out: `/localization/map_odom` under `slam`/`mapping`/`amcl`, one result for
  every `/localization/odom` input. A correction is derived from the backend's
  `map->root` pose (for slam_toolbox, its `map->lidar` pose converted with the
  `root->lidar` TF at the pose stamp) and interpolated local `nav_odom->root` at the **same backend
  capture stamp**, then composed with the input pose. No global TF lookup or
  latest-TF fallback is used: AMCL future-dates TF by its transform tolerance.
  Results retain the input capture stamp and child-frame twist. The pose covariance is the local one rotated into `map`,
  cross terms included, plus the backend's xy covariance and yaw variance. The backend sample must be
  in `map`, no newer than the input and at most `max_backend_age_s` (1 s) old.
  A backend pose with a nonfinite position or orientation is ignored, keeping
  the last good sample, and a nonfinite composed pose is invalid.
  Nonfinite/nonpositive-semidefinite covariance is rejected, with a 1e-9
  roundoff tolerance for AMCL's zero-spread prior. In AMCL mode the adapter
  requests `/request_nomotion_update` when no backend sample exists or its age reaches 0.5 s, at most
  twice per simulated/ROS second. This obtains fresh scan-backed covariance
  while parked, including startup retries. Requests never unblock an invalid
  pose; missing service responses remain bounded to one pending request.
- Missing same-stamp local history or stale/invalid covariance produces a result at the same stamp with
  NaN x/y and infinite xy/yaw variance. This is an invalid result, never a
  usable position. It lets lockstep consumers answer every EKF tick without
  waiting for a future scan. Consumers must check finiteness and covariance.
- Lockstep simulation only: with `backend_result_topic` set, the adapter answers
  input `t` only after AMCL has answered every scan it has seen at or before
  `t - backend_delay_s`, and uses no newer sample. This includes the first scan;
  with no backend connected, nothing waits. It publishes `~/scan_seen`
  for each scan, for the sim's `scan` chain. `TrackedMountAmcl` then answers
  every scan once on `scan_result_topic` (its pose for that scan, or an empty
  `frame_id`) and runs on sim time alone; see [config/amcl.yaml](#configamclyaml).
  Both subscribe to the scan reliably and transient-local in this mode, so the
  scan publisher must latch it: a scan one of them dropped under CPU load, or
  one sent before discovery matched it, would hold the simulation forever.
  `scan_result_topic` is latched for the same reason: AMCL answers the latched
  scans as soon as it starts, possibly before the adapter has matched it.
  All of it defaults off; the robot keeps the newest arrived sample.
- `mcb_relay` consumes these absolute field poses with AMCL and saved-map SLAM.
  Blank mapping's local-zero map is not a field reference: mapping and
  odometry-only operation retain team-start `/localization/odom` instead.
  Relay gates and the held firmware-position estimate are owned by
  [thornbots_pkg](../thornbots_pkg/README.md#mcb_relay).

`thornbots_pkg/launch/auto.launch.py` includes `launch/localization.launch.py`.
Use that robot entrypoint; do not run a second localization launch alongside it.
The [operator workflow](../thornbots_pkg/README.md#field-day-and-room-workflow) wraps the same entrypoint.

`localization_mode` picks the `map->nav_odom` owner:

| Value | Owner | Use |
| --- | --- | --- |
| `slam` | `slam_toolbox`, localization mode | localize against the saved field map |
| `mapping` | `slam_toolbox`, mapping mode | build or extend the map |
| `amcl` | `nav2_amcl` + `nav2_map_server` | particle filter on a saved occupancy grid |
| `none` | no map frame | odometry only, usually with `use_rf2o:=true` |

`localization.launch.py` and `auto.launch.py` default to `amcl` on
`map_file` (since 2026-10-30; `auto.launch.py` used `mapping` from
2026-10-02). `mcb_relay` now uses the absolute map result for match navigation.

`use_rf2o` (named `use_ekf` before 2026-09-28) picks the `/localization/odom`
source, with any mode:

| Value | Source |
| --- | --- |
| `false` | `passthrough_odom_publisher`, raw pose plus team start, labeled `nav_odom` |
| `true` | `ekf_input_publisher` supplies root velocity/fixed heading; `ekf_node` fuses these with rf2o's team-offset `/localization/scan_odom` position |

`true` is the default in both this file and `auto.launch.py` (since
2026-09-20), so the stack runs rf2o + the EKF unless you pass
`use_rf2o:=false`.

`use_rf2o:=true` also starts `rf2o_laser_odometry_node` on `/scan`. The
Thornbots fork re-queries `lidar->root` every scan, so the head-mounted lidar
can move.

Other args:

- `map_file` (default `map/clean_map`, no extension): `slam_toolbox` reads
  `<map_file>.posegraph/.data`, `amcl` reads `<map_file>.yaml`. The
  shipped `clean_map` is the [CAD-derived occupancy map](#saved-map). No pose graph ships:
  for `slam`, or `mapping` with `load_map:=true`, save one from a `mapping`
  run (`autosave_map`) and pass its `map_file`.
- `load_map` (default `true`): load the saved pose graph at startup
  (`slam`/`mapping` only).
- `odom_frame` (default `nav_odom`).
- `use_sim_time`: set by `auto.launch.py` from `real_hardware`.
- `scan_pose_time_offset_s` (default empty, off): turns on the
  [late-scan fix](#configekfyaml) with this measured offset.
- `autosave_map` (default `false`; `auto.launch.py` passes `real_hardware`):
  under `mapping`, `map_autosaver` saves `map.posegraph/.data`
  (`serialize_map`) and `map.pgm/.yaml` (written from `/map` itself, as
  nav2's map_saver would) into `map_save_dir` (`/workspaces/isaac_ros-dev/maps`,
  the bind-mounted workspace) `/<boot time>/`, every `map_save_period_s`
  (30 s). Not slam_toolbox's `save_map`: its `map_saver_cli` process must
  find `/map` within 2 s, and on the sentry mostly didn't. A power cut during a save
  leaves the previous pose graph loadable: each graph is serialized into its own
  hidden `.graph-<n>/`, synced, then published as a pair by renaming the `graph` link that
  `map.posegraph` and `map.data` point through. Copy the whole directory, or use a copy
  that follows links, so the graph comes with them. Load one back
  with `load_map:=true map_file:=<dir>/map`. Saved-map startup currently
  uses the actual referee team's start for `slam` localization. Mapping with a
  saved graph keeps `map_start_pose: [0, 0, 0]`; blank mapping cancels the first
  navigation pose so its first map pose is also zero. Matches use `amcl`; `slam`
  is second class, so graph registration on a different field is unsupported
  ([policy](../docs/ROADMAP.md#localization-policy)).

### Explicit mapping snapshots

Mapping always starts `map_autosaver`, including with `autosave_map:=false`.
Its `periodic_enabled` parameter receives `autosave_map`; the periodic directory,
interval and overwrite behavior above are unchanged. Explicit saves use
`sentry_localization/srv/SaveMap` at `/map_autosaver/save_now`:

```srv
string directory
bool validated
builtin_interfaces/Time minimum_stamp
---
bool success
string message
```

The caller supplies a new `session/snapshot` or `session/incomplete-<id>`
directory and a nonzero ROS timestamp at session start or the latest SLAM reset.
The cached map must be at least that new, at least as new as saver startup,
and within `max_map_age_s` (30 seconds) of the current ROS clock. The map frame,
dimensions, resolution, planar origin quaternion and occupancy values must be
valid and at least one cell known. A reset caller must advance `minimum_stamp`;
the saver cannot infer a SLAM reset from occupancy messages alone.

The caller owns parked-at-start validation, session identity, boot metadata and
any motion stop. `validated` only records that caller verdict in `save.json`.
The saver owns asynchronous `/slam_toolbox/serialize_map`, nonempty regular
`map.posegraph`/`map.data` checks and verified PGM/YAML generated through
`map_image`. It stages all five files in a private sibling directory, then
atomically renames without replacing any destination, even an empty directory.
It does not copy `boot.json`; the caller attaches its own metadata after success.
Serialized graph syntax is opaque here; SLAM deserialization remains a separate
consumer check.

Missing services/maps, existing outputs, overlapping periodic/explicit requests,
and invalid data return `success=false` with a diagnostic. Serialization has a
wall-clock `serialize_timeout_s` (60 seconds) deadline. A timeout responds with
failure and leaves the saver busy until the backend eventually replies, then
removes the abandoned staging directory. The service cannot cancel backend
writes; hidden staging directories can remain after process shutdown and are
never published as successful snapshots. Explicit directories are separate from
periodic backups. Backends and noise parameters are unchanged.

Nodes (C++, `src/`): `localization_backend`, `ekf_input_publisher`, `passthrough_odom_publisher`, `map_pose_publisher` (math in
`map_pose_core`) and `map_autosaver` (file writers in `map_image`). `scan_timing_test` is an operator tool, not part of the stack. `thornbots_pkg/src/mcb_relay.cpp` compares
`/localization/map_odom` with its held navigation estimate; mapping/none use
team-start `/localization/odom`.

## Node failures

On the robot, `localization.launch.py` restarts a dead node in place after 2 s, at most 100
times, then leaves it dead: the policy of [thornbots_pkg](../thornbots_pkg/README.md)'s
`auto.launch.py`. Simulation (`use_sim_time`) restarts nothing, so a crash fails a run.
The launch log names each exit (`process has died`).

| Node | On exit | Why |
| --- | --- | --- |
| `ekf_input_publisher` | restarted | Stateless. Meanwhile the EKF coasts on its last velocity and scan position |
| `rf2o_laser_odometry` | restarted | It starts at raw `/odom`, without the slip corrections it had made. `scan_navigation_publisher` sees a new publisher and takes a new offset, below |
| `scan_navigation_publisher` | restarted | It takes its offset from the running navigation pose, not from the team start |
| `passthrough_odom_publisher` (`use_rf2o:=false`) | restarted | Raw odometry plus team start gives the same position again, but only within 0.3 m of raw zero. Elsewhere it logs [`NAVIGATION UNAVAILABLE`](#initial-field-position) and publishes nothing |
| `map_pose_publisher` | restarted | It publishes invalid poses until the backend's next sample |
| EKF (`ekf_filter_node`) | restarted | It continues from scan position, never from raw odometry, below |
| AMCL (`localization_container`) | restarted with `use_rf2o:=true`, else left dead | It resumes from its last good correction, never from the team start, below |
| `slam_toolbox` | left dead | A new one would start from the team start, or from a blank map. `/localization/map_odom` turns invalid within 1 s, so no more fixes reach the MCB |
| `map_autosaver` | left dead | Not needed to drive. Saves stop, so end the mapping run |

**Scan offset.** On the robot `scan_navigation_publisher` (`continue_navigation`) places each
rf2o process by its first scan: the offset is `/localization/odom` at that scan's stamp minus
rf2o's position. It skips scans over 0.2 s old until then: a starting rf2o sends the scans it
queued while waiting for TF in one burst, and the EKF would take each as the current position.
Scan position therefore never jumps when either restarts; the EKF runs on
wheel velocity in between, and any slip in those seconds stays until AMCL corrects it. While
`/localization/odom` is missing, a known rf2o keeps its offset and a new one is withheld.
Simulation keeps the team-start offset.

**EKF restart.** Only the first EKF of a launch seeds from raw `/odom`. After driving, wheel
slip makes raw odometry wrong even when it reads zero, so once the EKF publishes, `seeded_ekf`
records it in a directory made per launch, and a later process starts its filter disabled. An EKF
that dies before publishing held no position, so its successor seeds like the first. It takes the
position from `/localization/scan_odom`, which kept its offset, hands it to the filter with a
0.5 m std-dev and only then enables it. Each scan refreshes that position until the EKF is seen
publishing, since its inputs can connect seconds after it starts. Until the next scan position `mcb_relay` ignores
these poses. If scan position was lost too, nothing can place the robot: no
`/localization/odom`, and `NAVIGATION UNAVAILABLE: the EKF restarted` every 15 s until the
stack is restarted at the team start with the MCB rebooted there. CV and aiming keep running.
In simulation an EKF exit still ends the launch.

**AMCL restart.** An AMCL that died before publishing `/amcl_pose` starts again from the team
start. After that, `map_pose_publisher` retains the newest good `map->nav_odom` with its
covariance on `/localization/map_correction`. A restarted AMCL applies it to `nav_odom->root` at its
first scan, so driving meanwhile does not matter, and adds 0.05 m of std-dev per second of age
for navigation drift. It refuses one older than 10 s. Then, or with none, it starts no
filter and publishes no pose: `MAP LOCALIZATION UNAVAILABLE` every 15 s, and `mcb_relay` sends no
corrections. Set the pose on `/initialpose`, or restart the stack at the team start with the
MCB rebooted there. Passthrough odometry carries wheel slip, so AMCL does not resume on it.

## Testing

The drift and jerk suite is `ros2 launch sim localization_tests.launch.py`;
see `sim/README.md`.
It reads these `config/*.yaml` files from `install/`, so rebuild with
`--symlink-install` after editing them.

`colcon test --packages-select sentry_localization` runs the ament copyright
check, flake8 and pep257 on `launch/`, plus gtest unit tests for
`map_pose_core`, `map_image`, `scan_timing_core`, EKF inputs and navigation offsets, the standalone
seed/team-gate and launch checks, the fake-backend `test_save_now` service suite
(success, validation, output collisions, reset stamps, timeout/busy), the
`test_autosave` periodic-save suite (interrupted and failed saves), the
[restart](#node-failures) suites `test_launch_respawn` (this launch file, stand-in executables, also the late-scan switch)
and `test_restart_continuity` and `test_amcl_resume` (real nodes killed after moving),
`test_scan_timing_ros` (the [timing tool](#scan-timing-test) on real rf2o and swept scans with known delays), and the
standalone [field-map tests](#saved-map).

### Scan timing test

`scan_timing_test` measures `scan_pose_time_offset_s`, the time from a scan's stamp to when its
rf2o position was true ([why](#configekfyaml)). Run it in the container beside the running stack,
in a cleared area with the robot parked and `use_rf2o:=true`:

```bash
ros2 run sentry_localization scan_timing_test                    # live: guide, record, measure
ros2 run sentry_localization scan_timing_test --bag scan_timing_<time>/bag    # again, offline
```

It never commands motion. An operator drives by remote: straight legs of at least 2 m at 2 m/s or
more, forward then back along one line, hard starts and stops, 1 s still between legs, head still.
It checks that `/scan`, `/scan_odom`, `/scan_odom/quality`, `/odom` and `/localization/odom` arrive,
reads the driver's `stamp_from_first_sample`, says after each leg whether it counted and what is
still needed (three each way; `--legs`), and stops by itself or after `--timeout` (300 s).
`scan_timing_<time>/` keeps the bag, `result.txt` and the replay's node logs.

- **Exit 0, `PASS`:** the offset with its 95% uncertainty, the exact setting, and the EKF's
  along-track error with the fix off and on, from replaying the bag through the real adapter and
  `ekf_node`. The setting is only printed, never applied.
  **It holds for one heading.** The lidar measures its rays over an 88 ms sweep, and rf2o's
  position is true when the rays that saw walls across the path were measured. In simulation with
  mid-sweep at 22 ms, four headings a quarter turn apart gave 15.8, 26.3, 14.0 and 28.8 ms (mean
  21.2). One heading can be about 8 ms from the mean, so don't use a
  number until all four are averaged.
- **Exit 1, `FAIL`:** a reason and no number. Among them: too few good legs, legs that disagree by
  more than 10 ms, an uncertainty over 5 ms, `/odom` twist at zero, a clock step, an unknown
  stamp mode, simulation-time stamps, or a replay that is no better with the fix on.

The replay runs on its own loopback-only ROS domain (`--domain`, 98), so nothing it publishes can
reach the robot. For a bag recorded by something else, give `--stamp-mode now` or `first_sample`.

**Method.** Within one leg the scan path is fitted as `offset + scale * wheel path(stamp + delay) +
drift * time`. A delay shifts the path only while the robot moves, and in proportion to speed; at
rest before and after the leg it does nothing, so the rests fix the offset, scale and drift
and the starts and stops fix the delay. The fit weights the scan path as a random walk (match
errors add up) plus white noise (stamp jitter), and a match not graded good breaks the walk,
so rf2o's fallback to wheel motion cannot pull the delay to zero. Legs are fitted one by one; the
result is the mean of the two directions' means.

**Limit.** Wheels that slip at every start and slip back at every stop look exactly like a delay:
1 cm at 2.5 m/s is 4 ms, in both directions, and neither the uncertainty nor the replay shows it.
Drive on a floor with grip, and repeat at another speed or on another surface before using the number.

## Notes

Rationale for the current values. Read it before changing a value back to
one already rejected.

### launch/localization.launch.py

- `slam` with `load_map:=false` has no map to localize against.
- `amcl` always loads `<map_file>.yaml`; it can't start blank. `load_map` does
  nothing for `amcl` or `none`.
- `use_map_saver` is on only in `mapping`, so saving a map is always a
  deliberate choice.
- `map_server`, `amcl` and (since Jazzy) `slam_toolbox` are lifecycle
  nodes, each activated by a `lifecycle_manager` with `autostart: true`:
  `lifecycle_manager_localization` for amcl, `lifecycle_manager_slam` for
  slam_toolbox. Without it slam_toolbox sits unconfigured and never
  publishes `map->nav_odom`.
- Each backend and its lifecycle manager share the C++ `localization_backend`
  process, constructed locally without a `load_node` service call. Local service endpoints share a DDS participant, so a configure
  response cannot race discovery of a remote client's response reader. Each
  component has its own executor; the manager can wait for a transition while
  the backend services it. This uses the existing transition and bond deadlines.
- rf2o used to cache its lidar->root transform from the first scan, which
  assumes a rigid mount. The fork (built by `isaac_ros_common`'s Dockerfile)
  re-queries every scan, so the old `head_home_scan_gate` and its
  `/scan_gated` topic are gone.
- rf2o runs with `fixed_heading: true` and `odom_prior_topic: /odom`. The
  `root` is heading-fixed (the chassis yaw is a joint below it), so rf2o's
  accumulated yaw error would only rotate its x/y. Its own velocity prior is the previous scan's motion, so every move
  from rest started with a prior of "stopped" and came up short: legs of
  x0.86-0.98 at 4 m/s in sim, only in some directions. Seeded with wheel
  odometry's motion between the two scans, every leg reads x1.00 and the
  EKF's mean error (0.050 m) beats raw `/odom` (0.134 m) on `suite:=ekf`,
  real time, `sentry_v2`.

### config/rf2o.yaml

rf2o grades every scan match good, degraded or failed, from its own
evidence only: whether it solved, the fraction of valid beams, the match's
own covariance (`cov_odo`), a 6 m/s speed limit and scan gaps. It never
compares against `/odom`, because on Bumpy Road the wheels slip and rf2o is
the one that's right. A scan whose lidar extrinsic is stale (the latest head
TF more than `max_extrinsic_age` older than the scan) is skipped like a
dropped scan: the head's swing since the last match is unknown, and
matching across it reads that swing as translation.

- good: `position_covariance` (0.02 m std-dev).
- degraded: adds `degraded_position_variance` along each weak axis of
  the match, so a single long wall in view inflates only the along-wall
  axis.
- failed: the match is discarded and the pose advances by `/odom`'s motion
  between the two scans, so rf2o's pose never jumps. The variance grows by
  `failed_variance_rate` per second failed and sheds over
  `recovery_matches` good matches. Without `/odom` covering both stamps,
  nothing is published for that scan.

The grade has to act on the increment, not on publishing. rf2o's pose
accumulates, so dropping a bad message leaves its error in every later
one, and the EKF's Mahalanobis gate would lock rf2o out after one jump.

A shove lands within one scan, so it reads 6-10 m/s. Between `max_speed` and
`max_good_speed` a match counts only if every other check grades it good.
Raising `max_speed` itself would also let in degraded ones: in replays of
42,705 robot scans, the one match in that range was a parked robot reading
6.6 m/s from two scans stamped under 1 ms apart, and it graded degraded
([sim#201](https://github.com/Thornbots/sim/issues/201)).

Every grade is on `/scan_odom/quality` (`diagnostic_msgs/DiagnosticArray`,
scan stamp) with the signals as values, whether `confidence_enabled` is on
or not. With it off, the topic reports what would have happened.
`ros2 run sim rf2o_quality record OUT` records it and
`ros2 run sim rf2o_quality summary FILE...` prints the distributions; see
[quality recording](../sim/README.md#more-on-the-tests).

Over the drift suite (2026-09-28, amcl, `--use-rf2o`, 2418 matches), every
match in the five clean scenarios graded good bar each stack's first scan.
Clean driving's worst: valid fraction 0.64, sigma 1.5 mm, 4.03 m/s,
extrinsic 0.04 s old. The rest landed where meant: jerks and `odom_stuck`
failed on speed (7-18 m/s), `scan_degraded`'s 60 deg arc failed on
`few_points` (0.10-0.17). Grading that arc degraded instead
(`fail_valid_fraction` 0.05) read 0.377 and 0.417 m during the blackout
against 0.415 and 0.434 m failed: within run-to-run spread, so it stays
failed.

Until 2026-09-28 any extrinsic not exactly at the scan's stamp was stale,
so 94% of clean matches graded degraded and the EKF leaned on `/odom`:
`suite:=ekf` fell from ~95% to 75-80% better than raw. The lidar rides the
head's yaw joint 0.22 m off its axis, and its TF comes from
`robot_state_publisher` at the 90 Hz POSE rate
([auto.launch.py](../thornbots_pkg/README.md#pose_translator)). Each match
is seeded with the head's swing between the two scans' extrinsics. Until
2026-10-22 the head TF was throttled to 20 Hz and the seed held the head
still, so a parked robot gained 0.1-0.4 m whenever the head slewed onto a
target; nothing corrected that while parked, since AMCL then waited for
`update_min_d` of motion.

Two upstream bugs are fixed with it, in every mode: a failed match used to
republish the previous pose at full confidence, and a scan with too few
points on every pyramid level read as zero motion.

Parked, scan-to-scan matching still integrated match noise, the EKF
followed `/scan_odom`, and AMCL's motion thresholds are not reached (only
no-motion update requests, above, refresh it). With
`reference_scans` (rf2o's [README](../rf2o_laser_odometry/README.md)) a
parked scan matches one bounded-age anchor through the stamped head offset. That
anchors the pose without trusting the wheels, so a shove still moves it
(`parked_push`, [drift suite](../sim/README.md#localization-drift-suite)).
References apply only once `/odom` has held still for 2 s. Kept while
driving slowly, they matched across up to 5 cm, read short and raised AMCL
drift-suite corrections.
The follow-up bounds anchor age at 7.5 s and discards degraded anchors.
References are on by default since
[localization #18](https://github.com/Thornbots/sentry_localization/pull/18),
enabled before the robot acceptance below by decision on 2026-11-15; that
run confirms them.

#### Robot parked acceptance

1. Build the improved rf2o follow-up and this config on the sentry; record
   exact package SHAs and active rf2o parameters. Use the normal top-level
   stack with `use_rf2o:=true` in an operator-controlled, cleared test area.
2. Bag `/scan_odom`, `/scan_odom/quality`, `/odom`, `/localization/odom`,
   `/scan`, `/scan_raw`, `/tf` and `/tf_static`. Run the
   [room screening](https://github.com/Thornbots/thornbots_pkg/pull/26) tool alongside
   it for 180 s with rf2o and localization required. Retain its observations
   and output with the bag and independent motion measurements.
3. Park for at least 180 s with repeated pedestrian crossings, including
   someone present at anchor capture who then leaves. Pan at measured
   competition speed in **both directions**, including full patrol turns,
   back-and-forth sweeps, angle revisits and anchor refreshes. Record actual
   head angular speed and timestamps; the scripted sim patrol rate is not
   a calibrated competition rate.
4. With wheels held and `/odom` confirming a still wheel prior, apply a
   measured slow shove **under 4 cm/s** (target about 3.5 cm/s), with about
   4 cm total displacement. Measure the chassis position over time
   independently of localization to establish speed and the full XY
   displacement vector; mark the shove and settling intervals in the bag.
   Keep the head panning during the shove. A fast hand bump does not satisfy
   this test of slow motion hidden from the wheels.
5. Outside the intentional shove/settling interval, calculate every
   consecutive stamped `/scan_odom` XY step: require <=5 mm and compare the
   maximum with the prior sim worst of about **2.3 mm** (2.266 mm). Require
   maximum displacement from the park origin **<=3 cm** for both
   `/scan_odom` and the localized root pose. Report steps around crossings,
   reversals and anchor refreshes separately. During shove/settling, require
   both displacement vectors to agree with the independent measurement
   within 1 cm; report this interval separately from stationary bounds.
6. Reject failed matches, missing scan increments, stale TF, stamp/clock
   errors, coverage gaps or wheel fallback that hides a bad match. Retain
   the bag, step/displacement calculations, measured shove/head speeds and
   SHAs for review. A default room screening pass alone does not enforce
   these panning, step and shove criteria.

The real A2M8 acquires one revolution over roughly **100 ms**. Head motion
during that interval skews the scan: its rays were measured at different
head poses. Gazebo captures all rays simultaneously, so its timing fields
do not reproduce that motion skew; see
[lidar model limits](../sim/README.md#lidar-format-and-model-limits).
The stamped head transform compensates the scan-to-anchor mount offset,
but a single anchor and one transform per scan cannot remove within-scan
motion distortion. Bounded anchor age and quality rejection limit exposure;
they do not establish real-sensor robustness during fast panning. The robot
test must establish it. A still wheel prior
also cannot establish a still chassis: an anchor may contain a pedestrian
or mask slow translation until it is replaced. The crossing and wheels-held
slow-shove checks must show that anchoring neither jumps on scene changes
nor suppresses real displacement.

### config/amcl.yaml

**Tracked lidar mount.** nav2_amcl (Jazzy) caches each scan frame's
`root->lidar` x/y at its first scan and re-reads only the mount yaw per scan.
The head-mounted lidar sits about 0.22 m off root's yaw axis, so `localization_backend`
runs `TrackedMountAmcl`, which refreshes that x/y from TF at each scan stamp
before AMCL's own callback. `root` stays AMCL's base, so seeds and `/amcl_pose`
keep their meaning. Parked checks cannot see this bug, since parked AMCL adds no
motion noise; a head-sweeping drive can.
It relies on AmclNode's protected members; recheck it after a nav2 upgrade.

**Lockstep AMCL.** With `scan_result_topic` set (sim only), `TrackedMountAmcl`
takes scans from its own subscription, in stamp order, once TF reaches
`tf_lookahead_s` past each, and answers every scan, active or not. It ignores
scans before `start_at_s`, then starts from `start_pose`/`start_cov` with its own
`pf_seed`ed draws and seeds `drand48` for the filter. Stock `pf_init` reseeds
from a count of earlier `/initialpose` messages, which the sim sends on wall
time. It registers the laser at the scan stamp, not latest TF, and forces an
update when a scan is `refresh_after_s` past its last pose. Defaults are off.

`robot_model_type` is `nav2_amcl::OmniMotionModel`, with its strafe noise
term, since the chassis is holonomic (it translates without turning).

**alpha1-5: 0.0875** (stock 0.2). On 2026-07-21 all five at 0.05 crashed
amcl on every startup, before any driving:

```
amcl: ./src/pf/pf_kdtree.c:363: pf_kdtree_cluster:
Assertion `node == pf_kdtree_find_node(self, self->root, node->key)' failed
```

Low alphas let resampling collapse particle diversity until the kd-tree's
node-uniqueness assertion fails, a known nav2_amcl failure. A binary search
found 0.0875 as the lowest value that never crashed, and the retired
`continuous_drift` scenario (injected drift, jitter and slip) still measured
growth_ratio ~1.0-1.1. The ~0.3-0.4m `map->odom` wobble that prompted the
change, in the retired `unmapped_obstacle` scenario, came from motion-model
noise against sim's exact odometry, not from the obstacle. To go lower, step
to 0.075 then 0.0625, check for the crash each time, and test drift and
obstacle cases together.

**sigma_hit: 0.08** (stock 0.2). The likelihood field is nearly flat within
about one sigma, so at 0.2 amcl can't tell poses within ~0.2m apart. That
matched `unmapped_obstacle`'s ~0.2-0.3m noise floor, where the alpha,
`resample_interval` and particle knobs all plateaued, pointing at the sensor
model. Sim's lidar matches the RPLIDAR A2M8's 720-bin grid with 0.01 m
noise ([sim README](../sim/README.md#lidar-format-and-model-limits)) and runs
on the real field mesh. 0.15 measured worse (see Tuning history), but on the
old noise model, and nothing has been re-measured since;
0.08 remains a starting value, not a completed calibration.

**do_beamskip: true** (stock `false`, 2026-07-21) drops beams that disagree
with the map from the weight update. It didn't fix the wobble (0.409m after,
0.395-0.443m before), since the wobble wasn't about obstacles. It stays as a
cheap defence against real obstacles in a match.

**resample_interval: 2** (was 1). With `update_min_d`/`update_min_a` at
0.1m/0.05rad and the robot at 4.0 m/s, nearly every scan triggers an update,
and each resample adds variance to the mean pose. Every other update halves
that without slowing convergence much.

**min/max_particles: 1000/3000** (was 500/2000) lowers the mean pose's
variance too. `max_beams` 500 already fell behind real time (it is 180 now),
and particle count multiplies per-beam cost, so counts stay well under 5000.
Both knobs target amcl's own noise: in `unmapped_obstacle` odometry was exact,
so any `map->odom` movement was amcl's.

### config/ekf.yaml

Covariance and process noise are unmeasured starting guesses.

- `odom0` (`/localization/ekf_input`): fixed root heading, vx, vy. The adapter
  preserves `/odom` capture stamps and root-frame twist, discards raw x/y,
  and defines identity heading directly in navigation axes. It requires no TF.
- `odom1` (`/localization/scan_odom`, team-offset rf2o): x, y. It used to be gated to head-home
  windows; since the rf2o fix it streams continuously.

x/y from `/odom` stay out. Wheel slip (the "Bumpy Road" zone, sim's
`odom_slip_ratio`) is an error in integrated distance, and no covariance lets
`/scan_odom` pull the filter off the slipped position. On 2026-07-25, driving
~42m straight at 0.05 slip, EKF output tracked `/odom` within 0.001m while
both sat 2.02m behind truth. Encoders now supply velocity and `/scan_odom`
supplies position.

The heading measurement is identity because `root`
is heading-fixed: the physical chassis spins while driving
(`ARCC_2026_SENTRY_CONTEXT.md`, "Our Sentry's drivetrain"), but that yaw is
a joint below `root`. That identity is the true `root` heading. `robot_localization` rotates
body-frame velocity by the filter's yaw, so a wrong yaw integrates velocity in
the wrong direction. On 2026-07-25, taking yaw from rf2o instead (off by ~pi)
rotated the estimate 180 degrees: 2.97m mean error against raw odometry's
0.22m.

Directly fusing `/odom` yaw after separating `nav_odom` would transform that
measurement through `nav_odom->odom`, computed from this filter's output.
The adapter removes that circular dependency: only fixed navigation heading
and root-frame twist enter `odom0`. `nav_odom` keeps raw odometry's axes;
the correction TF changes translation only, matching the MCB navigation offset.
Historical measurements below use the frame names present during those runs.

**Late rf2o positions.** rf2o's position reaches the EKF about 90 ms after its scan
stamp (median 89-111 ms in the robot bags, worst 1.19 s), when newer wheel samples are already
fused, so it corrects the current state with an old position and drags it back. The fix has two
halves, both **off by default** and both switched by one launch argument,
`scan_pose_time_offset_s`. Empty is off; a number (0 included) turns on:

- [ekf_late_scan.yaml](config/ekf_late_scan.yaml): `smooth_lagged_data` with a 2 s
  `history_length` rewinds to the measurement's stamp and replays the wheel samples since.
- The restamp: `scan_navigation_publisher` moves the position's stamp by that many seconds, from
  the scan stamp to when the pose was true.

Neither is safe alone, so no argument enables only one. Real `ekf_node`, exact inputs, 4 m/s
cruise, pose true mid-sweep (2026-12-25): -0.093 m with neither, +0.176 m with replay alone,
-0.085 m with the offset alone, +0.001 m with both. An offset wrong by `d` seconds leaves
`speed * d` metres of error, so at 4 m/s the fix beats the default only within about 23 ms of the
true time. `test_late_scan_position` fails without either half, with and without
`continue_navigation`.

There is no default number because the right one depends on where in the sweep the driver stamps,
which is not yet checked on the robot
([workspace #279](https://github.com/Thornbots/thornbots_workspace/issues/279)). rf2o on synthetic
swept scans stamped at the start of an 88 ms sweep fits truth best 43-51 ms after the stamp, for
either spin direction. Calculated from the SDK, not measured: today's `now()` stamp falls 16-23 ms
into the sweep, which would make it 21-28 ms.
[Measure it](#scan-timing-test), and measure again whenever the driver's
`stamp_from_first_sample` changes. Simulated rays all share the stamp, so there it is 0.

**Static process covariance.** With velocity scaling enabled, `robot_localization`
multiplies the pose process covariance by the squared norm of the estimated
twist. When the wheels read still, this drives the position process noise
toward zero and makes the EKF slow to accept scan position corrections after a
shove. `dynamic_process_noise_covariance: false` keeps the configured position
process noise active while parked. The earlier velocity-scaled tuning
(`8a719ab`) helped isolated `noise_correction` runs but failed both full-suite
attempts (growth ratios 2.17 and 2.49).

### config/slam.yaml

**base_frame: lidar** (was `root`). slam_toolbox 2.8.5 caches each scan frame's
mounting transform when it first sees that frame. Our lidar moves with the head
relative to heading-fixed `root`; a fixed cached mount interprets head motion as
robot motion. Using the sensor itself as SLAM's tracking base makes that cached
transform identity. The stamped `nav_odom->lidar` lookup carries the head's yaw
and offset on every scan; `map->nav_odom` still corrects the public root pose.
slam_toolbox's `/pose` and `map_start_pose` are therefore lidar poses. `map_pose_publisher`
(`backend_frame: lidar`) converts the first to root, covariance included, and the backend
(`start_pose_frame: root`) converts the team start to the lidar at the first scan. Until TF
covers a pose's stamp, that pose is not used.
AMCL and rf2o keep their `root` base and refresh the moving mount each scan
([AMCL](#configamclyaml)). This does not compensate physical scan
tilt or height changes missing from the planar TF tree.
Start a new mapping session after this change; do not resume a serialized graph
created with the old root tracking base.

**minimum_travel_distance: 0.1** (was 0.5). A jerk (slip, bump, collision;
see `sim/src/pose_emulator.cpp`'s `trigger_jerk`) is invisible to wheel
odometry, so a slow or stopped robot never travelled 0.5m, slam_toolbox never
matched a new scan, and `map->odom` froze. Live check: a stationary
`trigger_jerk` got no update in 30s at 0.5, while `/cmd_vel` motion updated
normally. 0.1m is two cells, cheap enough and prompt.
`minimum_travel_heading: 0.05` also admits scans as the lidar/head rotates,
including a parked coverage sweep.

**min_laser_range: 0.15** (slam.yaml and amcl.yaml `laser_min_range`). The
RPLIDAR A2M8's minimum is 0.05 m (real scans report `range_min` 0.05), so 0.15
is a margin, not the hardware limit. It is kept because nothing proves the
self-filter covers the body: [`lidar_self_filter`](../thornbots_pkg/README.md#lidar_self_filter)
blanks the level-pitch head sector measured for the earlier upright mount;
the restored mount and nose-up/down sectors still need robot validation, and
the 2026-10-18 robot capture logged per-scan statistics rather than per-beam
ranges (0.05-0.15 m returns were never inspected). Sim cannot test it: its
lidar never sees the robot. The physical range/mount gate is maintained in
[ROBOT_TESTS LIDAR-mount](../docs/ROBOT_TESTS.md#consolidated-hardware-checks).

**correlation_search_space_dimension: 2.5** (was 0.5) and
**minimum_time_interval: 1.0** (was 0.5), `f23c6be`: see Tuning history.

## Tuning history (2026-07-26/27)

These two days searched for a config that passes `drift_correction` and
`drift_correction_obstacle`. Run-by-run logs are in this file's git history.

### Outcome: tuned `slam`, no EKF

Widening `correlation_search_space_dimension` to 2.5 did the work. At 0.25
slip, raw odometry can sit ~0.53m off true pose at the far corners, outside a
+-0.25m window. `minimum_time_interval: 1.0` gives fewer, wider-baseline
matches on the fast corners; 0.1 measured 0.89m.

At the current 0.15 slip, three full-suite runs gave `drift_correction`
0.3125/0.3261/0.3224m and `drift_correction_obstacle` 0.3150/0.3002/0.3194m.
Every amcl config spread 0.4-1.3m run to run. `kMaxDelta` (in
`sim/test/localization/localization_suite.cpp`) went from 0.30m to 0.40m, ~25% over
the worst sample, and the scenarios then present passed reliably.

`auto.launch.py` defaults to `amcl`, so pass
`localization_mode:=slam` to get this configuration.

### Closed levers

Measured and reverted. Don't reopen without new information.

| Knob | Tried | Result |
| --- | --- | --- |
| `amcl.yaml` alpha1-5 | 0.2 (alpha3/5), 0.07 (all) | 0.51m / 0.47m vs 0.43-0.44m |
| `amcl.yaml` min/max_particles | 2000/5000 | 0.45m |
| `amcl.yaml` sigma_hit | 0.08 -> 0.15 | 1.12m |
| `ekf.yaml` x/y `process_noise_covariance` | 0.05 -> 0.02, 0.05 -> 0.1 | spreads overlap, 0.40-1.00m at one config |
| `slam.yaml` distance/minimum_distance_penalty | 0.5 -> 1.0/0.8 | no gain over the search-space change |
| `slam.yaml` minimum_time_interval | 0.5 -> 0.1 | 0.89m |

amcl was rechecked at the looser 0.15 slip and 0.30m threshold. The verdict
held.

### Why the map-based drift scenarios are hard

`sim/src/pose_emulator.cpp` adds only `(1 - slip_ratio)` of each true step to `/odom`,
so `odom_error(t) = slip_ratio * |true_pos(t) - true_pos(t0)|`, measured from
the start point, not along the path. The loop's corners reach 2.12m from
spawn, so at 0.25 slip the correction must move ~0.53m, over 2.5x the 0.20m
threshold of the time. Plain amcl has only its scan match for absolute
position and can't get under that. Configs that tracked the true error more
faithfully landed closer to 0.53m.

Two findings locate the remaining error:

- rf2o is fine. In a 50s bag, `/odom` moved +2.272m in x against ~3.03m true,
  while `/scan_odom` and `/localization/odom` moved +2.932m, within ~3%.
- The error ramps. `map->odom` climbs from ~0.04-0.08m at t=2s to 0.65-0.76m
  at t=45s and peaks at loop close. Error measured from the start point
  should shrink as the robot returns to its start corner, so this looks like
  path-length drift in the fused estimate upstream of amcl, not filter noise.

### `slam --use-rf2o`: worse

Back to back on a quiet host against plain `slam`: `drift_correction`
1.0659m vs 0.5066m, `drift_correction_obstacle` 0.8652m vs 0.4876m, and
`noise_correction` newly failing (growth_ratio 2.42). Likely cause, from
reading the code rather than bags: `slam_toolbox` corrects relative to its
`odom_frame`, which here is the EKF output, so the EKF's rf2o position
correction and slam_toolbox's correction stack on the same lidar data.

### Measurement caveats

- Host load corrupts results. One batch ran beside ~18 agent sessions (load
  4-8 on 22 CPUs) and its `--use-rf2o` numbers were unusable. Check `uptime`
  and `ps aux --sort=-%cpu` before trusting a number near threshold.
- Bringup failures are distinct from tuning results. Check lifecycle activation
  and each link of `map -> nav_odom -> odom -> root` before interpreting an
  absent `map->root` as missing raw odometry. A discarded startup is not an
  accuracy sample.
- The metric is a max over a 45s drive, so one transient correction sets it.
  No process-noise knob can change that.
- Geometry changes invalidate baselines. The 0.1642m `amcl+ekf` result and
  the 0.20m threshold came from a 2m loop (corners ~1.80m from spawn), before
  `4f182e7` widened it to 3m (~2.12m).


### Initial field position

Raw `/odom` boots at `(0, 0)` for both teams, with field-aligned axes and
heading-fixed `root` (identity yaw). Navigation adds the independent per-team
field start supplied by `thornbots_pkg/auto.launch.py`: `red_start_x`,
`red_start_y`, `blue_start_x`, `blue_start_y`, in metres from field centre.
That launch owns the only defaults; configure surveyed per-robot values in
`/etc/thornbots/launch.env` through `AUTO_LAUNCH_ARGS`
([configuration](../thornbots_pkg/README.md#point_to_cv_target)). No team-pair
mirroring is assumed. Firmware contains no start position: the Jetson sets
MCB navigation through RELOCALIZE after receiving the referee team.
Both chassis boot headings are π/2 (+y); chassis heading remains separate from root yaw.
Team changes translation, never mirrors axes or rotates heading.

Navigation defaults to `seed_require_team:=true`. The `seeded_ekf` launcher
waits for the first nonzero `robot_id` on `/dji_serial_bridge/ref_sys`, then
fresh raw `/odom` captured after assignment and within 0.3 m of raw zero.
It initializes EKF with raw x/y plus team start, and all other state entries
zero. Raw stamps must be nonzero, finite in x/y, no more than 0.5 s old and
not in the future. Waiting for referee has no deadline. After assignment, missing usable
odometry logs `NAVIGATION UNAVAILABLE` every 15 s on the robot and keeps waiting; in
simulation it ends the launch after 15 wall seconds. No EKF runs with a guessed team. The first valid team is held for that run; restart bringup
to change teams.

Raw odometry is zeroed only when the MCB boots, so it is displaced when just the
Jetson stack restarts away from the start, or when the team arrives after the
robot was driven. The field position is then unknown: the MCB may have booted
anywhere, and POSE carries no MCB boot identity that could show it is still the
boot an earlier run seeded from. The gate keeps waiting without a deadline and
the launch, with CV and aiming, stays up. Navigation is unavailable:
no `/localization/odom`, `/localization/map_odom`, RELOCALIZE or NAV_GOAL, and a
`NAVIGATION UNAVAILABLE` error every 15 s. It starts by itself once raw odometry
is back within 0.3 m of zero: return the robot to where the MCB booted, or
reboot the MCB at the team start.

`use_rf2o:=false` waits for team and a near-zero raw position before publishing
the same field offset through passthrough, and reports a displaced start alike. With rf2o enabled, its raw-zero
`/scan_odom` is offset into `/localization/scan_odom` before EKF fusion ([by the running
navigation pose](#node-failures) on the robot, by the team start in simulation), so scan
position cannot pull navigation back to zero. Input stamps, twist and covariance
are preserved; `/odom` and rf2o's raw motion priors are unchanged.

The room operator workflow explicitly uses `seed_require_team:=false` with
`seed_explicit_team:=''`: navigation seeds from raw odometry without a field
offset. An explicit practice team with `seed_require_team:=false` adds that
team's start to a near-zero raw seed. These options affect navigation only.
`seed_from_raw_odom` remains accepted for compatibility; raw seeding is always
used. The former `initial_x/y` and `amcl_initial_x/y/yaw` launch arguments are
also accepted but no longer override initialization.
Simulation only: `seed_known_team:=red|blue` (default `none`) starts the EKF at
once from that team's start, skipping its wait for referee and raw odometry, so
the EKF's start is not set by data latency (the simulator's epoch-zero startup
uses it). AMCL and SLAM keep their referee wait. Also simulation only,
`ekf_frequency_hz` (default empty, keeping `config/ekf.yaml`'s 30 Hz) replaces the EKF
frequency; a lockstep simulation sets 29.4 Hz, a 34 ms period, so every EKF tick lands on one
whole-millisecond clock value.
`ekf_deterministic_order:=true` (default empty, off) sets `deterministic_measurement_order` on
the EKF, options only the [Thornbots `robot_localization` fork](../robot_localization/README.md#thornbots-fork)
has: `deterministic_measurement_order` (measurements with the same stamp, a message's pose and twist
halves or rf2o's result against the adapter's, are processed by topic name instead of in whatever order the
callbacks pushed them: a wall-time race that changed yaw by 2e-16) and `publish_queued_stamps` (a Header
per queued measurement, which lets the lockstep simulation hold its clock until a tick cannot miss one).
The stock apt package ignores them, so the simulation checks for the fork; the robot never sets them.
`rf2o_extrinsic_lookahead_s` (default empty, meaning 0) is the matching rf2o option for a lockstep simulation:
[its README](../rf2o_laser_odometry/README.md#extrinsic-lookahead) says why.

AMCL **always waits for actual REF_SYS**, including in a no-referee room
workflow. Its process, map server and lifecycle manager do not start before
the first valid team; startup then sets the team-start prior at root yaw zero.
There is no default team or global-localization fallback. A respawned AMCL
[resumes](#node-failures) instead of using the team start again. Saved-map `slam`
localization uses the same gate and team-start `map_start_pose`. Mapping bypasses
that field prior: a blank map starts at map `(0, 0, 0)` using the inverse first
navigation pose as SLAM Toolbox's reprocessing transform; loading a graph for
mapping retains its zero map start. Navigation can therefore remain field-offset
while a new map uses a local zero origin.

For another field, register the occupancy map using the
[operator workflow](../thornbots_pkg/README.md#field-day-and-room-workflow).
Map registration does not relocate raw CV aim, firmware routes or waypoints.

## Broad-field coverage

Map overlapping views of both side lanes, the centre, and the far ends; return
through previously observed geometry and close the loop at the captured start.
A small central loop can look accurate while leaving much of the field unseen.
Inspect coverage and wall placement, including the backs of obstacles, before
deploying the map. Keep a rollback snapshot if a transfer distorts established
walls.

Use level, parked observation stations around rough ground. Pause scan insertion
before a rough transfer, drive using the existing controls, stop on level ground,
and let the chassis settle before resuming. On the real robot, keep the head
centred and still while mapping: the Oct 25 rehearsal measured head-turn-dependent
map shifts and the lidar mount remains under investigation. Old workflow prompts suggesting a parked head
sweep are not hardware acceptance guidance. Both workflow modes launch the full
`auto.launch.py` graph (without YOLO), including CV aim and idle looks by default. For
manual mapping/localization append `enable_cv_target_bridge:=false
 enable_target_selector:=false enable_target_tracker:=false`
(on one command line). These flags suppress Jetson head commands; they do not
lock the firmware gimbal. Select controller left MID
(out of automatic aim/fire) and right MID (manual no-spin), centre with the
right stick and leave it neutral; verify the head stays still. Keep the controller
on and avoid keyboard/autonomous modes during acceptance. Fill coverage gaps by moving between
level stations with overlapping views, checking that scans stay on mapped walls.
Long unobserved transfers leave wheel slip for the next match to recover.
Reduced speed alone did not make the simulated rough crossings reliable.

`pause "$SESSION"` and `resume "$SESSION"` set slam_toolbox's scan insertion.
Its service only toggles, so each command reads `paused_new_measurements`, calls
the toggle only when needed and fails unless the parameter then matches; the
live mapping session must be this session. Pause before each rough transfer;
resume parked and settled, before observing or saving. This pauses mapping
updates, not the robot. It does not repair invalid scans or an already
distorted map. If the chassis cannot settle or scan/wall overlap cannot be
recovered, stop and remap from level stations.
Hardware still needs lidar geometry, extrinsics, wheel-slip and surveyed-heading
validation; the sim's ground-truth-derived raw input establishes no wheel accuracy.

## Saved map

`clean_map` is the canonical CAD-derived occupancy image for sim's default
field, the ARCC Season 2 3v3 Battlefield (2026-11-01), not a SLAM map or
serialized pose graph. Geometry and frame placement come from
[sim's world](../sim/README.md#the-world-frame); the 2026 field's map is retired.
Its 2 cm canvas, YAML origin and thresholds are unchanged. The field frame
is REP-105, centred at (0, 0), with x toward blue's base. Pixels
are 0 occupied, 254 free and 128 unknown, including unobserved exterior and
enclosed regions. The generator requires trinary mode (also the default when
omitted), negate=0 and thresholds that decode all three intensities with a
strict margin: 128 corresponds to occupancy 127/255, between this map's
free and occupied thresholds. YAML metadata stays unchanged.

`tools/field_map.py` continues the CAD-slice workflow from the held map draft,
reading collision poses/scales of the world's first model from the SDF instead
of duplicating placement.
It slices at nominal sim lidar z = 0.357296694 m (the 2026-10-26 CAD's
0.368796694 m root-relative FOV reference minus the simulation's estimated
0.0115 m suspension sag), flood fills the field
interior from `--seed` (default (0, 0); this field uses (0, -2.5) because the
origin is inside the Central Wall base), keeps surfaces bordering that interior,
and grows occupied cells by one cell to cover raster discretization.
Plane intersections use a 1e-7 m tolerance to classify on-plane vertices and
deduplicate endpoints; noncoplanar intersections use the farthest distinct
endpoints. A single tangent vertex contributes no segment. A coplanar edge
contributes that edge; a fully coplanar face contributes its three edges,
not a filled horizontal surface. Segments are sampled at resolution/4,
which is approximate rasterization rather than an exact supercover. This
is a horizontal ideal-geometry slice; it does not model robot tilt, sensor
noise, dynamic obstacles or material returns. Confirm the export against
the physical field before relying on this map on hardware.

NumPy, SciPy, Pillow, PyYAML and pytest are declared test dependencies;
`rosdep install` supplies them for the existing colcon/CI test workflow.
No extra runtime dependency is needed to load the shipped PGM assets.
With those dependencies available, regenerate from this package:

```bash
python3 tools/field_map.py map/clean_map.yaml ../sim/world/ARCC_S2_3v3.sdf map/clean_map.pgm --z 0.357296694 --grow 1 --seed 0 -2.5
python3 -m pytest test/test_field_map.py
```

The registered `test_field_map` test always checks synthetic plane/mesh
fixtures, metadata constraints and independent YAML-based decoding of the
saved image; it runs in a standalone localization checkout without sim.
Optional actual-field bounds and image reproduction use an explicitly
supplied corrected-world fixture (including its package-relative meshes):

```bash
FIELD_MAP_WORLD=/path/to/sim/world/ARCC_S2_3v3.sdf python3 -m pytest test/test_field_map_fixture.py
```

To register that additional test during a colcon build, pass
`--cmake-args -DSENTRY_FIELD_MAP_WORLD=/path/to/sim/world/ARCC_S2_3v3.sdf`.
Without that option only the standalone suite is registered; direct pytest
collection reports the actual-field tests skipped when no fixture is given.
An explicitly provided missing or incompatible fixture fails the test/build.

At the slice height the map holds the perimeter and Side Walls (0.5/0.422 m),
the Central Wall base (0.422 m, its 0.17 m core enclosed and unknown), the
Central Limbo Bar's post, the Side High Grounds' 0.41 m upper tiers (outlines,
interiors unknown) and the Side Limbo Bars' two spacers each. It omits the
0.21 m Central High Ground and lower tiers, both limbo bars themselves (Side
lower bar 0.300-0.338 m, 2 cm under the slice; upper bars 0.41 m and above),
the Central Wall panel (above 0.422 m), Scoring Areas, Pipe Chutes, Bumpy Road
and the movable objectives. The sim lidar also sees the visual-only zig-zag
pole, which the map lacks. A tilted chassis can put the Side lower bar or the
0.41 m tier tops into real scans; this map does not model that. The
[sim AMCL suite](../sim/README.md#localization-drift-suite) is the runtime check
on this map; hardware needs the physical field.

## Planning maps

`map/planning_red` and `map/planning_blue` are for path planning only
([thornbots_nav](../nav_pkg/README.md#nav2-planner)); AMCL never loads them. `clean_map`
cannot plan: it is a slice at lidar height, so it shows the Central High Ground, the
lower Side High Ground tier, the bucket and the Scoring Areas as free floor.

`tools/planning_map.py` reads the same collision meshes as sim and projects everything
between 0.03 m and 0.55 m onto the floor. That covers the 0.52 m robot, so both Limbo
Bars are closed and the high grounds are blocked with their ramps. A cell is occupied if
any geometry enters it, so gaps are never wider than the mesh. Floor that cannot be
reached from the seed is occupied too; there is no unknown space.

[`map/planning_map.yaml`](map/planning_map.yaml) lists everything added by hand: the
bucket, both Scoring Areas and the opponent's Resupply Zone, which is why there is one
map per team. The dimensions are nominal; the rules allow the field to differ by 10%.

Regenerate after a change to sim's field or to that file:

```bash
python3 tools/planning_map.py ../sim/world/ARCC_S2_3v3.sdf map
python3 -m pytest test/test_planning_map.py
```

`test_planning_map` compares the saved maps with sim's mesh whenever a `sim` checkout
is beside this one, as in the workspace and in CI, or `FIELD_MAP_WORLD` names a world.
