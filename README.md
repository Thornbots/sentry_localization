# sentry_localization

SLAM, AMCL and EKF localization for the Sentry, with their tuning. It turns `/odom` and `/scan` into
`/localization/odom` (drift-limited odometry) and `/localization/map_odom` (field pose). Drivers, the robot
description and the MCB relay are in [thornbots_pkg](../thornbots_pkg/README.md).

`thornbots_pkg`'s `auto.launch.py` includes `launch/localization.launch.py`. Run that; never start a second
localization launch beside it.

## Modes

`localization_mode` picks what owns `map->nav_odom`:

| Value | Owner | Use |
| --- | --- | --- |
| `amcl` (default) | `nav2_amcl` and `nav2_map_server` | matches: particle filter on `<map_file>.yaml` |
| `mapping` | `slam_toolbox` | build a map, or extend one with `load_map:=true` |
| `slam` | `slam_toolbox`, localization mode | localize on a saved pose graph; [second class](../docs/ROADMAP.md#localization-policy) |
| `none` | nobody | odometry only |

`use_rf2o` picks the source of `/localization/odom`, in any mode:

| Value | Source |
| --- | --- |
| `true` (default) | the EKF: wheel velocity from `ekf_input_publisher`, x/y from rf2o through `scan_navigation_publisher` |
| `false` | `passthrough_odom_publisher`: raw wheel odometry plus the team start |

`ros2 launch sentry_localization localization.launch.py --show-args` lists every argument. What it doesn't
say:

- `map_file` has no extension. No pose graph ships, so `slam`, and `mapping` with `load_map:=true`, need the
  `map_file` of a graph saved from a `mapping` run.
- `auto.launch.py` sets `load_map` false under `mapping`, and turns on `autosave_map` on the robot.
- `slam` with `load_map:=false` starts no backend. `amcl` ignores `load_map`.

### Outcome: tuned `slam`, no EKF

`localization_mode:=slam` needs `use_rf2o:=false` too, since rf2o is on by default. With the EKF, slam_toolbox
and rf2o both correct from the same scans, and the sim drift suite got clearly worse.

## Contract with thornbots_pkg

| Topic | Direction | Meaning |
| --- | --- | --- |
| `/odom` | in | raw wheel odometry; zero where the MCB booted |
| `/scan` | in | after `lidar_self_filter` |
| `/dji_serial_bridge/ref_sys` | in | the team |
| `/localization/odom` | out | `root` in `nav_odom`, in every mode |
| `/localization/map_odom` | out | `root` in `map`, one result per `/localization/odom`; not with `none` |

- `thornbots_pkg` owns raw `odom->root`, and publishes `nav_odom->odom` from `/localization/odom` against the
  same-stamp `/odom`. That TF is translation only. Frame roles are in [its
  README](../thornbots_pkg/README.md#pose_translator).
- **`/localization/map_odom` can be invalid**: NaN x/y and infinite xy/yaw variance, at the input's stamp.
  Check that it is finite and check its covariance before using it. It is invalid without a backend pose, with
  one over 1 s old (`max_backend_age_s`), or without local history at the backend pose's stamp.
- It combines the backend pose with the local pose *at the backend's capture stamp*, never with the latest TF:
  AMCL future-dates its TF. Its covariance is the local one rotated into `map` plus the backend's.
- While AMCL's pose is missing or 0.5 s old, `map_pose_publisher` asks it for a no-motion update, at most
  twice a second, so the covariance stays fresh while parked.
- `mcb_relay` uses the field pose with `amcl` and saved-map `slam`. Under `mapping` and `none` it uses
  `/localization/odom`, because a blank map's zero is not on the field.

### Lockstep simulation

These parameters are off on the robot. With `backend_result_topic` set, `map_pose_publisher` answers input `t`
only after AMCL has answered every scan up to `t - backend_delay_s`. AMCL (`scan_result_topic`) then answers
each scan once, in stamp order, with its pose or an empty `frame_id`, and starts from `start_pose` at
`start_at_s` with its own seed. All these topics are reliable and transient-local, because one lost scan or
answer would stop the simulation forever. The launch arguments marked "Simulation only" belong to this too.
`ekf_deterministic_order` needs the [Thornbots robot_localization
fork](../robot_localization/README.md#thornbots-fork); the apt package silently ignores it.

## Initial field position

Raw `/odom` starts at zero for both teams, with field axes and a fixed heading. Navigation adds the team's
start: `red_start_x`, `red_start_y`, `blue_start_x`, `blue_start_y`, metres from field centre. Their only
defaults are in `auto.launch.py`; set surveyed values for a robot in `/etc/thornbots/launch.env` through
`AUTO_LAUNCH_ARGS`. The team changes the translation only, never the axes or the heading. Both chassis boot
facing +y; `root` yaw stays zero.

- Navigation waits, without a deadline, for the first nonzero `robot_id`. It then needs a fresh `/odom` (at
  most 0.5 s old) within 0.3 m of zero. The first team is held for the run: restart bringup to change it.
- **`NAVIGATION UNAVAILABLE` in the log** means raw odometry is displaced or missing. The robot's place is
  unknown, so there is no `/localization/odom`, `/localization/map_odom`, RELOCALIZE or NAV_GOAL. CV and
  aiming keep running. Return the robot to where the MCB booted, or reboot the MCB at the team start;
  navigation then starts by itself.
- AMCL and saved-map `slam` always wait for a real referee team, also in a room without a referee. They then
  start from that team's start. A blank `mapping` run starts at map zero.
- Without a referee, `seed_require_team:=false` starts navigation from raw odometry with no field offset. Add
  `seed_explicit_team:=red|blue` for that team's start. Neither unlocks AMCL.
- `seed_from_raw_odom`, `initial_x/y` and `amcl_initial_x/y/yaw` are accepted and do nothing.

## Node failures

On the robot the launch restarts a dead node after 2 s, up to 100 times. In simulation nothing restarts, and
an EKF exit ends the launch.

| Node | On exit | Afterwards |
| --- | --- | --- |
| `ekf_input_publisher` | restarted | the EKF coasts meanwhile |
| `rf2o_laser_odometry`, `scan_navigation_publisher` | restarted | scan position continues from the running navigation pose |
| `passthrough_odom_publisher` | restarted | the same position, but only within 0.3 m of raw zero; elsewhere [navigation is unavailable](#initial-field-position) |
| `map_pose_publisher` | restarted | invalid poses until the backend's next one |
| EKF (`ekf_filter_node`) | restarted | continues from scan position |
| AMCL (`localization_container`) | restarted with `use_rf2o:=true`, else left dead | continues from its last good correction |
| `slam_toolbox` | left dead | it would restart at the team start or on a blank map; `map_odom` turns invalid within 1 s |
| `map_autosaver` | left dead | saves stop: end the mapping run |

- **Scan offset.** rf2o restarts at raw `/odom`, without the slip it had corrected. So
  `scan_navigation_publisher` takes a new offset from `/localization/odom` at the first scan's stamp, never
  from the team start.
- **EKF.** Only a launch's first EKF may seed from raw `/odom`: after driving, slip makes it wrong even near
  zero. A later one takes `/localization/scan_odom` and publishes nothing until it has. If scan position was
  lost too, the log says `NAVIGATION UNAVAILABLE: the EKF restarted`. Restart the stack at the team start and
  reboot the MCB there.
- **AMCL.** It resumes from the retained `/localization/map_correction` if that is under 10 s old. Otherwise
  it publishes no pose and logs `MAP LOCALIZATION UNAVAILABLE`. Set the pose on `/initialpose`, or restart the
  stack at the team start and reboot the MCB there.

## Testing

```bash
colcon test --packages-select sentry_localization
ros2 launch sim localization_tests.launch.py    # drift and shove suite
```

Run the [sim suite](../sim/README.md#localization-drift-suite) after changing a backend, the EKF or their
tuning. It reads the installed YAML, so build with `--symlink-install`. A loaded host spoils its numbers:
check `uptime` first.

### Scan timing test

`scan_timing_test` measures `scan_pose_time_offset_s`, the time from a scan's stamp to when its rf2o position
was true ([why](#configekfyaml)). Run it in the container beside the running stack, in a cleared area, robot
parked, with `use_rf2o:=true`:

```bash
ros2 run sentry_localization scan_timing_test                                 # guide, record, measure
ros2 run sentry_localization scan_timing_test --bag scan_timing_<time>/bag    # again, offline
```

It never commands motion. Drive by remote: straight legs of at least 2 m at 2 m/s or more, forward then back
along one line, hard starts and stops, 1 s still between legs, head still. It says after each leg whether it
counted, and stops after three each way (`--legs`) or 300 s (`--timeout`). `scan_timing_<time>/` keeps the
bag, `result.txt` and logs.

- **Exit 0, `PASS`:** prints the offset with its 95% uncertainty, the setting to use, and the EKF's error with
  the fix off and on. It applies nothing.
- **Exit 1, `FAIL`:** a reason and no number.
- **One heading is not enough.** The lidar measures its rays over an 88 ms sweep, so the offset depends on
  which rays see the walls across the path. Average four headings a quarter turn apart before using a number.
- **Slipping wheels look like a delay**, and nothing in the result shows it. Drive on a floor with grip, and
  repeat at another speed or on another surface.
- The replay runs on its own loopback-only ROS domain (`--domain`, 98), so it can't reach the robot. For a bag
  from another recorder, give `--stamp-mode now` or `first_sample`.

### Robot parked acceptance

This accepts rf2o's parked reference scans on the robot.

1. Build the current workspace. Record the package SHAs and rf2o's active parameters. Run the normal stack
   with `use_rf2o:=true` in a cleared, operator-controlled area.
2. Bag `/scan_odom`, `/scan_odom/quality`, `/odom`, `/localization/odom`, `/scan`, `/scan_raw`, `/tf` and
   `/tf_static`. Beside it run [`room_check`](../thornbots_pkg/README.md#parked-room-health-check) and keep
   its output:

   ```bash
   ros2 run thornbots_pkg room_check --ros-args -p duration_s:=180.0 -p require_rf2o:=true -p require_localization:=true
   ```

3. Park for at least 180 s while people cross repeatedly, including someone who is there when an anchor is
   taken and then leaves. Pan the head at measured competition speed in **both directions**: full turns,
   sweeps back and forth, and returns to earlier angles. Record the head speed.
4. With the wheels held and `/odom` still, shove the chassis slowly, **under 4 cm/s** (aim for 3.5), about 4
   cm in total, with the head still panning. Measure the displacement independently of localization, and mark
   the shove in the bag. A fast bump doesn't test this.
5. Outside the shove and its settling, every `/scan_odom` XY step must be at most 5 mm, and `/scan_odom` and
   the localized root must stay within 3 cm of the park origin. Across the shove, both displacements must
   agree with the independent measurement within 1 cm. Report steps near crossings, reversals and anchor
   refreshes separately.
6. Reject the run for failed matches, missing scans, stale TF, clock errors, coverage gaps, or wheel fallback
   that hides a bad match. A `room_check` pass alone is not enough. Keep the bag, calculations and SHAs.

Sim can't replace this. Gazebo takes all rays at once; the real lidar takes about 100 ms, so a panning head
skews each scan.

## Constraints

Values that look improvable but aren't have a one-line comment in the YAML. The rest is here.

### launch/localization.launch.py

- `fixed_heading: true` for rf2o: `root` never turns (chassis yaw is a joint below it). Without it, rf2o's yaw
  error rotates its x/y.
- `odom_prior_topic: /odom` for rf2o: its own guess is the previous scan's motion, so every move from rest
  would come up short.
- Backends and their lifecycle manager share one process, `localization_backend`, each with its own executor.
  Splitting them brings back a race in which a `configure` response arrives before DDS has discovered its
  reader.
- slam_toolbox is a lifecycle node: without its manager it never publishes `map->nav_odom`.
- `use_map_saver` is on only in `mapping`.
- `passthrough_odom_publisher` and `ekf_input_publisher` run with `config/fastdds_no_shm*.xml`. Shared memory
  can hang a node at startup, deaf to SIGINT, when killed runs left stale `/dev/shm/fastrtps_*` files. The
  `_local` file is loopback only and is used unless `remote_dds` is on.

### config/rf2o.yaml

rf2o grades every match by its own evidence, never against `/odom`: on Bumpy Road the wheels slip and rf2o is
right.

| Grade | Effect |
| --- | --- |
| good | `position_covariance` |
| degraded | adds `degraded_position_variance` along each weak axis of the match, such as along a single wall |
| failed | the match is discarded and the pose advances by `/odom`'s motion; variance grows by `failed_variance_rate` and sheds over `recovery_matches` |

- A failed match must change the increment, not just go unpublished: rf2o's pose accumulates, so its error
  would stay in every later one.
- Grades and signals are on `/scan_odom/quality`, also with `confidence_enabled` off. Record and summarize
  them with [`ros2 run sim rf2o_quality`](../sim/README.md#more-on-the-tests).
- `max_speed` to `max_good_speed`: a shove lands within one scan and reads 6-10 m/s, so a match that fast
  counts only if everything else is good.
- `max_extrinsic_age` needs the full-rate head TF. Throttle it and clean scans get skipped.
- `reference_scans` keeps a parked robot from drifting
  ([how](../rf2o_laser_odometry/README.md#parked-reference-scans)). A still `/odom` doesn't prove a still
  chassis: the anchor must expire (`reference_max_age`) and drop on motion.

### config/amcl.yaml

- `TrackedMountAmcl` (`src/localization_backend.cpp`) refreshes the lidar's x/y in `root` at every scan stamp.
  Stock AMCL caches it at the first scan, but the lidar rides the head, 0.22 m off its axis. It uses
  AmclNode's protected members: recheck it after a nav2 upgrade. Parked tests can't see this bug; a drive with
  a sweeping head can.
- `robot_model_type` stays omni: the chassis strafes.
- `alpha1`-`alpha5`: lower values crash AMCL at startup with ``pf_kdtree_cluster: Assertion `node ==
  pf_kdtree_find_node(...)' failed``. Particles collapse. To go lower, take small steps and check startup each
  time.
- `max_beams` and the particle counts multiply in cost. 500 beams fell behind real time.
- `sigma_hit` is a starting value, not a finished calibration.

### config/ekf.yaml

The covariances are guesses, not measurements.

- `odom0` fuses only velocity and an identity heading, which is `root`'s true heading. The filter rotates
  velocity by its yaw, so rf2o's yaw must not be fused: an error there drives the estimate the wrong way.
- The heading comes from `ekf_input_publisher`, not from `/odom` through TF: that path runs through
  `nav_odom->odom`, which is computed from this filter's own output.

**Late rf2o positions.** rf2o's position arrives about 90 ms after its scan stamp, and drags the estimate back
while driving. The fix is **off by default**. Setting `scan_pose_time_offset_s` to a number, 0 included, turns
on both halves: `config/ekf_late_scan.yaml` replays the wheel samples since the measurement, and
`scan_navigation_publisher` moves the stamp to when the pose was true. Either half alone is worse than
neither. An offset wrong by `d` seconds costs `speed * d` metres, so [measure it](#scan-timing-test) first,
and again whenever the driver's `stamp_from_first_sample` changes. In simulation the right value is 0.

### config/slam.yaml

- `base_frame: lidar` makes `/pose` and `map_start_pose` lidar poses. `map_pose_publisher` (`backend_frame`)
  and the backend (`start_pose_frame`) convert them to and from `root` at the scan's stamp. A pose graph saved
  with a `root` base frame can't be continued.
- `minimum_travel_heading` counts lidar rotation, so a parked head sweep adds scans.

### Tried, made it worse

Measured on the sim drift suite. Don't retry without new information.

- `amcl.yaml` `alpha3`/`alpha5` 0.2, or all alphas 0.07: larger error.
- `amcl.yaml` `sigma_hit` 0.15: more than twice the error.
- `amcl.yaml` particles 2000/5000: no better, and slower.
- `amcl.yaml` `do_beamskip`: doesn't reduce wobble; it is on against obstacles.
- `ekf.yaml` x/y process noise 0.02 or 0.1: no difference beyond run-to-run spread.
- `ekf.yaml` `dynamic_process_noise_covariance: true`: failed the full suite.
- `slam.yaml` distance penalties 1.0/0.8: no gain.
- `rf2o.yaml` `fail_valid_fraction` 0.05: no gain in a blackout.

## Saving maps

Under `mapping`, `map_autosaver` saves to `<map_save_dir>/<boot time>/` every `map_save_period_s`. Load one
back with `load_map:=true map_file:=<dir>/map`. `map.posegraph` and `map.data` are links: copy the whole
directory, or follow links.

- slam_toolbox truncates its output files. So each graph goes to its own `.graph-<n>/`, and one rename
  switches both links; a power cut keeps the last pair.
- Don't use slam_toolbox's `save_map`: it must find `/map` within 2 s, and on the sentry it mostly didn't.

### Explicit mapping snapshots

`/map_autosaver/save_now` ([SaveMap.srv](srv/SaveMap.srv)) also works with `autosave_map:=false`. It writes
PGM, YAML, graph, data and `save.json` to a new directory in one rename, and never replaces anything.

- The caller passes a new `directory` and a nonzero `minimum_stamp`: session start or the latest SLAM reset.
  The saver can't see a reset by itself.
- The caller owns parked checks, session identity, `boot.json` and stopping the robot. `validated` only
  records its verdict.
- The cached map must be newer than `minimum_stamp` and at most `max_map_age_s` old.
- After `serialize_timeout_s` the call fails, but the saver stays busy until slam_toolbox answers. A killed
  run can leave a hidden staging directory; it is never a valid snapshot.
- Success doesn't prove that slam_toolbox can load the graph.

## Broad-field coverage

Follow the [operator workflow](../thornbots_pkg/README.md#field-day-and-room-workflow) for the commands. How
to drive:

- Map overlapping views of both side lanes, the centre and the far ends, then return through known geometry to
  the start. A small central loop can look accurate and miss most of the field. Check the backs of obstacles
  before deploying.
- Observe from level, parked spots. Before rough ground, `pause`; cross; stop on level ground and let the
  chassis settle; then `resume`. This pauses map updates, not the robot. Driving slower is not enough.
- Keep the head centred and still: turning it shifts the map on the real robot. Append
  `enable_cv_target_bridge:=false enable_target_selector:=false enable_target_tracker:=false` to stop Jetson
  head commands. They don't lock the firmware gimbal.
- Set the controller's left switch to MID (no automatic aim or fire) and the right to MID (manual, no spin).
  Centre the head with the right stick, leave it neutral, and check that the head stays still. Keep the
  controller on, and don't use keyboard or autonomous modes.
- Pausing doesn't repair a distorted map. If scans no longer land on mapped walls, stop and map again. Keep
  the last good snapshot.

## Saved map

`map/clean_map` is generated from the CAD of sim's field (ARCC Season 2 3v3), not from SLAM. The field frame
is centred at (0, 0), with x toward blue's base. Pixels are 0 occupied, 254 free, 128 unknown. It is one
horizontal slice at the lidar's height, so the low platforms, ramps, limbo bars and movable objects are
missing. A tilted robot can see things this map lacks. Compare it with the physical field before relying on
it.

Regenerate it after a field or lidar height change:

```bash
python3 tools/field_map.py map/clean_map.yaml ../sim/world/ARCC_S2_3v3.sdf map/clean_map.pgm --z 0.357296694 --grow 1 --seed 0 -2.5
python3 -m pytest test/test_field_map.py
FIELD_MAP_WORLD=$PWD/../sim/world/ARCC_S2_3v3.sdf python3 -m pytest test/test_field_map_fixture.py
```

- `--z` is the lidar's nominal height in sim, less 11.5 mm of suspension sag.
- `--seed` must be free floor. (0, 0) is inside the Central Wall.
- `colcon` runs the last test only with `--cmake-args -DSENTRY_FIELD_MAP_WORLD=<world>`.

## Planning maps

`map/planning_red` and `map/planning_blue` are only for [Nav2 path
planning](../nav_pkg/README.md#nav2-planner). AMCL never loads them, and `clean_map` can't plan: it shows low
platforms as free floor.

`tools/planning_map.py` projects sim's collision meshes between 0.03 m and 0.55 m, the robot's height, onto
the floor. A cell is occupied if anything enters it, or if the seed can't reach it.
[`map/planning_map.yaml`](map/planning_map.yaml) lists what is added by hand, including the opponent's
Resupply Zone, which is why each team has a map. The zig-zag poles, donuts and cube need no entry: they stand
on blocked platforms. The real field may differ by 10%.

Regenerate after changing sim's field or that file:

```bash
python3 tools/planning_map.py ../sim/world/ARCC_S2_3v3.sdf map
python3 -m pytest test/test_planning_map.py
```
