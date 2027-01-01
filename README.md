# sentry_localization

Turns `/odom` and `/scan` into `/localization/odom` (drift-limited odometry) and `/localization/map_odom`
(field pose). Drivers, URDF and the MCB relay are in [thornbots_pkg](../thornbots_pkg/README.md).

## Run and test

`thornbots_pkg`'s `auto.launch.py` includes `launch/localization.launch.py`; never start a second one
beside it. `localization_mode` picks the owner of `map->nav_odom`:

- `amcl` (default, matches): AMCL on `<map_file>.yaml`.
- `mapping`: slam_toolbox builds a map, or extends a saved graph with `load_map:=true`.
- `slam`: slam_toolbox on a saved graph ([second class](../docs/ROADMAP.md#localization-policy)). Add
  `use_rf2o:=false`: with the EKF, both correct from the same scans and drift got worse.
- `none`: odometry only, no `/localization/map_odom`.

`use_rf2o` (default true) makes `/localization/odom` an EKF of wheel velocity and rf2o x/y; false passes
raw `/odom` plus the team start through. `map_file` has no extension; no pose graph ships, so `slam` and
loaded `mapping` need one saved by `mapping`. `slam` with `load_map:=false` starts no backend.

```bash
colcon test --packages-select sentry_localization
ros2 launch sim localization_tests.launch.py    # drift and shove suite
```

Nodes are Rust, in `rust/`, except `localization_backend`, which subclasses Nav2 and slam_toolbox in C++.

Run the [sim suite](../sim/README.md#suites) after changing a backend, the EKF or tuning.
Build with `--symlink-install` (it reads installed YAML); check `uptime` first.

## Contract with thornbots_pkg

`/odom` is zero where the MCB booted; `/scan` is after `lidar_self_filter`. `thornbots_pkg` publishes the
translation-only `nav_odom->odom` from `/localization/odom` ([frames](../thornbots_pkg/README.md#pose_translator)).

- **`/localization/map_odom` can be invalid** (NaN x/y, infinite variance): without a backend pose, with
  one over 1 s old, or without local history at its stamp. Check before use.
- `mcb_relay` uses the field pose with `amcl` and saved-map `slam`, else `/localization/odom`: a blank
  map's zero is not on the field.

## Initial field position

Raw `/odom` starts at zero, heading +y, for both teams. Navigation adds the team start (`red_start_x` etc.,
metres from field centre), translation only. Defaults live only in `auto.launch.py`; set surveyed values in
`/etc/thornbots/launch.env` via `AUTO_LAUNCH_ARGS`.

- Navigation waits indefinitely for a nonzero `robot_id`, then needs `/odom` under 0.5 s old within 0.3 m
  of zero. The first team holds until bringup restarts.
- **`NAVIGATION UNAVAILABLE`**: raw odometry is displaced or missing, so no `/localization/*`, RELOCALIZE
  or NAV_GOAL; CV and aiming continue. Return the robot to where the MCB booted, or reboot the MCB at the
  team start; navigation then starts itself.
- AMCL and saved-map `slam` always wait for a real referee team and start at its start; blank `mapping`
  starts at map zero.
- No referee: `seed_require_team:=false` uses raw odometry, no offset; add `seed_explicit_team:=red|blue`
  for that start. Neither unlocks AMCL.
- `seed_from_raw_odom`, `initial_x/y` and `amcl_initial_x/y/yaw` do nothing.

## Node failures

On the robot dead nodes restart after 2 s, up to 100 times, except: `slam_toolbox` (would restart at the
team start or a blank map; `map_odom` goes invalid within 1 s), `map_autosaver` (end the mapping run), and
AMCL with `use_rf2o:=false`. In sim nothing restarts and an EKF exit ends the launch.

- Restarted rf2o loses corrected slip, so `scan_navigation_publisher` re-offsets from
  `/localization/odom`, never the team start. `passthrough_odom_publisher` recovers only within 0.3 m of
  raw zero.
- Only a launch's first EKF seeds from raw `/odom`; later ones wait for `/localization/scan_odom`, or log
  `NAVIGATION UNAVAILABLE: the EKF restarted`.
- AMCL resumes from a `/localization/map_correction` under 10 s old, else logs `MAP LOCALIZATION
  UNAVAILABLE`: set `/initialpose`.
- Otherwise restart the stack at the team start and reboot the MCB there.

## Testing

### Scan timing test

Measures `scan_pose_time_offset_s` ([why](#late-rf2o-positions)). Run in the container beside the stack,
`use_rf2o:=true`, cleared area: `ros2 run sentry_localization scan_timing_test` (offline:
add `--bag scan_timing_<time>/bag`). It never
commands motion.

- Drive by remote: straight legs of 2 m or more at 2 m/s or more, forward then back on one line, hard
  starts and stops, 1 s still between legs, head still. It stops after three legs each way (`--legs`) or
  300 s (`--timeout`); `scan_timing_<time>/` keeps bag, `result.txt` and logs.
- `PASS` (exit 0) prints the offset ±95%, the setting and EKF error with the fix off/on, applying nothing.
  `FAIL` (exit 1) gives a reason.
- Average four headings a quarter turn apart: the 88 ms sweep makes the offset depend on which rays see
  walls.
- Slipping wheels look like delay, invisibly: use a grippy floor; repeat at another speed or surface.
- Replay uses loopback-only domain 98 (`--domain`). Other recorders' bags need `--stamp-mode now` or
  `first_sample`.

### Robot parked acceptance

Accepts rf2o's parked reference scans. Sim can't: the real lidar takes about 100 ms per scan, so a panning
head skews it.

1. Build; record package SHAs and rf2o's active parameters. Run the normal stack, `use_rf2o:=true`, in a
   cleared, operator-controlled area.
2. Bag `/scan_odom`, `/scan_odom/quality`, `/odom`, `/localization/odom`, `/scan`, `/scan_raw`, `/tf`,
   `/tf_static`. Keep [`room_check`](../thornbots_pkg/README.md#parked-room-health-check) output from
   `ros2 run thornbots_pkg room_check --ros-args -p duration_s:=180.0 -p require_rf2o:=true -p require_localization:=true`.
3. Park 180 s or more while people cross, including one present at an anchor who then leaves. Pan the head
   at measured competition speed **both ways**: full turns, sweeps, returns. Record the speed.
4. Wheels held, `/odom` still, head panning: shove the chassis about 4 cm **under 4 cm/s** (aim 3.5).
   Measure it independently; mark it in the bag. A fast bump doesn't count.
5. Outside the shove and settling, `/scan_odom` XY steps at most 5 mm, and `/scan_odom` and localized root
   within 3 cm of the park origin. Across the shove both match the measurement within 1 cm. Report steps
   near crossings, reversals and anchor refreshes separately.
6. Reject for failed matches, missing scans, stale TF, clock errors, coverage gaps, or wheel fallback hiding
   a bad match; a `room_check` pass isn't enough. Keep bag, calculations and SHAs.

## Constraints

Tried in sim and no better, so don't retry without new evidence: AMCL `sigma_hit` 0.15, `alpha3`/`alpha5` 0.2,
2000/5000 particles; EKF x/y process noise 0.02 or 0.1, dynamic process noise; SLAM distance penalties
1.0/0.8; rf2o `fail_valid_fraction` 0.05.

### launch/localization.launch.py

- rf2o `fixed_heading: true`: `root` never turns; otherwise yaw error rotates x/y.
- rf2o `odom_prior_topic: /odom`: otherwise moves from rest come up short.
- Backends share a process with their lifecycle manager: split, `configure` races DDS discovery. Without
  the manager slam_toolbox never publishes `map->nav_odom`.
- `fastdds_no_shm*.xml`: stale `/dev/shm/fastrtps_*` can hang a node at startup, deaf to SIGINT. Over shared
  memory a respawned node can also stay deaf for good: running nodes keep writing to the deleted port file of
  the process it replaced. Every node that respawns uses them. Keep `maxInitialPeersRange` at 120, as in `thornbots_pkg`'s
  `fastdds_local.xml`, or pinned nodes with high participant ids miss each other.
- `ekf_deterministic_order` needs the [fork](../robot_localization/README.md#thornbots-fork); apt ignores it.

### config/rf2o.yaml

- Grade matches on their own evidence, never against `/odom`: on Bumpy Road the wheels slip.
- A failed match must change the increment, not just go unpublished: the pose accumulates.
- `max_extrinsic_age` needs full-rate head TF; throttled, clean scans are skipped.
- `reference_scans` ([how](../rf2o_laser_odometry/README.md#parked-reference-scans)): still `/odom` isn't a
  still chassis; anchors must expire and drop on motion.

### config/amcl.yaml

- `TrackedMountAmcl` (`src/localization_backend.cpp`) re-reads the head-mounted lidar's offset each scan;
  stock AMCL caches it. Uses AmclNode internals: recheck after nav2 upgrades. Only a drive with a sweeping
  head shows the bug.
- Lower `alpha1`-`alpha5` crash AMCL at startup.
- `robot_model_type` stays omni: the chassis strafes. Raising `max_beams` (500) fell behind real time.

### config/ekf.yaml

- Don't fuse rf2o yaw, or take heading from TF: that TF comes from this filter's output.

#### Late rf2o positions

rf2o positions arrive about 90 ms after the scan. Any `scan_pose_time_offset_s`, 0 included, enables both
EKF replay and restamp; either alone is worse. An offset off by `d` s costs `speed * d` m: [measure
it](#scan-timing-test), again when the driver's `stamp_from_first_sample` changes. Sim needs 0.

### config/slam.yaml

- `base_frame: lidar`: graphs saved with a `root` base frame can't be continued.

## Saving maps

`map_autosaver` saves to `<map_save_dir>/<boot time>/` every `map_save_period_s`; load with
`load_map:=true map_file:=<dir>/map`. `map.posegraph` and `map.data` are links: copy the whole directory or
follow links. Don't use slam_toolbox's `save_map`; it mostly fails on the sentry.

### Explicit mapping snapshots

`/map_autosaver/save_now` ([SaveMap.srv](srv/SaveMap.srv)) works without autosave and never overwrites.
The caller owns parked checks, session identity, `boot.json`, stopping the robot and `minimum_stamp`. After
`serialize_timeout_s` the call fails but the saver stays busy. Success doesn't prove the graph loads.

## Broad-field coverage

Commands: [operator workflow](../thornbots_pkg/README.md#field-day-and-room-workflow).

- Map overlapping views of both side lanes, centre and far ends, then return to the start through known
  geometry. A small central loop can look accurate yet miss most of the field. Check obstacle backs before
  deploying.
- Observe from level, parked spots. Before rough ground `pause`; cross; stop on level ground; let the
  chassis settle; `resume`. This pauses mapping, not the robot; slower driving isn't enough.
- Keep the head centred and still; turning shifts the map. Append `enable_cv_target_bridge:=false
  enable_target_selector:=false enable_target_tracker:=false` (doesn't lock the firmware gimbal).
- Controller: left and right switch MID; centre the head with the right stick, leave it neutral, check it
  stays still. Keep the controller on; no keyboard or autonomous modes.
- Pausing doesn't repair a distorted map. If scans miss mapped walls, stop and remap; keep the last good
  snapshot.

## Saved map

`map/clean_map` is a lidar-height slice of sim's field (ARCC Season 2 3v3): it lacks low platforms, ramps,
limbo bars and movable objects, which a tilted robot may see. Compare with the real field before relying
on it. Regenerate after a field or lidar height change:

```bash
python3 tools/field_map.py map/clean_map.yaml ../sim/world/ARCC_S2_3v3.sdf map/clean_map.pgm --z 0.357296694 --grow 1 --seed 0 -2.5
python3 -m pytest test/test_field_map.py
FIELD_MAP_WORLD=$PWD/../sim/world/ARCC_S2_3v3.sdf python3 -m pytest test/test_field_map_fixture.py
```

`--z` is sim lidar height less 11.5 mm sag; `--seed` must be free floor.

## Planning maps

`map/planning_red`/`_blue` are only for [Nav2](../nav_pkg/README.md#nav2-planner); `clean_map` shows low
platforms as free. Hand additions are in [`map/planning_map.yaml`](map/planning_map.yaml). Regenerate:
`python3 tools/planning_map.py ../sim/world/ARCC_S2_3v3.sdf map`, then `test/test_planning_map.py`.

## Licence

[GPL 3.0](LICENSE) or later.
