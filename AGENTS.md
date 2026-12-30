# sentry_localization

Read the [README](README.md); its [constraints](README.md#constraints) before changing any YAML value or
launch parameter. Launch through `thornbots_pkg`'s `auto.launch.py`, never beside it.

- Owns SLAM, AMCL, the EKF and their tuning, including rf2o's. Hardware, URDF and the MCB relay are in
  `thornbots_pkg`.
- Build with `--symlink-install`, and check the installed YAML when an edit seems to do nothing.
- After a backend or noise change, run the [sim drift suite](../sim/README.md#localization-drift-suite). After
  an rf2o change also run `scan_degraded`, and `drift_correction` at 0.15 slip.
