SYSID experiment tasks (pixi)

Overview
--------
This repository includes a helper shell script for running system-identification
experiments with automatic ROS bag recording:

  code/utils/scripts/run_sysid_experiment.sh

To make it easy to run from the `code/surface-computer` workspace, there are
three pixi tasks defined in `pixi.toml`:

- `run_sysid`      – runs the experiment in the foreground (non-detached).
- `run_sysid_bg`   – runs the experiment in the background and writes a
  dated logfile to `/tmp`.
- `run_sysid_shell` – launches an interactive pixi shell, runs the
  `run_sysid_experiment.sh` inside that shell (with any arguments you supply),
  and leaves you in the interactive shell after the script completes. This is
  useful for debugging or when you want the full pixi environment and an
  interactive prompt.

All tasks change directory into the sibling `../utils/scripts` directory and
invoke `./run_sysid_experiment.sh`. Any additional CLI arguments you pass to
the pixi task are forwarded to the script.

Examples
--------
Run an interactive full-system experiment with two depth setpoints:

  # from repository root, or from code/surface-computer
  pixi run humble.run_sysid -- full --depth 2.0 3.0 --depth-pid 0.5 0.05 0.1

Run the same experiment in the background and keep logs in /tmp:

  pixi run humble.run_sysid_bg -- full --depth 2.0 3.0 --depth-pid 0.5 0.05 0.1

Notes and tips
--------------
- The pixi tasks are defined in `code/surface-computer/pixi.toml` under the
  `humble` feature. If you use a different feature name adjust the `pixi run`
  invocation accordingly.

- The tasks will attempt to source the repository-local overlay at
  `code/surface-computer/install/setup.bash` before running the experiment.
  This makes locally-built message packages (for example `batman_msgs`) and
  any workspace overlays available to `ros2` and `ros2 bag` inside the pixi
  environment. If `install/setup.bash` is not present the task will continue
  without error (useful when running on systems without a local build).

  Note: These pixi tasks intentionally do NOT source `/opt/ros/...` — the
  pixi environment is expected to provide a working ROS runtime. If you need
  to source additional system overlays, let me know and I can add that.

- `run_sysid_bg` detaches the process using `nohup` and redirects stdout/stderr
  into `/tmp/sysid_<timestamp>.log` — check that file for runtime logs.

- If you prefer the script to record bags to a different directory, use the
  `--bag-dir` or `--bag-name` options supported by
  `run_sysid_experiment.sh`.

Troubleshooting
---------------
- If the pixi task does not start, verify the relative path from
  `code/surface-computer` to `../utils/scripts` in the task matches your
  repository layout. In this project the scripts live at
  `code/utils/scripts/run_sysid_experiment.sh`.

- To run the script manually (for debugging) do:

  cd code/utils/scripts
  ./run_sysid_experiment.sh full --depth 2.0 3.0 --duration 30

Questions or changes
--------------------
If you'd like the pixi tasks to be installed under a different feature or to
support additional environment setup (sourcing ROS, activating conda, etc.),
I can add that and update this documentation accordingly.
