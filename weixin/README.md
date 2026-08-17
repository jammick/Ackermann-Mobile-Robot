# Ackermann Deployment and Mini-Program Sources

`ros_car_core/` is the deployable Ackermann feature baseline. It maps onto the
standard ROS2 package at `src/yahboomcar_ctrl/`:

- Python nodes -> `yahboomcar_ctrl/`
- `*.launch.py` -> `launch/`
- YAML files -> `config/`
- behavior-tree XML -> `behavior_trees/`

`r3plus_manager/` and `r3plus_interfaces/` are the matching manager and service
packages. The canonical full ROS2 workspace source is also checked in under the
repository root `src/`, including Astra and YDLidar drivers.

Use `tools/release_r3plus.py` for a controlled update. It creates a remote
backup, builds the affected packages, restarts the manager, verifies health and
rolls back on failure. Do not edit remote `build/`, `install/`, `__pycache__/`
or legacy copies; they are not source of truth.

`miniprogram_core/` is the mini-program source. After editing it, synchronize
the generated/packaged `ant/miniprogram/` copy before release. Never commit
`ant/project.private.config.json`, API keys, maps or local music files.
