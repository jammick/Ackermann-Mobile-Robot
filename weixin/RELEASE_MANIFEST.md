# Ackermann Release Baseline

The only deployable ROS sources are:

- `r3plus_manager/r3plus_manager/r3plus_manager_node.py`
- `ros_car_core/*.py` -> `/home/sunrise/ros_car/src/yahboomcar_ctrl/yahboomcar_ctrl/`
- `ros_car_core/*.launch.py` -> `/home/sunrise/ros_car/src/yahboomcar_ctrl/launch/`

Build on the robot with:

```bash
cd /home/sunrise/ros_car
source /opt/ros/humble/setup.bash
colcon build --packages-select r3plus_manager yahboomcar_ctrl --symlink-install
sudo systemctl restart r3plus-manager
python3 /home/sunrise/ros_car/tools/verify_r3plus_runtime.py
```

For a controlled upload from the development machine, use
`tools/release_r3plus.py`. It creates a backup, builds, restarts the manager,
runs the health check and restores the backup when release verification fails.

`build/`, `install/`, and `__pycache__/` are generated artifacts, not edit
targets. The manager is the sole owner of feature process groups; it must not
use global `pkill -f` cleanup during normal operation.

Known deferred risk: historical source snapshots may contain plaintext API
credentials. Credential rotation and backup cleanup are deliberately outside
this stabilization release.
