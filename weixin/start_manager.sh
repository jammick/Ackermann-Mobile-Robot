#!/usr/bin/env bash
# ROS setup.bash reads optional environment variables that may be unset under
# systemd, so nounset (-u) is intentionally not enabled here.
set -eo pipefail

# ALSA card indexes change when USB devices are re-enumerated. Audio nodes use
# stable Newmine/duplexaudio names, so the manager must not force card numbers.
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source /home/sunrise/ros_car/install/setup.bash
exec python3 -c 'from r3plus_manager.r3plus_manager_node import main; main()'
