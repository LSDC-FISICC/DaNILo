#!/bin/bash
set -e
source /opt/ros/foxy/setup.bash
source /root/dani_ws/install/setup.bash
exec "$@"
