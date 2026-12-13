#!/bin/bash
# Entry point of the FDC-MPPI demo image: source the workspace and run the driver.
set -e
source /opt/ros/noetic/setup.bash
source /home/fdc/FDC-MPPI/devel/setup.bash
exec python3 /opt/fdc_demo/run_demo.py "$@"
