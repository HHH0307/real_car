#!/bin/bash
cd ~/projects/IMU_ws
source install/setup.bash
ros2 launch fdilink_ahrs ahrs_driver.launch.py
