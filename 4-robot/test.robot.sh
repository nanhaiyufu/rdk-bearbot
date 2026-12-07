#!/bin/bash

cd /home/sunrise/doc/4-robot
source /opt/ros/humble/setup.bash
source q1-sdk-v1.1.8.0/install/setup.bash

# 检查电池管理 (BMS) 数据
timeout 5 ros2 topic echo /aima/hal/bms/state --once


