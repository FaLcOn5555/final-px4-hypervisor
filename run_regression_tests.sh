#!/bin/bash

echo "============================================="
echo " PX4 Drone Hypervisor Regression Test Suite "
echo "============================================="

cd ~/final_px4_hypervisor_ws || exit 1

echo "[1/4] Sourcing ROS 2 Humble..."
source /opt/ros/humble/setup.bash

echo "[2/4] Building final_px4_hypervisor package..."
colcon build --packages-select final_px4_hypervisor

echo "[3/4] Sourcing workspace..."
source install/setup.bash

echo "[4/4] Running regression tests..."
python3 src/final_px4_hypervisor/test/test_hypervisor_logic.py
python3 src/final_px4_hypervisor/test/test_scenarios.py
echo "[Extra] Running readable scenario demo..."
python3 src/final_px4_hypervisor/final_px4_hypervisor/scenario_demo.py
echo "============================================="
echo " Regression testing completed successfully "
echo "============================================="
