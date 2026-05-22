#!/bin/bash

set -e

echo "====================================================="
echo " FINAL PX4 + QGC + GAZEBO + RVIZ DRONE HYPERVISOR"
echo "====================================================="

echo "[1/8] Killing old processes safely..."

# Do NOT use: pkill -f px4
# Because this script path contains 'final_px4_hypervisor_ws',
# so it can kill itself.

pkill -x px4 || true
pkill -f "px4_sitl_default" || true
pkill -f "gz sim" || true
pkill -f "gzserver" || true
pkill -f "gzclient" || true
pkill -f "MicroXRCEAgent" || true
pkill -f "QGroundControl" || true
pkill -f "rviz2" || true
pkill -f "ros2 run final_px4_hypervisor px4_hypervisor_node" || true

sleep 2

echo "[2/8] Sourcing ROS workspaces..."
source /opt/ros/humble/setup.bash
source ~/px4_hypervisor_ws/install/setup.bash
source ~/final_px4_hypervisor_ws/install/setup.bash

echo "[3/8] Starting Micro XRCE-DDS Agent..."
gnome-terminal --title="Micro XRCE Agent" -- bash -c "MicroXRCEAgent udp4 -p 8888; exec bash"

sleep 3

echo "[4/8] Starting PX4 SITL + Gazebo x500..."
gnome-terminal --title="PX4 + Gazebo" -- bash -c "cd ~/PX4-Autopilot && LIBGL_ALWAYS_SOFTWARE=1 make px4_sitl gz_x500; exec bash"

echo "Waiting for PX4/Gazebo to boot..."
sleep 25

echo "[5/8] Starting QGroundControl..."
if [ -f "$HOME/Downloads/QGroundControl.AppImage" ]; then
    chmod +x "$HOME/Downloads/QGroundControl.AppImage"
    gnome-terminal --title="QGroundControl" -- bash -c "cd ~/Downloads && ./QGroundControl.AppImage; exec bash"
else
    echo "WARNING: QGroundControl.AppImage not found in ~/Downloads"
    echo "Download it later with:"
    echo "cd ~/Downloads && wget -O QGroundControl.AppImage https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl.AppImage && chmod +x QGroundControl.AppImage"
fi

echo "Waiting for QGroundControl to connect..."
sleep 15

echo "[6/8] Spawning hypervisor obstacles and fault zones into Gazebo..."
bash ~/final_px4_hypervisor_ws/src/final_px4_hypervisor/scripts/spawn_hypervisor_obstacles.sh || true

sleep 4

echo "[7/8] Starting PX4 hypervisor autonomy node..."
gnome-terminal --title="PX4 Hypervisor Node" -- bash -c "source /opt/ros/humble/setup.bash && source ~/px4_hypervisor_ws/install/setup.bash && source ~/final_px4_hypervisor_ws/install/setup.bash && ros2 run final_px4_hypervisor px4_hypervisor_node; exec bash"

sleep 4

echo "[8/8] Starting RViz dashboard..."
gnome-terminal --title="RViz Hypervisor Dashboard" -- bash -c "source /opt/ros/humble/setup.bash && source ~/px4_hypervisor_ws/install/setup.bash && source ~/final_px4_hypervisor_ws/install/setup.bash && rviz2 -d ~/final_px4_hypervisor_ws/src/final_px4_hypervisor/rviz/hypervisor_dashboard.rviz; exec bash"

echo "====================================================="
echo " SIMULATION STARTED"
echo ""
echo "Windows opened:"
echo "  1. Micro XRCE Agent"
echo "  2. PX4 + Gazebo"
echo "  3. QGroundControl"
echo "  4. PX4 Hypervisor Node"
echo "  5. RViz Dashboard"
echo ""
echo "Watch:"
echo "  Gazebo = PX4 drone + obstacle world"
echo "  QGC    = PX4 arming/mode/status"
echo "  RViz   = LiDAR, occupancy map, route, hypervisor states"
echo "====================================================="
