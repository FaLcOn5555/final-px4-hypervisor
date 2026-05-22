#!/bin/bash

set -e

MODEL_DIR="/tmp/hypervisor_gz_models"
mkdir -p "$MODEL_DIR"

create_box_model () {
  NAME=$1
  SIZE_X=$2
  SIZE_Y=$3
  SIZE_Z=$4
  R=$5
  G=$6
  B=$7

  mkdir -p "$MODEL_DIR/$NAME"

  cat > "$MODEL_DIR/$NAME/model.sdf" <<EOF
<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="$NAME">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <box>
            <size>$SIZE_X $SIZE_Y $SIZE_Z</size>
          </box>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <box>
            <size>$SIZE_X $SIZE_Y $SIZE_Z</size>
          </box>
        </geometry>
        <material>
          <ambient>$R $G $B 1</ambient>
          <diffuse>$R $G $B 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
EOF
}

create_cylinder_model () {
  NAME=$1
  RADIUS=$2
  LENGTH=$3
  R=$4
  G=$5
  B=$6

  mkdir -p "$MODEL_DIR/$NAME"

  cat > "$MODEL_DIR/$NAME/model.sdf" <<EOF
<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="$NAME">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry>
          <cylinder>
            <radius>$RADIUS</radius>
            <length>$LENGTH</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>$R $G $B 1</ambient>
          <diffuse>$R $G $B 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
EOF
}

spawn_model () {
  NAME=$1
  X=$2
  Y=$3
  Z=$4

  echo "Spawning $NAME at $X $Y $Z"

  gz service -s /world/default/create \
    --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean \
    --timeout 3000 \
    --req "sdf_filename: \"$MODEL_DIR/$NAME/model.sdf\", name: \"$NAME\", pose: {position: {x: $X, y: $Y, z: $Z}}"
}

echo "Creating Gazebo hypervisor models..."

create_box_model small_obstacle 0.6 1.0 1.0 1.0 0.45 0.0
create_box_model partial_wall 0.3 3.8 2.8 1.0 0.0 0.0
create_box_model large_block 1.2 1.8 3.2 0.6 0.0 1.0
create_box_model tall_pillar 0.9 1.5 3.5 0.6 0.0 1.0
create_box_model dead_end_wall 0.35 14.0 4.0 1.0 0.0 0.0
create_box_model target_congestion 2.0 1.8 0.6 1.0 1.0 0.0

create_box_model wind_zone 1.2 14.0 0.05 0.0 0.8 1.0
create_box_model thermal_zone 1.0 14.0 0.05 1.0 0.3 0.0
create_box_model gps_denied_zone 1.0 14.0 0.05 1.0 0.0 1.0
create_box_model comm_loss_zone 1.0 14.0 0.05 1.0 1.0 0.0

create_cylinder_model safe_landing_patch 1.0 0.08 0.0 1.0 0.2

echo "Waiting for Gazebo create service..."
sleep 2

spawn_model small_obstacle 2.5 0.0 0.5
sleep 0.5

spawn_model partial_wall 4.7 -0.7 1.4
sleep 0.5

spawn_model large_block 7.4 1.5 1.6
sleep 0.5

spawn_model tall_pillar 8.9 -2.1 1.75
sleep 0.5

spawn_model dead_end_wall 11.2 0.0 2.0
sleep 0.5

spawn_model target_congestion 13.5 0.0 0.3
sleep 0.5

spawn_model wind_zone 5.6 0.0 0.03
sleep 0.5

spawn_model thermal_zone 6.5 0.0 0.04
sleep 0.5

spawn_model gps_denied_zone 8.3 0.0 0.05
sleep 0.5

spawn_model comm_loss_zone 9.9 0.0 0.06
sleep 0.5

spawn_model safe_landing_patch 8.0 -4.3 0.04

echo "All hypervisor obstacles/fault zones spawned."
