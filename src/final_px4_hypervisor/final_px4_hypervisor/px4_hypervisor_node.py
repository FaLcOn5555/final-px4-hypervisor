#!/usr/bin/env python3

import math
import heapq
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
    BatteryStatus,
)


class PX4DroneHypervisor(Node):
    """
    Final PX4 + Gazebo + RViz drone hypervisor simulation.

    Real-time-convertible architecture:
    - PX4 SITL now -> Pixhawk/PX4 later
    - Gazebo world now -> real outdoor/indoor world later
    - Simulated LiDAR raycasting now -> real LiDAR/depth camera later
    - ROS 2 hypervisor node now -> companion computer node later
    - PX4 offboard setpoints now -> real PX4 offboard setpoints later

    Core abilities:
    - PX4 offboard control
    - autonomous takeoff
    - LiDAR-style sensing
    - occupancy grid mapping
    - A* path planning
    - obstacle inflation
    - collision safety shield
    - small/large obstacle avoidance
    - wall/dead-end detection
    - wind/GPS/communication/thermal fault zones
    - safe landing / return-home decision
    - RViz dashboard
    """

    def __init__(self):
        super().__init__("px4_drone_hypervisor")

        # ============================================================
        # PX4 publishers/subscribers
        # ============================================================
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            10
        )

        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            10
        )

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            10
        )

        self.odom_sub = self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            self.odom_callback,
            10
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status",
            self.status_callback,
            10
        )

        self.battery_sub = self.create_subscription(
            BatteryStatus,
            "/fmu/out/battery_status",
            self.battery_callback,
            10
        )

        # ============================================================
        # Visualization publishers
        # ============================================================
        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/hypervisor/visualization",
            10
        )

        self.scan_pub = self.create_publisher(
            LaserScan,
            "/hypervisor/lidar_scan",
            10
        )

        self.state_pub = self.create_publisher(
            String,
            "/hypervisor/state",
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        # ============================================================
        # Time
        # ============================================================
        self.dt = 0.1
        self.t = 0.0

        # ============================================================
        # PX4 state
        # ============================================================
        self.have_odom = False
        self.vehicle_status = None
        self.nav_state = None
        self.arming_state = None

        # PX4 odometry is NED.
        # We maintain a positive-up planning frame:
        # planner_pos = [north, east, altitude_up]
        self.px4_ned = np.array([0.0, 0.0, 0.0])
        self.pos = np.array([0.0, 0.0, 0.0])
        self.yaw = 0.0

        self.last_setpoint = np.array([0.0, 0.0, 1.5])

        # ============================================================
        # Mission
        # ============================================================
        self.home = np.array([0.0, 0.0, 0.0])
        self.takeoff_altitude = 2.0
        self.target = np.array([15.0, 0.0, self.takeoff_altitude])
        self.current_goal = np.array([0.0, 0.0, self.takeoff_altitude])
        self.safe_landing_goal = None

        # ============================================================
        # Drone/path
        # ============================================================
        self.path_history = []
        self.planned_path = []
        self.path_index = 0

        # ============================================================
        # Motion/setpoint behavior
        # ============================================================
        self.nominal_speed = 0.12
        self.cautious_speed = 0.07
        self.path_tolerance = 0.35

        # ============================================================
        # Simulated LiDAR
        # ============================================================
        self.lidar_range = 6.0
        self.num_beams = 181
        self.ray_step = 0.05
        self.front_safety_distance = 1.1
        self.warning_distance = 2.0

        # ============================================================
        # Occupancy grid
        # ============================================================
        self.map_x_min = -2.0
        self.map_x_max = 18.0
        self.map_y_min = -7.0
        self.map_y_max = 7.0
        self.resolution = 0.25

        self.grid_w = int((self.map_x_max - self.map_x_min) / self.resolution)
        self.grid_h = int((self.map_y_max - self.map_y_min) / self.resolution)

        self.occupancy = np.full(
            (self.grid_h, self.grid_w),
            -1,
            dtype=np.int16
        )

        self.inflation_radius_m = 0.70
        self.inflation_cells = max(
            1,
            int(self.inflation_radius_m / self.resolution)
        )

        # ============================================================
        # Health/fault variables
        # ============================================================
        self.battery = 100.0
        self.temperature = 35.0
        self.wind_strength = 0.0

        self.gps_quality = 1.0
        self.comm_quality = 1.0
        self.sensor_health = 1.0
        self.motor_health = 1.0
        self.body_health = 1.0

        self.faults = {
            "small_obstacle": False,
            "large_obstacle": False,
            "wall_or_dead_end": False,
            "dead_end_confirmed": False,
            "wind": False,
            "overheat": False,
            "gps_degraded": False,
            "communication_loss": False,
            "sensor_degraded": False,
            "battery_low": False,
            "battery_critical": False,
            "target_congested": False,
            "stuck": False,
            "safe_landing_found": False,
            "combined_failure": False,
        }

        # ============================================================
        # Hypervisor state machine
        # ============================================================
        self.state = "WAIT_FOR_PX4"
        self.prev_state = None
        self.state_counter = 0

        self.offboard_counter = 0
        self.command_counter = 0

        self.replan_counter = 0
        self.replan_period = 15
        self.failed_plan_count = 0
        self.dead_end_scan_counter = 0

        self.last_progress_position = self.pos.copy()
        self.no_progress_counter = 0

        # ============================================================
        # Environment mirrors Gazebo spawned obstacles.
        # box = [xmin, xmax, ymin, ymax, zmin, zmax]
        # ============================================================
        self.world_obstacles = [
            {
                "name": "small_obstacle",
                "type": "small",
                "box": [2.2, 2.8, -0.5, 0.5, 0.0, 1.0],
            },
            {
                "name": "partial_wall",
                "type": "wall",
                "box": [4.55, 4.85, -2.6, 1.2, 0.0, 2.8],
            },
            {
                "name": "large_block",
                "type": "large",
                "box": [6.8, 8.0, 0.6, 2.4, 0.0, 3.2],
            },
            {
                "name": "tall_pillar",
                "type": "large",
                "box": [8.45, 9.35, -2.85, -1.35, 0.0, 3.5],
            },
            {
                "name": "dead_end_wall",
                "type": "big_wall",
                "box": [11.0, 11.35, -7.0, 7.0, 0.0, 4.0],
            },
            {
                "name": "target_congestion",
                "type": "congestion",
                "box": [12.5, 14.5, -0.9, 0.9, 0.0, 0.6],
            },
        ]

        self.fault_zones = [
            {
                "name": "wind_zone",
                "type": "wind",
                "box": [5.0, 6.2, -7.0, 7.0, 0.0, 4.0],
            },
            {
                "name": "thermal_zone",
                "type": "heat",
                "box": [6.0, 7.0, -7.0, 7.0, 0.0, 4.0],
            },
            {
                "name": "gps_denied_zone",
                "type": "gps",
                "box": [7.8, 8.8, -7.0, 7.0, 0.0, 4.0],
            },
            {
                "name": "comm_loss_zone",
                "type": "comm",
                "box": [9.4, 10.4, -7.0, 7.0, 0.0, 4.0],
            },
        ]

        self.unsafe_landing_zones = [
            {
                "name": "rocky_ground",
                "box": [7.3, 9.5, -1.0, 1.0, 0.0, 0.1],
            },
            {
                "name": "crowded_ground",
                "box": [9.2, 10.8, -3.2, -1.2, 0.0, 0.1],
            },
            {
                "name": "target_crowd",
                "box": [12.3, 14.6, -1.2, 1.2, 0.0, 0.1],
            },
        ]

        # Preferred safe landing patch visible in Gazebo.
        self.preferred_safe_landing = np.array([8.0, -4.3, self.takeoff_altitude])

        self.timer = self.create_timer(self.dt, self.loop)

        self.get_logger().info("Final PX4 Drone Hypervisor started")
        self.get_logger().info("Requires: MicroXRCEAgent + PX4 SITL + QGroundControl")
        self.get_logger().info("RViz topics:")
        self.get_logger().info("  MarkerArray: /hypervisor/visualization")
        self.get_logger().info("  LaserScan:   /hypervisor/lidar_scan")
        self.get_logger().info("  Fixed Frame: map")

    # ============================================================
    # PX4 callbacks
    # ============================================================
    def odom_callback(self, msg):
        self.px4_ned = np.array([
            float(msg.position[0]),
            float(msg.position[1]),
            float(msg.position[2])
        ])

        # Convert NED z to positive-up altitude.
        self.pos = np.array([
            self.px4_ned[0],
            self.px4_ned[1],
            -self.px4_ned[2]
        ])

        # Extract yaw approximately from quaternion.
        q = msg.q
        self.yaw = self.quaternion_to_yaw(q)

        self.have_odom = True

    def status_callback(self, msg):
        self.vehicle_status = msg
        self.nav_state = int(msg.nav_state)
        self.arming_state = int(msg.arming_state)

    def battery_callback(self, msg):
        try:
            if msg.remaining >= 0.0:
                self.battery = float(msg.remaining) * 100.0
        except Exception:
            pass

    def quaternion_to_yaw(self, q):
        # PX4 q format [w, x, y, z]
        w = q[0]
        x = q[1]
        y = q[2]
        z = q[3]

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)

        return math.atan2(siny_cosp, cosy_cosp)

    # ============================================================
    # Main loop
    # ============================================================
    def loop(self):
        self.t += self.dt

        self.publish_offboard_mode()

        if not self.have_odom:
            self.publish_state()
            return

        scan = self.simulate_lidar()
        self.update_occupancy_grid(scan)
        self.update_faults(scan)
        self.hypervisor_decision(scan)
        self.send_current_setpoint()

        self.publish_tf()
        self.publish_laserscan(scan)
        self.publish_visualization(scan)
        self.publish_state()

        self.path_history.append(self.pos.copy())

        if len(self.path_history) > 2500:
            self.path_history.pop(0)

    # ============================================================
    # PX4 command publishing
    # ============================================================
    def timestamp_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.timestamp_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        self.offboard_mode_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_us()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = int(command)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True

        self.vehicle_command_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0,
            0.0
        )
        self.get_logger().info("PX4 ARM command sent")

    def disarm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            0.0,
            0.0
        )
        self.get_logger().info("PX4 DISARM command sent")

    def set_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,
            6.0
        )
        self.get_logger().info("PX4 OFFBOARD mode command sent")

    def publish_position_setpoint(self, x, y, z_up, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.timestamp = self.timestamp_us()

        # PX4 expects NED position: z is negative altitude.
        msg.position = [
            float(x),
            float(y),
            float(-z_up)
        ]

        msg.yaw = float(yaw)

        self.trajectory_pub.publish(msg)

    def send_current_setpoint(self):
        # Always stream a setpoint while offboard is expected.
        x = self.last_setpoint[0]
        y = self.last_setpoint[1]
        z = self.last_setpoint[2]

        self.publish_position_setpoint(x, y, z, self.yaw)

    # ============================================================
    # LiDAR simulation
    # ============================================================
    def simulate_lidar(self):
        ranges = []
        hit_points = []
        hit_types = []

        angle_min = -math.pi
        angle_inc = 2.0 * math.pi / (self.num_beams - 1)

        for i in range(self.num_beams):
            local_angle = angle_min + i * angle_inc
            global_angle = self.yaw + local_angle

            direction = np.array([
                math.cos(global_angle),
                math.sin(global_angle),
                0.0
            ])

            dist, hit_point, hit_type = self.raycast(direction)

            if self.faults["sensor_degraded"]:
                if i % 13 == 0:
                    dist = float("inf")
                    hit_type = None
                elif i % 9 == 0:
                    dist = max(0.2, dist + np.random.uniform(-0.45, 0.45))

            ranges.append(dist)
            hit_points.append(hit_point)
            hit_types.append(hit_type)

        front_dist, front_type = self.sector_min(
            ranges,
            hit_types,
            0.0,
            25.0,
            angle_min,
            angle_inc
        )

        left_dist, left_type = self.sector_min(
            ranges,
            hit_types,
            math.pi / 2.0,
            35.0,
            angle_min,
            angle_inc
        )

        right_dist, right_type = self.sector_min(
            ranges,
            hit_types,
            -math.pi / 2.0,
            35.0,
            angle_min,
            angle_inc
        )

        return {
            "ranges": ranges,
            "hit_points": hit_points,
            "hit_types": hit_types,
            "front_dist": front_dist,
            "front_type": front_type,
            "left_dist": left_dist,
            "left_type": left_type,
            "right_dist": right_dist,
            "right_type": right_type,
            "angle_min": angle_min,
            "angle_inc": angle_inc,
        }

    def raycast(self, direction):
        direction = direction / max(np.linalg.norm(direction), 1e-6)

        d = 0.0

        while d <= self.lidar_range:
            p = self.pos + direction * d

            for obs in self.world_obstacles:
                if self.point_inside_box(p, obs["box"]):
                    return d, p, obs["type"]

            d += self.ray_step

        return self.lidar_range, self.pos + direction * self.lidar_range, None

    def sector_min(self, ranges, hit_types, center_angle, half_width_deg, angle_min, angle_inc):
        half_width = math.radians(half_width_deg)
        best_dist = self.lidar_range
        best_type = None

        for i, r in enumerate(ranges):
            if math.isinf(r):
                continue

            local_angle = angle_min + i * angle_inc

            diff = math.atan2(
                math.sin(local_angle - center_angle),
                math.cos(local_angle - center_angle)
            )

            if abs(diff) <= half_width and r < best_dist:
                best_dist = r
                best_type = hit_types[i]

        return best_dist, best_type

    # ============================================================
    # Occupancy grid mapping
    # ============================================================
    def update_occupancy_grid(self, scan):
        ranges = scan["ranges"]
        angle_min = scan["angle_min"]
        angle_inc = scan["angle_inc"]

        for i, dist in enumerate(ranges):
            local_angle = angle_min + i * angle_inc
            global_angle = self.yaw + local_angle

            direction = np.array([
                math.cos(global_angle),
                math.sin(global_angle),
                0.0
            ])

            max_dist = min(dist, self.lidar_range)

            d = 0.0

            while d < max_dist:
                p = self.pos + direction * d
                cell = self.world_to_grid(p)

                if cell is not None:
                    gy, gx = cell

                    if self.occupancy[gy, gx] != 100:
                        self.occupancy[gy, gx] = 0

                d += self.resolution * 0.65

            if not math.isinf(dist) and dist < self.lidar_range - 0.05:
                p_hit = self.pos + direction * dist
                cell = self.world_to_grid(p_hit)

                if cell is not None:
                    gy, gx = cell
                    self.occupancy[gy, gx] = 100

    def inflated_occupancy(self):
        inflated = np.zeros((self.grid_h, self.grid_w), dtype=np.uint8)

        occupied = np.argwhere(self.occupancy == 100)

        for gy, gx in occupied:
            for dy in range(-self.inflation_cells, self.inflation_cells + 1):
                for dx in range(-self.inflation_cells, self.inflation_cells + 1):
                    ny = gy + dy
                    nx = gx + dx

                    if 0 <= ny < self.grid_h and 0 <= nx < self.grid_w:
                        if math.sqrt(dx * dx + dy * dy) <= self.inflation_cells:
                            inflated[ny, nx] = 1

        start_cell = self.world_to_grid(self.pos)

        if start_cell is not None:
            self.clear_bubble(inflated, start_cell, radius_cells=2)

        goal_cell = self.world_to_grid(self.current_goal)

        if goal_cell is not None:
            self.clear_bubble(inflated, goal_cell, radius_cells=2)

        return inflated

    def clear_bubble(self, grid, center_cell, radius_cells=2):
        cy, cx = center_cell

        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                ny = cy + dy
                nx = cx + dx

                if 0 <= ny < self.grid_h and 0 <= nx < self.grid_w:
                    if math.sqrt(dx * dx + dy * dy) <= radius_cells:
                        grid[ny, nx] = 0

    # ============================================================
    # A* planner
    # ============================================================
    def plan_path(self, start_world, goal_world):
        start = self.world_to_grid(start_world)
        goal = self.world_to_grid(goal_world)

        if start is None or goal is None:
            return []

        inflated = self.inflated_occupancy()

        if inflated[goal[0], goal[1]] == 1:
            new_goal = self.nearest_free_cell(goal, inflated)

            if new_goal is None:
                return []

            goal = new_goal

        open_heap = []
        heapq.heappush(open_heap, (0.0, start))

        came_from = {}
        g_score = {start: 0.0}
        visited = set()

        neighbors = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, 1.414),
            (-1, 1, 1.414),
            (1, -1, 1.414),
            (1, 1, 1.414),
        ]

        while open_heap:
            _, current = heapq.heappop(open_heap)

            if current in visited:
                continue

            visited.add(current)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            cy, cx = current

            for dy, dx, cost in neighbors:
                ny = cy + dy
                nx = cx + dx

                if not (0 <= ny < self.grid_h and 0 <= nx < self.grid_w):
                    continue

                if inflated[ny, nx] == 1:
                    continue

                neighbor = (ny, nx)
                tentative = g_score[current] + cost

                if neighbor not in g_score or tentative < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative
                    f = tentative + self.heuristic(neighbor, goal)
                    heapq.heappush(open_heap, (f, neighbor))

        return []

    def heuristic(self, a, b):
        ay, ax = a
        by, bx = b

        return math.sqrt((ay - by) ** 2 + (ax - bx) ** 2)

    def reconstruct_path(self, came_from, current):
        cells = [current]

        while current in came_from:
            current = came_from[current]
            cells.append(current)

        cells.reverse()

        path = []

        for cell in cells:
            p = self.grid_to_world(cell)
            p[2] = self.takeoff_altitude
            path.append(p)

        return self.smooth_path(path)

    def smooth_path(self, path):
        if len(path) <= 2:
            return path

        smoothed = [path[0]]
        i = 0

        while i < len(path) - 1:
            j = len(path) - 1

            while j > i + 1:
                if self.segment_is_safe(path[i], path[j], samples=25):
                    break

                j -= 1

            smoothed.append(path[j])
            i = j

        return smoothed

    def nearest_free_cell(self, goal, inflated):
        gy, gx = goal

        for radius in range(1, 30):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    ny = gy + dy
                    nx = gx + dx

                    if 0 <= ny < self.grid_h and 0 <= nx < self.grid_w:
                        if inflated[ny, nx] == 0:
                            return (ny, nx)

        return None

    # ============================================================
    # Fault logic
    # ============================================================
    def update_faults(self, scan):
        for k in self.faults:
            self.faults[k] = False

        self.temperature += 0.002
        self.wind_strength = 0.0
        self.gps_quality = 1.0
        self.comm_quality = 1.0
        self.sensor_health = 1.0

        if self.battery < 30.0:
            self.faults["battery_low"] = True

        if self.battery < 12.0:
            self.faults["battery_critical"] = True

        if scan["front_type"] == "small":
            self.faults["small_obstacle"] = True

        if scan["front_type"] == "large":
            self.faults["large_obstacle"] = True

        if scan["front_type"] == "big_wall":
            self.faults["wall_or_dead_end"] = True

        if scan["front_type"] == "congestion":
            self.faults["target_congested"] = True

        for zone in self.fault_zones:
            if self.point_inside_box(self.pos, zone["box"]):
                if zone["type"] == "wind":
                    self.faults["wind"] = True
                    self.wind_strength = 0.35

                elif zone["type"] == "gps":
                    self.faults["gps_degraded"] = True
                    self.gps_quality = 0.3

                elif zone["type"] == "comm":
                    self.faults["communication_loss"] = True
                    self.comm_quality = 0.25

                elif zone["type"] == "heat":
                    self.temperature += 0.25
                    if self.temperature > 42.0:
                        self.faults["overheat"] = True

        progress = np.linalg.norm(self.pos[:2] - self.last_progress_position[:2])

        if progress < 0.02 and self.state in ["FOLLOW_PATH", "RETURN_HOME", "GO_TO_SAFE_LANDING"]:
            self.no_progress_counter += 1
        else:
            self.no_progress_counter = 0
            self.last_progress_position = self.pos.copy()

        if self.no_progress_counter > 60:
            self.faults["stuck"] = True

        serious = [
            self.faults["battery_low"],
            self.faults["gps_degraded"],
            self.faults["communication_loss"],
            self.faults["overheat"],
            self.faults["stuck"],
        ]

        if sum(serious) >= 3:
            self.faults["combined_failure"] = True

    # ============================================================
    # Hypervisor decision
    # ============================================================
    def hypervisor_decision(self, scan):
        self.state_counter += 1

        if self.state != self.prev_state:
            self.get_logger().info(f"STATE: {self.prev_state} -> {self.state}")
            self.prev_state = self.state
            self.state_counter = 0

        # Wait for odometry
        if self.state == "WAIT_FOR_PX4":
            if self.have_odom:
                self.state = "PRESTREAM_OFFBOARD"
            self.last_setpoint = np.array([0.0, 0.0, self.takeoff_altitude])
            return

        # Stream setpoints before switching to offboard
        if self.state == "PRESTREAM_OFFBOARD":
            self.last_setpoint = np.array([0.0, 0.0, self.takeoff_altitude])
            self.offboard_counter += 1

            if self.offboard_counter > 30:
                self.set_offboard_mode()
                self.arm()
                self.state = "TAKEOFF"

            return

        # Critical failsafes
        if self.faults["battery_critical"]:
            self.state = "BATTERY_CRITICAL_LAND"
            return

        if self.faults["combined_failure"]:
            self.state = "COMBINED_FAILURE_SAFE_LAND"
            return

        # Takeoff
        if self.state == "TAKEOFF":
            self.last_setpoint = np.array([0.0, 0.0, self.takeoff_altitude])

            if self.pos[2] > self.takeoff_altitude * 0.75:
                self.current_goal = self.target.copy()
                self.state = "PLAN_PATH"

            return

        # Dead-end detection
        if (
            self.faults["wall_or_dead_end"]
            or self.pos[0] > 9.7
        ) and self.state not in [
            "SCAN_DEAD_END",
            "DEAD_END_DECISION",
            "RETURN_HOME",
            "GO_TO_SAFE_LANDING",
            "LANDING",
            "MISSION_COMPLETE",
            "BATTERY_CRITICAL_LAND",
            "COMBINED_FAILURE_SAFE_LAND",
        ]:
            self.state = "SCAN_DEAD_END"
            self.dead_end_scan_counter = 0
            return

        # GPS degradation: continue cautiously using LiDAR/local map
        if self.faults["gps_degraded"] and self.state == "FOLLOW_PATH":
            self.state = "GPS_DEGRADED_CAUTIOUS_MODE"
            return

        if self.state == "GPS_DEGRADED_CAUTIOUS_MODE":
            if self.state_counter > 25:
                self.state = "FOLLOW_PATH"
            return

        if self.state == "PLAN_PATH":
            self.run_planner(self.current_goal)
            return

        if self.state == "FOLLOW_PATH":
            self.replan_counter += 1

            if scan["front_dist"] < self.front_safety_distance:
                self.state = "HOVER_AND_REPLAN"
                return

            if self.replan_counter > self.replan_period:
                self.replan_counter = 0
                self.state = "PLAN_PATH"
                return

            if np.linalg.norm(self.pos[:2] - self.current_goal[:2]) < 0.6:
                if self.target_area_congested():
                    self.state = "TARGET_CONGESTED_DECISION"
                else:
                    self.state = "MISSION_COMPLETE"
                return

            self.follow_path_setpoint()
            return

        if self.state == "HOVER_AND_REPLAN":
            self.last_setpoint = self.pos.copy()
            if self.state_counter > 10:
                self.state = "PLAN_PATH"
            return

        if self.state == "SCAN_DEAD_END":
            self.last_setpoint = self.pos.copy()
            self.dead_end_scan_counter += 1

            if self.dead_end_scan_counter > 60:
                self.state = "DEAD_END_DECISION"
            return

        if self.state == "DEAD_END_DECISION":
            self.faults["dead_end_confirmed"] = True

            landing = self.find_safe_landing_zone()

            if landing is not None:
                self.safe_landing_goal = landing
                self.current_goal = landing.copy()
                self.state = "GO_TO_SAFE_LANDING"
                self.run_planner(self.current_goal)
                return

            home_air = np.array([self.home[0], self.home[1], self.takeoff_altitude])
            self.current_goal = home_air
            self.state = "RETURN_HOME"
            self.run_planner(self.current_goal)
            return

        if self.state == "TARGET_CONGESTED_DECISION":
            landing = self.find_safe_landing_zone()

            if landing is not None:
                self.safe_landing_goal = landing
                self.current_goal = landing.copy()
                self.state = "GO_TO_SAFE_LANDING"
                self.run_planner(self.current_goal)
                return

            self.current_goal = np.array([self.home[0], self.home[1], self.takeoff_altitude])
            self.state = "RETURN_HOME"
            self.run_planner(self.current_goal)
            return

        if self.state in ["RETURN_HOME", "GO_TO_SAFE_LANDING"]:
            if scan["front_dist"] < self.front_safety_distance:
                self.state = "HOVER_AND_REPLAN"
                return

            if np.linalg.norm(self.pos[:2] - self.current_goal[:2]) < 0.6:
                self.state = "LANDING"
                return

            self.follow_path_setpoint()
            return

        if self.state in [
            "LANDING",
            "BATTERY_CRITICAL_LAND",
            "COMBINED_FAILURE_SAFE_LAND",
        ]:
            self.last_setpoint = np.array([self.pos[0], self.pos[1], 0.05])

            if self.pos[2] < 0.15:
                self.state = "MISSION_COMPLETE"
                self.disarm()

            return

        if self.state == "MISSION_COMPLETE":
            self.last_setpoint = np.array([self.pos[0], self.pos[1], max(self.pos[2], 0.05)])
            return

    def run_planner(self, goal):
        path = self.plan_path(self.pos, goal)

        if len(path) < 2:
            self.failed_plan_count += 1

            if self.failed_plan_count > 4:
                self.state = "DEAD_END_DECISION"
            else:
                self.state = "HOVER_AND_REPLAN"

            return

        self.failed_plan_count = 0
        self.planned_path = path
        self.path_index = 1
        self.state = "FOLLOW_PATH"

    def follow_path_setpoint(self):
        if self.path_index >= len(self.planned_path):
            return

        waypoint = self.planned_path[self.path_index]

        if np.linalg.norm(self.pos[:2] - waypoint[:2]) < self.path_tolerance:
            self.path_index += 1

            if self.path_index >= len(self.planned_path):
                return

            waypoint = self.planned_path[self.path_index]

        direction = waypoint - self.pos
        direction[2] = 0.0

        norm = np.linalg.norm(direction)

        if norm < 1e-6:
            return

        direction = direction / norm

        speed = self.nominal_speed

        if self.faults["wind"] or self.faults["gps_degraded"] or self.faults["communication_loss"]:
            speed = self.cautious_speed

        proposed = self.pos.copy()
        proposed[:2] += direction[:2] * speed
        proposed[2] = self.takeoff_altitude

        if self.faults["wind"]:
            proposed[1] += np.random.uniform(-0.03, 0.03)

        if self.segment_is_safe(self.pos, proposed, samples=8):
            self.last_setpoint = proposed.copy()
        else:
            self.state = "HOVER_AND_REPLAN"
            self.last_setpoint = self.pos.copy()

    # ============================================================
    # Safety and landing
    # ============================================================
    def segment_is_safe(self, start, end, samples=20):
        inflated = self.inflated_occupancy()

        for k in range(samples + 1):
            a = k / samples
            p = start * (1.0 - a) + end * a

            cell = self.world_to_grid(p)

            if cell is None:
                return False

            gy, gx = cell

            if inflated[gy, gx] == 1:
                return False

            if self.collides_with_world(p, margin=0.35):
                return False

        return True

    def find_safe_landing_zone(self):
        # Prefer visible safe landing patch first
        if self.downward_landing_safe(self.preferred_safe_landing):
            if self.segment_is_safe(self.pos, self.preferred_safe_landing, samples=20):
                self.faults["safe_landing_found"] = True
                return self.preferred_safe_landing.copy()

        search_radii = [0.8, 1.2, 1.8, 2.4, 3.2, 4.0]

        for radius in search_radii:
            for angle in np.linspace(-math.pi, math.pi, 36, endpoint=False):
                candidate = self.pos.copy()
                candidate[0] += radius * math.cos(angle)
                candidate[1] += radius * math.sin(angle)
                candidate[2] = self.takeoff_altitude

                if self.world_to_grid(candidate) is None:
                    continue

                if candidate[0] > 10.7:
                    continue

                if self.downward_landing_safe(candidate):
                    if self.segment_is_safe(self.pos, candidate, samples=15):
                        self.faults["safe_landing_found"] = True
                        return candidate

        return None

    def downward_landing_safe(self, p):
        for obs in self.world_obstacles:
            if self.point_inside_xy_box(p, obs["box"], margin=0.65):
                return False

        for zone in self.unsafe_landing_zones:
            if self.point_inside_xy_box(p, zone["box"], margin=0.35):
                return False

        return True

    def target_area_congested(self):
        for zone in self.unsafe_landing_zones:
            center = np.array([
                (zone["box"][0] + zone["box"][1]) / 2.0,
                (zone["box"][2] + zone["box"][3]) / 2.0,
                self.takeoff_altitude
            ])

            if np.linalg.norm(center[:2] - self.target[:2]) < 2.5:
                return True

        return False

    # ============================================================
    # Geometry
    # ============================================================
    def world_to_grid(self, p):
        x = p[0]
        y = p[1]

        if x < self.map_x_min or x >= self.map_x_max:
            return None

        if y < self.map_y_min or y >= self.map_y_max:
            return None

        gx = int((x - self.map_x_min) / self.resolution)
        gy = int((y - self.map_y_min) / self.resolution)

        return (gy, gx)

    def grid_to_world(self, cell):
        gy, gx = cell

        x = self.map_x_min + (gx + 0.5) * self.resolution
        y = self.map_y_min + (gy + 0.5) * self.resolution

        return np.array([x, y, self.takeoff_altitude])

    def point_inside_box(self, p, box):
        xmin, xmax, ymin, ymax, zmin, zmax = box

        return (
            xmin <= p[0] <= xmax and
            ymin <= p[1] <= ymax and
            zmin <= p[2] <= zmax
        )

    def point_inside_xy_box(self, p, box, margin=0.0):
        xmin, xmax, ymin, ymax, _, _ = box

        return (
            xmin - margin <= p[0] <= xmax + margin and
            ymin - margin <= p[1] <= ymax + margin
        )

    def collides_with_world(self, p, margin=0.35):
        for obs in self.world_obstacles:
            xmin, xmax, ymin, ymax, zmin, zmax = obs["box"]

            expanded = [
                xmin - margin,
                xmax + margin,
                ymin - margin,
                ymax + margin,
                zmin - margin,
                zmax + margin,
            ]

            if self.point_inside_box(p, expanded):
                return True

        return False

    # ============================================================
    # Visualization
    # ============================================================
    def publish_visualization(self, scan):
        markers = MarkerArray()
        marker_id = 0

        marker_id = self.add_mission_points(markers, marker_id)
        marker_id = self.add_fault_zones(markers, marker_id)
        marker_id = self.add_drone_marker(markers, marker_id)
        marker_id = self.add_lidar_rays(markers, marker_id, scan)
        marker_id = self.add_planned_path(markers, marker_id)
        marker_id = self.add_actual_path(markers, marker_id)
        marker_id = self.add_occupied_cells(markers, marker_id)
        marker_id = self.add_info_panel(markers, marker_id)
        marker_id = self.add_state_text(markers, marker_id)

        self.marker_pub.publish(markers)

    def make_marker(self, marker_id, marker_type, ns):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = ns
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.lifetime.sec = 0
        return marker

    def add_mission_points(self, markers, marker_id):
        # Home
        m = self.make_marker(marker_id, Marker.CYLINDER, "home")
        m.pose.position.x = self.home[0]
        m.pose.position.y = self.home[1]
        m.pose.position.z = 0.05
        m.scale.x = 0.8
        m.scale.y = 0.8
        m.scale.z = 0.1
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.0
        m.color.a = 1.0
        markers.markers.append(m)
        marker_id += 1

        # Target
        m = self.make_marker(marker_id, Marker.SPHERE, "target")
        m.pose.position.x = self.target[0]
        m.pose.position.y = self.target[1]
        m.pose.position.z = self.target[2]
        m.scale.x = 0.5
        m.scale.y = 0.5
        m.scale.z = 0.5
        m.color.r = 1.0
        m.color.g = 0.8
        m.color.b = 0.0
        m.color.a = 1.0
        markers.markers.append(m)
        marker_id += 1

        # Safe landing
        m = self.make_marker(marker_id, Marker.CYLINDER, "safe_landing_patch")
        m.pose.position.x = self.preferred_safe_landing[0]
        m.pose.position.y = self.preferred_safe_landing[1]
        m.pose.position.z = 0.06
        m.scale.x = 1.4
        m.scale.y = 1.4
        m.scale.z = 0.12
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.3
        m.color.a = 0.75
        markers.markers.append(m)
        marker_id += 1

        return marker_id

    def add_fault_zones(self, markers, marker_id):
        for zone in self.fault_zones:
            xmin, xmax, ymin, ymax, _, _ = zone["box"]

            m = self.make_marker(marker_id, Marker.CUBE, "fault_zones")
            m.pose.position.x = (xmin + xmax) / 2.0
            m.pose.position.y = (ymin + ymax) / 2.0
            m.pose.position.z = 0.04
            m.scale.x = xmax - xmin
            m.scale.y = ymax - ymin
            m.scale.z = 0.08

            if zone["type"] == "wind":
                m.color.r = 0.0
                m.color.g = 0.8
                m.color.b = 1.0
            elif zone["type"] == "gps":
                m.color.r = 1.0
                m.color.g = 0.0
                m.color.b = 1.0
            elif zone["type"] == "comm":
                m.color.r = 1.0
                m.color.g = 1.0
                m.color.b = 0.0
            else:
                m.color.r = 1.0
                m.color.g = 0.3
                m.color.b = 0.0

            m.color.a = 0.22
            markers.markers.append(m)
            marker_id += 1

        return marker_id

    def add_drone_marker(self, markers, marker_id):
        m = self.make_marker(marker_id, Marker.CUBE, "drone_marker")
        m.pose.position.x = self.pos[0]
        m.pose.position.y = self.pos[1]
        m.pose.position.z = self.pos[2]
        m.scale.x = 0.6
        m.scale.y = 0.4
        m.scale.z = 0.18
        m.color.r = 0.0
        m.color.g = 0.35
        m.color.b = 1.0
        m.color.a = 1.0
        markers.markers.append(m)
        marker_id += 1

        front = np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])

        m = self.make_marker(marker_id, Marker.ARROW, "heading")
        m.points.append(self.to_point(self.pos))
        m.points.append(self.to_point(self.pos + front * 1.0))
        m.scale.x = 0.08
        m.scale.y = 0.18
        m.scale.z = 0.18
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0
        markers.markers.append(m)
        marker_id += 1

        return marker_id

    def add_lidar_rays(self, markers, marker_id, scan):
        ranges = scan["ranges"]
        angle_min = scan["angle_min"]
        angle_inc = scan["angle_inc"]

        for i in range(0, self.num_beams, 4):
            d = ranges[i]

            if math.isinf(d):
                d = self.lidar_range

            angle = self.yaw + angle_min + i * angle_inc
            direction = np.array([math.cos(angle), math.sin(angle), 0.0])

            start = self.pos.copy()
            end = self.pos + direction * min(d, self.lidar_range)

            m = self.make_marker(marker_id, Marker.LINE_STRIP, "lidar_rays")
            m.points.append(self.to_point(start))
            m.points.append(self.to_point(end))
            m.scale.x = 0.022

            if d < self.front_safety_distance:
                m.color.r = 1.0
                m.color.g = 0.0
                m.color.b = 0.0
            elif d < self.warning_distance:
                m.color.r = 1.0
                m.color.g = 1.0
                m.color.b = 0.0
            else:
                m.color.r = 0.0
                m.color.g = 1.0
                m.color.b = 0.0

            m.color.a = 0.75
            markers.markers.append(m)
            marker_id += 1

        return marker_id

    def add_planned_path(self, markers, marker_id):
        m = self.make_marker(marker_id, Marker.LINE_STRIP, "planned_path")
        m.scale.x = 0.07
        m.color.r = 0.0
        m.color.g = 0.65
        m.color.b = 1.0
        m.color.a = 1.0

        for p in self.planned_path:
            m.points.append(self.to_point(p))

        markers.markers.append(m)
        return marker_id + 1

    def add_actual_path(self, markers, marker_id):
        m = self.make_marker(marker_id, Marker.LINE_STRIP, "actual_path")
        m.scale.x = 0.06
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0

        for p in self.path_history:
            m.points.append(self.to_point(p))

        markers.markers.append(m)
        return marker_id + 1

    def add_occupied_cells(self, markers, marker_id):
        occupied = np.argwhere(self.occupancy == 100)

        max_cells = 900
        step = max(1, len(occupied) // max_cells)

        for gy, gx in occupied[::step]:
            p = self.grid_to_world((gy, gx))

            m = self.make_marker(marker_id, Marker.CUBE, "occupied_cells")
            m.pose.position.x = p[0]
            m.pose.position.y = p[1]
            m.pose.position.z = 0.08
            m.scale.x = self.resolution
            m.scale.y = self.resolution
            m.scale.z = 0.12
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 0.50
            markers.markers.append(m)
            marker_id += 1

        return marker_id

    def add_info_panel(self, markers, marker_id):
        m = self.make_marker(marker_id, Marker.TEXT_VIEW_FACING, "info_panel")
        m.pose.position.x = 5.0
        m.pose.position.y = 6.3
        m.pose.position.z = 3.4
        m.scale.z = 0.27
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0

        active_faults = [k for k, v in self.faults.items() if v]
        fault_text = "None" if not active_faults else ", ".join(active_faults[:8])

        if len(active_faults) > 8:
            fault_text += " ..."

        m.text = (
            "PX4 DRONE HYPERVISOR DASHBOARD\n"
            f"State: {self.state}\n"
            f"PX4 Armed State: {self.arming_state}\n"
            f"PX4 Nav State: {self.nav_state}\n"
            f"Battery: {self.battery:.1f}%\n"
            f"Temp: {self.temperature:.1f} C\n"
            f"Wind: {self.wind_strength:.2f}\n"
            f"GPS Quality: {self.gps_quality:.2f}\n"
            f"Comm Quality: {self.comm_quality:.2f}\n"
            f"Sensor Health: {self.sensor_health:.2f}\n"
            f"Active Faults: {fault_text}\n"
            f"Position: x={self.pos[0]:.2f}, y={self.pos[1]:.2f}, z={self.pos[2]:.2f}"
        )

        markers.markers.append(m)
        return marker_id + 1

    def add_state_text(self, markers, marker_id):
        m = self.make_marker(marker_id, Marker.TEXT_VIEW_FACING, "state_text")
        m.pose.position.x = self.pos[0]
        m.pose.position.y = self.pos[1]
        m.pose.position.z = self.pos[2] + 0.9
        m.scale.z = 0.30
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0

        m.text = self.state

        markers.markers.append(m)
        return marker_id + 1

    # ============================================================
    # ROS visualization publishing
    # ============================================================
    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"

        t.transform.translation.x = float(self.pos[0])
        t.transform.translation.y = float(self.pos[1])
        t.transform.translation.z = float(self.pos[2])

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.yaw / 2.0)

        self.tf_broadcaster.sendTransform(t)

    def publish_laserscan(self, scan):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = 2.0 * math.pi / (self.num_beams - 1)
        msg.time_increment = 0.0
        msg.scan_time = self.dt
        msg.range_min = 0.05
        msg.range_max = self.lidar_range
        msg.ranges = [
            float(r) if not math.isinf(r) else float("inf")
            for r in scan["ranges"]
        ]

        self.scan_pub.publish(msg)

    def publish_state(self):
        msg = String()
        msg.data = self.state
        self.state_pub.publish(msg)

    def to_point(self, arr):
        p = Point()
        p.x = float(arr[0])
        p.y = float(arr[1])
        p.z = float(arr[2])
        return p


def main(args=None):
    rclpy.init(args=args)
    node = PX4DroneHypervisor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
