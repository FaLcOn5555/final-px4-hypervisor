"""
hypervisor_logic.py

Core decision logic for the PX4 drone hypervisor.

This file is intentionally separated from PX4, Gazebo, RViz, QGroundControl,
and MAVSDK so that the safety decisions can be regression-tested quickly.
"""


def hypervisor_decision(
    lidar_distance,
    battery_percent,
    gps_ok,
    wind_warning,
    mission_active=True
):
    """
    Decide the drone action based on safety-critical inputs.

    Priority order:
    1. Low battery -> RETURN_HOME
    2. GPS/localization failure -> HOVER_SAFE
    3. Wind warning -> HOVER_SAFE
    4. Obstacle too close -> AVOID_OBSTACLE
    5. Mission active and all safe -> CONTINUE_MISSION
    6. No active mission -> IDLE
    """

    if battery_percent < 25:
        return "RETURN_HOME"

    if not gps_ok:
        return "HOVER_SAFE"

    if wind_warning:
        return "HOVER_SAFE"

    if lidar_distance < 3.0:
        return "AVOID_OBSTACLE"

    if mission_active:
        return "CONTINUE_MISSION"

    return "IDLE"
