from final_px4_hypervisor.hypervisor_logic import hypervisor_decision


def run_scenario(name, lidar_distance, battery_percent, gps_ok, wind_warning, mission_active, expected):
    decision = hypervisor_decision(
        lidar_distance=lidar_distance,
        battery_percent=battery_percent,
        gps_ok=gps_ok,
        wind_warning=wind_warning,
        mission_active=mission_active
    )

    result = "PASS" if decision == expected else "FAIL"

    print("--------------------------------------------------")
    print(f"Scenario: {name}")
    print(f"LiDAR Distance: {lidar_distance} m")
    print(f"Battery: {battery_percent}%")
    print(f"GPS OK: {gps_ok}")
    print(f"Wind Warning: {wind_warning}")
    print(f"Mission Active: {mission_active}")
    print(f"Expected Decision: {expected}")
    print(f"Actual Decision:   {decision}")
    print(f"Result: {result}")


def main():
    print("PX4 Drone Hypervisor Scenario Regression Demo")

    scenarios = [
        {
            "name": "Normal clear path",
            "lidar_distance": 10.0,
            "battery_percent": 80,
            "gps_ok": True,
            "wind_warning": False,
            "mission_active": True,
            "expected": "CONTINUE_MISSION"
        },
        {
            "name": "Wall detected ahead",
            "lidar_distance": 1.5,
            "battery_percent": 80,
            "gps_ok": True,
            "wind_warning": False,
            "mission_active": True,
            "expected": "AVOID_OBSTACLE"
        },
        {
            "name": "Low battery emergency",
            "lidar_distance": 8.0,
            "battery_percent": 15,
            "gps_ok": True,
            "wind_warning": False,
            "mission_active": True,
            "expected": "RETURN_HOME"
        },
        {
            "name": "GPS failure during mission",
            "lidar_distance": 8.0,
            "battery_percent": 70,
            "gps_ok": False,
            "wind_warning": False,
            "mission_active": True,
            "expected": "HOVER_SAFE"
        },
        {
            "name": "Wind warning during mission",
            "lidar_distance": 8.0,
            "battery_percent": 70,
            "gps_ok": True,
            "wind_warning": True,
            "mission_active": True,
            "expected": "HOVER_SAFE"
        },
        {
            "name": "Obstacle plus low battery",
            "lidar_distance": 1.5,
            "battery_percent": 15,
            "gps_ok": True,
            "wind_warning": False,
            "mission_active": True,
            "expected": "RETURN_HOME"
        },
        {
            "name": "No active mission",
            "lidar_distance": 10.0,
            "battery_percent": 90,
            "gps_ok": True,
            "wind_warning": False,
            "mission_active": False,
            "expected": "IDLE"
        }
    ]

    for scenario in scenarios:
        run_scenario(**scenario)


if __name__ == "__main__":
    main()
