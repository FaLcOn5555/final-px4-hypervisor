import unittest

from final_px4_hypervisor.hypervisor_logic import hypervisor_decision


class TestPX4HypervisorRegression(unittest.TestCase):

    def test_clear_path_continue_mission(self):
        decision = hypervisor_decision(
            lidar_distance=10.0,
            battery_percent=80,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "CONTINUE_MISSION")

    def test_wall_ahead_avoid_obstacle(self):
        decision = hypervisor_decision(
            lidar_distance=1.5,
            battery_percent=80,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "AVOID_OBSTACLE")

    def test_low_battery_return_home(self):
        decision = hypervisor_decision(
            lidar_distance=10.0,
            battery_percent=15,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "RETURN_HOME")

    def test_gps_failure_hover_safe(self):
        decision = hypervisor_decision(
            lidar_distance=10.0,
            battery_percent=80,
            gps_ok=False,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "HOVER_SAFE")

    def test_wind_warning_hover_safe(self):
        decision = hypervisor_decision(
            lidar_distance=10.0,
            battery_percent=80,
            gps_ok=True,
            wind_warning=True,
            mission_active=True
        )
        self.assertEqual(decision, "HOVER_SAFE")

    def test_low_battery_priority_over_obstacle(self):
        decision = hypervisor_decision(
            lidar_distance=1.5,
            battery_percent=15,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "RETURN_HOME")

    def test_idle_when_no_mission_active(self):
        decision = hypervisor_decision(
            lidar_distance=10.0,
            battery_percent=80,
            gps_ok=True,
            wind_warning=False,
            mission_active=False
        )
        self.assertEqual(decision, "IDLE")


if __name__ == "__main__":
    unittest.main()
