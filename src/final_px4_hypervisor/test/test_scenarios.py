import unittest

from final_px4_hypervisor.hypervisor_logic import hypervisor_decision


class TestPX4ScenarioRegression(unittest.TestCase):

    def test_scenario_01_normal_flight(self):
        decision = hypervisor_decision(
            lidar_distance=12.0,
            battery_percent=90,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "CONTINUE_MISSION")

    def test_scenario_02_wall_detected(self):
        decision = hypervisor_decision(
            lidar_distance=2.0,
            battery_percent=75,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "AVOID_OBSTACLE")

    def test_scenario_03_emergency_low_battery(self):
        decision = hypervisor_decision(
            lidar_distance=8.0,
            battery_percent=20,
            gps_ok=True,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "RETURN_HOME")

    def test_scenario_04_gps_failure(self):
        decision = hypervisor_decision(
            lidar_distance=8.0,
            battery_percent=70,
            gps_ok=False,
            wind_warning=False,
            mission_active=True
        )
        self.assertEqual(decision, "HOVER_SAFE")

    def test_scenario_05_wind_fault(self):
        decision = hypervisor_decision(
            lidar_distance=8.0,
            battery_percent=70,
            gps_ok=True,
            wind_warning=True,
            mission_active=True
        )
        self.assertEqual(decision, "HOVER_SAFE")


if __name__ == "__main__":
    unittest.main()
