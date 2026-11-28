import math
import json
import sys
import unittest
from pathlib import Path

CONTROLLER_DIR = (
    Path(__file__).resolve().parents[1]
    / "controllers"
    / "line_following_Localization"
)
sys.path.insert(0, str(CONTROLLER_DIR))

from differential_drive_odometry import (
    DifferentialDriveOdometry,
    OdometryPose,
    gps_to_robot_pose,
)
from line_follower import LineFollower, LineFollowerConfig
from lidar_mapping import beam_angles, lidar_scan_to_world, world_to_map
from webots_devices import count_device_instances, require_device


class FakeDevice:
    def __init__(self, name):
        self._name = name

    def getName(self):
        return self._name


class FakeRobot:
    def __init__(self, names):
        self._devices = [FakeDevice(name) for name in names]
        self._named_devices = {device.getName(): device for device in self._devices}

    def getDevice(self, name):
        return self._named_devices.get(name)

    def getNumberOfDevices(self):
        return len(self._devices)

    def getDeviceByIndex(self, index):
        return self._named_devices[self._devices[index].getName()]


class LineFollowerTests(unittest.TestCase):
    def setUp(self):
        self.follower = LineFollower()

    def test_centered_line_keeps_equal_forward_speeds(self):
        speeds = self.follower.update((500, 350, 500))

        self.assertEqual(speeds, (6.28, 6.28))

    def test_left_and_right_line_errors_steer_symmetrically(self):
        left_line = self.follower.update((350, 500, 500))
        right_line = self.follower.update((500, 500, 350))

        self.assertGreater(left_line[1], left_line[0])
        self.assertGreater(right_line[0], right_line[1])
        self.assertAlmostEqual(left_line[0], right_line[1])
        self.assertAlmostEqual(left_line[1], right_line[0])

    def test_wheel_speeds_are_bounded(self):
        speeds = self.follower.update((0, 500, 500))

        self.assertTrue(all(-6.28 <= speed <= 6.28 for speed in speeds))

    def test_line_loss_searches_then_stops_after_timeout(self):
        follower = LineFollower(
            LineFollowerConfig(recovery_timeout_seconds=0.3),
            timestep_seconds=0.1,
        )

        self.assertEqual(follower.update((500, 500, 500)), (-1.57, 1.57))
        self.assertEqual(follower.update((500, 500, 500)), (-1.57, 1.57))
        self.assertEqual(follower.update((500, 500, 500)), (-1.57, 1.57))
        self.assertEqual(follower.update((500, 500, 500)), (0.0, 0.0))

    def test_reacquisition_resets_recovery_timeout(self):
        follower = LineFollower(
            LineFollowerConfig(recovery_timeout_seconds=0.2),
            timestep_seconds=0.1,
        )
        follower.update((500, 500, 500))
        follower.update((500, 500, 500))

        self.assertEqual(follower.update((500, 350, 500)), (6.28, 6.28))
        self.assertEqual(follower.update((500, 500, 500)), (-1.57, 1.57))

    def test_invalid_sensor_readings_are_rejected(self):
        with self.assertRaises(ValueError):
            self.follower.update((500, float("nan"), 500))


class DifferentialDriveOdometryTests(unittest.TestCase):
    def setUp(self):
        self.odometry = DifferentialDriveOdometry(
            wheel_radius=0.02,
            track_width=0.052,
        )
        self.odometry.initialize(0.0, 0.0, OdometryPose(0.0, 0.0, 0.0))

    def test_equal_wheel_motion_moves_forward(self):
        pose = self.odometry.update(1.0, 1.0)

        self.assertAlmostEqual(pose.x, 0.02)
        self.assertAlmostEqual(pose.y, 0.0)
        self.assertAlmostEqual(pose.heading, 0.0)

    def test_opposite_wheel_motion_rotates_in_place(self):
        pose = self.odometry.update(-1.0, 1.0)

        self.assertAlmostEqual(pose.x, 0.0)
        self.assertAlmostEqual(pose.y, 0.0)
        self.assertAlmostEqual(pose.heading, 0.04 / 0.052)

    def test_differential_motion_follows_exact_arc(self):
        pose = self.odometry.update(0.0, 1.0)
        delta_heading = 0.02 / 0.052
        turn_radius = 0.01 / delta_heading

        self.assertAlmostEqual(
            pose.x, turn_radius * math.sin(delta_heading)
        )
        self.assertAlmostEqual(
            pose.y, turn_radius * (1.0 - math.cos(delta_heading))
        )
        self.assertAlmostEqual(pose.heading, delta_heading)

    def test_gps_sensor_offset_is_removed_from_reference_pose(self):
        pose = gps_to_robot_pose(
            gps_x=1.0,
            gps_y=2.0,
            heading=math.pi / 2.0,
            sensor_offset_x=-0.0095,
            sensor_offset_y=0.0,
        )

        self.assertAlmostEqual(pose.x, 1.0)
        self.assertAlmostEqual(pose.y, 2.0095)
        self.assertAlmostEqual(pose.heading, math.pi / 2.0)

    def test_update_requires_initialization_and_finite_encoders(self):
        uninitialized = DifferentialDriveOdometry(0.02, 0.052)
        with self.assertRaises(RuntimeError):
            uninitialized.update(0.0, 0.0)
        with self.assertRaises(ValueError):
            self.odometry.update(0.0, float("nan"))


class LidarMappingTests(unittest.TestCase):
    def test_beam_angles_match_fixed_lidar_left_to_right_order(self):
        angles = beam_angles(3, 2.0 * math.pi)

        self.assertAlmostEqual(angles[0], math.pi)
        self.assertAlmostEqual(angles[1], 0.0)
        self.assertAlmostEqual(angles[2], -math.pi)

    def test_scan_projection_rotates_sensor_frame_into_world(self):
        east = lidar_scan_to_world(
            ranges=(1.0,),
            angles=(0.0,),
            sensor_x=2.0,
            sensor_y=3.0,
            heading=0.0,
            min_range=0.12,
            max_range=3.5,
        )
        north = lidar_scan_to_world(
            ranges=(1.0,),
            angles=(0.0,),
            sensor_x=2.0,
            sensor_y=3.0,
            heading=math.pi / 2.0,
            min_range=0.12,
            max_range=3.5,
        )

        self.assertAlmostEqual(east[0][0], 3.0)
        self.assertAlmostEqual(east[0][1], 3.0)
        self.assertAlmostEqual(north[0][0], 2.0)
        self.assertAlmostEqual(north[0][1], 4.0)

    def test_scan_projection_filters_invalid_and_out_of_range_returns(self):
        points = lidar_scan_to_world(
            ranges=(0.1, 0.12, 3.5, math.inf, math.nan, 3.51),
            angles=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            sensor_x=0.0,
            sensor_y=0.0,
            heading=0.0,
            min_range=0.12,
            max_range=3.5,
        )

        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[0][0], 0.12)
        self.assertAlmostEqual(points[1][0], 3.5)

    def test_world_to_map_covers_floor_bounds_and_rejects_outside_points(self):
        dimensions = (300, 299, -0.2, 0.8, -0.28, 0.72)

        self.assertEqual(world_to_map(-0.2, 0.72, *dimensions), (0, 0))
        self.assertEqual(world_to_map(0.8, -0.28, *dimensions), (299, 298))
        self.assertIsNone(world_to_map(0.81, 0.0, *dimensions))


class WebotsDeviceValidationTests(unittest.TestCase):
    def test_required_device_returns_configured_device(self):
        robot = FakeRobot(('gps', 'compass'))

        self.assertEqual(require_device(robot, 'gps').getName(), 'gps')

    def test_missing_required_device_reports_its_name(self):
        with self.assertRaisesRegex(RuntimeError, 'missing lidar'):
            require_device(FakeRobot(('gps',)), 'missing lidar')

    def test_duplicate_device_names_are_counted(self):
        robot = FakeRobot(('LDS-01', 'gps', 'LDS-01'))

        self.assertEqual(count_device_instances(robot, 'LDS-01'), 2)


class ConfigurationTests(unittest.TestCase):
    def test_controller_configuration_is_consistent(self):
        project_root = Path(__file__).resolve().parents[1]
        with (project_root / "config" / "controller.json").open(
            "r", encoding="utf-8"
        ) as config_file:
            config = json.load(config_file)

        follower_config = LineFollowerConfig(**config["line_follower"])
        robot_config = config["robot"]
        map_config = config["map"]

        self.assertGreater(follower_config.max_speed, 0.0)
        self.assertGreater(robot_config["wheel_radius"], 0.0)
        self.assertGreater(robot_config["track_width"], 0.0)
        self.assertLess(map_config["min_x"], map_config["max_x"])
        self.assertLess(map_config["min_y"], map_config["max_y"])


if __name__ == "__main__":
    unittest.main()
