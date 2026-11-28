"""launch_testing: the mock ros2_control backend (mock_components/GenericSystem) comes up.

No firmware or plant: this only checks that the description, controller configuration and
spawners are consistent, which is what a hardware-free CI smoke test needs.
"""

import os
import threading
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rs_bringup")
    sil = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sil.launch.py")),
        launch_arguments={"hardware": "mock"}.items(),
    )
    return launch.LaunchDescription([sil, launch_testing.actions.ReadyToTest()])


class TestMockBringup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_mock_bringup")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.1)
        return pred()

    def active_controllers(self):
        cli = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        try:
            if not cli.wait_for_service(timeout_sec=1.0):
                return set()
            fut = cli.call_async(ListControllers.Request())
            if not self.wait_for(fut.done, 5.0):
                return set()
            return {c.name for c in fut.result().controller if c.state == "active"}
        finally:
            self.node.destroy_client(cli)

    def test_controllers_active(self):
        joints = []
        self.node.create_subscription(JointState, "/joint_states", joints.append, 10)
        want = {"joint_state_broadcaster", "diff_drive_controller"}
        self.assertTrue(
            self.wait_for(lambda: want <= self.active_controllers(), 60.0),
            f"controllers not active: {self.active_controllers()}",
        )
        self.assertTrue(self.wait_for(lambda: joints, 10.0), "no joint states")
        self.assertEqual(sorted(joints[-1].name), ["left_wheel_joint", "right_wheel_joint"])
