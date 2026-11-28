"""launch_testing: the full ros2_control SIL chain in real ROS 2 Jazzy.

diff_drive_controller -> RsoSilSystem -> transport client -> wire protocol -> real firmware core
-> plant. Checks: controllers come up, a TwistStamped moves the (ground-truth) robot and the
controller's odometry agrees, LiDAR is published, firmware diagnostics report ACTIVE; then the
serial link is cut and the firmware's own watchdog stops the robot while diagnostics go
STALE/ERROR.
"""

import math
import os
import threading
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rs_bringup")
    sil = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sil.launch.py"))
    )
    return launch.LaunchDescription([sil, launch_testing.actions.ReadyToTest()])


class TestSilDrive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_sil_drive")
        # Callbacks are processed continuously in the background: spin_once() handles only one
        # callback per call, which let 50 Hz queues overflow and returned stale "latest" samples.
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds, step=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if step:
                step()
            time.sleep(0.05)

    def spin_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.1)
        return pred()

    def test_drive_then_link_fault(self):
        odom, truth, scans, diags, joints = [], [], [], [], []
        n = self.node
        n.create_subscription(Odometry, "/diff_drive_controller/odom", odom.append, 10)
        n.create_subscription(Odometry, "/sim/ground_truth", truth.append, 10)
        n.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
        n.create_subscription(DiagnosticArray, "/diagnostics", diags.append, 10)
        n.create_subscription(JointState, "/joint_states", joints.append, 10)
        cmd = n.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        fault = n.create_publisher(Bool, "/sim/fault/link_disconnect", 10)

        self.assertTrue(
            self.spin_until(lambda: odom and truth and joints, 90.0),
            "controllers/hardware did not come up",
        )
        self.assertTrue(
            self.spin_until(
                lambda: any(s.message == "ACTIVE" for d in diags for s in d.status), 10.0
            ),
            "firmware never reported ACTIVE",
        )

        x_truth0 = truth[-1].pose.pose.position.x
        x_odom0 = odom[-1].pose.pose.position.x

        def send(v=0.3):
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.header.frame_id = "base_link"
            m.twist.linear.x = v
            cmd.publish(m)

        self.spin_for(4.0, step=send)
        time.sleep(0.3)  # let the last samples arrive
        dx_truth = truth[-1].pose.pose.position.x - x_truth0
        dx_odom = odom[-1].pose.pose.position.x - x_odom0
        self.assertGreater(dx_truth, 0.6, "robot did not drive")
        print(
            f"dx_truth={dx_truth:.3f} dx_odom={dx_odom:.3f} n_odom={len(odom)} n_truth={len(truth)}"
        )
        self.assertLess(
            abs(dx_odom - dx_truth), 0.15, f"odometry {dx_odom:.3f} m vs truth {dx_truth:.3f} m"
        )
        self.assertTrue(scans and len(scans[-1].ranges) == 360)
        self.assertTrue(all(math.isfinite(r) or math.isinf(r) for r in scans[-1].ranges))

        # Cut the serial link while still commanding: the firmware must stop on its own.
        fault.publish(Bool(data=True))
        self.spin_for(3.0, step=send)
        v = truth[-1].twist.twist.linear.x
        self.assertLess(abs(v), 0.02, f"robot still moving at {v:.3f} m/s after link loss")
        levels = [s.level for d in diags[-3:] for s in d.status]
        self.assertTrue(
            any(lv in (DiagnosticStatus.STALE, DiagnosticStatus.ERROR) for lv in levels),
            f"diagnostics did not degrade: {levels}",
        )
