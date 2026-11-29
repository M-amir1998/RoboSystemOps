"""launch_testing: Nav2 drives the SIL robot to a station around a shelf row.

Full chain: AMCL (map -> odom) + EKF (odom -> base_link) + Nav2 planner/controller ->
diff_drive_controller -> RsoSilSystem -> wire protocol -> real firmware core -> plant.
The verdict uses the SIL ground truth, not only the action result: the robot must really be at
the goal, and AMCL's estimate must agree with the truth.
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
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile

GOAL = (6.0, 4.5, 0.0)  # station pick_a: north of shelf row 1, start is the dock (1.5, 1.5)


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rs_bringup")
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav.launch.py"))
    )
    return launch.LaunchDescription([nav, launch_testing.actions.ReadyToTest()])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TestNavGoal(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_nav_goal")
        cls.executor = MultiThreadedExecutor(num_threads=2)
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

    def is_active(self, node_name):
        cli = self.node.create_client(GetState, f"/{node_name}/get_state")
        try:
            if not cli.wait_for_service(timeout_sec=1.0):
                return False
            fut = cli.call_async(GetState.Request())
            if not self.wait_for(fut.done, 5.0):
                return False
            return fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE
        finally:
            self.node.destroy_client(cli)

    def test_navigate_to_station(self):
        n = self.node
        truth, amcl = [], []
        n.create_subscription(Odometry, "/sim/ground_truth", truth.append, 10)
        n.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            amcl.append,
            QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        client = ActionClient(n, NavigateToPose, "navigate_to_pose")
        self.assertTrue(client.wait_for_server(timeout_sec=120.0), "Nav2 never came up")
        for name in ("amcl", "controller_server", "planner_server", "bt_navigator"):
            self.assertTrue(
                self.wait_for(lambda name=name: self.is_active(name), 120.0),
                f"{name} never became active",
            )
        self.assertTrue(self.wait_for(lambda: truth and amcl, 60.0), "no truth / AMCL pose")

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = n.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL[0], GOAL[1]
        goal.pose.pose.orientation.z = math.sin(GOAL[2] / 2.0)
        goal.pose.pose.orientation.w = math.cos(GOAL[2] / 2.0)

        accepted = []
        client.send_goal_async(goal).add_done_callback(lambda f: accepted.append(f.result()))
        self.assertTrue(
            self.wait_for(lambda: accepted, 30.0) and accepted[0].accepted, "goal rejected"
        )
        result = []
        accepted[0].get_result_async().add_done_callback(lambda f: result.append(f.result()))
        t0 = time.monotonic()
        self.assertTrue(self.wait_for(lambda: result, 150.0), "navigation timed out")
        elapsed = time.monotonic() - t0
        time.sleep(1.0)  # settle: final truth / AMCL samples

        t = truth[-1].pose.pose
        a = amcl[-1].pose.pose
        dist_goal = math.hypot(t.position.x - GOAL[0], t.position.y - GOAL[1])
        loc_err = math.hypot(a.position.x - t.position.x, a.position.y - t.position.y)
        yaw_err = abs(math.remainder(yaw_of(a.orientation) - yaw_of(t.orientation), math.tau))
        print(
            f"status={result[0].status} elapsed={elapsed:.1f}s truth=({t.position.x:.3f},"
            f"{t.position.y:.3f}) dist_goal={dist_goal:.3f} amcl_err={loc_err:.3f} "
            f"amcl_yaw_err={yaw_err:.3f}"
        )
        self.assertEqual(result[0].status, GoalStatus.STATUS_SUCCEEDED)
        self.assertLess(dist_goal, 0.3, "robot is not at the goal (ground truth)")
        self.assertLess(loc_err, 0.25, "AMCL estimate disagrees with ground truth")
        self.assertLess(yaw_err, 0.15, "AMCL heading disagrees with ground truth")
