"""launch_testing: end-to-end mission and E-stop through the single safety-gated command path.

mission.launch.py: Nav2 -> /rso/cmd_vel/nav -> rso_safety_node -> diff_drive_controller ->
RsoSilSystem -> wire protocol -> real firmware core -> plant. The firmware starts DISARMED.

One ordered test:
  1. nothing moves before an explicit ARM; the safety node is the only cmd_vel publisher;
  2. ARM, run a two-station mission, judge completion on ground truth;
  3. start another mission, E-stop while moving: the robot stops, the mission ends with
     SAFETY_ABORT and no Nav2 goal is left executing.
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
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rs_interfaces.action import ExecuteMission
from rs_interfaces.msg import SafetyStatus
from std_srvs.srv import Trigger

STATIONS = {"pick_a": (6.0, 4.5), "pick_b": (14.0, 7.5), "dock": (1.5, 1.5)}


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rs_bringup")
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "mission.launch.py"))
    )
    return launch.LaunchDescription([mission, launch_testing.actions.ReadyToTest()])


class TestMissionE2E(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_mission_e2e")
        cls.executor = MultiThreadedExecutor(num_threads=2)
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for(self, pred, timeout, step=0.05):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(step)
        return pred()

    def call(self, srv_type, name, request, timeout=10.0):
        cli = self.node.create_client(srv_type, name)
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return None
            fut = cli.call_async(request)
            return fut.result() if self.wait_for(fut.done, timeout) else None
        finally:
            self.node.destroy_client(cli)

    def is_active(self, node_name):
        r = self.call(GetState, f"/{node_name}/get_state", GetState.Request(), 1.0)
        return r is not None and r.current_state.id == State.PRIMARY_STATE_ACTIVE

    def run_mission(self, client, mission_id, stations, dwell_s=1.0):
        goal = ExecuteMission.Goal(mission_id=mission_id, stations=stations, dwell_s=dwell_s)
        accepted, result = [], []
        client.send_goal_async(goal).add_done_callback(lambda f: accepted.append(f.result()))
        self.assertTrue(self.wait_for(lambda: accepted, 10.0) and accepted[0].accepted)
        accepted[0].get_result_async().add_done_callback(lambda f: result.append(f.result()))
        return result

    def test_mission_then_estop(self):
        n = self.node
        truth, safety, nav_status = [], [], []
        n.create_subscription(Odometry, "/sim/ground_truth", truth.append, 10)
        n.create_subscription(SafetyStatus, "/rso/safety/status", safety.append, 10)
        n.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            nav_status.append,
            rclpy.qos.QoSProfile(depth=10, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL),
        )
        client = ActionClient(n, ExecuteMission, "/rso/execute_mission")
        self.assertTrue(client.wait_for_server(timeout_sec=120.0), "mission node not up")
        for name in ("amcl", "controller_server", "planner_server", "bt_navigator"):
            self.assertTrue(
                self.wait_for(lambda name=name: self.is_active(name), 120.0, 0.5),
                f"{name} never became active",
            )
        self.assertTrue(
            self.wait_for(lambda: safety and safety[-1].state == "DISARMED", 30.0),
            f"supervisor not DISARMED: {safety[-1].state if safety else None}",
        )
        # The supervisor refuses ARM until wheel odometry is fresh (diff_drive_controller can
        # become active after Nav2): an operator arms only once the system is ready.
        odom = []
        n.create_subscription(Odometry, "/diff_drive_controller/odom", odom.append, 10)
        self.assertTrue(self.wait_for(lambda: len(odom) > 10, 60.0), "no wheel odometry")

        # 1. Not armed: nothing moves and the safety node is the only wheel-command publisher.
        time.sleep(1.0)
        self.assertLess(abs(truth[-1].twist.twist.linear.x), 1e-3)
        self.assertFalse(safety[-1].motion_authority)
        pubs = n.get_publishers_info_by_topic("/diff_drive_controller/cmd_vel")
        self.assertEqual([p.node_name for p in pubs], ["rso_safety_node"], "ADR 0003 violated")

        # 2. ARM and run a two-station mission.
        self.assertIsNotNone(self.call(Trigger, "/rso_safety_node/arm", Trigger.Request()))
        self.assertTrue(
            self.wait_for(
                lambda: safety[-1].state == "ACTIVE" and safety[-1].motion_authority, 10.0
            ),
            f"ARM failed: {safety[-1].state} {safety[-1].last_refusal}",
        )
        t0 = time.monotonic()
        result = self.run_mission(client, "M-1", ["pick_a", "pick_b"])
        self.assertTrue(self.wait_for(lambda: result, 200.0), "mission M-1 timed out")
        r = result[0].result
        t = truth[-1].pose.pose.position
        dist = math.hypot(t.x - STATIONS["pick_b"][0], t.y - STATIONS["pick_b"][1])
        print(
            f"M-1 state={r.state} error={r.error} reached={r.waypoints_reached} "
            f"elapsed={time.monotonic() - t0:.1f}s dist_to_pick_b={dist:.3f}"
        )
        self.assertEqual((r.state, r.error, r.waypoints_reached), ("COMPLETED", "NONE", 2))
        self.assertLess(dist, 0.3, "robot is not at pick_b (ground truth)")

        # 3. Second mission; E-stop while moving.
        result = self.run_mission(client, "M-2", ["dock"])
        self.assertTrue(
            self.wait_for(lambda: abs(truth[-1].twist.twist.linear.x) > 0.2, 60.0),
            "robot never started M-2",
        )
        self.assertIsNotNone(self.call(Trigger, "/rso_safety_node/estop", Trigger.Request()))
        t_estop = time.monotonic()
        self.assertTrue(
            self.wait_for(lambda: abs(truth[-1].twist.twist.linear.x) < 0.02, 3.0),
            "robot did not stop after E-stop",
        )
        t_stop = time.monotonic() - t_estop
        self.assertTrue(self.wait_for(lambda: result, 10.0), "M-2 never finished")
        r = result[0].result
        print(
            f"E-stop: stopped in {t_stop:.2f}s; M-2 state={r.state} error={r.error}; "
            f"supervisor={safety[-1].state} faults={list(safety[-1].faults)}"
        )
        self.assertLess(t_stop, 1.5)
        self.assertEqual((r.state, r.error), ("FAILED", "SAFETY_ABORT"))
        self.assertFalse(safety[-1].motion_authority)
        self.assertIn(safety[-1].state, ("E_STOP_REQUESTED", "FAULT_LATCHED"))

        # No Nav2 goal left executing, and the robot stays put.
        time.sleep(3.0)
        executing = [
            s
            for s in (nav_status[-1].status_list if nav_status else [])
            if s.status in (GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_ACCEPTED)
        ]
        self.assertEqual(executing, [], "a Nav2 goal is still executing")
        self.assertLess(abs(truth[-1].twist.twist.linear.x), 0.02)
