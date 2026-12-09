# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Synapticon GmbH
# Copyright (c) 2026 b-robotized GmbH

"""The example robot with one simulated drive, in a Gazebo server without a window."""

import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch.actions
import launch.launch_description_sources
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from synapticon_control_msgs.msg import DriveStatus, DriveStatusArray
from synapticon_control_msgs.srv import SetDriveAction

JOINT = "joint_1"
VELOCITY = 2.0  # rad/s
VELOCITY_TOLERANCE = 0.05  # rad/s
# Gazebo, the spawn of the robot and the controllers all have to come up first.
BRINGUP_TIMEOUT_S = 90.0
STEP_TIMEOUT_S = 10.0


@pytest.mark.launch_test
def generate_test_description():
    """The example launch with headless:=true."""
    launch_file = f"{get_package_share_directory('synapticon_gazebo')}/launch/gazebo_1dof.launch.xml"
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                launch.launch_description_sources.AnyLaunchDescriptionSource(
                    launch_file
                ),
                launch_arguments={"headless": "true"}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestGazeboDrive(unittest.TestCase):
    """The drive needs an enable to move the joint in Gazebo, and its stops bring the joint to rest."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("gazebo_drive_probe")
        self.velocity = None
        self.position = None
        self.device_state = None
        self.node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )
        self.node.create_subscription(
            DriveStatusArray,
            "/drive_controller/drive_status",
            self._on_drive_status,
            10,
        )
        self.commands = self.node.create_publisher(
            Float64MultiArray, "/forward_velocity_controller/commands", 10
        )
        self.drive_action = self.node.create_client(
            SetDriveAction, "/drive_controller/set_drive_action"
        )

    def tearDown(self):
        self.node.destroy_node()

    def _on_joint_state(self, msg: JointState) -> None:
        """Keep the position and the velocity of the joint."""
        index = msg.name.index(JOINT)
        self.position = msg.position[index]
        self.velocity = msg.velocity[index]

    def _on_drive_status(self, msg: DriveStatusArray) -> None:
        """Keep the CiA 402 state of the drive."""
        for drive in msg.drives:
            if drive.name == JOINT:
                self.device_state = drive.device_state

    def _wait_for(self, predicate, timeout_s: float, what: str) -> None:
        """Spin until `predicate` holds, and fail with `what` on a timeout."""
        deadline = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail(
                    f"timeout waiting for {what}: device state {self.device_state}, velocity {self.velocity}"
                )
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _wait_for_state(self, state: int, timeout_s: float = STEP_TIMEOUT_S) -> None:
        """Wait until the drive reports the CiA 402 state `state`."""
        self._wait_for(
            lambda: self.device_state == state, timeout_s, f"device state {state}"
        )

    def _wait_for_velocity(self, velocity: float) -> None:
        """Wait until the joint turns at `velocity` rad/s."""
        self._wait_for(
            lambda: self.velocity is not None
            and abs(self.velocity - velocity) < VELOCITY_TOLERANCE,
            STEP_TIMEOUT_S,
            f"a joint velocity of {velocity} rad/s",
        )

    def _request(self, action: str) -> None:
        """Ask the drive controller for `action` and expect it to accept."""
        self.assertTrue(self.drive_action.wait_for_service(timeout_sec=STEP_TIMEOUT_S))
        future = self.drive_action.call_async(SetDriveAction.Request(action=action))
        self._wait_for(future.done, STEP_TIMEOUT_S, f"the answer to {action}")
        self.assertTrue(future.result().success, future.result().message)

    def _command(self, velocity: float) -> None:
        """Send `velocity` rad/s to the velocity controller."""
        self.commands.publish(Float64MultiArray(data=[velocity]))

    def test_enable_move_and_stop(self):
        """Walk the drive through enable, quick stop and disable, and watch the joint in Gazebo."""
        self._wait_for_state(DriveStatus.STATE_SWITCH_ON_DISABLED, BRINGUP_TIMEOUT_S)
        self._wait_for(
            lambda: self.velocity is not None, STEP_TIMEOUT_S, "the joint states"
        )
        self._wait_for(
            lambda: self.commands.get_subscription_count() > 0,
            STEP_TIMEOUT_S,
            "the velocity controller",
        )

        # Without power the drive keeps the joint at rest, whatever is commanded.
        self._command(VELOCITY)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.assertAlmostEqual(self.velocity, 0.0, delta=VELOCITY_TOLERANCE)

        self._request(SetDriveAction.Request.ENABLE)
        self._wait_for_state(DriveStatus.STATE_OPERATION_ENABLED)
        self._command(VELOCITY)
        self._wait_for_velocity(VELOCITY)
        start = self.position
        self._wait_for(
            lambda: self.position > start + 1.0,
            STEP_TIMEOUT_S,
            "the joint to turn by 1 rad",
        )

        self._request(SetDriveAction.Request.QUICK_STOP)
        self._wait_for_state(DriveStatus.STATE_QUICK_STOP_ACTIVE)
        self._wait_for_velocity(0.0)

        self._request(SetDriveAction.Request.ENABLE)
        self._wait_for_state(DriveStatus.STATE_OPERATION_ENABLED)
        self._command(-VELOCITY)
        self._wait_for_velocity(-VELOCITY)

        self._request(SetDriveAction.Request.DISABLE)
        self._wait_for_state(DriveStatus.STATE_SWITCH_ON_DISABLED)
        self._wait_for_velocity(0.0)

        # The joint turns when the test ends, so the shutdown has to take a powered drive down.
        self._request(SetDriveAction.Request.ENABLE)
        self._wait_for_state(DriveStatus.STATE_OPERATION_ENABLED)
        self._command(VELOCITY)
        self._wait_for_velocity(VELOCITY)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """The stack ends cleanly, also with Gazebo gone before the drive is down."""

    def test_every_process_exits_cleanly(self, proc_info):
        """No process crashes or needs to be killed."""
        launch_testing.asserts.assertExitCodes(proc_info)
