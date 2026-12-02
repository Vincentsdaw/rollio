import math
import unittest
from unittest.mock import Mock, call, patch

from rollio_device_piper.arm import ArmController
from rollio_device_piper.backend import MotionFeedback
from rollio_device_piper.controllers import JSController, MITController, create_arm_controller
from rollio_device_piper.joint_control import execute_trajectory
from rollio_device_piper.motion import JointLimits, JointTrajectory, MotionError
from test_joint_control import FakeBackend, FakeStop
from test_motion import device_report


class ControllerContractTests(unittest.TestCase):
    def setUp(self):
        self.backend = Mock(spec=["read", "send", "select_mode", "enable", "request_stop", "close"])
        self.stop = FakeStop()
        self.plan = JointTrajectory.plan(
            JointLimits.from_report(device_report(), "can0"), [0] * 6, [0] * 6
        )

    def test_selecting_controller_is_inert_and_feedback_uses_the_shared_backend(self):
        state = MotionFeedback((0.1,) * 6, (True,) * 6, True)
        self.backend.read.return_value = state
        controller = create_arm_controller(self.backend)
        self.assertIsInstance(controller, JSController)
        self.assertEqual(self.backend.mock_calls, [])
        self.assertIs(controller.read_feedback(), state)
        self.assertEqual(self.backend.mock_calls, [call.read()])

    def test_reserved_mit_selection_and_direct_run_never_fall_back_to_move_j(self):
        with self.assertRaisesRegex(MotionError, "reserved.*not implemented"):
            create_arm_controller(self.backend, mode="mit")
        reserved = MITController(self.backend)
        with self.assertRaisesRegex(MotionError, "No MIT commands were sent"):
            reserved.run(self.plan, self.stop, allow_enable=True)
        self.assertEqual(self.backend.mock_calls, [])

    def test_unknown_controller_names_are_rejected_before_backend_access(self):
        for name in ("JS", "MOVE J", "MIT", "", None):
            with self.subTest(mode=name), self.assertRaisesRegex(MotionError, "unsupported"):
                create_arm_controller(self.backend, mode=name)
        self.assertEqual(self.backend.mock_calls, [])

    def test_general_entry_point_dispatches_only_through_the_common_run_contract(self):
        controller = Mock(spec=ArmController)
        controller.run.return_value = (0.25,) * 6

        def clock():
            return self.stop.now

        with patch(
            "rollio_device_piper.joint_control.create_arm_controller", return_value=controller
        ) as create:
            final = execute_trajectory(
                self.backend, self.plan, self.stop, allow_enable=True, clock=clock
            )
        create.assert_called_once_with(self.backend, mode="js", clock=clock, frequency_hz=200)
        controller.run.assert_called_once_with(self.plan, self.stop, allow_enable=True)
        self.assertEqual(final, (0.25,) * 6)
        self.assertEqual(self.backend.mock_calls, [])

    def test_move_j_execution_through_common_interface_keeps_nonzero_pose_and_connection(self):
        backend = FakeBackend()
        backend.positions = (0.1, -0.2, 0.3, -0.4, 0.5, -0.6)
        target = list(backend.positions)
        target[5] += math.radians(1)
        plan = JointTrajectory.plan(self.plan.limits, backend.positions, target)
        controller: ArmController = create_arm_controller(
            backend, mode="move_j", clock=lambda: self.stop.now
        )
        final = controller.run(plan, self.stop)
        self.assertEqual(final, plan.target)
        self.assertEqual(backend.calls[:2], [("mode",), ("send", plan.start)])
        self.assertNotIn(("enable",), backend.calls)
        self.assertNotIn(("close",), backend.calls)
        self.assertFalse(any(call == ("send", (0.0,) * 6) for call in backend.calls))
