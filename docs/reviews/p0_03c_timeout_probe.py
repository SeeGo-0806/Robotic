"""Offline parity check for a lost completion callback at the platform boundary."""
import time
import unittest
from unittest.mock import Mock
from p0_03c_review_probe import ArmState, RobotPlatform, require_env
from robot_core.adapters.alicia_m import AliciaMArmAdapter

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03C platform timeout parity")


class TimeoutParity(unittest.TestCase):
    def run_case(self, structured, reply):
        arm = AliciaMArmAdapter()
        ctrl = Mock(is_connected=True, last_disconnect_info=None)
        arm._ctrl = ctrl
        arm.get_state = lambda: ArmState(connected=True, enabled=True, busy=False,
                                        timestamp=time.perf_counter())
        def submit(**kw):
            if reply:
                kw["on_done"](True)
            return True
        ctrl.send_joint_target.side_effect = submit
        bot = RobotPlatform("fake", arm=arm)
        move = bot.move_joints_result if structured else bot.move_joints
        out = move([0.] * 6, wait=True, timeout_s=0.001)
        if structured:
            self.assertEqual(out.status.value, "succeeded" if reply else "timed_out")
        else:
            self.assertIs(out, reply)
        ctrl.send_joint_target.assert_called_once()
        bot.shutdown(park_first=True)
        ctrl.disconnect.assert_called_once_with(park_first=reply)

    def test_structured_timeout(self):
        self.run_case(True, False)

    def test_legacy_timeout(self):
        self.run_case(False, False)

    def test_legacy_success(self):
        self.run_case(False, True)

    def test_structured_success(self):
        self.run_case(True, True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
