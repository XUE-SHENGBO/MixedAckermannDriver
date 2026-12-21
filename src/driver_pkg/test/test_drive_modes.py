"""Check mode changes without starting a ROS graph."""

from itertools import permutations
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.serialization import serialize_message
from rclpy.time import Time
from std_msgs.msg import String

from driver_pkg.MainController import MainControllerNode, MODE_FOUR, PIDController
from driver_pkg.keyboard_teleop import KeyboardTeleop


ACTIVE = {'four': (True, True, True), 'front': (True, False, False),
          'rear': (False, True, True)}


@pytest.mark.parametrize('before,after', permutations(ACTIVE, 2))
def test_switch_and_resume(before, after):
    motors = [PIDController(100, 1, 2, 0) for _ in range(3)]
    outputs = [Mock() for _ in motors]
    node = SimpleNamespace(
        active_mask=MODE_FOUR, mode_status=Mock(), get_clock=Mock(), get_logger=Mock(),
        speed_target_analyzer=Mock(), sim_f_v=1., rl_v=1., rr_v=1.,
        front_v_target=2., rear_left_v_target=2., rear_right_v_target=2.,
        front_sim_motor_controller=motors[0], rear_left_motor_controller=motors[1],
        rear_right_motor_controller=motors[2], front_torque_handle=outputs[0],
        rear_left_torque_handle=outputs[1], rear_right_torque_handle=outputs[2])

    def step(mode, ms):
        MainControllerNode.mode_receiver(node, String(data=mode))
        node.get_clock.return_value.now.return_value = Time(nanoseconds=ms * 1000000)
        MainControllerNode.main_loop(node)
        for enabled, output in zip(ACTIVE[node.mode], outputs):
            msg = output.publish.call_args.args[0]
            assert type(msg.data) is float
            serialize_message(msg)
            assert (msg.data > 0) if enabled else (msg.data == 0.0)

    step(before, 0)
    step(before, 50)
    step(after, 100)
    for motor, old, new in zip(motors, ACTIVE[before], ACTIVE[after]):
        if old and not new:
            assert motor.last_time is motor.last_measure is motor.derivative is motor.dt is None
            assert motor.addup == motor.p_part == motor.i_part == motor.d_part == motor.control == 0
        if old and new:
            assert motor.addup == pytest.approx(0.1)
    step('invalid', 150)
    assert node.mode == after
    step(after, 10050)
    step(before, 10100)
    for motor, old, new in zip(motors, ACTIVE[before], ACTIVE[after]):
        if old and not new:
            assert motor.dt is None
            assert motor.control == motor.p_part == 100.0
    assert node.mode_status.publish.call_args.args[0].data == before


def test_mode_key_repeat_and_overlap():
    keyboard = SimpleNamespace(held=set(), releases={}, mode_pub=Mock(),
                               publish_command=Mock())
    for key in '223232':
        KeyboardTeleop.press(keyboard, SimpleNamespace(keysym=key))
    assert [call.args[0].data for call in keyboard.mode_pub.publish.call_args_list] == [
        'front', 'rear']
