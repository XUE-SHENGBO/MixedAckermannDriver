"""Check mode changes without starting a ROS graph."""

from itertools import permutations
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.serialization import serialize_message
from std_msgs.msg import String

from driver_pkg.MainController import MainControllerNode
from driver_pkg.keyboard_teleop import KeyboardTeleop


ACTIVE = {'four': (True, True, True), 'front': (True, False, False),
          'rear': (False, True, True)}


@pytest.mark.parametrize('before,after', permutations(ACTIVE, 2))
def test_switch_and_resume(before, after):
    outputs = [Mock() for _ in range(3)]
    node = SimpleNamespace(
        mode='four', mode_status=Mock(), get_logger=Mock(),
        target_acc=1., target_radius=float('inf'), wheel_r=0.75,
        K1=2., K3=0.4, L=3., COM=0., M=514., I=3409.18,
        front_torque_handle=outputs[0], rear_left_torque_handle=outputs[1],
        rear_right_torque_handle=outputs[2])
    node.torque_analyzer = lambda: MainControllerNode.torque_analyzer(node)

    def step(mode):
        MainControllerNode.mode_receiver(node, String(data=mode))
        MainControllerNode.main_loop(node)
        for enabled, output in zip(ACTIVE[node.mode], outputs):
            msg = output.publish.call_args.args[0]
            assert type(msg.data) is float
            serialize_message(msg)
            assert (msg.data > 0) if enabled else (msg.data == 0.0)
        assert sum(node.torque_analyzer()) == pytest.approx(node.M * node.wheel_r)

    step(before)
    step(after)
    step('invalid')
    assert node.mode == after
    step(before)
    assert node.mode_status.publish.call_args.args[0].data == before


@pytest.mark.parametrize('radius', [float('inf'), 8., 1., 0.5])
def test_acceleration_direction(radius):
    node = SimpleNamespace(mode='four', target_radius=radius, target_acc=1.,
                           K1=2., K3=0.4, L=3., COM=0., M=514., I=3409.18, wheel_r=0.75)
    forward = MainControllerNode.torque_analyzer(node)
    assert all(0 < t < float('inf') for t in forward)
    node.target_radius = -radius
    assert MainControllerNode.torque_analyzer(node) == pytest.approx(forward)
    node.target_acc = -1.
    assert MainControllerNode.torque_analyzer(node) == pytest.approx(tuple(-t for t in forward))
    node.target_acc = 0.
    assert MainControllerNode.torque_analyzer(node) == (0., 0., 0.)


def test_keyboard_acceleration():
    keyboard = SimpleNamespace(held=set(), releases={}, acc=1.5, radius=8.,
                               acc_pub=Mock(), radius_pub=Mock(), current_mode=None, status=Mock())
    keyboard.publish_command = lambda: KeyboardTeleop.publish_command(keyboard)
    for key, expected in [('w', 1.5), ('i', 1.6), ('k', 1.5), ('s', 0.)]:
        KeyboardTeleop.press(keyboard, SimpleNamespace(keysym=key))
        assert keyboard.acc_pub.publish.call_args.args[0].data == expected
    for key, expected in [('w', -1.5), ('s', 0.)]:
        keyboard.releases[key] = 1
        KeyboardTeleop.finish_release(keyboard, key)
        assert keyboard.acc_pub.publish.call_args.args[0].data == expected


def test_mode_key_repeat_and_overlap():
    keyboard = SimpleNamespace(held=set(), releases={}, mode_pub=Mock(),
                               publish_command=Mock())
    for key in '223232':
        KeyboardTeleop.press(keyboard, SimpleNamespace(keysym=key))
    assert [call.args[0].data for call in keyboard.mode_pub.publish.call_args_list] == [
        'front', 'rear']
