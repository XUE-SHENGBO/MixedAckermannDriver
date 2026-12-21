"""Check turning geometry without starting ROS."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_msgs.msg import Float64

from driver_pkg.AckermannSim import AchermannSimulatorNode
from driver_pkg.keyboard_teleop import KeyboardTeleop
from driver_pkg.MainController import MainControllerNode
from driver_pkg.steering import SteeringGeometry


GEOMETRY = SteeringGeometry(3., 2., math.pi / 6, math.pi / 6)
MIN_RADIUS = 1 + 3 * math.sqrt(3)


@pytest.mark.parametrize('request_r,expected', [
    (0.5, MIN_RADIUS), (-3., -MIN_RADIUS), (8., 8.), (-8., -8.),
    (math.inf, math.inf), (0., 9.), (math.nan, 9.),
])
def test_shared_radius(request_r, expected):
    node = SimpleNamespace(geometry=GEOMETRY, target_radius=9., turning_radius=9.)
    msg = Float64(data=request_r)
    MainControllerNode.radius_input(node, msg)
    AchermannSimulatorNode.turning_radius_receiver(node, msg)
    assert node.target_radius == node.turning_radius == pytest.approx(expected)


def test_outer_wheel_can_limit_turn():
    geometry = SteeringGeometry(3., 2., math.pi / 6, math.pi / 12)
    assert geometry.min_radius == pytest.approx(3 / math.tan(math.pi / 12) - 1)


def test_keyboard_min_radius():
    keyboard = SimpleNamespace(held=set(), releases={}, radius=6.5,
                               min_radius=GEOMETRY.min_radius, publish_command=Mock())
    KeyboardTeleop.press(keyboard, SimpleNamespace(keysym='l'))
    assert keyboard.radius == pytest.approx(MIN_RADIUS)


@pytest.mark.parametrize('mode,share', [('front', 1.), ('four', 0.5), ('rear', 0.)])
def test_moment_balance(mode, share):
    node = SimpleNamespace(mode=mode, target_radius=8., target_acc=1.,
                           K1=2., L=3., COM=0., M=514., I=3409.18, wheel_r=0.75)
    front, left, right = MainControllerNode.torque_analyzer(node)
    centre = math.hypot(8, 1.5)
    front_arm = (math.hypot(7, 3) + math.hypot(9, 3)) / 2
    moment = (front * front_arm + left * 6.6 + right * 9.4) / node.wheel_r
    assert moment == pytest.approx((node.I + node.M * centre**2) / centre)
    assert front == pytest.approx(share * (front + left + right))
    assert left == right
