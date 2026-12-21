"""ROS の時計だけを使い、実機への配信・システム時刻変更なしで安全判定を検証する。"""
from unittest.mock import Mock, patch

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("chair_interfaces.msg")
from rclpy.clock import ClockType

from chair_behavior.behavior_node import BehaviorNode, SafetyStatus


@pytest.fixture
def make_node(monkeypatch):
    # DDS に接続せず、実際のノードの初期化とコールバックを通す。
    def make(sim):
        node = BehaviorNode.__new__(BehaviorNode)
        for name in ("get_logger", "get_parameter", "get_clock", "create_subscription",
                     "create_publisher", "create_client", "create_service", "create_timer"):
            monkeypatch.setattr(node, name, Mock())
        node.get_parameter.return_value.value = sim
        node.declare_parameter = lambda name, default: Mock(value=default)
        with patch("rclpy.node.Node.__init__", return_value=None):
            BehaviorNode.__init__(node)
        assert node.create_timer.call_args.kwargs["clock"] is node._control_clock
        return node
    return make


def test_system_clock_jump_and_real_timeout(make_node):
    node = make_node(False)
    assert node._control_clock.clock_type == ClockType.STEADY_TIME
    node._control_clock = Mock()
    node._control_clock.now.return_value.nanoseconds = 10_000_000_000
    node.get_clock().now.return_value.nanoseconds = 10_000_000_000
    node._on_safety(SafetyStatus(drive_power_on=True))
    node.get_clock().now.return_value.nanoseconds += 1_368_000_000
    node._control_clock.now.return_value.nanoseconds += 50_000_000
    assert node.behavior.step(node._now()).state == "MANUAL"
    node._control_clock.now.return_value.nanoseconds += 460_000_000
    result = node.behavior.step(node._now())
    assert result.state == "EMERGENCY"
    assert result.transition.name == "safety_lost"
    assert result.linear == result.angular == 0


def test_simulation_uses_ros_clock(make_node):
    node = make_node(True)
    assert node._control_clock is node.get_clock()
