from types import SimpleNamespace
from unittest.mock import patch

from rclpy.clock import Clock
from sensor_msgs.msg import JointState

from lookie_driver.joint_bridge_node import BridgeModule, JointBridgeNode


def bridge():
    module = BridgeModule("arm", "/feedback", "/control", {"local": "robot"}, {"robot": "local"}, {"robot"})
    messages = []
    node = SimpleNamespace(
        _modules=[module], _feedback_timeout_s=0.5, _reenable_hold_s=0.0,
        _feedback_pub=SimpleNamespace(publish=messages.append), get_clock=Clock,
        get_logger=lambda: SimpleNamespace(info=lambda message: None))
    return node, module, messages


def motor_status(*states):
    return SimpleNamespace(status=[
        SimpleNamespace(values=[SimpleNamespace(key="enabled", value=state)]) for state in states
    ])


def test_cached_module_feedback_expires_even_while_bridge_timer_runs():
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages[-1].name == ["robot"]
    assert list(messages[-1].position) == [0.4]
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.6):
        JointBridgeNode._publish_merged_feedback(node)
    assert len(messages) == 1


def test_invalid_feedback_does_not_refresh_cached_measurement():
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.6):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[float("nan")]))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[]))
        JointBridgeNode._publish_merged_feedback(node)
    assert module.feedback_stamp == 1.0 and messages == []


def test_fresh_module_resumes_after_expiry():
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=2.0):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.7]))
        JointBridgeNode._publish_merged_feedback(node)
    assert list(messages[-1].position) == [0.7]


def test_silent_module_is_dropped_while_others_continue():
    node, module, messages = bridge()
    node._feedback_timeout_s = 0.15
    other = BridgeModule("head", "/feedback2", "/control2", {"h": "head"}, {"head": "h"}, {"head"})
    node._modules.append(other)
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.2):
        JointBridgeNode._on_module_feedback(node, other, JointState(name=["h"], position=[0.1]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages[-1].name == ["head"]


def test_disabled_module_feedback_is_withheld_until_reenabled():
    node, module, messages = bridge()
    node._reenable_hold_s = 0.5
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._on_module_status(node, module, motor_status("false"))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages == []
    # The driver keeps reporting after the disable: those samples are fresh but must stay withheld.
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.2):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.9]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages == []
    # A re-enable holds feedback back for reenable_hold_s, so the controller detaches and rebases first.
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=2.0):
        JointBridgeNode._on_module_status(node, module, motor_status("true", "true"))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.9]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages == []
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=2.5):
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.9]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages[-1].name == ["robot"]
    assert list(messages[-1].position) == [0.9]


def test_one_disabled_joint_withholds_the_whole_module():
    # A module drives its joints as one group: one motor out of control means the group cannot be trusted.
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_status(node, module, motor_status("true", "true"))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._publish_merged_feedback(node)
    assert messages[-1].name == ["robot"]
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=2.0):
        JointBridgeNode._on_module_status(node, module, motor_status("true", "false"))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._publish_merged_feedback(node)
    assert not module.status_enabled
    assert len(messages) == 1


def test_unconfirmed_enable_state_keeps_feedback_trusted():
    # "unknown" is a status glitch, not proof of a disabled drive: dropping it would flap the group.
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_status(node, module, motor_status("unknown", "true"))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._publish_merged_feedback(node)
    assert module.status_enabled and messages[-1].name == ["robot"]


def test_status_without_enabled_field_leaves_feedback_trusted():
    node, module, messages = bridge()
    with patch("lookie_driver.joint_bridge_node.time.monotonic", return_value=1.0):
        JointBridgeNode._on_module_status(node, module, SimpleNamespace(status=[
            SimpleNamespace(values=[SimpleNamespace(key="stall_tripped", value="true")])]))
        JointBridgeNode._on_module_feedback(node, module, JointState(name=["local"], position=[0.4]))
        JointBridgeNode._publish_merged_feedback(node)
    assert module.status_enabled and messages[-1].name == ["robot"]
