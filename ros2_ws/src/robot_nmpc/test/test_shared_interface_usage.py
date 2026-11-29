from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_nmpc_uses_current_shared_contract():
    source = (PACKAGE_ROOT / "robot_nmpc" / "nmpc_sim_node.py").read_text(
        encoding="utf-8"
    )
    assert "TargetPose as TargetPoseMessage" in source
    assert "MotionCommand" in source
    assert "ChassisFeedback" in source
    assert "ControllerStatus" in source
    assert "MotionControlState" not in source
    assert "from robot_msgs.msg import ActuatorCmd" not in source
    assert "/cmd_wheel" not in source
    assert "legacy_command_pub" not in source
    assert "from agv_interfaces.action" not in source
