from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_task_publishes_current_target_contract():
    source = (PACKAGE_ROOT / "agv_perimeter_nmpc" / "task_node.py").read_text(
        encoding="utf-8"
    )
    assert "from agv_interfaces.msg import DataQuality, TargetPose" in source
    assert '"/control/target_pose"' in source
    assert "message.valid_until" in source
    assert "message.quality.status" in source


def test_alignment_simulator_has_no_removed_target_type():
    source = (
        PACKAGE_ROOT / "agv_perimeter_nmpc" / "alignment_target_sim.py"
    ).read_text(encoding="utf-8")
    assert "from agv_interfaces.msg import DataQuality, TargetPose" in source
    assert "from agv_interfaces.msg import AlignmentTarget" not in source
