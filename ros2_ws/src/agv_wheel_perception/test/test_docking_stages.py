import math

from agv_wheel_perception.docking_stages import (
    DockingStage,
    DockingStageConfig,
    DockingStagePlanner,
)


def test_two_stage_docking_prealign_insert_and_corridor_abort():
    cfg = DockingStageConfig(standoff_m=1.15)
    planner = DockingStagePlanner(cfg)
    axle = (2.75, 1.90, math.pi)  # Red sedan front axle facing -x

    # 1. Off-center and crooked robot stays in PRE_ALIGN at standoff (3.90, 1.90, pi)
    cmd = planner.update((4.15, 2.15, math.pi - 0.15), axle)
    assert cmd.stage == DockingStage.PRE_ALIGN
    assert abs(cmd.target_x - 3.90) < 1e-6
    assert abs(cmd.target_y - 1.90) < 1e-6

    # 2. Once aligned tightly on centerline at standoff -> advances to FINAL_INSERT (2.75, 1.90)
    cmd = planner.update((3.92, 1.91, math.pi - 0.02), axle)
    assert cmd.stage == DockingStage.FINAL_INSERT
    assert abs(cmd.target_x - 2.75) < 1e-6
    assert abs(cmd.target_y - 1.90) < 1e-6
    assert cmd.corridor_safe is True

    # 3. Excessive lateral/yaw drift mid-insertion safely aborts back to PRE_ALIGN
    cmd = planner.update((3.40, 2.05, math.pi - 0.25), axle)
    assert cmd.stage == DockingStage.PRE_ALIGN
    assert cmd.corridor_safe is False
    assert abs(cmd.target_x - 3.90) < 1e-6

    # 4. Re-align and drive straight to axle -> latches DOCKED
    cmd = planner.update((3.90, 1.90, math.pi), axle)
    assert cmd.stage == DockingStage.FINAL_INSERT
    cmd = planner.update((2.76, 1.905, math.pi + 0.01), axle)
    assert cmd.stage == DockingStage.DOCKED
