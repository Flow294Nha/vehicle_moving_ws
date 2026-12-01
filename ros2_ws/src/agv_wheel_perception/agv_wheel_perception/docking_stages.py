"""Two-stage corridor-safe underbody docking stage planner.

Because the inner gap between passenger-car front tires (~1.38 m) leaves only ~4.6 cm
per side for the 1.288 m-wide moving-car AGV, single-shot unconstrained NMPC can swing
laterally during approach and clip a tire. This planner enforces a two-stage strategy:

  1. PRE_ALIGN: Hold target outside the tires at `standoff_m` along `-axle_heading`
     until longitudinal, lateral, and heading errors are all within tight entry tolerances.
  2. FINAL_INSERT: Advance target straight to the axle midpoint once aligned on the
     corridor centerline; automatically abort back to PRE_ALIGN if lateral/heading drift
     exceeds safe corridor margins during insertion.
  3. DOCKED: Latched once final axle position and heading tolerances are satisfied.
"""
from dataclasses import dataclass
from enum import Enum
import math

from .detector_core import wrap_angle


class DockingStage(str, Enum):
    PRE_ALIGN = 'PRE_ALIGN'
    FINAL_INSERT = 'FINAL_INSERT'
    DOCKED = 'DOCKED'


@dataclass(frozen=True)
class DockingStageConfig:
    standoff_m: float = 1.15
    pre_align_lon_tol_m: float = 0.12
    pre_align_lat_tol_m: float = 0.04
    pre_align_yaw_tol_rad: float = math.radians(3.0)
    corridor_abort_lat_m: float = 0.08
    corridor_abort_yaw_rad: float = math.radians(8.0)
    final_pos_tol_m: float = 0.03
    final_yaw_tol_rad: float = math.radians(2.5)


@dataclass(frozen=True)
class DockingCommand:
    stage: DockingStage
    target_x: float
    target_y: float
    target_yaw: float
    longitudinal_err_m: float
    lateral_err_m: float
    yaw_err_rad: float
    corridor_safe: bool


class DockingStagePlanner:
    def __init__(self, cfg: DockingStageConfig | None = None):
        self.cfg = cfg or DockingStageConfig()
        self.stage = DockingStage.PRE_ALIGN

    def reset(self):
        self.stage = DockingStage.PRE_ALIGN

    def update(
        self,
        robot_pose: tuple[float, float, float],
        axle_pose: tuple[float, float, float],
    ) -> DockingCommand:
        rx, ry, ryaw = robot_pose
        ax, ay, ayaw = axle_pose

        # Express robot pose in axle frame (+x = into car along ayaw, +y = left of corridor)
        dx = rx - ax
        dy = ry - ay
        c, s = math.cos(ayaw), math.sin(ayaw)
        lon = c * dx + s * dy       # negative while robot is in front of axle
        lat = -s * dx + c * dy      # lateral offset from corridor centerline
        yaw_err = wrap_angle(ryaw - ayaw)

        pre_x = ax - self.cfg.standoff_m * c
        pre_y = ay - self.cfg.standoff_m * s
        pre_lon_err = abs(lon + self.cfg.standoff_m)
        corridor_safe = (
            abs(lat) <= self.cfg.corridor_abort_lat_m
            and abs(yaw_err) <= self.cfg.corridor_abort_yaw_rad
        )

        if self.stage == DockingStage.PRE_ALIGN:
            if (
                pre_lon_err <= self.cfg.pre_align_lon_tol_m
                and abs(lat) <= self.cfg.pre_align_lat_tol_m
                and abs(yaw_err) <= self.cfg.pre_align_yaw_tol_rad
            ):
                self.stage = DockingStage.FINAL_INSERT
        elif self.stage == DockingStage.FINAL_INSERT:
            if (
                math.hypot(dx, dy) <= self.cfg.final_pos_tol_m
                and abs(yaw_err) <= self.cfg.final_yaw_tol_rad
            ):
                self.stage = DockingStage.DOCKED
            elif not corridor_safe:
                self.stage = DockingStage.PRE_ALIGN

        if self.stage == DockingStage.PRE_ALIGN:
            tx, ty, tyaw = pre_x, pre_y, ayaw
        else:
            tx, ty, tyaw = ax, ay, ayaw

        return DockingCommand(
            stage=self.stage,
            target_x=tx,
            target_y=ty,
            target_yaw=tyaw,
            longitudinal_err_m=lon,
            lateral_err_m=lat,
            yaw_err_rad=yaw_err,
            corridor_safe=corridor_safe,
        )
