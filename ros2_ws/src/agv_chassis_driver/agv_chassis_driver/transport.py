"""Hardware transport abstraction and deterministic x86 mock STM32 chassis."""
from dataclasses import dataclass
import math
from typing import Optional

from .protocol import CommandFrame, RawTelemetry


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class TelemetrySnapshot:
    raw: RawTelemetry
    drive_stamp_s: float
    steering_stamp_s: float
    rx_time_s: float


class MockChassisTransport:
    """In-memory virtual STM32 chassis for x86/WSL testing without physical hardware."""

    def __init__(self, wheel_radius_m: float = 0.04, wheel_track_m: float = 0.27):
        self.wheel_radius_m = float(wheel_radius_m)
        self.wheel_track_m = float(wheel_track_m)
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.steering_angle = 0.0
        self.steering_vel = 0.0
        self.target_left_vel = 0.0
        self.target_right_vel = 0.0
        self.target_steering_angle = 0.0
        self.max_steering_vel = 0.5
        self.drive_enabled = False
        self.steering_enabled = False
        self.hw_estop_active = False
        self.comm_lost = False
        self.fault_code = 0
        self.sample_skew_s = 0.0
        self.lifting_state = 1  # LiftingStatus.STATE_IDLE
        self.lifting_height_m = 0.0
        self._seq = 0
        self._last_step_s: Optional[float] = None

    def set_hw_estop(self, active: bool):
        self.hw_estop_active = bool(active)
        if self.hw_estop_active:
            self.left_vel = 0.0
            self.right_vel = 0.0
            self.steering_vel = 0.0
            self.drive_enabled = False
            self.steering_enabled = False

    def set_comm_lost(self, lost: bool):
        self.comm_lost = bool(lost)

    def set_sample_skew_s(self, skew_s: float):
        self.sample_skew_s = float(skew_s)

    def set_fault_code(self, code: int):
        self.fault_code = int(code)

    def send_command(self, cmd: CommandFrame) -> bool:
        if self.comm_lost:
            return False
        if self.hw_estop_active or not cmd.enable_drive:
            self.target_left_vel = 0.0
            self.target_right_vel = 0.0
            self.drive_enabled = False
            self.steering_enabled = False
            return True
        self.target_left_vel = float(cmd.left_wheel_velocity)
        self.target_right_vel = float(cmd.right_wheel_velocity)
        self.target_steering_angle = float(cmd.steering_angle)
        self.max_steering_vel = max(0.0, float(cmd.max_steering_velocity))
        self.drive_enabled = True
        self.steering_enabled = True
        return True

    def step_and_read(self, now_s: float) -> Optional[TelemetrySnapshot]:
        if self._last_step_s is None:
            dt = 0.0
        else:
            dt = max(0.0, min(0.2, now_s - self._last_step_s))
        self._last_step_s = now_s

        if self.hw_estop_active or not self.drive_enabled:
            self.left_vel = 0.0
            self.right_vel = 0.0
            self.steering_vel = 0.0
        else:
            self.left_vel = self.target_left_vel
            self.right_vel = self.target_right_vel
            self.left_pos += self.left_vel * dt
            self.right_pos += self.right_vel * dt
            err = _wrap_angle(self.target_steering_angle - self.steering_angle)
            max_step = self.max_steering_vel * dt
            if dt > 0.0 and abs(err) > 1e-9:
                step = err if abs(err) <= max_step else math.copysign(max_step, err)
                self.steering_angle = _wrap_angle(self.steering_angle + step)
                self.steering_vel = step / dt
            else:
                self.steering_vel = 0.0

        if self.comm_lost:
            return None

        self._seq += 1
        raw = RawTelemetry(
            sequence=self._seq,
            left_wheel_velocity=self.left_vel,
            right_wheel_velocity=self.right_vel,
            left_wheel_position=self.left_pos,
            right_wheel_position=self.right_pos,
            steering_angle=self.steering_angle,
            steering_velocity=self.steering_vel,
            drive_enabled=self.drive_enabled,
            steering_enabled=self.steering_enabled,
            hw_estop_active=self.hw_estop_active,
            fault_code=self.fault_code,
            lifting_state=self.lifting_state,
            lifting_height_m=self.lifting_height_m,
        )
        return TelemetrySnapshot(
            raw=raw,
            drive_stamp_s=now_s,
            steering_stamp_s=max(0.0, now_s - abs(self.sample_skew_s)),
            rx_time_s=now_s,
        )
