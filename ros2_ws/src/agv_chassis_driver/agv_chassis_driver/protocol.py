"""Binary serial frame codec with CRC-16/MODBUS for Jetson <-> STM32 chassis link.

Frame layout (little-endian):
  [0..1]  Header: 0xAA 0x55
  [2]     Frame type: 0x01 = WheelCommand (Jetson -> STM32), 0x81 = Telemetry (STM32 -> Jetson)
  [3]     Payload length N (bytes)
  [4..4+N-1] Payload
  [4+N..5+N] CRC-16/MODBUS over bytes [2 .. 4+N-1]
"""
from dataclasses import dataclass
import struct

FRAME_HEADER = b'\xAA\x55'
MSG_WHEEL_CMD = 0x01
MSG_TELEMETRY = 0x81

# WheelCommand payload: seq(I), left_vel(f), right_vel(f), steer_ang(f), max_steer_vel(f), flags(B)
_CMD_FMT = '<IffffB'
_CMD_SIZE = struct.calcsize(_CMD_FMT)

# Telemetry payload: seq(I), l_vel(f), r_vel(f), l_pos(f), r_pos(f),
#                    steer_ang(f), steer_vel(f), status_bits(B), fault_code(I),
#                    lift_state(B), lift_height_m(f)
_TEL_FMT = '<IffffffBIBf'
_TEL_SIZE = struct.calcsize(_TEL_FMT)


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


@dataclass(frozen=True)
class CommandFrame:
    sequence: int
    left_wheel_velocity: float
    right_wheel_velocity: float
    steering_angle: float
    max_steering_velocity: float
    enable_drive: bool = True


@dataclass(frozen=True)
class RawTelemetry:
    sequence: int
    left_wheel_velocity: float
    right_wheel_velocity: float
    left_wheel_position: float
    right_wheel_position: float
    steering_angle: float
    steering_velocity: float
    drive_enabled: bool
    steering_enabled: bool
    hw_estop_active: bool
    fault_code: int
    lifting_state: int
    lifting_height_m: float


def pack_wheel_command(cmd: CommandFrame) -> bytes:
    flags = 0x01 if cmd.enable_drive else 0x00
    payload = struct.pack(
        _CMD_FMT,
        int(cmd.sequence) & 0xFFFFFFFF,
        float(cmd.left_wheel_velocity),
        float(cmd.right_wheel_velocity),
        float(cmd.steering_angle),
        float(cmd.max_steering_velocity),
        flags,
    )
    body = bytes([MSG_WHEEL_CMD, len(payload)]) + payload
    crc = crc16_modbus(body)
    return FRAME_HEADER + body + struct.pack('<H', crc)


def unpack_wheel_command(frame: bytes) -> CommandFrame:
    if len(frame) != 4 + _CMD_SIZE + 2 or frame[:2] != FRAME_HEADER:
        raise ValueError('invalid wheel command frame header or length')
    if frame[2] != MSG_WHEEL_CMD or frame[3] != _CMD_SIZE:
        raise ValueError('unexpected wheel command frame type or payload size')
    body = frame[2:-2]
    expected_crc = struct.unpack('<H', frame[-2:])[0]
    if crc16_modbus(body) != expected_crc:
        raise ValueError('wheel command CRC mismatch')
    seq, lv, rv, sa, msv, flags = struct.unpack(_CMD_FMT, frame[4:-2])
    return CommandFrame(
        sequence=seq,
        left_wheel_velocity=lv,
        right_wheel_velocity=rv,
        steering_angle=sa,
        max_steering_velocity=msv,
        enable_drive=bool(flags & 0x01),
    )


def pack_telemetry(tel: RawTelemetry) -> bytes:
    status_bits = (
        (0x01 if tel.drive_enabled else 0)
        | (0x02 if tel.steering_enabled else 0)
        | (0x04 if tel.hw_estop_active else 0)
    )
    payload = struct.pack(
        _TEL_FMT,
        int(tel.sequence) & 0xFFFFFFFF,
        float(tel.left_wheel_velocity),
        float(tel.right_wheel_velocity),
        float(tel.left_wheel_position),
        float(tel.right_wheel_position),
        float(tel.steering_angle),
        float(tel.steering_velocity),
        status_bits,
        int(tel.fault_code) & 0xFFFFFFFF,
        int(tel.lifting_state) & 0xFF,
        float(tel.lifting_height_m),
    )
    body = bytes([MSG_TELEMETRY, len(payload)]) + payload
    crc = crc16_modbus(body)
    return FRAME_HEADER + body + struct.pack('<H', crc)


def unpack_telemetry(frame: bytes) -> RawTelemetry:
    if len(frame) != 4 + _TEL_SIZE + 2 or frame[:2] != FRAME_HEADER:
        raise ValueError('invalid telemetry frame header or length')
    if frame[2] != MSG_TELEMETRY or frame[3] != _TEL_SIZE:
        raise ValueError('unexpected telemetry frame type or payload size')
    body = frame[2:-2]
    expected_crc = struct.unpack('<H', frame[-2:])[0]
    if crc16_modbus(body) != expected_crc:
        raise ValueError('telemetry CRC mismatch')
    (
        seq,
        lv,
        rv,
        lp,
        rp,
        sa,
        sv,
        status_bits,
        fault_code,
        lift_state,
        lift_h,
    ) = struct.unpack(_TEL_FMT, frame[4:-2])
    return RawTelemetry(
        sequence=seq,
        left_wheel_velocity=lv,
        right_wheel_velocity=rv,
        left_wheel_position=lp,
        right_wheel_position=rp,
        steering_angle=sa,
        steering_velocity=sv,
        drive_enabled=bool(status_bits & 0x01),
        steering_enabled=bool(status_bits & 0x02),
        hw_estop_active=bool(status_bits & 0x04),
        fault_code=fault_code,
        lifting_state=lift_state,
        lifting_height_m=lift_h,
    )
