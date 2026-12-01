"""Safety supervisor implementing topic_contract.yaml failure_policy & SafetyStatus latching."""
from dataclasses import dataclass, field


# Stable safety fault codes
FAULT_NONE = 0
FAULT_HW_ESTOP = 1001
FAULT_MCU_COMM_TIMEOUT = 1002
FAULT_SAMPLE_SKEW = 1003
FAULT_MCU_REPORTED = 1004


@dataclass(frozen=True)
class SafetyFaultInfo:
    fault_code: int
    severity: int  # SafetyFault.SEVERITY_*
    source: str
    description: str


@dataclass(frozen=True)
class SafetySnapshot:
    safety_state: int
    emergency_stop: bool
    emergency_stop_latched: bool
    motion_permitted: bool
    reset_required: bool
    fault_code: int
    active_faults: list[SafetyFaultInfo] = field(default_factory=list)


class SafetySupervisor:
    """Tracks hardware e-stop latching, MCU communication timeout, and sample skew."""

    # Numeric mirrors of agv_interfaces/msg/SafetyStatus & SafetyFault constants
    STATE_NORMAL = 1
    STATE_WARNING = 2
    STATE_EMERGENCY_STOP_LATCHED = 3
    STATE_FAULT = 4

    SEVERITY_WARNING = 2
    SEVERITY_CRITICAL = 3

    def __init__(
        self,
        mcu_timeout_s: float = 0.25,
        max_sample_skew_s: float = 0.05,
    ):
        self.mcu_timeout_s = float(mcu_timeout_s)
        self.max_sample_skew_s = float(max_sample_skew_s)
        self.hw_estop_active = False
        self.estop_latched = False
        self.mcu_fault_code = 0
        self.last_telemetry_rx_s: float | None = None
        self.last_sample_skew_s = 0.0

    def trigger_estop(self):
        self.hw_estop_active = True
        self.estop_latched = True

    def clear_estop_input(self):
        """Clear physical e-stop input; latch remains until authorized reset."""
        self.hw_estop_active = False

    def observe_telemetry(
        self,
        rx_time_s: float,
        hw_estop_active: bool,
        mcu_fault_code: int,
        sample_skew_s: float,
    ):
        self.last_telemetry_rx_s = float(rx_time_s)
        self.hw_estop_active = bool(hw_estop_active)
        if self.hw_estop_active:
            self.estop_latched = True
        self.mcu_fault_code = int(mcu_fault_code)
        self.last_sample_skew_s = abs(float(sample_skew_s))

    def evaluate(self, now_s: float) -> SafetySnapshot:
        faults: list[SafetyFaultInfo] = []
        comm_timeout = (
            self.last_telemetry_rx_s is None
            or (now_s - self.last_telemetry_rx_s) > self.mcu_timeout_s
        )
        skew_excess = (not comm_timeout) and (self.last_sample_skew_s > self.max_sample_skew_s)

        if self.hw_estop_active or self.estop_latched:
            faults.append(
                SafetyFaultInfo(
                    fault_code=FAULT_HW_ESTOP,
                    severity=self.SEVERITY_CRITICAL,
                    source='stm32_safety',
                    description='hardware_emergency_stop_latched',
                )
            )
        if comm_timeout:
            faults.append(
                SafetyFaultInfo(
                    fault_code=FAULT_MCU_COMM_TIMEOUT,
                    severity=self.SEVERITY_CRITICAL,
                    source='stm32_driver',
                    description='chassis_feedback_stale',
                )
            )
        if self.mcu_fault_code != 0:
            faults.append(
                SafetyFaultInfo(
                    fault_code=FAULT_MCU_REPORTED,
                    severity=self.SEVERITY_CRITICAL,
                    source='stm32_mcu',
                    description=f'mcu_fault_code_{self.mcu_fault_code}',
                )
            )
        if skew_excess:
            faults.append(
                SafetyFaultInfo(
                    fault_code=FAULT_SAMPLE_SKEW,
                    severity=self.SEVERITY_WARNING,
                    source='stm32_driver',
                    description='chassis_feedback_excess_sample_skew',
                )
            )

        if self.hw_estop_active or self.estop_latched:
            return SafetySnapshot(
                safety_state=self.STATE_EMERGENCY_STOP_LATCHED,
                emergency_stop=self.hw_estop_active,
                emergency_stop_latched=True,
                motion_permitted=False,
                reset_required=True,
                fault_code=FAULT_HW_ESTOP,
                active_faults=faults,
            )

        if comm_timeout or self.mcu_fault_code != 0:
            top_code = FAULT_MCU_COMM_TIMEOUT if comm_timeout else FAULT_MCU_REPORTED
            return SafetySnapshot(
                safety_state=self.STATE_FAULT,
                emergency_stop=False,
                emergency_stop_latched=False,
                motion_permitted=False,
                reset_required=False,
                fault_code=top_code,
                active_faults=faults,
            )

        if skew_excess:
            return SafetySnapshot(
                safety_state=self.STATE_WARNING,
                emergency_stop=False,
                emergency_stop_latched=False,
                motion_permitted=False,
                reset_required=False,
                fault_code=FAULT_SAMPLE_SKEW,
                active_faults=faults,
            )

        return SafetySnapshot(
            safety_state=self.STATE_NORMAL,
            emergency_stop=False,
            emergency_stop_latched=False,
            motion_permitted=True,
            reset_required=False,
            fault_code=FAULT_NONE,
            active_faults=[],
        )

    def request_reset(self, now_s: float) -> tuple[bool, str]:
        """Clear latched e-stop only when physical stop, comm loss, and MCU faults are all clear."""
        if self.hw_estop_active:
            return False, 'hardware_estop_still_active'
        comm_timeout = (
            self.last_telemetry_rx_s is None
            or (now_s - self.last_telemetry_rx_s) > self.mcu_timeout_s
        )
        if comm_timeout:
            return False, 'mcu_communication_timeout'
        if self.mcu_fault_code != 0:
            return False, f'mcu_fault_active_{self.mcu_fault_code}'
        self.estop_latched = False
        return True, 'safety_reset_complete'
