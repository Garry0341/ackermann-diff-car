"""系统2：双轮速度闭环、匀加速曲线与松电门怠速保轨控制系统。"""

from .config import System2Config, IdleCoastMode, DriveMode
from .tachometer import (
    WheelTachometer,
    TachometerSample,
    Hall3PhaseDecoder,
    Hall2WireQuadDecoder,
    ScPulseDecoder,
)
from .motion_profile import BodyMotionProfiler, ProfiledWheelTarget
from .controller import (
    WheelSpeedCommand,
    DualWheelSpeedController,
    ControllerOutput,
    FaultState,
    SafetyOverrideLevel,
    SafetyOverride,
)
from .pwm_adapter import (
    RcPwmMapper,
    HBridgePwmOutput,
    to_hbridge_pwm,
    ZsX11fPins,
    ZsX11fBldcDriverAdapter,
)
from .driver_hal import (
    MotorDriverProfile,
    DriverPinCommand,
    UniversalMotorDriverHAL,
    ScCalibrationResult,
    ScMysteryPortCalibrator,
    SpeedometerReading,
    SpeedometerDisplay,
)

__all__ = [
    "System2Config",
    "IdleCoastMode",
    "DriveMode",
    "WheelTachometer",
    "TachometerSample",
    "Hall3PhaseDecoder",
    "Hall2WireQuadDecoder",
    "ScPulseDecoder",
    "BodyMotionProfiler",
    "ProfiledWheelTarget",
    "WheelSpeedCommand",
    "DualWheelSpeedController",
    "ControllerOutput",
    "FaultState",
    "SafetyOverrideLevel",
    "SafetyOverride",
    "RcPwmMapper",
    "HBridgePwmOutput",
    "to_hbridge_pwm",
    "ZsX11fPins",
    "ZsX11fBldcDriverAdapter",
    "MotorDriverProfile",
    "DriverPinCommand",
    "UniversalMotorDriverHAL",
    "ScCalibrationResult",
    "ScMysteryPortCalibrator",
    "SpeedometerReading",
    "SpeedometerDisplay",
]
