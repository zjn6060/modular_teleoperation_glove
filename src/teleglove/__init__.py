"""TeleGlove configuration, calibration, and XL330 driver construction.

Importing this package does not connect to hardware or enable motor torque.
"""

from .config import (
    CONFIG_PATH,
    DEFAULT_SERVOS,
    GloveConfig,
    ServoConfig,
    load_config,
    motor_configs,
    open_driver,
    save_config,
)

__all__ = [
    "CONFIG_PATH",
    "DEFAULT_SERVOS",
    "ControlPhase",
    "FeedbackLaw",
    "FeedbackOptions",
    "FeedbackOutput",
    "ForceFeedbackController",
    "Glove",
    "GloveConfig",
    "PositionControlOptions",
    "PositionController",
    "PositionStatus",
    "ServoConfig",
    "VirtualWall",
    "ZeroCalibration",
    "load_config",
    "motor_configs",
    "open_driver",
    "save_config",
]

from .controllers import ControlPhase, PositionController, PositionControlOptions, PositionStatus
from .feedback import FeedbackLaw, VirtualWall
from .force_feedback import FeedbackOptions, FeedbackOutput, ForceFeedbackController
from .glove import Glove
from .glove_zero_calibration import ZeroCalibration
