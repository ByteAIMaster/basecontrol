"""
四驱四转农业机器人底盘运动控制模块

核心功能：
- 四轮独立控制
- 运动模式适配
- 地形自适应调节
- 路径偏差修正
"""

__version__ = "1.0.0"
__author__ = "Kiro AI"

from .data_models import (
    MotionCommand,
    WheelState,
    Pose,
    TerrainData,
    OperationMode,
    TerrainType,
)
from .motion_mode_manager import MotionModeManager
from .wheel_controller import WheelController
from .path_tracking_controller import PathTrackingController
from .terrain_adaptation_module import TerrainAdaptationModule

__all__ = [
    "MotionCommand",
    "WheelState",
    "Pose",
    "TerrainData",
    "OperationMode",
    "TerrainType",
    "MotionModeManager",
    "WheelController",
    "PathTrackingController",
    "TerrainAdaptationModule",
]
