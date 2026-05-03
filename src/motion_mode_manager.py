"""
运动模式管理器 (MotionModeManager)

该模块实现了运动模式管理功能，包括：
- 管理播种、中耕等作业模式
- 根据模式设置速度范围和扭矩参数
- 模式切换时平滑过渡

作者: 农业机器人控制系统
版本: 1.0
"""

from enum import Enum
from dataclasses import dataclass
from typing import Optional, Tuple
import math


class OperationMode(Enum):
    """
    操作模式枚举
    
    定义系统支持的所有操作模式。
    """
    SEEDED_MODE = "seeded"          # 播种模式
    CULTIVATION_MODE = "cultivation"  # 中耕模式
    IDLE_MODE = "idle"              # 空闲模式


@dataclass
class SpeedRange:
    """
    速度范围数据结构
    
    属性:
        min_speed: 最小速度 (km/h)
        max_speed: 最大速度 (km/h)
        target_speed: 目标速度 (km/h)
    """
    min_speed: float
    max_speed: float
    target_speed: float
    
    def __post_init__(self):
        """验证速度范围的有效性"""
        if self.min_speed < 0 or self.max_speed < 0:
            raise ValueError("速度不能为负数")
        if self.min_speed > self.max_speed:
            raise ValueError("最小速度不能大于最大速度")
        if not (self.min_speed <= self.target_speed <= self.max_speed):
            raise ValueError("目标速度必须在最小和最大速度之间")
    
    def is_valid_speed(self, speed: float) -> bool:
        """
        检查速度是否在有效范围内
        
        参数:
            speed: 要检查的速度 (km/h)
            
        返回:
            True 如果速度在范围内，否则 False
        """
        return self.min_speed <= speed <= self.max_speed


@dataclass
class TorqueProfile:
    """
    扭矩配置数据结构
    
    属性:
        max_torque: 最大扭矩 (Nm)
        steering_response: 转向响应系数 [0, 2]
        path_tolerance: 路径容差 (m)
    """
    max_torque: float
    steering_response: float
    path_tolerance: float
    
    def __post_init__(self):
        """验证扭矩配置的有效性"""
        if self.max_torque <= 0:
            raise ValueError("最大扭矩必须为正数")
        if self.max_torque > 150:
            raise ValueError("最大扭矩不能超过150 Nm")
        if not (0 <= self.steering_response <= 2):
            raise ValueError("转向响应系数必须在 [0, 2] 范围内")
        if self.path_tolerance <= 0:
            raise ValueError("路径容差必须为正数")
    
    def is_valid_torque(self, torque: float) -> bool:
        """
        检查扭矩是否在有效范围内
        
        参数:
            torque: 要检查的扭矩 (Nm)
            
        返回:
            True 如果扭矩在范围内，否则 False
        """
        return 0 <= torque <= self.max_torque


class MotionModeManager:
    """
    运动模式管理器
    
    该类管理农业机器人的运动模式，包括播种模式和中耕模式。
    根据不同的模式设置相应的速度范围和扭矩参数，并支持模式之间的平滑过渡。
    
    属性:
        current_mode: 当前运动模式
        previous_mode: 前一个运动模式
        transition_in_progress: 是否正在进行模式切换
        transition_progress: 模式切换进度 [0, 1]
    """
    
    # 播种模式配置
    SEEDED_MODE_CONFIG = {
        "speed_range": SpeedRange(min_speed=5.0, max_speed=8.0, target_speed=6.5),
        "torque_profile": TorqueProfile(max_torque=80.0, steering_response=0.8, path_tolerance=0.05)
    }
    
    # 中耕模式配置
    CULTIVATION_MODE_CONFIG = {
        "speed_range": SpeedRange(min_speed=2.0, max_speed=5.0, target_speed=3.5),
        "torque_profile": TorqueProfile(max_torque=120.0, steering_response=1.2, path_tolerance=0.03)
    }
    
    # 空闲模式配置
    IDLE_MODE_CONFIG = {
        "speed_range": SpeedRange(min_speed=0.0, max_speed=0.0, target_speed=0.0),
        "torque_profile": TorqueProfile(max_torque=0.0, steering_response=0.0, path_tolerance=0.0)
    }
    
    # 模式切换的最大加速度 (m/s²)
    MAX_ACCELERATION = 0.5
    
    # 模式切换的时间常数 (ms)
    TRANSITION_TIME_CONSTANT = 1000
    
    def __init__(self):
        """初始化运动模式管理器"""
        self.current_mode: OperationMode = OperationMode.IDLE_MODE
        self.previous_mode: Optional[OperationMode] = None
        self.transition_in_progress: bool = False
        self.transition_progress: float = 0.0
        self.transition_start_time: Optional[float] = None
        self.current_speed: float = 0.0
        self.target_speed: float = 0.0
    
    def setMode(self, mode: OperationMode) -> bool:
        """
        设置运动模式
        
        该方法设置系统的运动模式。如果模式与当前模式不同，
        则启动模式切换过程。
        
        参数:
            mode: 要设置的运动模式 (OperationMode)
            
        返回:
            True 如果模式设置成功，False 如果模式无效
            
        验证:
            - mode 必须是有效的 OperationMode
            - 如果已在切换中，返回 False
        """
        # 验证模式有效性
        if not isinstance(mode, OperationMode):
            raise TypeError("mode 必须是 OperationMode 类型")
        
        # 如果模式相同，直接返回
        if self.current_mode == mode:
            return True
        
        # 如果已在切换中，不允许新的切换
        if self.transition_in_progress:
            return False
        
        # 保存前一个模式
        self.previous_mode = self.current_mode
        
        # 设置新模式
        self.current_mode = mode
        
        # 获取新模式的目标速度
        config = self._get_mode_config(mode)
        self.target_speed = config["speed_range"].target_speed
        
        return True
    
    def getSpeedRange(self) -> SpeedRange:
        """
        获取当前模式的速度范围
        
        该方法返回当前运动模式的速度范围配置。
        
        返回:
            SpeedRange 对象，包含最小速度、最大速度和目标速度
            
        验证:
            - 返回的 SpeedRange 必须有效
        """
        config = self._get_mode_config(self.current_mode)
        return config["speed_range"]
    
    def getTorqueProfile(self) -> TorqueProfile:
        """
        获取当前模式的扭矩配置
        
        该方法返回当前运动模式的扭矩配置，包括最大扭矩、
        转向响应系数和路径容差。
        
        返回:
            TorqueProfile 对象，包含扭矩参数
            
        验证:
            - 返回的 TorqueProfile 必须有效
        """
        config = self._get_mode_config(self.current_mode)
        return config["torque_profile"]
    
    def transitionMode(self, from_mode: OperationMode, to_mode: OperationMode, 
                      current_time_ms: float) -> Tuple[bool, float]:
        """
        执行模式切换，支持平滑过渡
        
        该方法实现模式切换的平滑过渡。在切换过程中，速度会根据
        最大加速度限制逐步从当前速度变化到目标速度。
        
        参数:
            from_mode: 源模式 (OperationMode)
            to_mode: 目标模式 (OperationMode)
            current_time_ms: 当前时间 (毫秒)
            
        返回:
            (success, transition_progress) 元组
            - success: 切换是否成功
            - transition_progress: 切换进度 [0, 1]，1 表示切换完成
            
        验证:
            - from_mode 和 to_mode 必须是有效的 OperationMode
            - 切换过程中的加速度不超过 MAX_ACCELERATION
            - 切换完成后，current_mode 应该等于 to_mode
        """
        # 验证模式有效性
        if not isinstance(from_mode, OperationMode) or not isinstance(to_mode, OperationMode):
            raise TypeError("from_mode 和 to_mode 必须是 OperationMode 类型")
        
        # 如果源模式和目标模式相同，直接返回
        if from_mode == to_mode:
            self.transition_in_progress = False
            self.transition_progress = 1.0
            return (True, 1.0)
        
        # 如果还未开始切换，初始化切换过程
        if not self.transition_in_progress:
            self.transition_in_progress = True
            self.transition_start_time = current_time_ms
            self.transition_progress = 0.0
            self.current_mode = from_mode
            self.previous_mode = from_mode
        
        # 计算切换经过的时间
        elapsed_time = current_time_ms - self.transition_start_time
        
        # 获取源模式和目标模式的配置
        from_config = self._get_mode_config(from_mode)
        to_config = self._get_mode_config(to_mode)
        
        from_speed = from_config["speed_range"].target_speed
        to_speed = to_config["speed_range"].target_speed
        
        # 计算速度差
        speed_diff = to_speed - from_speed
        
        # 计算最大允许的速度变化
        # 加速度 = 速度变化 / 时间
        # 时间 = 速度变化 / 加速度
        max_time_ms = abs(speed_diff) / self.MAX_ACCELERATION * 1000 if speed_diff != 0 else 0
        
        # 如果切换时间超过计算的最大时间，则切换完成
        if elapsed_time >= max_time_ms and max_time_ms > 0:
            self.transition_in_progress = False
            self.transition_progress = 1.0
            self.current_mode = to_mode
            self.current_speed = to_speed
            return (True, 1.0)
        
        # 计算切换进度
        if max_time_ms > 0:
            self.transition_progress = min(1.0, elapsed_time / max_time_ms)
        else:
            self.transition_progress = 1.0
        
        # 计算当前速度（线性插值）
        self.current_speed = from_speed + speed_diff * self.transition_progress
        
        # 如果切换完成，更新当前模式
        if self.transition_progress >= 1.0:
            self.transition_in_progress = False
            self.current_mode = to_mode
            self.current_speed = to_speed
            return (True, 1.0)
        
        return (True, self.transition_progress)
    
    def getCurrentMode(self) -> OperationMode:
        """
        获取当前运动模式
        
        返回:
            当前的 OperationMode
        """
        return self.current_mode
    
    def isTransitionInProgress(self) -> bool:
        """
        检查是否正在进行模式切换
        
        返回:
            True 如果正在切换，False 否则
        """
        return self.transition_in_progress
    
    def getTransitionProgress(self) -> float:
        """
        获取模式切换的进度
        
        返回:
            切换进度 [0, 1]，其中 1 表示切换完成
        """
        return self.transition_progress
    
    def getCurrentSpeed(self) -> float:
        """
        获取当前速度
        
        在模式切换过程中，返回根据加速度限制计算的当前速度。
        
        返回:
            当前速度 (km/h)
        """
        return self.current_speed
    
    def _get_mode_config(self, mode: OperationMode) -> dict:
        """
        获取指定模式的配置
        
        参数:
            mode: 运动模式
            
        返回:
            包含 speed_range 和 torque_profile 的配置字典
            
        异常:
            ValueError: 如果模式未知
        """
        if mode == OperationMode.SEEDED_MODE:
            return self.SEEDED_MODE_CONFIG
        elif mode == OperationMode.CULTIVATION_MODE:
            return self.CULTIVATION_MODE_CONFIG
        elif mode == OperationMode.IDLE_MODE:
            return self.IDLE_MODE_CONFIG
        else:
            raise ValueError(f"未知的运动模式: {mode}")
    
    def validateMode(self, mode: OperationMode) -> bool:
        """
        验证运动模式是否有效
        
        参数:
            mode: 要验证的运动模式
            
        返回:
            True 如果模式有效，False 否则
        """
        try:
            self._get_mode_config(mode)
            return True
        except ValueError:
            return False
