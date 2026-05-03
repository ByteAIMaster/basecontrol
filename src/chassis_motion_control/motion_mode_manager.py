"""
运动模式管理器

管理播种、中耕等作业模式，根据模式设置速度范围和扭矩参数
"""

from dataclasses import dataclass
from typing import Dict, Optional
from .data_models import (
    OperationMode,
    SpeedRange,
    TorqueProfile,
)


@dataclass
class ModeConfig:
    """模式配置"""
    target_speed: float  # 目标速度 (m/s)
    max_torque: float  # 最大扭矩 (Nm)
    steering_response: float  # 转向响应系数
    path_tolerance: float  # 路径容差 (m)


class MotionModeManager:
    """运动模式管理器
    
    职责：
    - 管理播种、中耕等作业模式
    - 根据模式设置速度范围和扭矩参数
    - 模式切换时平滑过渡
    """
    
    # 播种模式配置
    SEEDED_MODE_CONFIG = ModeConfig(
        target_speed=1.81,  # 6.5 km/h = 1.81 m/s
        max_torque=80.0,
        steering_response=0.8,
        path_tolerance=0.05,
    )
    
    # 中耕模式配置
    CULTIVATION_MODE_CONFIG = ModeConfig(
        target_speed=0.97,  # 3.5 km/h = 0.97 m/s
        max_torque=120.0,
        steering_response=1.2,
        path_tolerance=0.03,
    )
    
    def __init__(self):
        """初始化运动模式管理器"""
        self._current_mode: Optional[OperationMode] = None
        self._mode_configs: Dict[OperationMode, ModeConfig] = {
            OperationMode.SEEDED: self.SEEDED_MODE_CONFIG,
            OperationMode.CULTIVATION: self.CULTIVATION_MODE_CONFIG,
        }
        self._transition_in_progress = False
        self._transition_progress = 0.0
    
    def set_mode(self, mode: OperationMode) -> bool:
        """设置运动模式
        
        参数：
            mode: 目标运动模式
            
        返回：
            bool: 设置是否成功
        """
        if mode not in self._mode_configs:
            return False
        
        if self._current_mode is None:
            self._current_mode = mode
            return True
        
        if self._current_mode == mode:
            return True
        
        # 开始模式切换
        self._transition_in_progress = True
        self._transition_progress = 0.0
        self._current_mode = mode
        return True
    
    def get_current_mode(self) -> Optional[OperationMode]:
        """获取当前运动模式
        
        返回：
            OperationMode: 当前运动模式，如果未设置则返回None
        """
        return self._current_mode
    
    def get_speed_range(self) -> Optional[SpeedRange]:
        """获取当前模式的速度范围
        
        返回：
            SpeedRange: 速度范围，如果未设置模式则返回None
        """
        if self._current_mode is None:
            return None
        
        config = self._mode_configs[self._current_mode]
        
        # 播种模式：5-8 km/h
        if self._current_mode == OperationMode.SEEDED:
            return SpeedRange(
                min_speed=1.39,  # 5 km/h
                max_speed=2.22,  # 8 km/h
            )
        
        # 中耕模式：2-5 km/h
        elif self._current_mode == OperationMode.CULTIVATION:
            return SpeedRange(
                min_speed=0.56,  # 2 km/h
                max_speed=1.39,  # 5 km/h
            )
        
        return None
    
    def get_torque_profile(self) -> Optional[TorqueProfile]:
        """获取当前模式的扭矩配置
        
        返回：
            TorqueProfile: 扭矩配置，如果未设置模式则返回None
        """
        if self._current_mode is None:
            return None
        
        config = self._mode_configs[self._current_mode]
        return TorqueProfile(
            max_torque=config.max_torque,
            base_torque=config.max_torque * 0.5,
        )
    
    def get_mode_config(self) -> Optional[ModeConfig]:
        """获取当前模式的完整配置
        
        返回：
            ModeConfig: 模式配置，如果未设置模式则返回None
        """
        if self._current_mode is None:
            return None
        
        return self._mode_configs[self._current_mode]
    
    def transition_mode(
        self,
        from_mode: OperationMode,
        to_mode: OperationMode,
        progress: float = 1.0,
    ) -> bool:
        """模式切换时平滑过渡
        
        参数：
            from_mode: 源模式
            to_mode: 目标模式
            progress: 过渡进度 [0, 1]
            
        返回：
            bool: 过渡是否成功
        """
        if from_mode not in self._mode_configs or to_mode not in self._mode_configs:
            return False
        
        if progress < 0 or progress > 1:
            return False
        
        # 记录过渡进度
        self._transition_progress = progress
        
        # 如果过渡完成，切换到目标模式
        if progress >= 1.0:
            self._current_mode = to_mode
            self._transition_in_progress = False
            self._transition_progress = 0.0
            return True
        
        # 如果过渡未完成，标记为进行中
        if progress > 0:
            self._transition_in_progress = True
        
        return True
    
    def is_transition_in_progress(self) -> bool:
        """检查是否正在进行模式切换
        
        返回：
            bool: 是否正在切换
        """
        return self._transition_in_progress
    
    def get_transition_progress(self) -> float:
        """获取模式切换进度
        
        返回：
            float: 过渡进度 [0, 1]
        """
        return self._transition_progress
    
    def update_transition(self, delta_time: float) -> None:
        """更新模式切换进度
        
        参数：
            delta_time: 时间增量 (s)
        """
        if not self._transition_in_progress:
            return
        
        # 假设过渡时间为1秒
        transition_time = 1.0
        self._transition_progress += delta_time / transition_time
        
        if self._transition_progress >= 1.0:
            self._transition_progress = 1.0
            self._transition_in_progress = False
