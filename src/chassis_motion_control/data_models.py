"""
数据模型定义

包含所有核心数据结构及其验证规则
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import List, Tuple
import math


class OperationMode(Enum):
    """操作模式枚举"""
    SEEDED = "seeded"  # 播种模式
    CULTIVATION = "cultivation"  # 中耕模式


class TerrainType(Enum):
    """地形类型枚举"""
    NORMAL = "normal"  # 正常地形
    MUDDY = "muddy"  # 泥泞地形
    SLOPE = "slope"  # 坡地
    HARD = "hard"  # 硬地


@dataclass
class MotionCommand:
    """运动命令数据模型
    
    属性：
        target_velocity: 目标速度 (m/s)
        target_heading: 目标方向 (rad)
        steering_angle: 转向角度 (rad)
        timestamp: 时间戳 (ms)
        motion_mode: 运动模式
    """
    target_velocity: float
    target_heading: float
    steering_angle: float
    timestamp: int
    motion_mode: OperationMode
    
    def validate(self) -> bool:
        """验证运动命令的有效性
        
        验证规则：
        - target_velocity 在 [0, 8] km/h 范围内
        - target_heading 在 [0, 2π] 范围内
        - steering_angle 在 [-π/2, π/2] 范围内
        - timestamp 必须为正数
        
        返回：
            bool: 验证是否通过
        """
        # 速度范围检查 (0-8 km/h = 0-2.22 m/s)
        if not (0 <= self.target_velocity <= 2.22):
            return False
        
        # 方向范围检查 [0, 2π]
        if not (0 <= self.target_heading <= 2 * math.pi):
            return False
        
        # 转向角度范围检查 [-π/2, π/2]
        if not (-math.pi / 2 <= self.steering_angle <= math.pi / 2):
            return False
        
        # 时间戳检查
        if self.timestamp < 0:
            return False
        
        return True


@dataclass
class WheelState:
    """轮子状态数据模型
    
    属性：
        wheel_id: 轮子ID (0-3)
        current_speed: 当前转速 (rpm)
        target_speed: 目标转速 (rpm)
        steering_angle: 转向角度 (rad)
        torque: 输出扭矩 (Nm)
        wheel_load: 轮子负载 (N)
        slip_ratio: 打滑比例 [0, 1]
    """
    wheel_id: int
    current_speed: float
    target_speed: float
    steering_angle: float
    torque: float
    wheel_load: float
    slip_ratio: float
    
    def validate(self) -> bool:
        """验证轮子状态的有效性
        
        验证规则：
        - wheel_id 在 [0, 3] 范围内
        - current_speed 和 target_speed 在 [0, 500] rpm 范围内
        - slip_ratio 在 [0, 1] 范围内
        - wheel_load 为正数
        
        返回：
            bool: 验证是否通过
        """
        # 轮子ID检查
        if not (0 <= self.wheel_id <= 3):
            return False
        
        # 速度范围检查 [0, 500] rpm
        if not (0 <= self.current_speed <= 500):
            return False
        if not (0 <= self.target_speed <= 500):
            return False
        
        # 打滑比例检查 [0, 1]
        if not (0 <= self.slip_ratio <= 1):
            return False
        
        # 轮子负载检查
        if self.wheel_load < 0:
            return False
        
        return True


@dataclass
class Pose:
    """位置和姿态数据模型
    
    属性：
        x: X坐标 (m)
        y: Y坐标 (m)
        heading: 方向角 (rad)
        timestamp: 时间戳 (ms)
        confidence: 定位置信度 [0, 1]
    """
    x: float
    y: float
    heading: float
    timestamp: int
    confidence: float
    
    def validate(self) -> bool:
        """验证位置和姿态的有效性
        
        验证规则：
        - confidence 在 [0, 1] 范围内
        - heading 在 [0, 2π] 范围内
        - timestamp 必须为正数
        
        返回：
            bool: 验证是否通过
        """
        # 置信度检查 [0, 1]
        if not (0 <= self.confidence <= 1):
            return False
        
        # 方向角检查 [0, 2π]
        if not (0 <= self.heading <= 2 * math.pi):
            return False
        
        # 时间戳检查
        if self.timestamp < 0:
            return False
        
        return True


@dataclass
class TerrainData:
    """地形数据模型
    
    属性：
        soil_moisture: 土壤含水量 [0, 100]%
        soil_resistance: 土壤阻力 (N)
        tilt_angle: 倾斜角度 (rad)
        tilt_direction: 倾斜方向 (rad)
        terrain_type: 地形类型
    """
    soil_moisture: float
    soil_resistance: float
    tilt_angle: float
    tilt_direction: float
    terrain_type: TerrainType
    
    def validate(self) -> bool:
        """验证地形数据的有效性
        
        验证规则：
        - soil_moisture 在 [0, 100] 范围内
        - tilt_angle 在 [-π/2, π/2] 范围内
        - soil_resistance 为正数
        
        返回：
            bool: 验证是否通过
        """
        # 土壤含水量检查 [0, 100]%
        if not (0 <= self.soil_moisture <= 100):
            return False
        
        # 倾斜角度检查 [-π/2, π/2]
        if not (-math.pi / 2 <= self.tilt_angle <= math.pi / 2):
            return False
        
        # 土壤阻力检查
        if self.soil_resistance < 0:
            return False
        
        return True


@dataclass
class SpeedRange:
    """速度范围数据模型"""
    min_speed: float  # 最小速度 (m/s)
    max_speed: float  # 最大速度 (m/s)


@dataclass
class TorqueProfile:
    """扭矩配置数据模型"""
    max_torque: float  # 最大扭矩 (Nm)
    base_torque: float  # 基础扭矩 (Nm)


@dataclass
class Trajectory:
    """轨迹数据模型"""
    waypoints: List[Pose] = field(default_factory=list)
    
    def is_valid(self) -> bool:
        """检查轨迹是否有效"""
        if len(self.waypoints) < 2:
            return False
        return all(wp.validate() for wp in self.waypoints)
