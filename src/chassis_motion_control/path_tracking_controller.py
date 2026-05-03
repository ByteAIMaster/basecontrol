"""
路径跟踪控制器

实时对比规划路径与实际位置，计算偏差修正指令
"""

from dataclasses import dataclass
from typing import Optional, Tuple
import math
from .data_models import Pose, Trajectory, MotionCommand, OperationMode


@dataclass
class CorrectionCommand:
    """修正指令数据模型"""
    steering_adjustment: float  # 转向调整 (rad)
    speed_adjustment: float  # 速度调整 (m/s)
    confidence: float  # 修正置信度 [0, 1]


class PathTrackingController:
    """路径跟踪控制器
    
    职责：
    - 实时对比规划路径与实际位置
    - 计算偏差修正指令
    - 调整转向和速度以保证厘米级精度
    """
    
    # 最大允许偏差 (m)
    MAX_DEVIATION_SEEDED = 0.05  # 播种模式：5cm
    MAX_DEVIATION_CULTIVATION = 0.03  # 中耕模式：3cm
    
    # 最大修正转向角 (rad)
    MAX_CORRECTION_ANGLE = math.pi / 4  # 45度
    
    def __init__(self):
        """初始化路径跟踪控制器"""
        self._planned_path: Optional[Trajectory] = None
        self._current_pose: Optional[Pose] = None
        self._path_deviation = 0.0
        self._heading_deviation = 0.0
    
    def update_planned_path(self, path: Trajectory) -> bool:
        """更新规划路径
        
        参数：
            path: 规划轨迹
            
        返回：
            bool: 更新是否成功
        """
        if not path.is_valid():
            return False
        
        self._planned_path = path
        return True
    
    def update_current_position(
        self,
        x: float,
        y: float,
        heading: float,
    ) -> bool:
        """更新当前位置和姿态
        
        参数：
            x: X坐标 (m)
            y: Y坐标 (m)
            heading: 方向角 (rad)
            
        返回：
            bool: 更新是否成功
        """
        pose = Pose(
            x=x,
            y=y,
            heading=heading,
            timestamp=0,  # 由调用者设置
            confidence=1.0,
        )
        
        if not pose.validate():
            return False
        
        self._current_pose = pose
        
        # 计算路径偏差
        if self._planned_path is not None:
            self._calculate_path_deviation()
        
        return True
    
    def calculate_correction_command(
        self,
        operation_mode: OperationMode,
    ) -> Optional[CorrectionCommand]:
        """计算偏差修正指令
        
        参数：
            operation_mode: 操作模式
            
        返回：
            CorrectionCommand: 修正指令，如果无法计算则返回None
        """
        if self._current_pose is None or self._planned_path is None:
            return None
        
        # 获取最大允许偏差
        if operation_mode == OperationMode.SEEDED:
            max_deviation = self.MAX_DEVIATION_SEEDED
        else:
            max_deviation = self.MAX_DEVIATION_CULTIVATION
        
        # 检查偏差是否超限
        if abs(self._path_deviation) > max_deviation:
            correction_factor = 1.5
        else:
            correction_factor = 1.0
        
        # 计算修正转向角
        correction_angle = self._calculate_correction_angle(correction_factor)
        
        # 计算修正速度
        correction_speed = self._calculate_correction_speed()
        
        # 计算置信度
        confidence = self._calculate_confidence()
        
        return CorrectionCommand(
            steering_adjustment=correction_angle,
            speed_adjustment=correction_speed,
            confidence=confidence,
        )
    
    def get_path_deviation(self) -> float:
        """获取路径偏差
        
        返回：
            float: 路径偏差 (m)
        """
        return self._path_deviation
    
    def get_heading_deviation(self) -> float:
        """获取方向偏差
        
        返回：
            float: 方向偏差 (rad)
        """
        return self._heading_deviation
    
    def _calculate_path_deviation(self) -> None:
        """计算路径偏差"""
        if self._current_pose is None or self._planned_path is None:
            return
        
        # 找到路径上最近的点
        nearest_point, nearest_idx = self._find_nearest_path_point()
        
        if nearest_point is None:
            return
        
        # 计算横向偏差
        self._path_deviation = self._calculate_lateral_deviation(nearest_point)
        
        # 计算方向偏差
        self._heading_deviation = self._calculate_heading_deviation(nearest_point)
    
    def _find_nearest_path_point(self) -> Tuple[Optional[Pose], int]:
        """找到路径上最近的点
        
        返回：
            Tuple[Pose, int]: 最近的路径点和索引
        """
        if self._current_pose is None or self._planned_path is None:
            return None, -1
        
        min_distance = float('inf')
        nearest_point = None
        nearest_idx = -1
        
        for i, waypoint in enumerate(self._planned_path.waypoints):
            distance = self._calculate_distance(
                self._current_pose.x,
                self._current_pose.y,
                waypoint.x,
                waypoint.y,
            )
            
            if distance < min_distance:
                min_distance = distance
                nearest_point = waypoint
                nearest_idx = i
        
        return nearest_point, nearest_idx
    
    def _calculate_lateral_deviation(self, nearest_point: Pose) -> float:
        """计算横向偏差
        
        参数：
            nearest_point: 路径上最近的点
            
        返回：
            float: 横向偏差 (m)
        """
        if self._current_pose is None:
            return 0.0
        
        # 简化计算：使用欧几里得距离作为横向偏差
        return self._calculate_distance(
            self._current_pose.x,
            self._current_pose.y,
            nearest_point.x,
            nearest_point.y,
        )
    
    def _calculate_heading_deviation(self, nearest_point: Pose) -> float:
        """计算方向偏差
        
        参数：
            nearest_point: 路径上最近的点
            
        返回：
            float: 方向偏差 (rad)
        """
        if self._current_pose is None:
            return 0.0
        
        # 计算目标方向
        target_heading = math.atan2(
            nearest_point.y - self._current_pose.y,
            nearest_point.x - self._current_pose.x,
        )
        
        # 计算方向偏差
        deviation = target_heading - self._current_pose.heading
        
        # 归一化到 [-π, π]
        while deviation > math.pi:
            deviation -= 2 * math.pi
        while deviation < -math.pi:
            deviation += 2 * math.pi
        
        return deviation
    
    def _calculate_correction_angle(self, correction_factor: float) -> float:
        """计算修正转向角
        
        参数：
            correction_factor: 修正系数
            
        返回：
            float: 修正转向角 (rad)
        """
        # 基于方向偏差计算修正角
        correction_angle = self._heading_deviation * correction_factor
        
        # 限制在最大修正角范围内
        correction_angle = max(
            -self.MAX_CORRECTION_ANGLE,
            min(self.MAX_CORRECTION_ANGLE, correction_angle),
        )
        
        return correction_angle
    
    def _calculate_correction_speed(self) -> float:
        """计算修正速度
        
        返回：
            float: 修正速度 (m/s)
        """
        # 基于路径偏差计算速度调整
        # 偏差越大，速度调整越大
        if abs(self._path_deviation) > 0.1:
            return -0.1  # 降速
        elif abs(self._path_deviation) > 0.05:
            return -0.05
        else:
            return 0.0  # 不调整
    
    def _calculate_confidence(self) -> float:
        """计算修正置信度
        
        返回：
            float: 置信度 [0, 1]
        """
        # 基于路径偏差计算置信度
        # 偏差越小，置信度越高
        if abs(self._path_deviation) < 0.01:
            return 1.0
        elif abs(self._path_deviation) < 0.05:
            return 0.8
        elif abs(self._path_deviation) < 0.1:
            return 0.6
        else:
            return 0.4
    
    def _calculate_distance(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
    ) -> float:
        """计算两点间的欧几里得距离
        
        参数：
            x1, y1: 第一个点的坐标
            x2, y2: 第二个点的坐标
            
        返回：
            float: 距离 (m)
        """
        dx = x2 - x1
        dy = y2 - y1
        return math.sqrt(dx * dx + dy * dy)
