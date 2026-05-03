"""
四轮独立控制器

独立控制每个轮子的转速和转向角度，实现全向移动模式
"""

from typing import List, Optional
import math
from .data_models import WheelState


class WheelController:
    """四轮独立控制器
    
    职责：
    - 独立控制每个轮子的转速和转向角
    - 实现全向移动模式（原地转向、斜行、平移）
    - 监测轮速反馈并进行闭环控制
    """
    
    # 轮子数量
    NUM_WHEELS = 4
    
    # 轮子ID映射
    WHEEL_FL = 0  # 前左
    WHEEL_FR = 1  # 前右
    WHEEL_RL = 2  # 后左
    WHEEL_RR = 3  # 后右
    
    # 最大转速 (rpm)
    MAX_SPEED = 500
    
    # 最大转向角度 (rad)
    MAX_STEERING_ANGLE = math.pi / 2
    
    def __init__(self):
        """初始化四轮独立控制器"""
        self._wheel_states: List[WheelState] = [
            WheelState(
                wheel_id=i,
                current_speed=0.0,
                target_speed=0.0,
                steering_angle=0.0,
                torque=0.0,
                wheel_load=0.0,
                slip_ratio=0.0,
            )
            for i in range(self.NUM_WHEELS)
        ]
        self._feedback_control_enabled = [False] * self.NUM_WHEELS
    
    def set_wheel_speed(self, wheel_id: int, speed: float) -> bool:
        """设置轮子目标转速
        
        参数：
            wheel_id: 轮子ID (0-3)
            speed: 目标转速 (rpm)
            
        返回：
            bool: 设置是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if not (0 <= speed <= self.MAX_SPEED):
            return False
        
        self._wheel_states[wheel_id].target_speed = speed
        return True
    
    def set_steering_angle(self, wheel_id: int, angle: float) -> bool:
        """设置轮子转向角度
        
        参数：
            wheel_id: 轮子ID (0-3)
            angle: 转向角度 (rad)
            
        返回：
            bool: 设置是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if not (-self.MAX_STEERING_ANGLE <= angle <= self.MAX_STEERING_ANGLE):
            return False
        
        self._wheel_states[wheel_id].steering_angle = angle
        return True
    
    def get_wheel_speed(self, wheel_id: int) -> Optional[float]:
        """获取轮子当前转速
        
        参数：
            wheel_id: 轮子ID (0-3)
            
        返回：
            float: 当前转速 (rpm)，如果ID无效则返回None
        """
        if not self._validate_wheel_id(wheel_id):
            return None
        
        return self._wheel_states[wheel_id].current_speed
    
    def get_steering_angle(self, wheel_id: int) -> Optional[float]:
        """获取轮子转向角度
        
        参数：
            wheel_id: 轮子ID (0-3)
            
        返回：
            float: 转向角度 (rad)，如果ID无效则返回None
        """
        if not self._validate_wheel_id(wheel_id):
            return None
        
        return self._wheel_states[wheel_id].steering_angle
    
    def enable_feedback_control(self, wheel_id: int, enabled: bool) -> bool:
        """启用/禁用轮子反馈控制
        
        参数：
            wheel_id: 轮子ID (0-3)
            enabled: 是否启用反馈控制
            
        返回：
            bool: 操作是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        self._feedback_control_enabled[wheel_id] = enabled
        return True
    
    def get_wheel_state(self, wheel_id: int) -> Optional[WheelState]:
        """获取轮子完整状态
        
        参数：
            wheel_id: 轮子ID (0-3)
            
        返回：
            WheelState: 轮子状态，如果ID无效则返回None
        """
        if not self._validate_wheel_id(wheel_id):
            return None
        
        return self._wheel_states[wheel_id]
    
    def get_all_wheel_states(self) -> List[WheelState]:
        """获取所有轮子状态
        
        返回：
            List[WheelState]: 所有轮子的状态列表
        """
        return self._wheel_states.copy()
    
    def update_wheel_speed(self, wheel_id: int, current_speed: float) -> bool:
        """更新轮子当前转速（来自传感器反馈）
        
        参数：
            wheel_id: 轮子ID (0-3)
            current_speed: 当前转速 (rpm)
            
        返回：
            bool: 更新是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if not (0 <= current_speed <= self.MAX_SPEED):
            return False
        
        self._wheel_states[wheel_id].current_speed = current_speed
        return True
    
    def update_wheel_load(self, wheel_id: int, wheel_load: float) -> bool:
        """更新轮子负载
        
        参数：
            wheel_id: 轮子ID (0-3)
            wheel_load: 轮子负载 (N)
            
        返回：
            bool: 更新是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if wheel_load < 0:
            return False
        
        self._wheel_states[wheel_id].wheel_load = wheel_load
        return True
    
    def update_slip_ratio(self, wheel_id: int, slip_ratio: float) -> bool:
        """更新轮子打滑比例
        
        参数：
            wheel_id: 轮子ID (0-3)
            slip_ratio: 打滑比例 [0, 1]
            
        返回：
            bool: 更新是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if not (0 <= slip_ratio <= 1):
            return False
        
        self._wheel_states[wheel_id].slip_ratio = slip_ratio
        return True
    
    def update_torque(self, wheel_id: int, torque: float) -> bool:
        """更新轮子输出扭矩
        
        参数：
            wheel_id: 轮子ID (0-3)
            torque: 输出扭矩 (Nm)
            
        返回：
            bool: 更新是否成功
        """
        if not self._validate_wheel_id(wheel_id):
            return False
        
        if torque < 0:
            return False
        
        self._wheel_states[wheel_id].torque = torque
        return True
    
    def set_straight_motion(self, speed: float) -> bool:
        """设置直线运动模式
        
        四个轮子转向角度为0，速度相同
        
        参数：
            speed: 目标速度 (rpm)
            
        返回：
            bool: 设置是否成功
        """
        if not (0 <= speed <= self.MAX_SPEED):
            return False
        
        for i in range(self.NUM_WHEELS):
            self.set_wheel_speed(i, speed)
            self.set_steering_angle(i, 0.0)
        
        return True
    
    def set_in_place_rotation(self, speed: float) -> bool:
        """设置原地转向模式
        
        前轮和后轮转向角度相反，速度相反
        
        参数：
            speed: 目标速度 (rpm)
            
        返回：
            bool: 设置是否成功
        """
        if not (0 <= speed <= self.MAX_SPEED):
            return False
        
        # 前轮
        self.set_wheel_speed(self.WHEEL_FL, speed)
        self.set_steering_angle(self.WHEEL_FL, self.MAX_STEERING_ANGLE)
        
        self.set_wheel_speed(self.WHEEL_FR, speed)
        self.set_steering_angle(self.WHEEL_FR, -self.MAX_STEERING_ANGLE)
        
        # 后轮
        self.set_wheel_speed(self.WHEEL_RL, -speed)
        self.set_steering_angle(self.WHEEL_RL, -self.MAX_STEERING_ANGLE)
        
        self.set_wheel_speed(self.WHEEL_RR, -speed)
        self.set_steering_angle(self.WHEEL_RR, self.MAX_STEERING_ANGLE)
        
        return True
    
    def set_lateral_motion(self, speed: float) -> bool:
        """设置斜行模式
        
        四个轮子转向角度相同，速度相同
        
        参数：
            speed: 目标速度 (rpm)
            
        返回：
            bool: 设置是否成功
        """
        if not (0 <= speed <= self.MAX_SPEED):
            return False
        
        angle = self.MAX_STEERING_ANGLE * 0.5  # 45度
        
        for i in range(self.NUM_WHEELS):
            self.set_wheel_speed(i, speed)
            self.set_steering_angle(i, angle)
        
        return True
    
    def stop_all_wheels(self) -> bool:
        """停止所有轮子
        
        返回：
            bool: 操作是否成功
        """
        for i in range(self.NUM_WHEELS):
            self.set_wheel_speed(i, 0.0)
            self.set_steering_angle(i, 0.0)
        
        return True
    
    def _validate_wheel_id(self, wheel_id: int) -> bool:
        """验证轮子ID的有效性
        
        参数：
            wheel_id: 轮子ID
            
        返回：
            bool: ID是否有效
        """
        return 0 <= wheel_id < self.NUM_WHEELS
