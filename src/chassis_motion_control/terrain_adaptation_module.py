"""
地形自适应模块

分析土壤和倾角传感器数据，自动调整四轮动力分配
"""

from typing import List, Optional
import math
from .data_models import TerrainData, WheelState


class TerrainAdaptationModule:
    """地形自适应模块
    
    职责：
    - 分析土壤和倾角传感器数据
    - 自动调整四轮动力分配
    - 管理底盘升降以适应不同地形
    """
    
    # 土壤含水量阈值
    MUDDY_THRESHOLD = 0.6  # 60%
    
    # 倾斜角度阈值
    SLOPE_THRESHOLD = 0.1745  # 10度 = 0.1745 rad
    
    # 最大扭矩系数
    MAX_TORQUE_FACTOR = 1.5
    
    def __init__(self):
        """初始化地形自适应模块"""
        self._terrain_data: Optional[TerrainData] = None
        self._torque_factors: List[float] = [1.0] * 4
        self._chassis_height = 0.0  # 底盘高度 (m)
        self._adaptation_level = 0.0
    
    def update_terrain_data(
        self,
        soil_moisture: float,
        soil_resistance: float,
        tilt_angle: float,
        tilt_direction: float,
    ) -> bool:
        """更新地形数据
        
        参数：
            soil_moisture: 土壤含水量 [0, 100]%
            soil_resistance: 土壤阻力 (N)
            tilt_angle: 倾斜角度 (rad)
            tilt_direction: 倾斜方向 (rad)
            
        返回：
            bool: 更新是否成功
        """
        from .data_models import TerrainType
        
        # 验证输入
        if not (0 <= soil_moisture <= 100):
            return False
        if soil_resistance < 0:
            return False
        if not (-math.pi / 2 <= tilt_angle <= math.pi / 2):
            return False
        
        # 确定地形类型
        if soil_moisture > self.MUDDY_THRESHOLD:
            terrain_type = TerrainType.MUDDY
        elif abs(tilt_angle) > self.SLOPE_THRESHOLD:
            terrain_type = TerrainType.SLOPE
        else:
            terrain_type = TerrainType.NORMAL
        
        self._terrain_data = TerrainData(
            soil_moisture=soil_moisture,
            soil_resistance=soil_resistance,
            tilt_angle=tilt_angle,
            tilt_direction=tilt_direction,
            terrain_type=terrain_type,
        )
        
        return True
    
    def calculate_torque_distribution(
        self,
        wheel_states: List[WheelState],
    ) -> Optional[List[float]]:
        """计算扭矩分配
        
        参数：
            wheel_states: 四个轮子的状态
            
        返回：
            List[float]: 每个轮子的扭矩系数 [0, 1]，如果计算失败则返回None
        """
        if self._terrain_data is None or len(wheel_states) != 4:
            return None
        
        # 初始化扭矩系数
        torque_factors = [1.0] * 4
        
        # 根据土壤条件调整
        soil_adaptation = self._calculate_soil_adaptation()
        for i in range(4):
            torque_factors[i] *= soil_adaptation
        
        # 根据打滑比例调整
        for i in range(4):
            if wheel_states[i].slip_ratio > 0.3:
                slip_compensation = 1.0 + (wheel_states[i].slip_ratio - 0.3) * 2.0
                torque_factors[i] *= slip_compensation
        
        # 根据倾斜角度调整
        if self._terrain_data.tilt_angle > self.SLOPE_THRESHOLD:
            for i in range(4):
                torque_factors[i] *= (1.0 + self._terrain_data.tilt_angle * 2.0)
        
        # 归一化扭矩系数
        max_factor = max(torque_factors)
        if max_factor > 1.0:
            torque_factors = [f / max_factor for f in torque_factors]
        
        # 验证约束
        for factor in torque_factors:
            if not (0 <= factor <= 1.0):
                return None
        
        self._torque_factors = torque_factors
        return torque_factors
    
    def should_raise_chassis(self) -> bool:
        """判断是否需要抬升底盘
        
        返回：
            bool: 是否需要抬升
        """
        if self._terrain_data is None:
            return False
        
        # 陡坡或泥泞地形需要抬升
        if abs(self._terrain_data.tilt_angle) > 0.3:  # 17度
            return True
        
        if self._terrain_data.soil_moisture > 80:
            return True
        
        return False
    
    def get_adaptation_level(self) -> float:
        """获取地形自适应等级
        
        返回：
            float: 自适应等级 [0, 1]
        """
        if self._terrain_data is None:
            return 0.0
        
        # 基于土壤含水量和倾斜角度计算自适应等级
        soil_level = self._terrain_data.soil_moisture / 100.0
        tilt_level = abs(self._terrain_data.tilt_angle) / (math.pi / 2)
        
        # 取最大值作为自适应等级
        self._adaptation_level = max(soil_level, tilt_level)
        return self._adaptation_level
    
    def get_torque_factors(self) -> List[float]:
        """获取当前扭矩系数
        
        返回：
            List[float]: 扭矩系数列表
        """
        return self._torque_factors.copy()
    
    def set_chassis_height(self, height: float) -> bool:
        """设置底盘高度
        
        参数：
            height: 底盘高度 (m)
            
        返回：
            bool: 设置是否成功
        """
        if height < 0:
            return False
        
        self._chassis_height = height
        return True
    
    def get_chassis_height(self) -> float:
        """获取底盘高度
        
        返回：
            float: 底盘高度 (m)
        """
        return self._chassis_height
    
    def _calculate_soil_adaptation(self) -> float:
        """计算土壤自适应系数
        
        返回：
            float: 自适应系数
        """
        if self._terrain_data is None:
            return 1.0
        
        # 土壤含水量越高，扭矩系数越大
        if self._terrain_data.soil_moisture > self.MUDDY_THRESHOLD:
            # 泥泞地形：增加20-50%扭矩
            moisture_ratio = (
                self._terrain_data.soil_moisture - self.MUDDY_THRESHOLD
            ) / (100 - self.MUDDY_THRESHOLD)
            return 1.0 + moisture_ratio * 0.3
        
        return 1.0
    
    def _calculate_slope_adaptation(self) -> float:
        """计算坡地自适应系数
        
        返回：
            float: 自适应系数
        """
        if self._terrain_data is None:
            return 1.0
        
        # 倾斜角度越大，扭矩系数越大
        if abs(self._terrain_data.tilt_angle) > self.SLOPE_THRESHOLD:
            return 1.0 + abs(self._terrain_data.tilt_angle) * 2.0
        
        return 1.0
    
    def get_terrain_type_name(self) -> str:
        """获取地形类型名称
        
        返回：
            str: 地形类型名称
        """
        if self._terrain_data is None:
            return "unknown"
        
        return self._terrain_data.terrain_type.value
