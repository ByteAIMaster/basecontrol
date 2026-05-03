"""
运动模式管理器单元测试
"""

import pytest
import sys
from pathlib import Path

# 添加src目录到Python路径
sys.path.insert(0, str(Path(__file__).parent.parent))

from src.chassis_motion_control.motion_mode_manager import MotionModeManager
from src.chassis_motion_control.data_models import OperationMode


class TestMotionModeManager:
    """运动模式管理器测试"""
    
    def setup_method(self):
        """测试前准备"""
        self.manager = MotionModeManager()
    
    def test_set_mode_seeded(self):
        """测试设置播种模式"""
        assert self.manager.set_mode(OperationMode.SEEDED) is True
        assert self.manager.get_current_mode() == OperationMode.SEEDED
    
    def test_set_mode_cultivation(self):
        """测试设置中耕模式"""
        assert self.manager.set_mode(OperationMode.CULTIVATION) is True
        assert self.manager.get_current_mode() == OperationMode.CULTIVATION
    
    def test_get_speed_range_seeded(self):
        """测试获取播种模式速度范围"""
        self.manager.set_mode(OperationMode.SEEDED)
        speed_range = self.manager.get_speed_range()
        
        assert speed_range is not None
        assert speed_range.min_speed == pytest.approx(1.39, rel=0.01)  # 5 km/h
        assert speed_range.max_speed == pytest.approx(2.22, rel=0.01)  # 8 km/h
    
    def test_get_speed_range_cultivation(self):
        """测试获取中耕模式速度范围"""
        self.manager.set_mode(OperationMode.CULTIVATION)
        speed_range = self.manager.get_speed_range()
        
        assert speed_range is not None
        assert speed_range.min_speed == pytest.approx(0.56, rel=0.01)  # 2 km/h
        assert speed_range.max_speed == pytest.approx(1.39, rel=0.01)  # 5 km/h
    
    def test_get_torque_profile_seeded(self):
        """测试获取播种模式扭矩配置"""
        self.manager.set_mode(OperationMode.SEEDED)
        profile = self.manager.get_torque_profile()
        
        assert profile is not None
        assert profile.max_torque == 80.0
        assert profile.base_torque == 40.0
    
    def test_get_torque_profile_cultivation(self):
        """测试获取中耕模式扭矩配置"""
        self.manager.set_mode(OperationMode.CULTIVATION)
        profile = self.manager.get_torque_profile()
        
        assert profile is not None
        assert profile.max_torque == 120.0
        assert profile.base_torque == 60.0
    
    def test_mode_transition(self):
        """测试模式切换"""
        self.manager.set_mode(OperationMode.SEEDED)
        assert self.manager.transition_mode(
            OperationMode.SEEDED,
            OperationMode.CULTIVATION,
            progress=1.0,
        ) is True
        assert self.manager.get_current_mode() == OperationMode.CULTIVATION
    
    def test_transition_in_progress(self):
        """测试切换进度"""
        self.manager.set_mode(OperationMode.SEEDED)
        self.manager.transition_mode(
            OperationMode.SEEDED,
            OperationMode.CULTIVATION,
            progress=0.5,
        )
        assert self.manager.is_transition_in_progress() is True
        assert self.manager.get_transition_progress() == 0.5
    
    def test_update_transition(self):
        """测试更新切换进度"""
        self.manager.set_mode(OperationMode.SEEDED)
        self.manager.transition_mode(
            OperationMode.SEEDED,
            OperationMode.CULTIVATION,
            progress=0.1,  # 改为0.1以标记为进行中
        )
        
        # 重置进度为0
        self.manager._transition_progress = 0.0
        
        # 更新0.5秒，总过渡时间为1秒
        self.manager.update_transition(0.5)
        assert self.manager.get_transition_progress() == pytest.approx(0.5, rel=0.01)
        
        # 再更新0.5秒，应该完成
        self.manager.update_transition(0.5)
        assert self.manager.get_transition_progress() == 1.0
        assert self.manager.is_transition_in_progress() is False


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
