"""
四轮独立控制器单元测试
"""

import pytest
import sys
import math
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))

from src.chassis_motion_control.wheel_controller import WheelController


class TestWheelController:
    """四轮独立控制器测试"""
    
    def setup_method(self):
        """测试前准备"""
        self.controller = WheelController()
    
    def test_set_wheel_speed(self):
        """测试设置轮子转速"""
        assert self.controller.set_wheel_speed(0, 100.0) is True
        state = self.controller.get_wheel_state(0)
        assert state.target_speed == 100.0
    
    def test_set_wheel_speed_invalid_id(self):
        """测试设置无效轮子ID的转速"""
        assert self.controller.set_wheel_speed(5, 100.0) is False
    
    def test_set_wheel_speed_out_of_range(self):
        """测试设置超出范围的转速"""
        assert self.controller.set_wheel_speed(0, 600.0) is False
    
    def test_set_steering_angle(self):
        """测试设置转向角度"""
        angle = math.pi / 4
        assert self.controller.set_steering_angle(0, angle) is True
        assert self.controller.get_steering_angle(0) == angle
    
    def test_set_steering_angle_out_of_range(self):
        """测试设置超出范围的转向角度"""
        assert self.controller.set_steering_angle(0, 2.0) is False
    
    def test_enable_feedback_control(self):
        """测试启用反馈控制"""
        assert self.controller.enable_feedback_control(0, True) is True
    
    def test_get_all_wheel_states(self):
        """测试获取所有轮子状态"""
        states = self.controller.get_all_wheel_states()
        assert len(states) == 4
        assert all(state.wheel_id == i for i, state in enumerate(states))
    
    def test_update_wheel_speed(self):
        """测试更新轮子当前转速"""
        assert self.controller.update_wheel_speed(0, 150.0) is True
        assert self.controller.get_wheel_speed(0) == 150.0
    
    def test_update_wheel_load(self):
        """测试更新轮子负载"""
        assert self.controller.update_wheel_load(0, 1000.0) is True
        state = self.controller.get_wheel_state(0)
        assert state.wheel_load == 1000.0
    
    def test_update_slip_ratio(self):
        """测试更新打滑比例"""
        assert self.controller.update_slip_ratio(0, 0.2) is True
        state = self.controller.get_wheel_state(0)
        assert state.slip_ratio == 0.2
    
    def test_set_straight_motion(self):
        """测试直线运动模式"""
        assert self.controller.set_straight_motion(200.0) is True
        
        # 验证所有轮子速度相同，转向角度为0
        for i in range(4):
            state = self.controller.get_wheel_state(i)
            assert state.target_speed == 200.0
            assert state.steering_angle == 0.0
    
    def test_set_in_place_rotation(self):
        """测试原地转向模式"""
        assert self.controller.set_in_place_rotation(150.0) is True
        
        # 验证前轮和后轮转向角度相反
        fl_angle = self.controller.get_steering_angle(WheelController.WHEEL_FL)
        fr_angle = self.controller.get_steering_angle(WheelController.WHEEL_FR)
        rl_angle = self.controller.get_steering_angle(WheelController.WHEEL_RL)
        rr_angle = self.controller.get_steering_angle(WheelController.WHEEL_RR)
        
        assert fl_angle == pytest.approx(math.pi / 2, rel=0.01)
        assert fr_angle == pytest.approx(-math.pi / 2, rel=0.01)
        assert rl_angle == pytest.approx(-math.pi / 2, rel=0.01)
        assert rr_angle == pytest.approx(math.pi / 2, rel=0.01)
    
    def test_set_lateral_motion(self):
        """测试斜行模式"""
        assert self.controller.set_lateral_motion(200.0) is True
        
        # 验证所有轮子转向角度相同
        angles = [
            self.controller.get_steering_angle(i)
            for i in range(4)
        ]
        assert all(angle == angles[0] for angle in angles)
    
    def test_stop_all_wheels(self):
        """测试停止所有轮子"""
        # 先设置一些速度
        self.controller.set_straight_motion(200.0)
        
        # 停止所有轮子
        assert self.controller.stop_all_wheels() is True
        
        # 验证所有轮子速度为0，转向角度为0
        for i in range(4):
            assert self.controller.get_wheel_speed(i) == 0.0
            assert self.controller.get_steering_angle(i) == 0.0


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
