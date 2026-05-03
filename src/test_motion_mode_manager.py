"""
运动模式管理器单元测试

该模块包含对 MotionModeManager 的完整单元测试，验证：
- setMode() 方法的功能
- getSpeedRange() 方法的功能
- getTorqueProfile() 方法的功能
- transitionMode() 方法的平滑过渡功能
- 参数验证和错误处理

测试框架: pytest
"""

import pytest
import math
from motion_mode_manager import (
    MotionModeManager,
    OperationMode,
    SpeedRange,
    TorqueProfile
)


class TestSpeedRange:
    """SpeedRange 数据结构的单元测试"""
    
    def test_speed_range_creation_valid(self):
        """测试创建有效的 SpeedRange"""
        speed_range = SpeedRange(min_speed=5.0, max_speed=8.0, target_speed=6.5)
        assert speed_range.min_speed == 5.0
        assert speed_range.max_speed == 8.0
        assert speed_range.target_speed == 6.5
    
    def test_speed_range_invalid_negative_min(self):
        """测试最小速度为负数时的验证"""
        with pytest.raises(ValueError):
            SpeedRange(min_speed=-1.0, max_speed=8.0, target_speed=6.5)
    
    def test_speed_range_invalid_negative_max(self):
        """测试最大速度为负数时的验证"""
        with pytest.raises(ValueError):
            SpeedRange(min_speed=5.0, max_speed=-1.0, target_speed=6.5)
    
    def test_speed_range_invalid_min_greater_than_max(self):
        """测试最小速度大于最大速度时的验证"""
        with pytest.raises(ValueError):
            SpeedRange(min_speed=8.0, max_speed=5.0, target_speed=6.5)
    
    def test_speed_range_invalid_target_out_of_range(self):
        """测试目标速度超出范围时的验证"""
        with pytest.raises(ValueError):
            SpeedRange(min_speed=5.0, max_speed=8.0, target_speed=10.0)
    
    def test_speed_range_is_valid_speed(self):
        """测试 is_valid_speed 方法"""
        speed_range = SpeedRange(min_speed=5.0, max_speed=8.0, target_speed=6.5)
        assert speed_range.is_valid_speed(5.0) is True
        assert speed_range.is_valid_speed(6.5) is True
        assert speed_range.is_valid_speed(8.0) is True
        assert speed_range.is_valid_speed(4.0) is False
        assert speed_range.is_valid_speed(9.0) is False


class TestTorqueProfile:
    """TorqueProfile 数据结构的单元测试"""
    
    def test_torque_profile_creation_valid(self):
        """测试创建有效的 TorqueProfile"""
        profile = TorqueProfile(max_torque=80.0, steering_response=0.8, path_tolerance=0.05)
        assert profile.max_torque == 80.0
        assert profile.steering_response == 0.8
        assert profile.path_tolerance == 0.05
    
    def test_torque_profile_invalid_zero_torque(self):
        """测试最大扭矩为零时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=0.0, steering_response=0.8, path_tolerance=0.05)
    
    def test_torque_profile_invalid_negative_torque(self):
        """测试最大扭矩为负数时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=-10.0, steering_response=0.8, path_tolerance=0.05)
    
    def test_torque_profile_invalid_torque_exceeds_max(self):
        """测试最大扭矩超过150 Nm时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=160.0, steering_response=0.8, path_tolerance=0.05)
    
    def test_torque_profile_invalid_steering_response_negative(self):
        """测试转向响应系数为负数时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=80.0, steering_response=-0.5, path_tolerance=0.05)
    
    def test_torque_profile_invalid_steering_response_exceeds_max(self):
        """测试转向响应系数超过2时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=80.0, steering_response=2.5, path_tolerance=0.05)
    
    def test_torque_profile_invalid_zero_tolerance(self):
        """测试路径容差为零时的验证"""
        with pytest.raises(ValueError):
            TorqueProfile(max_torque=80.0, steering_response=0.8, path_tolerance=0.0)
    
    def test_torque_profile_is_valid_torque(self):
        """测试 is_valid_torque 方法"""
        profile = TorqueProfile(max_torque=80.0, steering_response=0.8, path_tolerance=0.05)
        assert profile.is_valid_torque(0.0) is True
        assert profile.is_valid_torque(40.0) is True
        assert profile.is_valid_torque(80.0) is True
        assert profile.is_valid_torque(100.0) is False


class TestMotionModeManagerSetMode:
    """MotionModeManager.setMode() 方法的单元测试"""
    
    def test_set_mode_to_seeded(self):
        """测试设置为播种模式"""
        manager = MotionModeManager()
        result = manager.setMode(OperationMode.SEEDED_MODE)
        assert result is True
        assert manager.getCurrentMode() == OperationMode.SEEDED_MODE
    
    def test_set_mode_to_cultivation(self):
        """测试设置为中耕模式"""
        manager = MotionModeManager()
        result = manager.setMode(OperationMode.CULTIVATION_MODE)
        assert result is True
        assert manager.getCurrentMode() == OperationMode.CULTIVATION_MODE
    
    def test_set_mode_same_mode(self):
        """测试设置相同的模式"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.SEEDED_MODE)
        result = manager.setMode(OperationMode.SEEDED_MODE)
        assert result is True
        assert manager.getCurrentMode() == OperationMode.SEEDED_MODE
    
    def test_set_mode_invalid_type(self):
        """测试设置无效的模式类型"""
        manager = MotionModeManager()
        with pytest.raises(TypeError):
            manager.setMode("invalid_mode")
    
    def test_set_mode_updates_target_speed(self):
        """测试设置模式时更新目标速度"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.SEEDED_MODE)
        assert manager.target_speed == 6.5
        
        manager.setMode(OperationMode.CULTIVATION_MODE)
        assert manager.target_speed == 3.5


class TestMotionModeManagerGetSpeedRange:
    """MotionModeManager.getSpeedRange() 方法的单元测试"""
    
    def test_get_speed_range_seeded_mode(self):
        """测试获取播种模式的速度范围"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.SEEDED_MODE)
        speed_range = manager.getSpeedRange()
        
        assert speed_range.min_speed == 5.0
        assert speed_range.max_speed == 8.0
        assert speed_range.target_speed == 6.5
    
    def test_get_speed_range_cultivation_mode(self):
        """测试获取中耕模式的速度范围"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.CULTIVATION_MODE)
        speed_range = manager.getSpeedRange()
        
        assert speed_range.min_speed == 2.0
        assert speed_range.max_speed == 5.0
        assert speed_range.target_speed == 3.5
    
    def test_get_speed_range_idle_mode(self):
        """测试获取空闲模式的速度范围"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.IDLE_MODE)
        speed_range = manager.getSpeedRange()
        
        assert speed_range.min_speed == 0.0
        assert speed_range.max_speed == 0.0
        assert speed_range.target_speed == 0.0


class TestMotionModeManagerGetTorqueProfile:
    """MotionModeManager.getTorqueProfile() 方法的单元测试"""
    
    def test_get_torque_profile_seeded_mode(self):
        """测试获取播种模式的扭矩配置"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.SEEDED_MODE)
        profile = manager.getTorqueProfile()
        
        assert profile.max_torque == 80.0
        assert profile.steering_response == 0.8
        assert profile.path_tolerance == 0.05
    
    def test_get_torque_profile_cultivation_mode(self):
        """测试获取中耕模式的扭矩配置"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.CULTIVATION_MODE)
        profile = manager.getTorqueProfile()
        
        assert profile.max_torque == 120.0
        assert profile.steering_response == 1.2
        assert profile.path_tolerance == 0.03
    
    def test_get_torque_profile_idle_mode(self):
        """测试获取空闲模式的扭矩配置"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.IDLE_MODE)
        profile = manager.getTorqueProfile()
        
        assert profile.max_torque == 0.0
        assert profile.steering_response == 0.0
        assert profile.path_tolerance == 0.0


class TestMotionModeManagerTransitionMode:
    """MotionModeManager.transitionMode() 方法的单元测试"""
    
    def test_transition_same_mode(self):
        """测试相同模式的切换"""
        manager = MotionModeManager()
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.SEEDED_MODE,
            0.0
        )
        assert success is True
        assert progress == 1.0
    
    def test_transition_seeded_to_cultivation(self):
        """测试从播种模式切换到中耕模式"""
        manager = MotionModeManager()
        manager.setMode(OperationMode.SEEDED_MODE)
        
        # 开始切换
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        assert success is True
        assert manager.isTransitionInProgress() is True
        assert 0 <= progress <= 1
    
    def test_transition_smooth_acceleration(self):
        """测试平滑加速过渡"""
        manager = MotionModeManager()
        
        # 从播种模式 (6.5 km/h) 切换到中耕模式 (3.5 km/h)
        # 速度差 = 3.5 - 6.5 = -3.0 km/h = -0.833 m/s
        # 最大加速度 = 0.5 m/s²
        # 最小切换时间 = 0.833 / 0.5 = 1.666 秒 = 1666 ms
        
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        assert success is True
        assert manager.isTransitionInProgress() is True
        
        # 在切换过程中，检查速度是否在合理范围内
        current_speed = manager.getCurrentSpeed()
        assert 3.5 <= current_speed <= 6.5
    
    def test_transition_progress_increases(self):
        """测试切换进度逐步增加"""
        manager = MotionModeManager()
        
        # 开始切换
        success1, progress1 = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        
        # 继续切换
        success2, progress2 = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            500.0
        )
        
        assert success1 is True
        assert success2 is True
        assert progress2 > progress1
    
    def test_transition_completes(self):
        """测试切换完成"""
        manager = MotionModeManager()
        
        # 开始切换
        manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        
        # 足够长的时间后，切换应该完成
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            5000.0  # 5 秒
        )
        
        assert success is True
        assert progress == 1.0
        assert manager.isTransitionInProgress() is False
        assert manager.getCurrentMode() == OperationMode.CULTIVATION_MODE
    
    def test_transition_invalid_mode_type(self):
        """测试无效的模式类型"""
        manager = MotionModeManager()
        with pytest.raises(TypeError):
            manager.transitionMode("invalid", OperationMode.SEEDED_MODE, 0.0)
    
    def test_transition_acceleration_constraint(self):
        """测试加速度约束"""
        manager = MotionModeManager()
        
        # 从播种模式 (6.5 km/h) 切换到中耕模式 (3.5 km/h)
        # 速度变化 = -3.0 km/h = -0.833 m/s
        # 最大加速度 = 0.5 m/s²
        
        manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        
        # 在 100ms 后
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            100.0
        )
        
        # 检查速度变化是否满足加速度约束
        # 最大速度变化 = 0.5 m/s² * 0.1 s = 0.05 m/s = 0.18 km/h
        current_speed = manager.getCurrentSpeed()
        speed_change = abs(6.5 - current_speed)
        max_allowed_change = MotionModeManager.MAX_ACCELERATION * 0.1 * 3.6  # 转换为 km/h
        
        assert speed_change <= max_allowed_change + 0.01  # 允许小的浮点误差


class TestMotionModeManagerIntegration:
    """MotionModeManager 的集成测试"""
    
    def test_complete_workflow_seeded_to_cultivation(self):
        """测试完整的播种到中耕模式切换工作流"""
        manager = MotionModeManager()
        
        # 1. 设置为播种模式
        assert manager.setMode(OperationMode.SEEDED_MODE) is True
        assert manager.getCurrentMode() == OperationMode.SEEDED_MODE
        
        speed_range = manager.getSpeedRange()
        assert speed_range.target_speed == 6.5
        
        profile = manager.getTorqueProfile()
        assert profile.max_torque == 80.0
        
        # 2. 开始切换到中耕模式
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        assert success is True
        assert manager.isTransitionInProgress() is True
        
        # 3. 完成切换
        success, progress = manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            5000.0
        )
        assert success is True
        assert progress == 1.0
        assert manager.getCurrentMode() == OperationMode.CULTIVATION_MODE
        
        # 4. 验证新模式的参数
        speed_range = manager.getSpeedRange()
        assert speed_range.target_speed == 3.5
        
        profile = manager.getTorqueProfile()
        assert profile.max_torque == 120.0
    
    def test_multiple_mode_switches(self):
        """测试多次模式切换"""
        manager = MotionModeManager()
        
        modes = [
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            OperationMode.IDLE_MODE,
            OperationMode.SEEDED_MODE
        ]
        
        for mode in modes:
            assert manager.setMode(mode) is True
            assert manager.getCurrentMode() == mode
    
    def test_validate_mode(self):
        """测试模式验证"""
        manager = MotionModeManager()
        
        assert manager.validateMode(OperationMode.SEEDED_MODE) is True
        assert manager.validateMode(OperationMode.CULTIVATION_MODE) is True
        assert manager.validateMode(OperationMode.IDLE_MODE) is True


class TestMotionModeManagerEdgeCases:
    """MotionModeManager 的边界情况测试"""
    
    def test_transition_with_zero_speed_difference(self):
        """测试速度差为零的切换"""
        manager = MotionModeManager()
        
        # 从空闲模式切换到空闲模式
        success, progress = manager.transitionMode(
            OperationMode.IDLE_MODE,
            OperationMode.IDLE_MODE,
            0.0
        )
        
        assert success is True
        assert progress == 1.0
    
    def test_get_current_speed_during_transition(self):
        """测试在切换过程中获取当前速度"""
        manager = MotionModeManager()
        
        manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        
        # 在切换过程中，当前速度应该在两个目标速度之间
        current_speed = manager.getCurrentSpeed()
        assert 3.5 <= current_speed <= 6.5
    
    def test_transition_progress_getter(self):
        """测试获取切换进度"""
        manager = MotionModeManager()
        
        manager.transitionMode(
            OperationMode.SEEDED_MODE,
            OperationMode.CULTIVATION_MODE,
            0.0
        )
        
        progress = manager.getTransitionProgress()
        assert 0 <= progress <= 1


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
