"""
数据模型单元测试
"""

import pytest
import math
import sys
from pathlib import Path

# 添加src目录到Python路径
sys.path.insert(0, str(Path(__file__).parent.parent))

from src.chassis_motion_control.data_models import (
    MotionCommand,
    WheelState,
    Pose,
    TerrainData,
    OperationMode,
    TerrainType,
    SpeedRange,
    TorqueProfile,
    Trajectory,
)


class TestMotionCommand:
    """运动命令测试"""
    
    def test_valid_motion_command(self):
        """测试有效的运动命令"""
        cmd = MotionCommand(
            target_velocity=1.0,
            target_heading=math.pi / 2,
            steering_angle=0.5,
            timestamp=1000,
            motion_mode=OperationMode.SEEDED,
        )
        assert cmd.validate() is True
    
    def test_invalid_velocity(self):
        """测试无效的速度"""
        cmd = MotionCommand(
            target_velocity=3.0,  # 超过8 km/h
            target_heading=math.pi / 2,
            steering_angle=0.5,
            timestamp=1000,
            motion_mode=OperationMode.SEEDED,
        )
        assert cmd.validate() is False
    
    def test_invalid_steering_angle(self):
        """测试无效的转向角度"""
        cmd = MotionCommand(
            target_velocity=1.0,
            target_heading=math.pi / 2,
            steering_angle=2.0,  # 超过π/2
            timestamp=1000,
            motion_mode=OperationMode.SEEDED,
        )
        assert cmd.validate() is False


class TestWheelState:
    """轮子状态测试"""
    
    def test_valid_wheel_state(self):
        """测试有效的轮子状态"""
        state = WheelState(
            wheel_id=0,
            current_speed=100.0,
            target_speed=150.0,
            steering_angle=0.5,
            torque=50.0,
            wheel_load=1000.0,
            slip_ratio=0.1,
        )
        assert state.validate() is True
    
    def test_invalid_wheel_id(self):
        """测试无效的轮子ID"""
        state = WheelState(
            wheel_id=5,  # 超过3
            current_speed=100.0,
            target_speed=150.0,
            steering_angle=0.5,
            torque=50.0,
            wheel_load=1000.0,
            slip_ratio=0.1,
        )
        assert state.validate() is False
    
    def test_invalid_slip_ratio(self):
        """测试无效的打滑比例"""
        state = WheelState(
            wheel_id=0,
            current_speed=100.0,
            target_speed=150.0,
            steering_angle=0.5,
            torque=50.0,
            wheel_load=1000.0,
            slip_ratio=1.5,  # 超过1
        )
        assert state.validate() is False


class TestPose:
    """位置和姿态测试"""
    
    def test_valid_pose(self):
        """测试有效的位置和姿态"""
        pose = Pose(
            x=10.0,
            y=20.0,
            heading=math.pi / 4,
            timestamp=1000,
            confidence=0.95,
        )
        assert pose.validate() is True
    
    def test_invalid_confidence(self):
        """测试无效的置信度"""
        pose = Pose(
            x=10.0,
            y=20.0,
            heading=math.pi / 4,
            timestamp=1000,
            confidence=1.5,  # 超过1
        )
        assert pose.validate() is False


class TestTerrainData:
    """地形数据测试"""
    
    def test_valid_terrain_data(self):
        """测试有效的地形数据"""
        data = TerrainData(
            soil_moisture=50.0,
            soil_resistance=100.0,
            tilt_angle=0.1,
            tilt_direction=0.0,
            terrain_type=TerrainType.NORMAL,
        )
        assert data.validate() is True
    
    def test_invalid_soil_moisture(self):
        """测试无效的土壤含水量"""
        data = TerrainData(
            soil_moisture=150.0,  # 超过100
            soil_resistance=100.0,
            tilt_angle=0.1,
            tilt_direction=0.0,
            terrain_type=TerrainType.NORMAL,
        )
        assert data.validate() is False


class TestTrajectory:
    """轨迹测试"""
    
    def test_valid_trajectory(self):
        """测试有效的轨迹"""
        waypoints = [
            Pose(x=0.0, y=0.0, heading=0.0, timestamp=0, confidence=1.0),
            Pose(x=1.0, y=1.0, heading=math.pi / 4, timestamp=100, confidence=1.0),
            Pose(x=2.0, y=2.0, heading=math.pi / 2, timestamp=200, confidence=1.0),
        ]
        trajectory = Trajectory(waypoints=waypoints)
        assert trajectory.is_valid() is True
    
    def test_invalid_trajectory_too_few_points(self):
        """测试轨迹点数过少"""
        waypoints = [
            Pose(x=0.0, y=0.0, heading=0.0, timestamp=0, confidence=1.0),
        ]
        trajectory = Trajectory(waypoints=waypoints)
        assert trajectory.is_valid() is False


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
