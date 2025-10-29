"""
速度缩放和平滑控制模块

功能:
1. 动态速度缩放：根据用户设置调整运动速度
2. 指数平滑滤波：消除抖动，实现平滑运动
3. 速度限制：防止过快运动导致不稳定
4. 加速度限制：实现渐进加速/减速

用法:
    scaler = VelocityScaler(
        max_linear_velocity=0.5,
        max_angular_velocity=1.0,
        smoothing_factor=0.8
    )

    # 每个控制周期调用
    smoothed_joints = scaler.scale_velocity(
        target_joints=target,
        current_joints=current,
        dt=0.016,  # 16ms @ 60Hz
        velocity_scale=1.0  # 用户可调节的速度倍率
    )
"""

import numpy as np
from typing import Optional


class VelocityScaler:
    """速度缩放和平滑控制器"""

    def __init__(
        self,
        max_linear_velocity: float = 0.5,
        max_angular_velocity: float = 1.0,
        smoothing_factor: float = 0.8,
        max_acceleration: float = 2.0
    ):
        """
        初始化速度缩放器

        Args:
            max_linear_velocity: 最大线速度 (m/s)
            max_angular_velocity: 最大角速度 (rad/s)
            smoothing_factor: 平滑系数 [0, 1], 越大越平滑但响应越慢
            max_acceleration: 最大加速度 (m/s²)
        """
        self.max_linear_velocity = max_linear_velocity
        self.max_angular_velocity = max_angular_velocity
        self.smoothing_factor = smoothing_factor
        self.max_acceleration = max_acceleration

        # 缓存上一帧的速度
        self.prev_velocity = None

        print(f"✅ 速度缩放器初始化完成")
        print(f"   最大线速度: {max_linear_velocity} m/s")
        print(f"   最大角速度: {max_angular_velocity} rad/s")
        print(f"   平滑系数: {smoothing_factor}")

    def scale_velocity(
        self,
        target_joints: np.ndarray,
        current_joints: np.ndarray,
        dt: float,
        velocity_scale: float = 1.0,
        workspace_scale: float = 1.0
    ) -> np.ndarray:
        """
        缩放和平滑关节速度

        Args:
            target_joints: 目标关节角度
            current_joints: 当前关节角度
            dt: 时间步长 (s)
            velocity_scale: 用户速度倍率 [0.1, 2.0]
            workspace_scale: 工作空间边界速度缩放 [0, 1]

        Returns:
            平滑后的关节角度
        """
        if dt <= 0:
            return current_joints

        # 1. 计算原始速度
        raw_velocity = (target_joints - current_joints) / dt

        # 2. 指数平滑滤波
        if self.prev_velocity is not None:
            smoothed_velocity = (
                self.smoothing_factor * self.prev_velocity +
                (1 - self.smoothing_factor) * raw_velocity
            )
        else:
            smoothed_velocity = raw_velocity

        # 3. 应用用户速度倍率
        scaled_velocity = smoothed_velocity * velocity_scale

        # 4. 应用工作空间边界缩放
        scaled_velocity = scaled_velocity * workspace_scale

        # 5. 速度限制
        # 假设前3个关节为线性运动，后4个为旋转
        # 实际应用中可能需要根据机器人结构调整
        for i in range(len(scaled_velocity)):
            max_vel = self.max_angular_velocity
            scaled_velocity[i] = np.clip(
                scaled_velocity[i],
                -max_vel,
                max_vel
            )

        # 6. 加速度限制（可选）
        if self.prev_velocity is not None and self.max_acceleration > 0:
            acceleration = (scaled_velocity - self.prev_velocity) / dt
            max_acc = self.max_acceleration

            for i in range(len(acceleration)):
                if abs(acceleration[i]) > max_acc:
                    # 限制加速度
                    sign = np.sign(acceleration[i])
                    scaled_velocity[i] = self.prev_velocity[i] + sign * max_acc * dt

        # 7. 更新缓存
        self.prev_velocity = scaled_velocity.copy()

        # 8. 计算新的关节位置
        new_joints = current_joints + scaled_velocity * dt

        return new_joints

    def reset(self):
        """重置内部状态"""
        self.prev_velocity = None

    def set_smoothing_factor(self, factor: float):
        """动态调整平滑系数"""
        self.smoothing_factor = np.clip(factor, 0.0, 1.0)

    def set_max_velocity(self, linear: float, angular: float):
        """动态调整最大速度"""
        self.max_linear_velocity = max(linear, 0.0)
        self.max_angular_velocity = max(angular, 0.0)
