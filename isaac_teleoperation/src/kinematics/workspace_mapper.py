"""
笛卡尔空间工作空间映射模块

功能:
1. 计算机器人可达工作空间边界（蒙特卡洛采样）
2. 实现主动臂到被动臂的笛卡尔位姿映射（含尺寸缩放）
3. 工作空间自适应：超出范围时自动边界裁剪和平滑减速
4. 支持手动指定或自动计算工作空间边界

用法:
    mapper = WorkspaceMapper(scale_ratio=1.5, boundary_margin=0.05)

    # 计算工作空间（可选，如果配置文件指定自动计算）
    mapper.compute_workspace_bounds(follower_robot, ik_solver, sample_count=10000)

    # 映射位姿
    follower_pos, follower_quat = mapper.map_pose(leader_pos, leader_quat)
"""

import numpy as np
from typing import Tuple, Dict, Optional
from dataclasses import dataclass
from scipy.spatial.transform import Rotation


@dataclass
class WorkspaceBounds:
    """工作空间边界数据类"""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def __str__(self):
        return (f"Workspace Bounds:\n"
                f"  X: [{self.x_min:.3f}, {self.x_max:.3f}]\n"
                f"  Y: [{self.y_min:.3f}, {self.y_max:.3f}]\n"
                f"  Z: [{self.z_min:.3f}, {self.z_max:.3f}]")

    def contains(self, position: np.ndarray) -> bool:
        """检查位置是否在工作空间内"""
        x, y, z = position
        return (self.x_min <= x <= self.x_max and
                self.y_min <= y <= self.y_max and
                self.z_min <= z <= self.z_max)

    def distance_to_boundary(self, position: np.ndarray) -> float:
        """计算位置到边界的最小距离"""
        x, y, z = position

        distances = [
            x - self.x_min, self.x_max - x,
            y - self.y_min, self.y_max - y,
            z - self.z_min, self.z_max - z
        ]

        return min(max(distances, 0.0), 0.0) if min(distances) < 0 else min(distances)


class WorkspaceMapper:
    """笛卡尔空间工作空间映射器"""

    def __init__(
        self,
        scale_ratio: float = 1.5,
        boundary_margin: float = 0.05,
        enable_boundary_check: bool = True
    ):
        """
        初始化映射器

        Args:
            scale_ratio: 尺寸缩放比例（被动臂/主动臂）
            boundary_margin: 边界处的减速距离 (m)
            enable_boundary_check: 是否启用边界检查
        """
        self.scale_ratio = scale_ratio
        self.boundary_margin = boundary_margin
        self.enable_boundary_check = enable_boundary_check

        # 工作空间边界（被动臂）
        self.workspace_bounds: Optional[WorkspaceBounds] = None

        # 统计信息
        self.total_mappings = 0
        self.boundary_violations = 0

        print(f"✅ 工作空间映射器初始化完成")
        print(f"   缩放比例: 1:{scale_ratio}")
        print(f"   边界余量: {boundary_margin}m")

    def set_workspace_bounds(
        self,
        x_range: Tuple[float, float],
        y_range: Tuple[float, float],
        z_range: Tuple[float, float]
    ):
        """
        手动设置工作空间边界

        Args:
            x_range: X轴范围 (min, max)
            y_range: Y轴范围 (min, max)
            z_range: Z轴范围 (min, max)
        """
        self.workspace_bounds = WorkspaceBounds(
            x_min=x_range[0], x_max=x_range[1],
            y_min=y_range[0], y_max=y_range[1],
            z_min=z_range[0], z_max=z_range[1]
        )

        print(f"📐 工作空间边界已设置:")
        print(self.workspace_bounds)

    def compute_workspace_bounds(
        self,
        robot,
        ik_solver,
        sample_count: int = 10000,
        percentile: float = 95.0
    ) -> WorkspaceBounds:
        """
        通过蒙特卡洛采样计算工作空间边界

        Args:
            robot: Articulation对象
            ik_solver: IK求解器（用于正运动学）
            sample_count: 采样点数
            percentile: 边界百分位数（去除极端值）

        Returns:
            WorkspaceBounds对象
        """
        print(f"\n🔍 开始计算工作空间边界...")
        print(f"   采样点数: {sample_count}")
        print(f"   百分位数: {percentile}%")

        try:
            # 获取关节限位
            joint_limits = robot.get_dof_limits()
            lower_limits = joint_limits[0]
            upper_limits = joint_limits[1]
            num_joints = len(lower_limits)

            print(f"   关节数量: {num_joints}")

            # 随机采样关节配置
            positions = []

            for i in range(sample_count):
                # 生成随机关节角度
                random_joints = np.random.uniform(
                    lower_limits,
                    upper_limits
                )

                # 计算正运动学（末端位置）
                try:
                    # 这里需要调用IK求解器的正运动学功能
                    # 具体实现取决于Lula API
                    ee_position, _ = ik_solver.compute_forward_kinematics(random_joints)
                    positions.append(ee_position)
                except:
                    continue

                if (i + 1) % 1000 == 0:
                    print(f"   进度: {i+1}/{sample_count}")

            if len(positions) == 0:
                print("⚠️  未能采样到有效位置，使用默认边界")
                self.workspace_bounds = WorkspaceBounds(
                    x_min=-0.5, x_max=0.5,
                    y_min=-0.5, y_max=0.5,
                    z_min=0.0, z_max=1.0
                )
                return self.workspace_bounds

            positions = np.array(positions)

            # 计算边界（使用百分位数去除极端值）
            lower_percentile = (100 - percentile) / 2
            upper_percentile = 100 - lower_percentile

            x_min, x_max = np.percentile(positions[:, 0], [lower_percentile, upper_percentile])
            y_min, y_max = np.percentile(positions[:, 1], [lower_percentile, upper_percentile])
            z_min, z_max = np.percentile(positions[:, 2], [lower_percentile, upper_percentile])

            self.workspace_bounds = WorkspaceBounds(
                x_min=x_min, x_max=x_max,
                y_min=y_min, y_max=y_max,
                z_min=z_min, z_max=z_max
            )

            print(f"✅ 工作空间计算完成:")
            print(self.workspace_bounds)

            return self.workspace_bounds

        except Exception as e:
            print(f"❌ 工作空间计算失败: {e}")
            # 返回默认边界
            self.workspace_bounds = WorkspaceBounds(
                x_min=-0.5, x_max=0.5,
                y_min=-0.5, y_max=0.5,
                z_min=0.0, z_max=1.0
            )
            return self.workspace_bounds

    def map_pose(
        self,
        leader_position: np.ndarray,
        leader_orientation: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        映射主动臂位姿到被动臂位姿

        Args:
            leader_position: 主动臂末端位置 [x, y, z]
            leader_orientation: 主动臂末端姿态（四元数 [w, x, y, z]）

        Returns:
            (被动臂位置, 被动臂姿态)
        """
        self.total_mappings += 1

        # 1. 位置缩放
        follower_position = leader_position * self.scale_ratio

        # 2. 姿态保持不变（可以根据需求调整）
        follower_orientation = leader_orientation.copy()

        # 3. 边界检查和裁剪
        if self.enable_boundary_check and self.workspace_bounds is not None:
            follower_position, is_clamped = self._clamp_to_workspace(follower_position)

            if is_clamped:
                self.boundary_violations += 1

        return follower_position, follower_orientation

    def _clamp_to_workspace(
        self,
        position: np.ndarray
    ) -> Tuple[np.ndarray, bool]:
        """
        将位置裁剪到工作空间内

        Args:
            position: 原始位置

        Returns:
            (裁剪后位置, 是否发生裁剪)
        """
        if self.workspace_bounds is None:
            return position, False

        clamped = position.copy()
        is_clamped = False

        # X轴裁剪
        if clamped[0] < self.workspace_bounds.x_min:
            clamped[0] = self.workspace_bounds.x_min
            is_clamped = True
        elif clamped[0] > self.workspace_bounds.x_max:
            clamped[0] = self.workspace_bounds.x_max
            is_clamped = True

        # Y轴裁剪
        if clamped[1] < self.workspace_bounds.y_min:
            clamped[1] = self.workspace_bounds.y_min
            is_clamped = True
        elif clamped[1] > self.workspace_bounds.y_max:
            clamped[1] = self.workspace_bounds.y_max
            is_clamped = True

        # Z轴裁剪
        if clamped[2] < self.workspace_bounds.z_min:
            clamped[2] = self.workspace_bounds.z_min
            is_clamped = True
        elif clamped[2] > self.workspace_bounds.z_max:
            clamped[2] = self.workspace_bounds.z_max
            is_clamped = True

        return clamped, is_clamped

    def compute_velocity_scale_factor(self, position: np.ndarray) -> float:
        """
        计算基于边界距离的速度缩放因子

        在边界附近平滑减速，避免突然停止

        Args:
            position: 当前位置

        Returns:
            速度缩放因子 [0, 1]
        """
        if self.workspace_bounds is None or not self.enable_boundary_check:
            return 1.0

        # 计算到边界的距离
        distance = self.workspace_bounds.distance_to_boundary(position)

        # 在边界余量内线性减速
        if distance < self.boundary_margin:
            scale_factor = max(distance / self.boundary_margin, 0.1)  # 最低10%速度
            return scale_factor

        return 1.0

    def get_statistics(self) -> Dict[str, float]:
        """获取映射统计信息"""
        violation_rate = (self.boundary_violations / self.total_mappings * 100
                         if self.total_mappings > 0 else 0.0)

        return {
            "total_mappings": self.total_mappings,
            "boundary_violations": self.boundary_violations,
            "violation_rate_percent": violation_rate
        }

    def print_statistics(self):
        """打印统计信息"""
        stats = self.get_statistics()
        print(f"\n📊 工作空间映射统计:")
        print(f"   总映射次数: {stats['total_mappings']}")
        print(f"   边界违规: {stats['boundary_violations']}")
        print(f"   违规率: {stats['violation_rate_percent']:.2f}%")


# 单元测试
if __name__ == "__main__":
    print("🧪 工作空间映射器模块 - 单元测试\n")

    # 创建映射器
    mapper = WorkspaceMapper(scale_ratio=1.5, boundary_margin=0.05)

    # 手动设置工作空间边界
    mapper.set_workspace_bounds(
        x_range=(-0.6, 0.6),
        y_range=(-0.6, 0.6),
        z_range=(0.0, 0.9)
    )

    # 测试位姿映射
    print("\n🧪 测试1: 基础位姿映射")
    leader_pos = np.array([0.2, 0.0, 0.5])
    leader_quat = np.array([1.0, 0.0, 0.0, 0.0])

    follower_pos, follower_quat = mapper.map_pose(leader_pos, leader_quat)

    print(f"   主动臂位置: {leader_pos}")
    print(f"   被动臂位置: {follower_pos}")
    print(f"   缩放验证: {np.allclose(follower_pos, leader_pos * 1.5)}")

    # 测试边界裁剪
    print("\n🧪 测试2: 边界裁剪")
    leader_pos_out = np.array([0.5, 0.5, 0.8])  # 超出边界
    follower_pos_out, _ = mapper.map_pose(leader_pos_out, leader_quat)

    print(f"   主动臂位置: {leader_pos_out}")
    print(f"   映射后位置: {leader_pos_out * 1.5}")
    print(f"   裁剪后位置: {follower_pos_out}")

    # 测试速度缩放
    print("\n🧪 测试3: 边界处速度缩放")
    test_positions = [
        np.array([0.0, 0.0, 0.5]),  # 中心
        np.array([0.55, 0.0, 0.5]),  # 接近边界
        np.array([0.6, 0.0, 0.5]),  # 边界
    ]

    for pos in test_positions:
        scale = mapper.compute_velocity_scale_factor(pos)
        print(f"   位置 {pos} -> 速度缩放: {scale:.2f}")

    # 打印统计
    mapper.print_statistics()

    print("\n✅ 单元测试完成")
