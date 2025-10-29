"""
安全监控模块

功能:
1. 关节限位检查
2. 工作空间边界检查
3. 速度限制检查
4. 碰撞检测（可选）
5. 紧急停止机制

用法:
    monitor = SafetyMonitor(robot, config)

    # 每个控制周期检查
    is_safe, violations = monitor.check_safety(
        target_joints=target,
        current_joints=current,
        dt=0.016
    )

    if not is_safe:
        print(f"安全违规: {violations}")
"""

import numpy as np
from typing import Dict, List, Tuple, Optional


class SafetyMonitor:
    """安全监控器"""

    def __init__(
        self,
        robot=None,
        enable_joint_limits: bool = True,
        enable_velocity_limits: bool = True,
        enable_workspace_limits: bool = True,
        enable_collision_detection: bool = False,
        joint_limit_margin: float = 0.05,
        max_joint_velocity: float = 2.0
    ):
        """
        初始化安全监控器

        Args:
            robot: Articulation对象
            enable_joint_limits: 是否启用关节限位检查
            enable_velocity_limits: 是否启用速度限制检查
            enable_workspace_limits: 是否启用工作空间检查
            enable_collision_detection: 是否启用碰撞检测（性能开销大）
            joint_limit_margin: 关节限位安全余量 (rad)
            max_joint_velocity: 最大关节速度 (rad/s)
        """
        self.robot = robot
        self.enable_joint_limits = enable_joint_limits
        self.enable_velocity_limits = enable_velocity_limits
        self.enable_workspace_limits = enable_workspace_limits
        self.enable_collision_detection = enable_collision_detection

        self.joint_limit_margin = joint_limit_margin
        self.max_joint_velocity = max_joint_velocity

        # 关节限位
        self.joint_lower_limits = None
        self.joint_upper_limits = None

        # 工作空间边界（从WorkspaceMapper设置）
        self.workspace_bounds = None

        # 统计信息
        self.total_checks = 0
        self.total_violations = 0
        self.violation_types = {
            "joint_limit": 0,
            "velocity_limit": 0,
            "workspace_limit": 0,
            "collision": 0
        }

        # 初始化
        if robot is not None:
            self._load_joint_limits()

        print(f"✅ 安全监控器初始化完成")
        print(f"   关节限位检查: {'启用' if enable_joint_limits else '禁用'}")
        print(f"   速度限制检查: {'启用' if enable_velocity_limits else '禁用'}")
        print(f"   工作空间检查: {'启用' if enable_workspace_limits else '禁用'}")
        print(f"   碰撞检测: {'启用' if enable_collision_detection else '禁用'}")

    def _load_joint_limits(self):
        """加载关节限位"""
        try:
            joint_limits = self.robot.get_dof_limits()
            self.joint_lower_limits = joint_limits[0]
            self.joint_upper_limits = joint_limits[1]

            print(f"   关节数量: {len(self.joint_lower_limits)}")

        except Exception as e:
            print(f"⚠️  加载关节限位失败: {e}")

    def set_workspace_bounds(self, workspace_bounds):
        """设置工作空间边界（从WorkspaceMapper）"""
        self.workspace_bounds = workspace_bounds
        print(f"✅ 工作空间边界已设置到安全监控器")

    def check_safety(
        self,
        target_joints: np.ndarray,
        current_joints: Optional[np.ndarray] = None,
        dt: Optional[float] = None
    ) -> Tuple[bool, List[str]]:
        """
        综合安全检查

        Args:
            target_joints: 目标关节角度
            current_joints: 当前关节角度（用于速度检查）
            dt: 时间步长（用于速度检查）

        Returns:
            (是否安全, 违规列表)
        """
        self.total_checks += 1
        violations = []

        # 1. 关节限位检查
        if self.enable_joint_limits:
            is_within_limits, joint_violations = self.check_joint_limits(target_joints)
            if not is_within_limits:
                violations.extend(joint_violations)
                self.violation_types["joint_limit"] += 1

        # 2. 速度限制检查
        if self.enable_velocity_limits and current_joints is not None and dt is not None:
            is_velocity_safe, velocity_violations = self.check_velocity_limits(
                target_joints, current_joints, dt
            )
            if not is_velocity_safe:
                violations.extend(velocity_violations)
                self.violation_types["velocity_limit"] += 1

        # 3. 工作空间检查（需要正运动学）
        # 这部分在上层TeleoperationController中处理，因为需要IK求解器

        # 4. 碰撞检测（可选，性能开销大）
        if self.enable_collision_detection:
            has_collision = self.check_collision()
            if has_collision:
                violations.append("collision_detected")
                self.violation_types["collision"] += 1

        # 统计
        if len(violations) > 0:
            self.total_violations += 1

        is_safe = len(violations) == 0

        return is_safe, violations

    def check_joint_limits(
        self,
        joints: np.ndarray
    ) -> Tuple[bool, List[str]]:
        """
        检查关节限位

        Args:
            joints: 关节角度

        Returns:
            (是否在限位内, 违规关节列表)
        """
        if self.joint_lower_limits is None or self.joint_upper_limits is None:
            return True, []

        violations = []

        for i, (joint, lower, upper) in enumerate(
            zip(joints, self.joint_lower_limits, self.joint_upper_limits)
        ):
            # 应用安全余量
            safe_lower = lower + self.joint_limit_margin
            safe_upper = upper - self.joint_limit_margin

            if joint < safe_lower:
                violations.append(f"joint_{i}_below_limit")
            elif joint > safe_upper:
                violations.append(f"joint_{i}_above_limit")

        return len(violations) == 0, violations

    def check_velocity_limits(
        self,
        target_joints: np.ndarray,
        current_joints: np.ndarray,
        dt: float
    ) -> Tuple[bool, List[str]]:
        """
        检查关节速度限制

        Args:
            target_joints: 目标关节角度
            current_joints: 当前关节角度
            dt: 时间步长

        Returns:
            (速度是否安全, 违规关节列表)
        """
        if dt <= 0:
            return True, []

        violations = []

        # 计算速度
        velocity = (target_joints - current_joints) / dt

        for i, vel in enumerate(velocity):
            if abs(vel) > self.max_joint_velocity:
                violations.append(f"joint_{i}_velocity_exceeded")

        return len(violations) == 0, violations

    def check_collision(self) -> bool:
        """
        检查碰撞（占位实现）

        实际实现需要Isaac Sim的碰撞检测API

        Returns:
            是否发生碰撞
        """
        # TODO: 实现实际的碰撞检测
        # 使用Isaac Sim的contact sensor或collision检测API

        return False

    def clamp_to_joint_limits(self, joints: np.ndarray) -> np.ndarray:
        """
        将关节角度裁剪到限位内

        Args:
            joints: 原始关节角度

        Returns:
            裁剪后的关节角度
        """
        if self.joint_lower_limits is None or self.joint_upper_limits is None:
            return joints

        clamped = joints.copy()

        for i in range(len(joints)):
            safe_lower = self.joint_lower_limits[i] + self.joint_limit_margin
            safe_upper = self.joint_upper_limits[i] - self.joint_limit_margin

            clamped[i] = np.clip(clamped[i], safe_lower, safe_upper)

        return clamped

    def get_statistics(self) -> Dict:
        """获取安全监控统计信息"""
        violation_rate = (self.total_violations / self.total_checks * 100
                         if self.total_checks > 0 else 0.0)

        return {
            "total_checks": self.total_checks,
            "total_violations": self.total_violations,
            "violation_rate_percent": violation_rate,
            "violation_types": self.violation_types.copy()
        }

    def print_statistics(self):
        """打印统计信息"""
        stats = self.get_statistics()

        print(f"\n🛡️  安全监控统计:")
        print(f"   总检查次数: {stats['total_checks']}")
        print(f"   总违规次数: {stats['total_violations']}")
        print(f"   违规率: {stats['violation_rate_percent']:.2f}%")
        print(f"   违规类型:")
        for vtype, count in stats['violation_types'].items():
            print(f"      {vtype}: {count}")

    def reset_statistics(self):
        """重置统计信息"""
        self.total_checks = 0
        self.total_violations = 0
        self.violation_types = {k: 0 for k in self.violation_types.keys()}


# 单元测试
if __name__ == "__main__":
    print("🧪 安全监控模块 - 单元测试\n")

    # 创建监控器
    monitor = SafetyMonitor(
        robot=None,
        enable_joint_limits=True,
        enable_velocity_limits=True,
        joint_limit_margin=0.05,
        max_joint_velocity=2.0
    )

    # 模拟关节限位
    monitor.joint_lower_limits = np.array([-3.14, -2.0, -3.14, -2.0, -3.14, -2.0, -3.14])
    monitor.joint_upper_limits = np.array([3.14, 2.0, 3.14, 2.0, 3.14, 2.0, 3.14])

    print("\n🧪 测试1: 正常关节角度")
    normal_joints = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    is_safe, violations = monitor.check_safety(normal_joints)
    print(f"   安全: {is_safe}, 违规: {violations}")

    print("\n🧪 测试2: 超出限位")
    exceed_joints = np.array([4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    is_safe, violations = monitor.check_safety(exceed_joints)
    print(f"   安全: {is_safe}, 违规: {violations}")

    print("\n🧪 测试3: 速度过快")
    current = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    target = np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    is_safe, violations = monitor.check_safety(target, current, dt=0.01)  # 50 rad/s
    print(f"   安全: {is_safe}, 违规: {violations}")

    # 测试裁剪
    print("\n🧪 测试4: 关节限位裁剪")
    clamped = monitor.clamp_to_joint_limits(exceed_joints)
    print(f"   原始: {exceed_joints[0]:.3f}")
    print(f"   裁剪: {clamped[0]:.3f}")

    monitor.print_statistics()

    print("\n✅ 单元测试完成")
