"""
遥操作控制器核心模块

这是整个系统的核心，整合所有子模块：
- URDF加载
- 工作空间映射
- Lula IK求解
- 速度缩放
- 安全监控
- 性能监控

主控制循环运行在Isaac Sim的Physics Step回调中（60Hz）

用法:
    controller = TeleoperationController(config)
    controller.initialize()

    # 注册到Isaac Sim
    from omni.isaac.core.utils.stage import add_physics_callback_fn
    add_physics_callback_fn("teleoperation", controller.physics_step_callback)
"""

import time
import numpy as np
import yaml
from pathlib import Path
from typing import Dict, Optional

# 导入项目模块
import sys
sys.path.append(str(Path(__file__).parent.parent))

from robot_loader import RobotLoader
from kinematics.workspace_mapper import WorkspaceMapper
from kinematics.lula_solver import LulaIKSolver
from controller.velocity_scaler import VelocityScaler
from controller.safety_monitor import SafetyMonitor
from utils.performance_monitor import PerformanceMonitor

try:
    from omni.isaac.core.utils.stage import add_physics_callback_fn, get_current_stage
    from omni.isaac.core import World
    ISAAC_SIM_AVAILABLE = True
except ImportError:
    print("⚠️  Isaac Sim未找到（开发模式）")
    ISAAC_SIM_AVAILABLE = False


class TeleoperationController:
    """遥操作控制器核心"""

    def __init__(self, config_path: str):
        """
        初始化控制器

        Args:
            config_path: 配置文件路径 (robot_config.yaml)
        """
        print(f"\n{'='*60}")
        print(f"🚀 初始化遥操作控制器")
        print(f"{'='*60}\n")

        # 加载配置
        self.config = self._load_config(config_path)

        # 机器人对象
        self.leader_robot = None
        self.follower_robot = None

        # 核心模块
        self.robot_loader = None
        self.workspace_mapper = None
        self.ik_solver = None
        self.velocity_scaler = None
        self.safety_monitor = None
        self.performance_monitor = None

        # 控制状态
        self.is_initialized = False
        self.is_running = False
        self.frame_count = 0

        # 当前速度倍率（GUI可调）
        self.velocity_scale_factor = 1.0

        # 主动臂末端位姿（虚拟，从GUI获取）
        self.leader_target_position = None
        self.leader_target_orientation = None

        print(f"✅ 控制器实例创建完成\n")

    def _load_config(self, config_path: str) -> Dict:
        """加载配置文件"""
        print(f"📖 加载配置: {config_path}")

        try:
            with open(config_path, 'r', encoding='utf-8') as f:
                config = yaml.safe_load(f)

            print(f"✅ 配置加载成功\n")
            return config

        except Exception as e:
            print(f"❌ 配置加载失败: {e}")
            raise

    def initialize(self):
        """初始化所有模块"""
        print(f"\n🔧 开始初始化子模块...\n")

        try:
            # 1. 初始化机器人加载器
            print(f"[1/7] 初始化机器人加载器...")
            stage = get_current_stage() if ISAAC_SIM_AVAILABLE else None
            self.robot_loader = RobotLoader(stage)

            # 2. 加载机器人URDF
            print(f"\n[2/7] 加载机器人URDF...")
            self._load_robots()

            # 3. 初始化工作空间映射器
            print(f"\n[3/7] 初始化工作空间映射器...")
            self.workspace_mapper = WorkspaceMapper(
                scale_ratio=self.config['teleoperation']['scale_ratio'],
                boundary_margin=self.config['teleoperation']['workspace']['boundary_margin'],
                enable_boundary_check=True
            )

            # 设置或计算工作空间边界
            if self.config['teleoperation']['workspace']['auto_compute']:
                print(f"   将在运行时自动计算工作空间...")
            else:
                bounds = self.config['teleoperation']['workspace']['manual_bounds']
                self.workspace_mapper.set_workspace_bounds(
                    x_range=(bounds['x'][0], bounds['x'][1]),
                    y_range=(bounds['y'][0], bounds['y'][1]),
                    z_range=(bounds['z'][0], bounds['z'][1])
                )

            # 4. 初始化IK求解器
            print(f"\n[4/7] 初始化Lula IK求解器...")
            follower_ee_link = (self.config['robots']['follower']['end_effector_link'] or
                               self.robot_loader.get_end_effector_link(self.follower_robot))

            self.ik_solver = LulaIKSolver(
                robot=self.follower_robot,
                end_effector_link=follower_ee_link,
                config_path=self.config['lula']['config_path'],
                max_iterations=self.config['lula']['max_iterations'],
                enable_warm_start=self.config['lula']['enable_warm_start'],
                skip_ik_threshold=self.config['lula']['skip_ik_threshold']
            )

            # 5. 初始化速度缩放器
            print(f"\n[5/7] 初始化速度缩放器...")
            self.velocity_scaler = VelocityScaler(
                max_linear_velocity=self.config['teleoperation']['max_linear_velocity'],
                max_angular_velocity=self.config['teleoperation']['max_angular_velocity'],
                smoothing_factor=self.config['teleoperation']['smoothing_factor']
            )

            # 6. 初始化安全监控
            print(f"\n[6/7] 初始化安全监控...")
            self.safety_monitor = SafetyMonitor(
                robot=self.follower_robot,
                enable_joint_limits=self.config['safety']['enable_joint_limits'],
                enable_velocity_limits=self.config['safety']['enable_velocity_limits'],
                enable_workspace_limits=self.config['safety']['enable_workspace_limits'],
                enable_collision_detection=self.config['safety']['enable_collision_detection'],
                joint_limit_margin=self.config['safety']['joint_limit_margin']
            )

            # 设置工作空间边界到安全监控
            if self.workspace_mapper.workspace_bounds:
                self.safety_monitor.set_workspace_bounds(
                    self.workspace_mapper.workspace_bounds
                )

            # 7. 初始化性能监控
            print(f"\n[7/7] 初始化性能监控...")
            self.performance_monitor = PerformanceMonitor(
                target_latency_ms=self.config['performance']['target_latency_ms'],
                target_position_error_mm=self.config['performance']['target_position_error_mm'],
                target_orientation_error_deg=self.config['performance']['target_orientation_error_deg'],
                enable_logging=self.config['performance']['enable_logging'],
                log_path=self.config['performance']['log_path']
            )

            self.is_initialized = True

            print(f"\n{'='*60}")
            print(f"✅ 所有模块初始化完成")
            print(f"{'='*60}\n")

        except Exception as e:
            print(f"\n❌ 初始化失败: {e}")
            import traceback
            traceback.print_exc()
            raise

    def _load_robots(self):
        """加载主动臂和被动臂"""
        # 加载被动臂（实际机器人）
        follower_config = self.config['robots']['follower']
        self.follower_robot = self.robot_loader.load_urdf(
            urdf_path=follower_config['urdf_path'],
            position=follower_config['spawn_position'],
            name="follower_arm",
            fix_base=True
        )

        if self.follower_robot:
            self.robot_loader.print_robot_info(self.follower_robot, "被动臂")

        # 主动臂是虚拟的，从GUI获取目标位姿
        # 不需要加载URDF，只需要初始化目标位姿
        self.leader_target_position = np.array([0.0, 0.0, 0.5])
        self.leader_target_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # w, x, y, z

        print(f"✅ 虚拟主动臂初始化完成（GUI控制）")

    def physics_step_callback(self, dt: float):
        """
        物理步骤回调（60Hz）

        这是主控制循环，每个物理帧调用一次

        Args:
            dt: 时间步长 (s)
        """
        if not self.is_initialized or not self.is_running:
            return

        self.frame_count += 1

        # 开始性能计时
        start_time = time.perf_counter()

        try:
            # 1. 获取主动臂目标位姿（从GUI）
            leader_pos = self.leader_target_position
            leader_quat = self.leader_target_orientation

            # 2. 工作空间映射（含尺寸缩放）
            follower_target_pos, follower_target_quat = self.workspace_mapper.map_pose(
                leader_pos,
                leader_quat
            )

            # 3. 计算边界处速度缩放
            workspace_scale = self.workspace_mapper.compute_velocity_scale_factor(
                follower_target_pos
            )

            # 4. IK求解（笛卡尔 -> 关节角度）
            current_joints = self.follower_robot.get_joint_positions()

            target_joints, ik_success = self.ik_solver.solve_ik(
                target_position=follower_target_pos,
                target_orientation=follower_target_quat,
                current_joints=current_joints
            )

            if not ik_success or target_joints is None:
                # IK失败，保持当前姿态
                self.performance_monitor.log_ik_failure()
                return

            # 5. 速度缩放和平滑
            smoothed_joints = self.velocity_scaler.scale_velocity(
                target_joints=target_joints,
                current_joints=current_joints,
                dt=dt,
                velocity_scale=self.velocity_scale_factor,
                workspace_scale=workspace_scale
            )

            # 6. 安全检查
            is_safe, violations = self.safety_monitor.check_safety(
                target_joints=smoothed_joints,
                current_joints=current_joints,
                dt=dt
            )

            if not is_safe:
                print(f"⚠️  安全违规: {violations}")
                # 裁剪到安全范围
                smoothed_joints = self.safety_monitor.clamp_to_joint_limits(smoothed_joints)

            # 7. 执行运动
            self.follower_robot.set_joint_positions(smoothed_joints)

            # 8. 性能监控
            elapsed_time = (time.perf_counter() - start_time) * 1000  # ms

            # 计算误差（需要正运动学）
            actual_pos, actual_quat = self.ik_solver.compute_forward_kinematics(smoothed_joints)

            if actual_pos is not None:
                position_error = np.linalg.norm(actual_pos - follower_target_pos) * 1000  # mm
                # 姿态误差计算（四元数）
                orientation_error = self._compute_orientation_error(actual_quat, follower_target_quat)
            else:
                position_error = 0.0
                orientation_error = 0.0

            self.performance_monitor.log_frame(
                latency_ms=elapsed_time,
                position_error_mm=position_error,
                orientation_error_deg=orientation_error
            )

            # 每秒打印一次统计
            if self.frame_count % 60 == 0:
                self.print_status()

        except Exception as e:
            print(f"❌ 控制循环异常: {e}")
            import traceback
            traceback.print_exc()

    def _compute_orientation_error(
        self,
        quat1: np.ndarray,
        quat2: np.ndarray
    ) -> float:
        """
        计算两个四元数之间的角度误差

        Args:
            quat1, quat2: 四元数 [w, x, y, z]

        Returns:
            角度误差 (度)
        """
        try:
            from scipy.spatial.transform import Rotation

            r1 = Rotation.from_quat([quat1[1], quat1[2], quat1[3], quat1[0]])  # scipy使用xyzw
            r2 = Rotation.from_quat([quat2[1], quat2[2], quat2[3], quat2[0]])

            # 相对旋转
            r_diff = r1.inv() * r2

            # 转换为角度
            angle = np.linalg.norm(r_diff.as_rotvec())
            return np.rad2deg(angle)

        except:
            return 0.0

    def set_leader_pose(self, position: np.ndarray, orientation: np.ndarray):
        """
        设置虚拟主动臂目标位姿（从GUI调用）

        Args:
            position: 位置 [x, y, z]
            orientation: 姿态（四元数 [w, x, y, z]）
        """
        self.leader_target_position = position.copy()
        self.leader_target_orientation = orientation.copy()

    def set_velocity_scale(self, scale: float):
        """设置速度倍率（从GUI调用）"""
        self.velocity_scale_factor = np.clip(scale, 0.1, 2.0)

    def start(self):
        """启动控制循环"""
        if not self.is_initialized:
            print("❌ 控制器未初始化，请先调用initialize()")
            return

        self.is_running = True
        print(f"\n✅ 遥操作控制器已启动")

    def stop(self):
        """停止控制循环"""
        self.is_running = False
        print(f"\n⏸️  遥操作控制器已停止")

    def print_status(self):
        """打印状态信息"""
        print(f"\n{'='*60}")
        print(f"📊 遥操作状态 (Frame {self.frame_count})")
        print(f"{'='*60}")

        # 性能统计
        perf_stats = self.performance_monitor.get_statistics()
        print(f"\n⏱️  性能:")
        print(f"   平均延迟: {perf_stats['avg_latency_ms']:.2f}ms")
        print(f"   平均位置误差: {perf_stats['avg_position_error_mm']:.3f}mm")
        print(f"   平均姿态误差: {perf_stats['avg_orientation_error_deg']:.3f}°")

        # IK统计
        ik_stats = self.ik_solver.get_statistics()
        print(f"\n🔧 IK求解:")
        print(f"   成功率: {ik_stats['success_rate_percent']:.1f}%")
        print(f"   平均时间: {ik_stats['average_solve_time_ms']:.3f}ms")

        # 安全统计
        safety_stats = self.safety_monitor.get_statistics()
        print(f"\n🛡️  安全监控:")
        print(f"   违规率: {safety_stats['violation_rate_percent']:.2f}%")

        print(f"{'='*60}\n")

    def print_final_report(self):
        """打印最终报告"""
        print(f"\n{'='*80}")
        print(f"📋 遥操作最终报告")
        print(f"{'='*80}\n")

        print(f"总帧数: {self.frame_count}")

        self.performance_monitor.print_statistics()
        self.ik_solver.print_statistics()
        self.workspace_mapper.print_statistics()
        self.safety_monitor.print_statistics()

        print(f"{'='*80}\n")


# 开发模式测试
if __name__ == "__main__":
    print("🧪 遥操作控制器模块 - 开发模式\n")
    print("注意: 需要在Isaac Sim环境中运行\n")

    # 模拟配置
    config = {
        'robots': {
            'leader': {'urdf_path': 'robots/leader.urdf', 'spawn_position': [0, -0.6, 0], 'end_effector_link': ''},
            'follower': {'urdf_path': 'robots/follower.urdf', 'spawn_position': [0, 0.6, 0], 'end_effector_link': ''}
        },
        'teleoperation': {
            'scale_ratio': 1.5,
            'max_linear_velocity': 0.5,
            'max_angular_velocity': 1.0,
            'smoothing_factor': 0.8,
            'workspace': {'auto_compute': False, 'boundary_margin': 0.05, 'manual_bounds': {'x': [-0.5, 0.5], 'y': [-0.5, 0.5], 'z': [0, 1]}}
        },
        'lula': {'config_path': '', 'max_iterations': 150, 'enable_warm_start': True, 'skip_ik_threshold': 0.001},
        'safety': {'enable_joint_limits': True, 'enable_velocity_limits': True, 'enable_workspace_limits': True, 'enable_collision_detection': False, 'joint_limit_margin': 0.05},
        'performance': {'target_latency_ms': 50, 'target_position_error_mm': 2.0, 'target_orientation_error_deg': 1.0, 'enable_logging': True, 'log_path': 'logs/performance.csv'}
    }

    print("✅ TeleoperationController类定义完成")
    print("\n📝 主要功能:")
    print("   - 整合所有子模块")
    print("   - 60Hz主控制循环")
    print("   - 实时性能监控")
    print("   - 安全检查和保护")
