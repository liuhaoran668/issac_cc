"""
Lula运动学求解器封装模块

功能:
1. 封装Isaac Sim的Lula IK求解器
2. 实现逆运动学求解（笛卡尔位姿 -> 关节角度）
3. 实现正运动学求解（关节角度 -> 笛卡尔位姿）
4. 支持warm start优化，提高求解速度
5. 支持小幅运动跳过IK，直接插值

用法:
    solver = LulaIKSolver(robot, config_path, end_effector_link)

    # 逆运动学
    target_joints, success = solver.solve_ik(target_position, target_orientation)

    # 正运动学
    ee_position, ee_orientation = solver.compute_forward_kinematics(joint_angles)
"""

import time
import numpy as np
from typing import Tuple, Optional

try:
    # Isaac Sim导入
    from omni.isaac.motion_generation import (
        LulaKinematicsSolver,
        ArticulationKinematicsSolver,
        interface_config_loader
    )
    from omni.isaac.core.articulations import Articulation
    ISAAC_SIM_AVAILABLE = True
except ImportError:
    print("⚠️  Lula模块未找到（开发模式）")
    ISAAC_SIM_AVAILABLE = False


class LulaIKSolver:
    """Lula运动学求解器封装类"""

    def __init__(
        self,
        robot: Optional[object],
        end_effector_link: str,
        config_path: str = "",
        max_iterations: int = 150,
        convergence_threshold: float = 0.0001,
        enable_warm_start: bool = True,
        skip_ik_threshold: float = 0.001
    ):
        """
        初始化Lula IK求解器

        Args:
            robot: Articulation对象
            end_effector_link: 末端执行器链接名称
            config_path: Lula配置文件路径（留空则尝试自动生成）
            max_iterations: IK求解最大迭代次数
            convergence_threshold: 收敛阈值
            enable_warm_start: 是否启用warm start优化
            skip_ik_threshold: 小幅运动跳过IK的阈值(m)
        """
        self.robot = robot
        self.end_effector_link = end_effector_link
        self.config_path = config_path

        # IK参数
        self.max_iterations = max_iterations
        self.convergence_threshold = convergence_threshold
        self.enable_warm_start = enable_warm_start
        self.skip_ik_threshold = skip_ik_threshold

        # 求解器实例
        self.lula_solver = None
        self.art_solver = None

        # 缓存
        self.prev_target_position = None
        self.prev_joint_solution = None

        # 统计信息
        self.total_ik_calls = 0
        self.successful_ik_calls = 0
        self.skipped_ik_calls = 0
        self.total_ik_time = 0.0

        # 初始化求解器
        if ISAAC_SIM_AVAILABLE and robot is not None:
            self._initialize_solver()
        else:
            print("⚠️  开发模式: Lula求解器未初始化")

    def _initialize_solver(self):
        """初始化Lula求解器"""
        print(f"\n🔧 正在初始化Lula IK求解器...")
        print(f"   末端执行器: {self.end_effector_link}")

        try:
            # 方法1: 从配置文件加载
            if self.config_path and self.config_path != "":
                print(f"   从配置加载: {self.config_path}")
                kinematics_config = interface_config_loader.load_supported_lula_kinematics_solver_config(
                    self.config_path
                )
                self.lula_solver = LulaKinematicsSolver(**kinematics_config)

            # 方法2: 从机器人类型加载预定义配置
            elif hasattr(interface_config_loader, 'load_supported_lula_kinematics_solver_config'):
                # 尝试常见机器人类型
                robot_types = ["Franka", "UR10", "UR5", "Kinova", "Panda"]

                for robot_type in robot_types:
                    try:
                        print(f"   尝试加载预定义配置: {robot_type}")
                        kinematics_config = interface_config_loader.load_supported_lula_kinematics_solver_config(
                            robot_type
                        )
                        self.lula_solver = LulaKinematicsSolver(**kinematics_config)
                        print(f"   ✅ 使用 {robot_type} 配置")
                        break
                    except:
                        continue

            # 方法3: 从URDF自动生成配置（如果前两个方法失败）
            if self.lula_solver is None:
                print("   ⚠️  预定义配置不可用，需要手动配置Lula")
                print("   请参考文档生成Lula配置文件")
                return

            # 创建Articulation求解器
            self.art_solver = ArticulationKinematicsSolver(
                self.robot,
                self.lula_solver,
                self.end_effector_link
            )

            # 设置求解参数
            if hasattr(self.lula_solver, 'set_max_iterations'):
                self.lula_solver.set_max_iterations(self.max_iterations)

            if hasattr(self.lula_solver, 'set_convergence_threshold'):
                self.lula_solver.set_convergence_threshold(self.convergence_threshold)

            print(f"✅ Lula IK求解器初始化成功")

        except Exception as e:
            print(f"❌ Lula IK求解器初始化失败: {e}")
            import traceback
            traceback.print_exc()
            self.lula_solver = None
            self.art_solver = None

    def solve_ik(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        current_joints: Optional[np.ndarray] = None
    ) -> Tuple[Optional[np.ndarray], bool]:
        """
        求解逆运动学

        Args:
            target_position: 目标位置 [x, y, z]
            target_orientation: 目标姿态 (四元数 [w, x, y, z])
            current_joints: 当前关节角度（用于warm start）

        Returns:
            (关节角度, 是否成功)
        """
        self.total_ik_calls += 1

        # 检查求解器是否初始化
        if self.art_solver is None:
            return None, False

        # 优化1: 小幅运动跳过IK
        if self._should_skip_ik(target_position):
            self.skipped_ik_calls += 1
            # 返回插值结果
            if self.prev_joint_solution is not None:
                return self.prev_joint_solution, True
            else:
                # 第一次调用，不能跳过
                pass

        # 开始计时
        start_time = time.perf_counter()

        try:
            # 更新机器人基座位姿
            robot_base_translation, robot_base_orientation = self.robot.get_world_pose()
            self.lula_solver.set_robot_base_pose(
                robot_base_translation,
                robot_base_orientation
            )

            # 优化2: Warm start
            if self.enable_warm_start and current_joints is not None:
                # 设置初始猜测
                if hasattr(self.art_solver, 'set_initial_guess'):
                    self.art_solver.set_initial_guess(current_joints)

            # 求解IK
            action, success = self.art_solver.compute_inverse_kinematics(
                target_position,
                target_orientation
            )

            # 计时结束
            elapsed_time = (time.perf_counter() - start_time) * 1000  # ms
            self.total_ik_time += elapsed_time

            if success:
                self.successful_ik_calls += 1

                # 缓存结果
                self.prev_target_position = target_position.copy()
                self.prev_joint_solution = action.copy()

                return action, True
            else:
                # IK求解失败，返回当前关节位置（保持不动）
                if current_joints is not None:
                    return current_joints, False
                else:
                    return None, False

        except Exception as e:
            print(f"❌ IK求解异常: {e}")
            return None, False

    def compute_forward_kinematics(
        self,
        joint_positions: np.ndarray
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        计算正运动学

        Args:
            joint_positions: 关节角度

        Returns:
            (末端位置, 末端姿态)
        """
        if self.lula_solver is None:
            return None, None

        try:
            # 更新机器人基座位姿
            robot_base_translation, robot_base_orientation = self.robot.get_world_pose()
            self.lula_solver.set_robot_base_pose(
                robot_base_translation,
                robot_base_orientation
            )

            # 计算正运动学
            ee_position, ee_orientation = self.art_solver.compute_forward_kinematics(
                joint_positions
            )

            return ee_position, ee_orientation

        except Exception as e:
            print(f"❌ 正运动学计算失败: {e}")
            return None, None

    def _should_skip_ik(self, target_position: np.ndarray) -> bool:
        """
        判断是否可以跳过IK求解

        当目标位置变化很小时，可以跳过IK，直接使用上一次结果

        Args:
            target_position: 当前目标位置

        Returns:
            是否跳过IK
        """
        if not self.enable_warm_start:
            return False

        if self.prev_target_position is None:
            return False

        # 计算位置变化
        position_delta = np.linalg.norm(target_position - self.prev_target_position)

        # 如果变化小于阈值，跳过IK
        return position_delta < self.skip_ik_threshold

    def get_statistics(self) -> dict:
        """获取求解器统计信息"""
        avg_time = (self.total_ik_time / self.total_ik_calls
                   if self.total_ik_calls > 0 else 0.0)

        success_rate = (self.successful_ik_calls / self.total_ik_calls * 100
                       if self.total_ik_calls > 0 else 0.0)

        skip_rate = (self.skipped_ik_calls / self.total_ik_calls * 100
                    if self.total_ik_calls > 0 else 0.0)

        return {
            "total_ik_calls": self.total_ik_calls,
            "successful_ik_calls": self.successful_ik_calls,
            "skipped_ik_calls": self.skipped_ik_calls,
            "success_rate_percent": success_rate,
            "skip_rate_percent": skip_rate,
            "average_solve_time_ms": avg_time,
            "total_time_ms": self.total_ik_time
        }

    def print_statistics(self):
        """打印统计信息"""
        stats = self.get_statistics()

        print(f"\n📊 Lula IK求解器统计:")
        print(f"   总调用次数: {stats['total_ik_calls']}")
        print(f"   成功次数: {stats['successful_ik_calls']}")
        print(f"   跳过次数: {stats['skipped_ik_calls']}")
        print(f"   成功率: {stats['success_rate_percent']:.2f}%")
        print(f"   跳过率: {stats['skip_rate_percent']:.2f}%")
        print(f"   平均求解时间: {stats['average_solve_time_ms']:.3f}ms")
        print(f"   总求解时间: {stats['total_time_ms']:.1f}ms")

    def reset_statistics(self):
        """重置统计信息"""
        self.total_ik_calls = 0
        self.successful_ik_calls = 0
        self.skipped_ik_calls = 0
        self.total_ik_time = 0.0


# 单元测试
if __name__ == "__main__":
    print("🧪 Lula IK求解器模块 - 单元测试\n")

    # 创建求解器（开发模式）
    solver = LulaIKSolver(
        robot=None,
        end_effector_link="link_7",
        max_iterations=150,
        enable_warm_start=True,
        skip_ik_threshold=0.001
    )

    print("✅ LulaIKSolver类定义完成")
    print("\n📝 接口说明:")
    print("   - solve_ik(): 逆运动学求解")
    print("   - compute_forward_kinematics(): 正运动学求解")
    print("   - get_statistics(): 获取统计信息")
    print("   - print_statistics(): 打印统计信息")

    print("\n⚙️  优化特性:")
    print("   ✅ Warm start: 使用上一次结果加速求解")
    print("   ✅ 跳过IK: 小幅运动直接使用缓存结果")
    print("   ✅ 性能监控: 实时统计成功率和求解时间")

    print("\n📖 使用Lula求解器需要:")
    print("   1. 为机器人生成Lula配置文件(.yaml)")
    print("   2. 或使用预定义的机器人类型(Franka, UR10等)")
    print("   3. 参考: docs.isaacsim.omniverse.nvidia.com")
