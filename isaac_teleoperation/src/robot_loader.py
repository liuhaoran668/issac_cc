"""
URDF机器人加载模块

功能:
1. 加载主动臂和被动臂URDF文件到Isaac Sim场景
2. 自动检测末端执行器和基座链接
3. 获取关节限位和属性
4. 创建Articulation对象用于控制

用法:
    loader = RobotLoader(stage)
    leader = loader.load_urdf("robots/leader_arm.urdf", position=[0, -0.6, 0], name="leader")
    follower = loader.load_urdf("robots/follower_arm.urdf", position=[0, 0.6, 0], name="follower")

    ee_link = loader.get_end_effector_link(leader)
    limits = loader.get_joint_limits(leader)
"""

import os
from typing import Dict, List, Tuple, Optional
import numpy as np

try:
    # Isaac Sim导入
    from isaacsim.asset.importer.urdf import _urdf
    from omni.isaac.core.articulations import Articulation
    from omni.isaac.core.utils.stage import get_current_stage
    from pxr import UsdPhysics, UsdGeom, Usd
except ImportError:
    print("⚠️  Isaac Sim模块未找到，部分功能将不可用（开发模式）")
    # 开发模式的占位类
    class Articulation:
        pass


class RobotLoader:
    """URDF机器人加载器"""

    def __init__(self, stage=None):
        """
        初始化加载器

        Args:
            stage: USD Stage对象，如果为None则自动获取当前stage
        """
        self.stage = stage if stage else self._get_stage()
        self.urdf_interface = None
        self._init_urdf_interface()

    def _get_stage(self):
        """获取当前USD Stage"""
        try:
            return get_current_stage()
        except:
            print("⚠️  无法获取USD Stage（开发模式）")
            return None

    def _init_urdf_interface(self):
        """初始化URDF导入接口"""
        try:
            self.urdf_interface = _urdf.acquire_urdf_interface()
            print("✅ URDF接口初始化成功")
        except Exception as e:
            print(f"⚠️  URDF接口初始化失败: {e}")
            self.urdf_interface = None

    def load_urdf(
        self,
        urdf_path: str,
        position: List[float],
        name: str,
        orientation: Optional[List[float]] = None,
        fix_base: bool = True
    ) -> Optional[Articulation]:
        """
        加载URDF文件到场景

        Args:
            urdf_path: URDF文件路径（相对或绝对）
            position: 机器人基座位置 [x, y, z]
            name: 机器人名称（用于场景路径）
            orientation: 机器人基座方向 [w, x, y, z] 四元数，默认为[1, 0, 0, 0]
            fix_base: 是否固定基座

        Returns:
            Articulation对象，失败返回None
        """
        if self.urdf_interface is None:
            print("❌ URDF接口未初始化")
            return None

        # 检查文件是否存在
        if not os.path.exists(urdf_path):
            print(f"❌ URDF文件不存在: {urdf_path}")
            return None

        print(f"\n📦 正在加载URDF: {urdf_path}")
        print(f"   位置: {position}")
        print(f"   名称: {name}")

        try:
            # 创建导入配置
            import_config = _urdf.ImportConfig()
            import_config.merge_fixed_joints = False
            import_config.convex_decomp = False
            import_config.import_inertia_tensor = True
            import_config.fix_base = fix_base
            import_config.make_default_prim = False
            import_config.self_collision = False
            import_config.create_physics_scene = True
            import_config.distance_scale = 1.0

            # 设置默认方向
            if orientation is None:
                orientation = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z

            # 执行导入
            success, prim_path = self.urdf_interface.parse_urdf(
                urdf_path,
                import_config
            )

            if not success:
                print(f"❌ URDF解析失败")
                return None

            # 设置位置和方向
            prim = self.stage.GetPrimAtPath(prim_path)
            if prim:
                xform = UsdGeom.Xformable(prim)
                xform.ClearXformOpOrder()

                # 设置平移
                translate_op = xform.AddTranslateOp()
                translate_op.Set(tuple(position))

                # 设置旋转（四元数 -> 欧拉角）
                orient_op = xform.AddOrientOp()
                orient_op.Set(tuple(orientation))

            # 创建Articulation对象
            articulation = Articulation(
                prim_path=prim_path,
                name=name
            )

            print(f"✅ 成功加载机器人: {name}")
            print(f"   Prim路径: {prim_path}")

            return articulation

        except Exception as e:
            print(f"❌ 加载URDF失败: {e}")
            import traceback
            traceback.print_exc()
            return None

    def get_end_effector_link(self, robot: Articulation, hint: str = "") -> str:
        """
        获取末端执行器链接名称

        Args:
            robot: Articulation对象
            hint: 末端执行器名称提示（例如"link_7", "ee_link"）

        Returns:
            末端执行器链接名称
        """
        if hint:
            # 如果提供了提示，直接返回
            return hint

        try:
            # 获取所有链接
            links = robot.body_names

            if not links:
                print("⚠️  无法获取机器人链接列表")
                return ""

            # 启发式搜索末端执行器
            # 通常是最后一个链接，或者名称包含 "ee", "end", "tool", "tcp", "tip"
            ee_keywords = ["ee", "end", "tool", "tcp", "tip", "gripper", "hand"]

            for link in reversed(links):
                link_lower = link.lower()
                for keyword in ee_keywords:
                    if keyword in link_lower:
                        print(f"🎯 检测到末端执行器: {link}")
                        return link

            # 如果没找到关键词，返回最后一个链接
            ee_link = links[-1]
            print(f"🎯 使用最后一个链接作为末端执行器: {ee_link}")
            return ee_link

        except Exception as e:
            print(f"❌ 获取末端执行器失败: {e}")
            return ""

    def get_base_link(self, robot: Articulation, hint: str = "") -> str:
        """
        获取基座链接名称

        Args:
            robot: Articulation对象
            hint: 基座名称提示

        Returns:
            基座链接名称
        """
        if hint:
            return hint

        try:
            links = robot.body_names

            if not links:
                return ""

            # 基座通常是第一个链接，或名称包含 "base", "root"
            base_keywords = ["base", "root", "world"]

            for link in links:
                link_lower = link.lower()
                for keyword in base_keywords:
                    if keyword in link_lower:
                        print(f"🎯 检测到基座: {link}")
                        return link

            # 返回第一个链接
            base_link = links[0]
            print(f"🎯 使用第一个链接作为基座: {base_link}")
            return base_link

        except Exception as e:
            print(f"❌ 获取基座失败: {e}")
            return ""

    def get_joint_limits(self, robot: Articulation) -> Dict[str, Tuple[float, float]]:
        """
        获取所有关节的限位

        Args:
            robot: Articulation对象

        Returns:
            字典 {关节名: (最小值, 最大值)}
        """
        limits = {}

        try:
            joint_names = robot.dof_names
            joint_limits = robot.get_dof_limits()

            for i, name in enumerate(joint_names):
                lower = joint_limits[0][i]
                upper = joint_limits[1][i]
                limits[name] = (lower, upper)
                print(f"   关节 {name}: [{lower:.3f}, {upper:.3f}]")

            return limits

        except Exception as e:
            print(f"❌ 获取关节限位失败: {e}")
            return {}

    def get_joint_properties(self, robot: Articulation) -> Dict[str, Dict]:
        """
        获取关节属性信息

        Args:
            robot: Articulation对象

        Returns:
            字典，包含每个关节的详细属性
        """
        properties = {}

        try:
            joint_names = robot.dof_names
            num_dof = robot.num_dof

            print(f"\n🔧 机器人关节信息:")
            print(f"   总自由度: {num_dof}")

            for i, name in enumerate(joint_names):
                prop = {
                    "index": i,
                    "name": name,
                    "type": "revolute",  # 默认假设旋转关节
                }
                properties[name] = prop
                print(f"   [{i}] {name}")

            return properties

        except Exception as e:
            print(f"❌ 获取关节属性失败: {e}")
            return {}

    def print_robot_info(self, robot: Articulation, name: str = ""):
        """
        打印机器人详细信息

        Args:
            robot: Articulation对象
            name: 机器人名称
        """
        print(f"\n{'='*60}")
        print(f"🤖 机器人信息: {name}")
        print(f"{'='*60}")

        try:
            print(f"Prim路径: {robot.prim_path}")
            print(f"自由度数量: {robot.num_dof}")
            print(f"链接数量: {len(robot.body_names)}")

            print(f"\n📋 所有链接:")
            for i, link in enumerate(robot.body_names):
                print(f"   [{i}] {link}")

            print(f"\n🔧 所有关节:")
            self.get_joint_limits(robot)

            ee_link = self.get_end_effector_link(robot)
            base_link = self.get_base_link(robot)

            print(f"\n🎯 关键链接:")
            print(f"   基座: {base_link}")
            print(f"   末端执行器: {ee_link}")

        except Exception as e:
            print(f"❌ 打印机器人信息失败: {e}")

        print(f"{'='*60}\n")


# 开发模式测试
if __name__ == "__main__":
    print("🧪 URDF加载器模块 - 开发模式测试")
    print("注意: 需要在Isaac Sim环境中运行才能正常工作\n")

    # 创建加载器实例
    loader = RobotLoader()
    print("✅ RobotLoader类定义完成")
    print("📝 接口说明:")
    print("   - load_urdf(): 加载URDF文件")
    print("   - get_end_effector_link(): 获取末端执行器")
    print("   - get_joint_limits(): 获取关节限位")
    print("   - print_robot_info(): 打印机器人信息")
