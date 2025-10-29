"""
IsaacSim双臂遥操作系统 - 主程序入口

这是项目的主入口文件，在Isaac Sim中运行：
1. 方式1: Script Editor中直接运行此文件
2. 方式2: 命令行运行 isaac-sim-python main.py

使用说明:
1. 将主动臂和被动臂URDF文件放入 robots/ 目录
2. 修改 config/robot_config.yaml 中的路径和参数
3. 运行此文件启动系统
"""

import sys
import signal
from pathlib import Path

# 添加项目路径到sys.path
PROJECT_ROOT = Path(__file__).parent
sys.path.insert(0, str(PROJECT_ROOT / "src"))

try:
    from omni.isaac.core import World
    from omni.isaac.core.utils.stage import add_physics_callback_fn, remove_physics_callback_fn
    ISAAC_SIM_AVAILABLE = True
except ImportError:
    print("❌ Isaac Sim模块未找到")
    print("请在Isaac Sim环境中运行此脚本")
    sys.exit(1)

from controller.teleoperation_core import TeleoperationController
from gui.teleoperation_window import TeleoperationWindow


class TeleoperationApp:
    """遥操作应用主类"""

    def __init__(self, config_path: str):
        """
        初始化应用

        Args:
            config_path: 配置文件路径
        """
        print(f"\n{'='*80}")
        print(f"🚀 IsaacSim双臂遥操作系统")
        print(f"{'='*80}\n")

        self.config_path = config_path

        # Isaac Sim World
        self.world = None

        # 核心组件
        self.controller = None
        self.gui = None

        # 回调ID
        self.physics_callback_name = "teleoperation_physics_step"

        print(f"📍 项目路径: {PROJECT_ROOT}")
        print(f"📖 配置文件: {config_path}\n")

    def setup(self):
        """设置场景和组件"""
        print(f"🔧 开始设置场景...\n")

        # 1. 创建Isaac Sim World
        print(f"[1/4] 创建World...")
        self.world = World(stage_units_in_meters=1.0)
        self.world.scene.add_default_ground_plane()

        print(f"✅ World创建完成\n")

        # 2. 初始化遥操作控制器
        print(f"[2/4] 初始化遥操作控制器...")
        self.controller = TeleoperationController(self.config_path)
        self.controller.initialize()

        # 3. 创建GUI
        print(f"[3/4] 创建GUI界面...")
        self.gui = TeleoperationWindow(self.controller)

        # 4. 注册物理回调
        print(f"[4/4] 注册物理回调...")
        add_physics_callback_fn(
            self.physics_callback_name,
            self.controller.physics_step_callback
        )

        print(f"\n✅ 场景设置完成\n")
        print(f"{'='*80}")
        print(f"📢 系统就绪!")
        print(f"{'='*80}\n")
        print(f"💡 使用说明:")
        print(f"   1. 在GUI中调整滑动条控制主动臂位姿")
        print(f"   2. 点击 '▶️ 启动' 按钮开始遥操作")
        print(f"   3. 被动臂将实时跟随主动臂运动")
        print(f"   4. 使用速度倍率调节运动速度")
        print(f"   5. 点击 '⏸️ 停止' 暂停运动")
        print(f"\n⚠️  提示:")
        print(f"   - 首次运行需要生成Lula配置文件")
        print(f"   - 确保URDF文件路径正确")
        print(f"   - 查看终端输出获取详细信息")
        print(f"\n{'='*80}\n")

    def run(self):
        """运行主循环"""
        try:
            # 重置World
            self.world.reset()

            print(f"🏃 系统运行中...\n")
            print(f"按 Ctrl+C 退出\n")

            # 开始仿真
            # Isaac Sim的主循环由系统控制，这里只需要保持脚本运行
            # 实际的控制在physics_step_callback中执行

            # 等待用户操作
            signal.pause()

        except KeyboardInterrupt:
            print(f"\n⏹️  收到停止信号")
            self.shutdown()

        except Exception as e:
            print(f"\n❌ 运行时错误: {e}")
            import traceback
            traceback.print_exc()
            self.shutdown()

    def shutdown(self):
        """清理和退出"""
        print(f"\n🛑 正在关闭系统...")

        try:
            # 停止控制器
            if self.controller:
                self.controller.stop()
                self.controller.print_final_report()

            # 移除物理回调
            remove_physics_callback_fn(self.physics_callback_name)

            # 清理World
            if self.world:
                self.world.clear()

            print(f"✅ 系统已安全关闭\n")

        except Exception as e:
            print(f"⚠️  关闭时出错: {e}")


def main():
    """主函数"""
    # 配置文件路径
    config_path = PROJECT_ROOT / "config" / "robot_config.yaml"

    if not config_path.exists():
        print(f"❌ 配置文件不存在: {config_path}")
        print(f"请先创建配置文件")
        sys.exit(1)

    # 创建应用
    app = TeleoperationApp(str(config_path))

    # 设置场景
    app.setup()

    # 运行
    # 注意: 在Isaac Sim中，主循环由系统管理
    # 此脚本执行完后，物理回调会继续运行
    print(f"✅ 脚本执行完成，系统继续运行")
    print(f"💡 通过GUI控制机器人，观察终端输出获取性能数据\n")


if __name__ == "__main__":
    main()
