"""
Omniverse UI遥操作控制面板（简化版）

功能:
1. 笛卡尔6DOF滑动条控制
2. 速度倍率调节
3. 实时状态显示
4. 启动/停止按钮

完整版GUI包含3D Gizmo将在后续完善

用法:
    window = TeleoperationWindow(controller)
    # 窗口会自动显示
"""

try:
    import omni.ui as ui
    OMNI_UI_AVAILABLE = True
except ImportError:
    print("⚠️  omni.ui未找到（开发模式）")
    OMNI_UI_AVAILABLE = False

import numpy as np
from scipy.spatial.transform import Rotation


class TeleoperationWindow:
    """遥操作控制窗口"""

    def __init__(self, controller, width=400, height=800):
        """
        初始化GUI窗口

        Args:
            controller: TeleoperationController实例
            width, height: 窗口尺寸
        """
        self.controller = controller

        # 当前笛卡尔位姿
        self.current_position = np.array([0.0, 0.0, 0.5])
        self.current_orientation_euler = np.array([0.0, 0.0, 0.0])  # roll, pitch, yaw (度)

        # 速度倍率
        self.velocity_scale = 1.0

        # GUI组件
        self.window = None
        self.sliders = {}
        self.status_labels = {}

        if OMNI_UI_AVAILABLE:
            self._build_window(width, height)
        else:
            print("⚠️  GUI在开发模式下不可用")

    def _build_window(self, width, height):
        """构建窗口"""
        self.window = ui.Window("机械臂遥操作控制台", width=width, height=height)

        with self.window.frame:
            with ui.VStack(spacing=10, style={"margin": 10}):
                # 标题
                ui.Label("🤖 双臂遥操作控制系统", height=30, style={"font_size": 18})
                ui.Spacer(height=10)

                # 状态显示区
                self._build_status_panel()
                ui.Spacer(height=10)

                # 笛卡尔控制区
                self._build_cartesian_panel()
                ui.Spacer(height=10)

                # 速度控制区
                self._build_velocity_panel()
                ui.Spacer(height=10)

                # 控制按钮
                self._build_control_buttons()

        print("✅ GUI窗口创建完成")

    def _build_status_panel(self):
        """构建状态显示面板"""
        with ui.CollapsableFrame("📊 系统状态", height=0):
            with ui.VStack(spacing=5):
                self.status_labels['running'] = ui.Label("状态: 未启动", height=20)
                self.status_labels['latency'] = ui.Label("延迟: -- ms", height=20)
                self.status_labels['position_error'] = ui.Label("位置误差: -- mm", height=20)
                self.status_labels['orientation_error'] = ui.Label("姿态误差: -- °", height=20)

    def _build_cartesian_panel(self):
        """构建笛卡尔6DOF控制面板"""
        with ui.CollapsableFrame("🎯 笛卡尔位姿控制", height=0, collapsed=False):
            with ui.VStack(spacing=8):
                # X, Y, Z 位置
                ui.Label("位置控制 (m):", height=20, style={"font_size": 14})

                self.sliders['x'] = self._create_slider(
                    "X", -0.6, 0.6, 0.0, 0.001,
                    lambda model: self._on_position_changed('x', model.get_value_as_float())
                )

                self.sliders['y'] = self._create_slider(
                    "Y", -0.6, 0.6, 0.0, 0.001,
                    lambda model: self._on_position_changed('y', model.get_value_as_float())
                )

                self.sliders['z'] = self._create_slider(
                    "Z", 0.0, 1.0, 0.5, 0.001,
                    lambda model: self._on_position_changed('z', model.get_value_as_float())
                )

                ui.Spacer(height=10)

                # Roll, Pitch, Yaw 姿态
                ui.Label("姿态控制 (度):", height=20, style={"font_size": 14})

                self.sliders['roll'] = self._create_slider(
                    "Roll", -180, 180, 0.0, 0.1,
                    lambda model: self._on_orientation_changed('roll', model.get_value_as_float())
                )

                self.sliders['pitch'] = self._create_slider(
                    "Pitch", -180, 180, 0.0, 0.1,
                    lambda model: self._on_orientation_changed('pitch', model.get_value_as_float())
                )

                self.sliders['yaw'] = self._create_slider(
                    "Yaw", -180, 180, 0.0, 0.1,
                    lambda model: self._on_orientation_changed('yaw', model.get_value_as_float())
                )

    def _build_velocity_panel(self):
        """构建速度控制面板"""
        with ui.CollapsableFrame("⚡ 速度控制", height=0):
            with ui.VStack(spacing=5):
                ui.Label("速度倍率:", height=20)

                with ui.HStack(height=30):
                    ui.Label("0.1x", width=40)
                    slider_model = ui.FloatSlider(min=0.1, max=2.0, step=0.1).model
                    slider_model.set_value(1.0)
                    slider_model.add_value_changed_fn(
                        lambda model: self._on_velocity_scale_changed(model.get_value_as_float())
                    )
                    ui.Label("2.0x", width=40)

                self.status_labels['velocity_scale'] = ui.Label("当前: 1.0x", height=20)

    def _build_control_buttons(self):
        """构建控制按钮"""
        with ui.HStack(spacing=10, height=40):
            ui.Button("▶️ 启动", clicked_fn=self._on_start_clicked, height=40)
            ui.Button("⏸️ 停止", clicked_fn=self._on_stop_clicked, height=40)
            ui.Button("🔄 重置", clicked_fn=self._on_reset_clicked, height=40)

    def _create_slider(self, label, min_val, max_val, default, step, callback):
        """创建滑动条"""
        with ui.HStack(height=25):
            ui.Label(f"{label}:", width=60)
            slider_model = ui.FloatSlider(min=min_val, max=max_val, step=step).model
            slider_model.set_value(default)
            slider_model.add_value_changed_fn(callback)
            ui.Label(f"{default:.3f}", width=80)

        return slider_model

    def _on_position_changed(self, axis, value):
        """位置滑动条回调"""
        if axis == 'x':
            self.current_position[0] = value
        elif axis == 'y':
            self.current_position[1] = value
        elif axis == 'z':
            self.current_position[2] = value

        self._update_controller_pose()

    def _on_orientation_changed(self, axis, value):
        """姿态滑动条回调"""
        if axis == 'roll':
            self.current_orientation_euler[0] = value
        elif axis == 'pitch':
            self.current_orientation_euler[1] = value
        elif axis == 'yaw':
            self.current_orientation_euler[2] = value

        self._update_controller_pose()

    def _on_velocity_scale_changed(self, value):
        """速度倍率回调"""
        self.velocity_scale = value
        self.controller.set_velocity_scale(value)
        self.status_labels['velocity_scale'].text = f"当前: {value:.1f}x"

    def _update_controller_pose(self):
        """更新控制器目标位姿"""
        # 欧拉角 -> 四元数
        r = Rotation.from_euler('xyz', self.current_orientation_euler, degrees=True)
        quat_xyzw = r.as_quat()  # [x, y, z, w]
        quat_wxyz = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])

        # 更新控制器
        self.controller.set_leader_pose(self.current_position, quat_wxyz)

    def _on_start_clicked(self):
        """启动按钮回调"""
        self.controller.start()
        self.status_labels['running'].text = "状态: ✅ 运行中"
        print("▶️ 启动遥操作")

    def _on_stop_clicked(self):
        """停止按钮回调"""
        self.controller.stop()
        self.status_labels['running'].text = "状态: ⏸️ 已停止"
        print("⏸️ 停止遥操作")

    def _on_reset_clicked(self):
        """重置按钮回调"""
        # 重置到初始位姿
        self.sliders['x'].set_value(0.0)
        self.sliders['y'].set_value(0.0)
        self.sliders['z'].set_value(0.5)
        self.sliders['roll'].set_value(0.0)
        self.sliders['pitch'].set_value(0.0)
        self.sliders['yaw'].set_value(0.0)
        print("🔄 位姿已重置")

    def update_status(self, stats):
        """更新状态显示（从外部调用）"""
        if not OMNI_UI_AVAILABLE:
            return

        self.status_labels['latency'].text = f"延迟: {stats.get('avg_latency_ms', 0):.2f} ms"
        self.status_labels['position_error'].text = f"位置误差: {stats.get('avg_position_error_mm', 0):.3f} mm"
        self.status_labels['orientation_error'].text = f"姿态误差: {stats.get('avg_orientation_error_deg', 0):.3f} °"


if __name__ == "__main__":
    print("🧪 GUI模块 - 开发模式\n")
    print("注意: 需要在Isaac Sim环境中运行\n")

    print("✅ TeleoperationWindow类定义完成")
    print("\n📝 GUI功能:")
    print("   - 6DOF笛卡尔滑动条 (1mm/0.1°精度)")
    print("   - 速度倍率调节 (0.1x - 2.0x)")
    print("   - 实时状态显示")
    print("   - 启动/停止/重置按钮")
    print("\n🚧 后续扩展:")
    print("   - 3D Gizmo交互拖拽")
    print("   - 工作空间可视化")
    print("   - 力反馈显示")
