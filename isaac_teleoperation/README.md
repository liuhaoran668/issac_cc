# IsaacSim 双臂遥操作仿真系统

<div align="center">

**基于NVIDIA Isaac Sim的高精度双臂遥操作系统**

[![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-4.2%2B-green)](https://developer.nvidia.com/isaac-sim)
[![Python](https://img.shields.io/badge/Python-3.10-blue)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)

</div>

---

## 📋 项目概述

本项目实现了一个基于Isaac Sim的双臂遥操作仿真系统，用于验证机械臂遥操作算法的可靠性。系统支持虚拟主动臂通过GUI控制，被动臂实时跟随，适用于7自由度机械臂。

### 核心特性

- ✅ **高精度跟随**: 位置误差 <2mm, 姿态误差 <1°
- ✅ **低延迟控制**: 端到端延迟 <50ms (目标 <30ms)
- ✅ **笛卡尔空间映射**: 支持1:1.5尺寸缩放
- ✅ **工作空间自适应**: 自动边界检测和平滑减速
- ✅ **速度缩放**: 实时可调速度倍率 (0.1x - 2.0x)
- ✅ **安全监控**: 关节限位、速度限制、边界检查
- ✅ **性能监控**: 实时延迟、误差统计和日志记录
- ✅ **直观GUI**: 6DOF笛卡尔滑动条控制 (1mm/0.1°精度)

---

## 🏗️ 系统架构

```
┌─────────────────────────────────────────┐
│   Omniverse UI (混合模式GUI)            │
│   ├─ 6DOF笛卡尔滑动条                   │
│   ├─ 速度倍率调节                        │
│   └─ 实时状态显示                        │
└──────────────┬──────────────────────────┘
               │ 用户输入
┌──────────────▼──────────────────────────┐
│   TeleoperationController (核心)        │
│   ├─ 工作空间映射 (1:1.5缩放)          │
│   ├─ Lula IK求解器 (<5ms)              │
│   ├─ 速度缩放器 (指数平滑)              │
│   ├─ 安全监控器                          │
│   └─ 性能监控器                          │
└──────────────┬──────────────────────────┘
               │ 关节角度指令
┌──────────────▼──────────────────────────┐
│   Isaac Sim Articulation (60Hz)         │
│   └─ 被动臂 (7-DOF机械臂)               │
└─────────────────────────────────────────┘
```

---

## 📦 项目结构

```
isaac_teleoperation/
├── README.md                          # 本文件
├── requirements.txt                   # Python依赖
├── config/
│   └── robot_config.yaml             # 机器人和系统配置
├── robots/
│   ├── leader_arm.urdf               # 主动臂URDF (用户提供)
│   └── follower_arm.urdf             # 被动臂URDF (用户提供)
├── src/
│   ├── main.py                       # 主程序入口
│   ├── robot_loader.py               # URDF加载器
│   ├── kinematics/
│   │   ├── workspace_mapper.py       # 工作空间映射
│   │   └── lula_solver.py            # Lula IK求解器
│   ├── controller/
│   │   ├── teleoperation_core.py     # 核心控制逻辑
│   │   ├── velocity_scaler.py        # 速度缩放
│   │   └── safety_monitor.py         # 安全监控
│   ├── gui/
│   │   └── teleoperation_window.py   # GUI界面
│   └── utils/
│       └── performance_monitor.py    # 性能监控
└── logs/                             # 性能日志 (自动生成)
```

---

## 🚀 快速开始

### 环境要求

- **操作系统**: Ubuntu 20.04/22.04 或 Windows 10/11
- **Isaac Sim**: 版本 4.2.0+
- **Python**: 3.10 (Isaac Sim内置)
- **GPU**: NVIDIA RTX 系列 (推荐 RTX 3060+)
- **内存**: 16GB+ RAM

### 安装步骤

#### 1. 安装Isaac Sim

从 [NVIDIA官网](https://developer.nvidia.com/isaac-sim) 下载并安装Isaac Sim。

```bash
# Ubuntu安装路径示例
~/.local/share/ov/pkg/isaac-sim-4.2.0/
```

#### 2. 克隆项目

```bash
cd /path/to/your/workspace
git clone <repository_url>
cd isaac_teleoperation
```

#### 3. 准备URDF文件

将您的7自由度机械臂URDF文件放入 `robots/` 目录:

```bash
robots/
├── leader_arm.urdf      # 主动臂
└── follower_arm.urdf    # 被动臂
```

#### 4. 配置系统参数

编辑 `config/robot_config.yaml`:

```yaml
robots:
  follower:
    urdf_path: "robots/follower_arm.urdf"  # 修改为您的URDF路径
    spawn_position: [0.0, 0.6, 0.0]
    end_effector_link: ""  # 留空自动检测，或手动指定

teleoperation:
  scale_ratio: 1.5  # 尺寸缩放比例
  max_linear_velocity: 0.5
  # ... 其他参数
```

#### 5. 安装Python依赖

使用Isaac Sim内置的Python:

```bash
# Linux
~/.local/share/ov/pkg/isaac-sim-*/python.sh -m pip install -r requirements.txt

# Windows
C:\Users\<Username>\AppData\Local\ov\pkg\isaac-sim-*\python.bat -m pip install -r requirements.txt
```

---

## 🎮 运行系统

### 方法1: 在Isaac Sim中直接运行（推荐）

1. 启动Isaac Sim
2. 打开 `Window -> Script Editor`
3. 加载并运行 `src/main.py`

### 方法2: 命令行运行

```bash
# Linux
~/.local/share/ov/pkg/isaac-sim-*/python.sh src/main.py

# Windows
C:\Users\<Username>\AppData\Local\ov\pkg\isaac-sim-*\python.bat src\main.py
```

### 使用流程

1. **系统启动**: 运行main.py后，系统会自动加载机器人和初始化各模块
2. **GUI操作**:
   - 使用6个滑动条调整主动臂位姿 (X, Y, Z, Roll, Pitch, Yaw)
   - 调节速度倍率 (0.1x - 2.0x)
3. **启动遥操作**: 点击 "▶️ 启动" 按钮
4. **观察跟随**: 被动臂将实时跟随虚拟主动臂运动
5. **监控性能**: 查看GUI状态面板和终端输出
6. **停止/重置**: 使用 "⏸️ 停止" 和 "🔄 重置" 按钮

---

## ⚙️ Lula配置生成

⚠️ **重要**: Lula IK求解器需要为您的机器人生成配置文件。

### 自动生成配置

```python
# 在Isaac Sim Script Editor中运行
from omni.isaac.motion_generation import interface_config_loader

# 从URDF生成配置
config = interface_config_loader.generate_config_from_urdf(
    urdf_path="robots/follower_arm.urdf",
    output_path="config/lula_config.yaml"
)
```

### 手动配置

如果自动生成失败，参考 [Lula官方文档](https://docs.isaacsim.omniverse.nvidia.com/latest/manipulators/manipulators_lula_kinematics.html) 手动创建配置文件。

---

## 📊 性能监控

### 实时监控指标

系统会实时监控以下指标:

- **延迟**: 控制循环端到端延迟 (目标: <50ms)
- **位置误差**: 被动臂末端与目标位置的偏差 (目标: <2mm)
- **姿态误差**: 末端姿态角度偏差 (目标: <1°)
- **IK成功率**: 逆运动学求解成功率 (目标: >95%)
- **安全违规**: 关节限位、速度超标等

### 日志记录

性能数据自动记录到 `logs/performance.csv`:

```csv
timestamp,frame,latency_ms,position_error_mm,orientation_error_deg
1234567890.123,1,25.3,1.5,0.8
...
```

可使用Python/Excel分析:

```python
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('logs/performance.csv')
plt.plot(df['latency_ms'])
plt.xlabel('Frame')
plt.ylabel('Latency (ms)')
plt.show()
```

---

## 🔧 配置参数说明

### 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `scale_ratio` | 1.5 | 尺寸缩放比例 (被动臂/主动臂) |
| `max_linear_velocity` | 0.5 m/s | 最大线速度 |
| `smoothing_factor` | 0.8 | 平滑系数 (0-1, 越大越平滑) |
| `boundary_margin` | 0.05 m | 边界处减速距离 |
| `max_iterations` | 150 | IK求解最大迭代次数 |
| `skip_ik_threshold` | 0.001 m | 跳过IK的运动阈值 |

完整参数说明见 `config/robot_config.yaml` 注释。

---

## 🐛 故障排除

### 常见问题

#### 1. URDF加载失败

**症状**: `❌ URDF文件不存在` 或 `❌ URDF解析失败`

**解决**:
- 检查URDF文件路径是否正确
- 确保URDF格式正确 (可用 `check_urdf` 验证)
- 检查mesh文件路径是否正确

#### 2. Lula IK求解器初始化失败

**症状**: `⚠️ 预定义配置不可用，需要手动配置Lula`

**解决**:
- 按照上文 "Lula配置生成" 部分生成配置文件
- 在 `robot_config.yaml` 中设置 `lula.config_path`

#### 3. 性能不达标 (延迟>50ms)

**原因**:
- IK求解时间过长
- 场景物体过多
- GPU性能不足

**优化方案**:
- 启用 `enable_warm_start: true`
- 调整 `skip_ik_threshold` 跳过小幅运动
- 降低GUI更新频率
- 简化场景

#### 4. 跟随不准确

**检查项**:
- 工作空间边界是否计算正确
- 尺寸缩放比例是否设置正确
- IK求解成功率是否 >95%
- 速度平滑系数是否过大

---

## 🔮 后续扩展

### 已预留接口

#### 1. 力反馈

```python
# 在 TeleoperationController 中
def register_force_feedback_callback(self, callback):
    """注册力反馈回调"""
    self.force_feedback_callback = callback

def get_contact_forces(self) -> np.ndarray:
    """获取被动臂接触力"""
    # 使用Isaac Sim接触传感器API
    pass
```

#### 2. 夹爪控制

修改 `robot_config.yaml` 添加夹爪配置,在控制器中添加夹爪指令通道。

#### 3. 双臂协同

扩展系统支持多个被动臂,实现多机器人协作。

### 规划功能

- [ ] 3D Gizmo可视化拖拽控制
- [ ] 工作空间边界3D可视化
- [ ] 轨迹录制和回放
- [ ] 碰撞检测和避障
- [ ] VR/AR设备集成
- [ ] 真机部署接口

---

## 📚 参考文档

- [Isaac Sim官方文档](https://docs.isaacsim.omniverse.nvidia.com/)
- [Lula运动学求解器](https://docs.isaacsim.omniverse.nvidia.com/latest/manipulators/manipulators_lula_kinematics.html)
- [URDF导入教程](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/import_urdf.html)
- [Omniverse UI文档](https://docs.omniverse.nvidia.com/kit/docs/omni.ui/latest/)

---

## 🤝 贡献指南

欢迎提交Issue和Pull Request!

### 开发环境

```bash
# 安装开发依赖
pip install pylint black pytest

# 代码格式化
black src/

# 运行测试
pytest tests/
```

---

## 📄 许可证

本项目采用 MIT 许可证 - 详见 [LICENSE](LICENSE) 文件

---

## 👨‍💻 作者

开发者: [您的名字]

如有问题,请通过以下方式联系:
- Email: your.email@example.com
- GitHub Issues: [项目Issues](https://github.com/yourusername/isaac_teleoperation/issues)

---

## 🙏 致谢

- NVIDIA Isaac Sim团队
- Lula运动学库
- 社区贡献者

---

<div align="center">

**⭐ 如果这个项目对您有帮助,请给个Star! ⭐**

Made with ❤️ and Isaac Sim

</div>
