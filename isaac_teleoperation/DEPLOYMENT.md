# Linux部署检查清单和故障排除指南

## 📋 部署前检查清单

### 1. 系统要求检查

- [ ] Ubuntu 20.04/22.04 或兼容系统
- [ ] NVIDIA GPU (RTX系列推荐)
- [ ] 16GB+ RAM
- [ ] 50GB+ 可用磁盘空间

**检查命令**:
```bash
# 检查GPU
nvidia-smi

# 检查内存
free -h

# 检查磁盘
df -h
```

### 2. Isaac Sim安装检查

- [ ] Isaac Sim 4.2.0+ 已安装
- [ ] Isaac Sim可以正常启动
- [ ] Python环境可用

**检查命令**:
```bash
# 查找Isaac Sim
ls ~/.local/share/ov/pkg/

# 测试Python
~/.local/share/ov/pkg/isaac-sim-*/python.sh --version
```

### 3. URDF文件准备

- [ ] 主动臂URDF文件已准备 (可选)
- [ ] 被动臂URDF文件已准备
- [ ] URDF文件格式正确
- [ ] 所有mesh文件可访问

**验证URDF**:
```bash
# 安装URDF检查工具
sudo apt install liburdfdom-tools

# 检查URDF
check_urdf robots/follower_arm.urdf
```

### 4. 项目文件完整性

- [ ] 所有源代码文件存在
- [ ] 配置文件存在
- [ ] requirements.txt存在

**检查命令**:
```bash
cd isaac_teleoperation

# 检查关键文件
ls -la src/main.py
ls -la config/robot_config.yaml
ls -la requirements.txt

# 检查Python模块
find src/ -name "*.py" | wc -l
```

---

## 🚀 部署步骤

### 步骤1: 克隆/复制项目

```bash
# 如果从Git克隆
git clone <repository_url>
cd isaac_teleoperation

# 或从Mac复制到Linux
scp -r /path/on/mac/isaac_teleoperation user@linux-host:/path/to/destination/
```

### 步骤2: 配置URDF路径

```bash
# 编辑配置文件
nano config/robot_config.yaml

# 修改这些行:
robots:
  follower:
    urdf_path: "robots/follower_arm.urdf"  # 您的URDF路径
    spawn_position: [0.0, 0.6, 0.0]
    end_effector_link: ""  # 留空自动检测
```

### 步骤3: 安装Python依赖

```bash
# 使用Isaac Sim的Python
~/.local/share/ov/pkg/isaac-sim-*/python.sh -m pip install -r requirements.txt

# 验证安装
~/.local/share/ov/pkg/isaac-sim-*/python.sh -c "import numpy, scipy, yaml; print('OK')"
```

### 步骤4: 生成Lula配置

在Isaac Sim Script Editor中运行:

```python
from omni.isaac.motion_generation import interface_config_loader

# 从URDF生成
config = interface_config_loader.generate_config_from_urdf(
    urdf_path="/full/path/to/robots/follower_arm.urdf",
    output_path="/full/path/to/config/lula_config.yaml"
)
print("Lula配置生成完成!")
```

然后更新 `robot_config.yaml`:
```yaml
lula:
  config_path: "config/lula_config.yaml"
```

### 步骤5: 测试运行

```bash
# 方法1: 使用启动脚本
./run.sh

# 方法2: 手动运行
~/.local/share/ov/pkg/isaac-sim-*/python.sh src/main.py
```

---

## 🐛 常见问题排查

### 问题1: Isaac Sim未找到

**症状**:
```
❌ 未找到Isaac Sim安装
```

**解决方案**:
```bash
# 手动指定路径
ISAAC_SIM_PATH=~/.local/share/ov/pkg/isaac-sim-4.2.0
export ISAAC_SIM_PATH

# 或在脚本中修改路径
nano run.sh  # 编辑ISAAC_SIM_PATH变量
```

### 问题2: 模块导入错误

**症状**:
```python
ImportError: No module named 'omni.isaac.core'
```

**原因**: 使用了系统Python而不是Isaac Sim的Python

**解决方案**:
```bash
# 始终使用Isaac Sim的Python
~/.local/share/ov/pkg/isaac-sim-*/python.sh src/main.py

# 不要使用
python3 src/main.py  # ❌ 错误!
```

### 问题3: URDF加载失败

**症状**:
```
❌ URDF文件不存在: robots/follower_arm.urdf
```

**检查项**:
```bash
# 1. 检查文件是否存在
ls -la robots/follower_arm.urdf

# 2. 检查文件权限
chmod 644 robots/follower_arm.urdf

# 3. 使用绝对路径 (在config/robot_config.yaml中)
urdf_path: "/home/username/isaac_teleoperation/robots/follower_arm.urdf"

# 4. 验证URDF格式
check_urdf robots/follower_arm.urdf
```

### 问题4: Lula配置错误

**症状**:
```
⚠️ 预定义配置不可用，需要手动配置Lula
```

**解决步骤**:
1. 在Isaac Sim GUI中打开Script Editor
2. 运行Lula配置生成脚本（见部署步骤4）
3. 检查生成的配置文件
4. 更新robot_config.yaml中的路径

**验证配置**:
```bash
# 检查配置文件
cat config/lula_config.yaml

# 应该包含以下内容:
# - robot_description
# - kinematics_config
# - urdf_path
```

### 问题5: GUI不显示

**症状**: 程序运行但看不到GUI窗口

**解决方案**:
```bash
# 1. 在Isaac Sim GUI中运行 (不是命令行)
# 2. 检查Window -> Extensions是否启用omni.ui
# 3. 查看Window菜单是否有"机械臂遥操作控制台"
```

### 问题6: 性能差/延迟高

**症状**: 延迟>100ms, 卡顿

**优化步骤**:
```yaml
# 在robot_config.yaml中调整:

# 1. 启用IK优化
lula:
  enable_warm_start: true
  skip_ik_threshold: 0.001  # 跳过小幅运动

# 2. 降低精度要求
performance:
  target_latency_ms: 80  # 放宽要求

# 3. 调整平滑系数
teleoperation:
  smoothing_factor: 0.9  # 更平滑,响应略慢

# 4. 禁用昂贵的检查
safety:
  enable_collision_detection: false
debug:
  enable_profiling: false
```

### 问题7: 跟随不准确

**症状**: 被动臂偏离目标位置>5mm

**检查项**:
```bash
# 1. 查看IK成功率
# 观察终端输出的"IK求解成功率"，应该>95%

# 2. 检查工作空间配置
# 确保工作空间边界正确计算

# 3. 验证尺寸缩放
# 在GUI中移动主动臂10cm，被动臂应移动15cm
```

---

## 📊 性能基准测试

运行系统60秒后,检查以下指标:

```
预期性能指标:
✅ 平均延迟: 20-30ms
✅ P95延迟: <50ms
✅ 平均位置误差: <2mm
✅ 平均姿态误差: <1°
✅ IK成功率: >95%
✅ 控制频率: 60Hz (稳定)
```

**收集性能数据**:
```bash
# 运行60秒
timeout 60 ~/.local/share/ov/pkg/isaac-sim-*/python.sh src/main.py

# 分析日志
python3 << EOF
import pandas as pd
df = pd.read_csv('logs/performance.csv')
print(f"平均延迟: {df['latency_ms'].mean():.2f}ms")
print(f"P95延迟: {df['latency_ms'].quantile(0.95):.2f}ms")
print(f"平均位置误差: {df['position_error_mm'].mean():.3f}mm")
print(f"最大位置误差: {df['position_error_mm'].max():.3f}mm")
EOF
```

---

## 🔄 从Mac迁移到Linux的特殊注意事项

### 路径差异

```bash
# Mac路径格式
/Users/username/Documents/isaac_teleoperation

# Linux路径格式
/home/username/isaac_teleoperation
```

### 文件传输

```bash
# 使用rsync (推荐)
rsync -avz --progress \
  /Users/username/issac/isaac_teleoperation \
  user@linux-host:/home/user/

# 或使用scp
scp -r /Users/username/issac/isaac_teleoperation \
  user@linux-host:/home/user/
```

### 配置文件更新

传输后需要更新配置中的绝对路径:

```bash
cd isaac_teleoperation

# 查找所有绝对路径
grep -r "/Users/" config/

# 替换为Linux路径
sed -i 's|/Users/username|/home/username|g' config/robot_config.yaml
```

---

## 📝 部署完成验证

运行以下检查确保系统正常:

```bash
# 1. 基础检查
./run.sh --help 2>&1 | grep -q "python.sh" && echo "✅ 脚本正常" || echo "❌ 脚本错误"

# 2. 文件完整性
[ -f src/main.py ] && echo "✅ main.py存在" || echo "❌ main.py缺失"
[ -f config/robot_config.yaml ] && echo "✅ 配置文件存在" || echo "❌ 配置缺失"
[ -f robots/follower_arm.urdf ] && echo "✅ URDF存在" || echo "⚠️ URDF缺失"

# 3. Python依赖
~/.local/share/ov/pkg/isaac-sim-*/python.sh -c "import numpy, scipy, yaml" && \
  echo "✅ 依赖正常" || echo "❌ 依赖缺失"

# 4. 日志目录
[ -d logs ] && echo "✅ 日志目录存在" || (mkdir -p logs && echo "✅ 日志目录已创建")
```

---

## 📞 获取帮助

如果遇到未解决的问题:

1. **查看日志**: `logs/performance.csv` 和终端输出
2. **启用调试**: 在 `robot_config.yaml` 中设置 `debug.verbose: true`
3. **提交Issue**: 包含错误信息、配置文件和Isaac Sim版本
4. **参考文档**:
   - Isaac Sim: https://docs.isaacsim.omniverse.nvidia.com/
   - 项目README: README.md

---

**部署完成后，运行测试以验证系统正常工作！** ✅
