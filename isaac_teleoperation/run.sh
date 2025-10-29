# Linux部署和运行说明

mkdir -p logs

# 创建示例URDF文件（如果没有）
if [ ! -f "robots/follower_arm.urdf" ]; then
    echo "⚠️  警告: robots/follower_arm.urdf 不存在"
    echo "请将您的URDF文件复制到 robots/ 目录"
fi

# 查找Isaac Sim安装路径
ISAAC_SIM_PATH=$(find ~/.local/share/ov/pkg -name "isaac-sim*" -type d 2>/dev/null | head -1)

if [ -z "$ISAAC_SIM_PATH" ]; then
    echo "❌ 未找到Isaac Sim安装"
    echo "请先安装Isaac Sim: https://developer.nvidia.com/isaac-sim"
    exit 1
fi

echo "✅ 找到Isaac Sim: $ISAAC_SIM_PATH"

# 安装依赖
echo "📦 安装Python依赖..."
$ISAAC_SIM_PATH/python.sh -m pip install -r requirements.txt

# 运行主程序
echo "🚀 启动遥操作系统..."
echo ""
echo "提示:"
echo "1. 确保 robots/ 目录包含您的URDF文件"
echo "2. 检查 config/robot_config.yaml 配置"
echo "3. 系统启动后使用GUI控制机器人"
echo ""

$ISAAC_SIM_PATH/python.sh src/main.py
