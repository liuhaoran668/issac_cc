"""
性能监控模块

功能:
1. 实时监控控制循环延迟
2. 监控位置和姿态误差
3. 计算统计指标（平均值、最大值、P95等）
4. 记录日志到CSV文件

用法:
    monitor = PerformanceMonitor(target_latency_ms=50)
    monitor.log_frame(latency_ms=25.3, position_error_mm=1.5, orientation_error_deg=0.8)
    stats = monitor.get_statistics()
"""

import time
import csv
import numpy as np
from pathlib import Path
from collections import deque
from typing import Dict, Optional


class PerformanceMonitor:
    """性能监控器"""

    def __init__(
        self,
        target_latency_ms: float = 50.0,
        target_position_error_mm: float = 2.0,
        target_orientation_error_deg: float = 1.0,
        enable_logging: bool = False,
        log_path: str = "logs/performance.csv",
        history_size: int = 1000
    ):
        """
        初始化性能监控器

        Args:
            target_latency_ms: 目标延迟阈值
            target_position_error_mm: 目标位置误差阈值
            target_orientation_error_deg: 目标姿态误差阈值
            enable_logging: 是否启用CSV日志
            log_path: 日志文件路径
            history_size: 历史数据保留数量
        """
        self.target_latency_ms = target_latency_ms
        self.target_position_error_mm = target_position_error_mm
        self.target_orientation_error_deg = target_orientation_error_deg

        self.enable_logging = enable_logging
        self.log_path = log_path

        # 历史数据（用于计算统计）
        self.latency_history = deque(maxlen=history_size)
        self.position_error_history = deque(maxlen=history_size)
        self.orientation_error_history = deque(maxlen=history_size)

        # 计数器
        self.total_frames = 0
        self.ik_failures = 0
        self.latency_violations = 0
        self.position_error_violations = 0
        self.orientation_error_violations = 0

        # 初始化日志文件
        if self.enable_logging:
            self._init_log_file()

        print(f"✅ 性能监控器初始化完成")

    def _init_log_file(self):
        """初始化CSV日志文件"""
        try:
            Path(self.log_path).parent.mkdir(parents=True, exist_ok=True)

            with open(self.log_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    'timestamp',
                    'frame',
                    'latency_ms',
                    'position_error_mm',
                    'orientation_error_deg'
                ])

            print(f"   日志文件: {self.log_path}")

        except Exception as e:
            print(f"⚠️  日志文件初始化失败: {e}")
            self.enable_logging = False

    def log_frame(
        self,
        latency_ms: float,
        position_error_mm: float,
        orientation_error_deg: float
    ):
        """记录一帧数据"""
        self.total_frames += 1

        # 存储历史
        self.latency_history.append(latency_ms)
        self.position_error_history.append(position_error_mm)
        self.orientation_error_history.append(orientation_error_deg)

        # 检查违规
        if latency_ms > self.target_latency_ms:
            self.latency_violations += 1

        if position_error_mm > self.target_position_error_mm:
            self.position_error_violations += 1

        if orientation_error_deg > self.target_orientation_error_deg:
            self.orientation_error_violations += 1

        # 写入日志
        if self.enable_logging:
            try:
                with open(self.log_path, 'a', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow([
                        time.time(),
                        self.total_frames,
                        f"{latency_ms:.3f}",
                        f"{position_error_mm:.3f}",
                        f"{orientation_error_deg:.3f}"
                    ])
            except:
                pass

    def log_ik_failure(self):
        """记录IK失败"""
        self.ik_failures += 1

    def get_statistics(self) -> Dict:
        """获取统计信息"""
        if len(self.latency_history) == 0:
            return {
                'total_frames': 0,
                'avg_latency_ms': 0.0,
                'max_latency_ms': 0.0,
                'p95_latency_ms': 0.0,
                'avg_position_error_mm': 0.0,
                'avg_orientation_error_deg': 0.0,
                'ik_failure_rate_percent': 0.0
            }

        latencies = np.array(self.latency_history)
        position_errors = np.array(self.position_error_history)
        orientation_errors = np.array(self.orientation_error_history)

        return {
            'total_frames': self.total_frames,
            'ik_failures': self.ik_failures,
            'ik_failure_rate_percent': (self.ik_failures / self.total_frames * 100 if self.total_frames > 0 else 0.0),
            'avg_latency_ms': np.mean(latencies),
            'max_latency_ms': np.max(latencies),
            'p95_latency_ms': np.percentile(latencies, 95),
            'latency_violations': self.latency_violations,
            'avg_position_error_mm': np.mean(position_errors),
            'max_position_error_mm': np.max(position_errors),
            'position_error_violations': self.position_error_violations,
            'avg_orientation_error_deg': np.mean(orientation_errors),
            'max_orientation_error_deg': np.max(orientation_errors),
            'orientation_error_violations': self.orientation_error_violations
        }

    def print_statistics(self):
        """打印统计信息"""
        stats = self.get_statistics()

        print(f"\n⏱️  性能统计:")
        print(f"   总帧数: {stats['total_frames']}")
        print(f"   IK失败: {stats['ik_failures']} ({stats['ik_failure_rate_percent']:.2f}%)")
        print(f"\n   延迟:")
        print(f"      平均: {stats['avg_latency_ms']:.2f}ms")
        print(f"      最大: {stats['max_latency_ms']:.2f}ms")
        print(f"      P95: {stats['p95_latency_ms']:.2f}ms")
        print(f"      超标: {stats['latency_violations']}")
        print(f"\n   位置误差:")
        print(f"      平均: {stats['avg_position_error_mm']:.3f}mm")
        print(f"      最大: {stats['max_position_error_mm']:.3f}mm")
        print(f"      超标: {stats['position_error_violations']}")
        print(f"\n   姿态误差:")
        print(f"      平均: {stats['avg_orientation_error_deg']:.3f}°")
        print(f"      最大: {stats['max_orientation_error_deg']:.3f}°")
        print(f"      超标: {stats['orientation_error_violations']}")


if __name__ == "__main__":
    print("🧪 性能监控模块 - 单元测试\n")

    monitor = PerformanceMonitor(target_latency_ms=50.0, enable_logging=False)

    # 模拟100帧数据
    for i in range(100):
        monitor.log_frame(
            latency_ms=np.random.uniform(20, 60),
            position_error_mm=np.random.uniform(0.5, 3.0),
            orientation_error_deg=np.random.uniform(0.2, 1.5)
        )

    monitor.print_statistics()
    print("\n✅ 单元测试完成")
