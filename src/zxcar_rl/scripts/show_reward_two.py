#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PPO训练平均奖励曲线对比绘制脚本
读取多个TensorBoard事件文件，绘制前5000轮次的eps_r(每回合奖励)曲线
"""

import os
import glob
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import rcParams

# 配置中文字体（避免中文显示问题）
rcParams['font.sans-serif'] = ['DejaVu Sans', 'SimHei', 'Arial Unicode MS', 'sans-serif']
rcParams['axes.unicode_minus'] = False

# ================= 配置区域 =================
# 你的TensorBoard日志路径列表（可添加多个）
LOG_DIRS = [
    "/home/ysh/new/src/zxcar_rl/scripts/ppo/runs/train--ppo--S0--model--2026-05-02_11_59",
    "/home/ysh/new/src/zxcar_rl/scripts/ppo/runs/train--ppo--S0--model--2026-03-11_16_32"
]

# 每条曲线对应的标签名称（与LOG_DIRS一一对应）
LOG_LABELS = [
    "Model 1 (11:59)",  # 可自定义标签，便于区分
    "Model 2 (17:39)"
]

# 每条曲线的颜色（可选，不设置则自动分配）
CURVE_COLORS = ['#DC143C', '#4682B4']  # 红色和蓝色

# 要绘制的tag名称（根据你训练时record的key，常见有：eps_r, reward, rolling_mean, raw_reward）
TAG_NAME = "ep_r"  # ⚠️ 请根据实际tensorboard显示的tag名称修改

# 绘制前多少轮次
MAX_EPISODES = 3000

# 滑动平均窗口大小（用于平滑曲线，设为1则不平滑）
SMOOTH_WINDOW = 100
# ===========================================


def parse_events(log_dir, tag):
    """
    解析TensorBoard事件文件，提取指定tag的标量数据
    """
    try:
        from tensorboard.backend.event_processing import event_accumulator
    except ImportError:
        print("❌ 未安装tensorboard，请先安装: pip install tensorboard")
        return None, None
    
    # 初始化EventAccumulator，只加载标量数据
    ea = event_accumulator.EventAccumulator(
        log_dir,
        size_guidance={'scalars': 0}  # 0表示加载所有数据
    )
    ea.Reload()
    
    # 获取所有可用的scalar tags
    available_tags = ea.Tags()['scalars']
    print(f"📋 目录 {os.path.basename(log_dir)} 可用的scalar tags: {available_tags}")
    
    if tag not in available_tags:
        print(f"⚠️ 警告: tag '{tag}' 在 {log_dir} 中未找到，请检查TAG_NAME配置")
        if available_tags:
            print(f"💡 建议尝试: {available_tags[0]}")
        return None, None
    
    # 提取数据
    events = ea.Scalars(tag)
    steps = [e.step for e in events]
    values = [e.value for e in events]
    
    return np.array(steps), np.array(values)


def smooth_curve(data, window_size):
    """
    使用滑动平均平滑曲线
    """
    if window_size <= 1:
        return data
    kernel = np.ones(window_size) / window_size
    # 使用'mode=valid'避免边界填充带来的偏差
    return np.convolve(data, kernel, mode='valid')


def plot_training_curves(all_data, max_episodes, smooth_window):
    """
    绘制多条训练曲线进行对比
    
    Args:
        all_data: 列表，每个元素为 (steps, values, label, color) 元组
        max_episodes: 最大episode数
        smooth_window: 滑动窗口大小
    """
    # 创建图形
    plt.figure(figsize=(14, 7))
    
    # 存储统计信息用于显示
    stats_info = []
    
    for idx, (steps, values, label, color) in enumerate(all_data):
        if steps is None or len(steps) == 0:
            continue
        
        # 截取前max_episodes个数据点
        mask = steps <= max_episodes
        steps_plot = steps[mask]
        values_plot = values[mask]
        
        print(f"📈 {label}: {len(steps_plot)} 个数据点 (episode 1 ~ {steps_plot[-1] if len(steps_plot) > 0 else 0})")
        
        # 平滑处理
        if smooth_window > 1 and len(values_plot) >= smooth_window:
            values_smooth = smooth_curve(values_plot, smooth_window)
            # 对齐step（滑动平均后长度会减少）
            if smooth_window % 2 == 1:
                steps_smooth = steps_plot[smooth_window//2 : -(smooth_window//2) + 1]
            else:
                steps_smooth = steps_plot[smooth_window//2 : -smooth_window//2 + 1]
        else:
            values_smooth = values_plot
            steps_smooth = steps_plot
        
        # 绘制原始曲线（浅色、细线）
        if len(steps_plot) > 0:
            plt.plot(steps_plot, values_plot, color=color, linewidth=0.5, alpha=0.3)
        
        # 绘制平滑曲线（主曲线）
        if len(steps_smooth) > 0:
            plt.plot(steps_smooth, values_smooth, color=color, linewidth=2, 
                    label=label, alpha=0.9)
        
        # 收集统计信息
        if len(values_plot) > 0:
            stats_info.append({
                'label': label,
                'color': color,
                'mean': np.mean(values_plot),
                'std': np.std(values_plot),
                'max': np.max(values_plot),
                'min': np.min(values_plot)
            })
    
    # 添加标签和标题
    plt.xlabel('Episode', fontsize=12)
    plt.ylabel('Average Reward', fontsize=12)
    plt.title('Training Curve Comparison: PPO', fontsize=14, pad=20, fontweight='bold')
    
    # 添加网格和图例
    plt.grid(True, linestyle='--', alpha=0.3)
    plt.legend(fontsize=10, framealpha=0.9, loc='lower right')
    
    # # 添加统计信息文本框
    # if stats_info:
    #     stats_text = "Statistics (final value comparison):\n"
    #     stats_text += "─" * 35 + "\n"
    #     for stat in stats_info:
    #         stats_text += f"{stat['label']}:\n"
    #         stats_text += f"  • Mean: {stat['mean']:.2f}\n"
    #         stats_text += f"  • Max:  {stat['max']:.2f}\n"
    #         stats_text += f"  • Std:  {stat['std']:.2f}\n"
    #         stats_text += "─" * 35 + "\n"
        
    #     # 将统计信息放在左上角
    #     plt.gcf().text(0.02, 0.98, stats_text, fontsize=8, 
    #                   verticalalignment='top', horizontalalignment='left',
    #                   bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8),
    #                   family='monospace')
    
    # 自动调整布局并显示
    # plt.tight_layout(rect=[0.25, 0, 1, 1])  # 给左边的文本框留空间
    plt.show()


def main():
    print(f"🔍 准备对比 {len(LOG_DIRS)} 个训练日志")
    print("=" * 50)
    
    all_data = []
    
    # 确保标签数量与路径数量匹配
    labels = LOG_LABELS if len(LOG_LABELS) == len(LOG_DIRS) else \
             [f"Model {i+1}" for i in range(len(LOG_DIRS))]
    
    # 确保颜色数量与路径数量匹配
    colors = CURVE_COLORS if len(CURVE_COLORS) == len(LOG_DIRS) else \
             ['#DC143C', '#4682B4', '#32CD32', '#FF8C00', '#9370DB'][:len(LOG_DIRS)]
    
    for idx, log_dir in enumerate(LOG_DIRS):
        print(f"\n📂 读取 [{idx+1}/{len(LOG_DIRS)}]: {log_dir}")
        
        if not os.path.exists(log_dir):
            print(f"  ❌ 错误: 目录不存在: {log_dir}")
            continue
        
        # 解析事件文件
        steps, values = parse_events(log_dir, TAG_NAME)
        
        if steps is None or len(steps) == 0:
            print(f"  ❌ 未读取到有效数据，跳过此目录")
            continue
        
        label = labels[idx] if idx < len(labels) else f"Model {idx+1}"
        color = colors[idx] if idx < len(colors) else None
        
        all_data.append((steps, values, label, color))
        print(f"  ✅ 成功加载 {len(steps)} 个数据点")
    
    if len(all_data) == 0:
        print("\n❌ 没有成功加载任何数据，请检查配置")
        return
    
    # 绘制对比曲线
    print("\n" + "=" * 50)
    plot_training_curves(all_data, MAX_EPISODES, SMOOTH_WINDOW)
    
    print("✅ 绘图完成！")


if __name__ == "__main__":
    main()