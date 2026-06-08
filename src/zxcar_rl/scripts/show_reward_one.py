#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PPO训练平均奖励曲线绘制脚本（单曲线版）
读取单个TensorBoard事件文件，绘制前5000轮次的eps_r(每回合奖励)曲线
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
# 你的TensorBoard日志路径（单条曲线）
# LOG_DIR = "/home/ysh/new/src/zxcar_rl/scripts/ppo/runs/train--ppo--S0--model--2026-03-12_11_44"
LOG_DIR = "/home/ysh/new/src/zxcar_rl/scripts/ppo/runs/train--ppo--S0--model--2026-05-12_17_32"

# 曲线标签名称（显示在图例中）
LOG_LABEL = "PPO Training"

# 曲线颜色（可选，不设置则使用默认）
CURVE_COLOR = '#DC143C'  # 深红色

# 要绘制的tag名称（根据你训练时record的key）
TAG_NAME = "ep_r"  # ⚠️ 请根据实际tensorboard显示的tag名称修改

# 绘制前多少轮次
MAX_EPISODES = 5000

# 滑动平均窗口大小（用于平滑曲线，设为1则不平滑）
SMOOTH_WINDOW = 300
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


def plot_single_curve(steps, values, label, color, max_episodes, smooth_window):
    """
    绘制单条训练曲线
    
    Args:
        steps: episode步数数组
        values: 奖励值数组
        label: 曲线标签
        color: 曲线颜色
        max_episodes: 最大episode数
        smooth_window: 滑动窗口大小
    """
    # 创建图形
    plt.figure(figsize=(14, 7))
    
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
        plt.plot(steps_plot, values_plot, color='lightblue', linewidth=0.5, alpha=0.3, label='Original')
    
    # 绘制平滑曲线（主曲线）
    if len(steps_smooth) > 0:
        plt.plot(steps_smooth, values_smooth, color=color, linewidth=2, 
                label='Smoothed', alpha=0.9)
    
    # 添加标签和标题
    plt.xlabel('Episode', fontsize=12)
    plt.ylabel('Reward', fontsize=12)
    plt.title(f'Training Curve: {label}', fontsize=14, pad=20, fontweight='bold')
    
    # 添加网格和图例
    plt.grid(True, linestyle='--', alpha=0.3)
    plt.legend(fontsize=10, framealpha=0.9, loc='lower right')
    
    # 添加统计信息文本框
    # if len(values_plot) > 0:
    #     stats_text = f"Statistics for {label}:\n"
    #     stats_text += "─" * 30 + "\n"
    #     stats_text += f"• Mean: {np.mean(values_plot):.2f}\n"
    #     stats_text += f"• Std:  {np.std(values_plot):.2f}\n"
    #     stats_text += f"• Max:  {np.max(values_plot):.2f}\n"
    #     stats_text += f"• Min:  {np.min(values_plot):.2f}\n"
    #     stats_text += f"• Final: {values_plot[-1]:.2f}"
        
    #     # 将统计信息放在右上角
    #     plt.gcf().text(0.82, 0.95, stats_text, fontsize=9, 
    #                   verticalalignment='top', horizontalalignment='left',
    #                   bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8),
    #                   family='monospace')
    
    # 自动调整布局并显示
    # plt.tight_layout(rect=[0, 0, 0.8, 1])  # 给右边的文本框留空间
    plt.show()


def main():
    print(f"🔍 准备绘制单条训练曲线")
    print("=" * 50)
    
    print(f"\n📂 读取日志: {LOG_DIR}")
    
    if not os.path.exists(LOG_DIR):
        print(f"  ❌ 错误: 目录不存在: {LOG_DIR}")
        return
    
    # 解析事件文件
    steps, values = parse_events(LOG_DIR, TAG_NAME)
    
    if steps is None or len(steps) == 0:
        print(f"  ❌ 未读取到有效数据，请检查配置")
        return
    
    print(f"  ✅ 成功加载 {len(steps)} 个数据点")
    
    # 绘制单条曲线
    print("\n" + "=" * 50)
    plot_single_curve(steps, values, LOG_LABEL, CURVE_COLOR, MAX_EPISODES, SMOOTH_WINDOW)
    
    print("✅ 绘图完成！")


if __name__ == "__main__":
    main()