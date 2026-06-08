#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import numpy as np
import matplotlib.pyplot as plt
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

# ===================== 1. 配置参数 =====================
TB_LOG_PATH = "/home/ysh/new/src/zxcar_rl/scripts/ppo/runs/train--ppo--S0--model--2026-05-12_17_32"
SMOOTH_WINDOW = 400
TAG_NAME = "eps_success"
SAVE_FIG_PATH = "navigation_success_rate.png"
MAX_EPISODE = 4500  # 限制显示到 4500 轮

# ===================== 2. 读取TensorBoard数据 =====================
def load_tensorboard_scalar(path, tag):
    if not os.path.exists(path):
        raise FileNotFoundError(f"TensorBoard path not exist: {path}")
    
    ea = EventAccumulator(path)
    ea.Reload()
    
    if tag not in ea.Tags()["scalars"]:
        raise ValueError(f"Tag {tag} not found, available: {ea.Tags()['scalars']}")
    
    events = ea.Scalars(tag)
    steps = [e.step for e in events]
    values = [e.value for e in events]
    
    return np.array(steps), np.array(values)

# ===================== 3. 滑动平均 =====================
def moving_average(data, window):
    conv_kernel = np.ones(window) / window
    smooth = np.convolve(data, conv_kernel, mode='same')
    return smooth

# ===================== 4. 绘图 =====================
if __name__ == "__main__":
    print(f"Loading TensorBoard log: {TB_LOG_PATH}")
    steps, success_raw = load_tensorboard_scalar(TB_LOG_PATH, TAG_NAME)
    print(f"Total episodes loaded: {len(steps)}")

    success_smooth = moving_average(success_raw, SMOOTH_WINDOW)
    final_success_rate = np.mean(success_raw[-100:]) if len(success_raw)>=100 else np.mean(success_raw)
    print(f"Final 100 episodes success rate: {final_success_rate:.2%}")

    # 风格设置
    plt.rcParams['figure.figsize'] = (12, 6)
    plt.rcParams['font.size'] = 12
    plt.rcParams['axes.grid'] = True
    plt.rcParams['grid.alpha'] = 0.3

    plt.figure()
    plt.plot(steps, success_raw, color='lightblue', alpha=0.4, label='Original')
    plt.plot(steps, success_smooth, color='red', linewidth=1.5, label='Smoothed')
    
    # 英文标题 + 轴标签
    plt.title('Robot Navigation - Training Success Rate Curve', fontsize=14, fontweight='bold')
    plt.xlabel('Episode', fontsize=12)
    plt.ylabel('Success Rate', fontsize=12)
    
    # X 轴限制到 4900
    plt.xlim(left=0, right=MAX_EPISODE)
    plt.ylim(-0.05, 1.05)
    
    # 图例放在右下角
    plt.legend(loc='lower right')
    plt.tight_layout()

    plt.show()