#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import matplotlib.image as mpimg
import os

def add_obstacles_to_map(image_path, obstacles, output_path=None):
    """
    在路径图上添加红色虚线圆表示障碍物
    :param image_path: 原始图片路径
    :param obstacles: 障碍物列表 [(name, x, y, radius), ...]
    :param output_path: 输出图片路径（可选，默认覆盖原图）
    """
    # 读取图片
    img = mpimg.imread(image_path)
    
    # 创建绘图对象
    fig, ax = plt.subplots(figsize=(12, 12))
    
    # 显示原图
    ax.imshow(img, extent=[-10.5, 10.5, -10.5, 10.5], origin='lower')
    
    # 绘制每个障碍物
    for name, x, y, radius in obstacles:
        # 创建红色虚线圆
        circle = Circle(
            (x, y), 
            radius, 
            color='red', 
            linestyle='--', 
            linewidth=2, 
            fill=False,
            label=name
        )
        ax.add_patch(circle)
        
        # 在圆心位置添加一个小十字标记
        ax.scatter(x, y, c='red', s=30, marker='+', zorder=5)
    
    # 设置坐标轴标签和标题
    ax.set_xlabel('X Position (m)', fontsize=12)
    ax.set_ylabel('Y Position (m)', fontsize=12)
    ax.set_title('Car Path with Obstacles (Red Dashed Circles)', fontsize=14)
    
    # 设置坐标轴范围
    ax.set_xlim(-10.5, 10.5)
    ax.set_ylim(-10.5, 10.5)
    
    # 添加图例
    ax.legend(loc='upper left', fontsize=10)
    
    # 保持坐标轴比例一致
    ax.set_aspect('equal', adjustable='box')
    
    # 确定输出路径
    if output_path is None:
        # 默认在原文件名后加 "_with_obstacles"
        name, ext = os.path.splitext(image_path)
        output_path = f"{name}_with_obstacles{ext}"
    
    # 保存图片
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"[完成] 已添加障碍物标记并保存至: {output_path}")
    
    # 显示图片
    plt.show()

if __name__ == '__main__':
    # ===================== 配置区域 =====================
    
    # 你的原始图片路径
    input_image = '/home/ysh/new/src/zxcar_rl/photo/car_path_episode_1_2026-03-28_15-55-02.png'
    
    # 输出图片路径（设为None则自动生成）
    output_image = None  # 或者指定路径，如: '/home/ysh/new/src/zxcar_rl/photo/result.png'
    
    # 障碍物列表 (名称, x坐标, y坐标, 半径)
    # 注意：半径要和你spawn_cylinder时设置的一致 (0.6)
    obstacle_list = [
        ("obs_1_1",      1.0,  1.0, 0.6),
        ("obs_5_5",      4.0,  7.0, 0.6),
        ("obs_neg2_neg2", -2.0, -2.0, 0.6),
        ("obs_neg5_neg5", -8.0, -5.0, 0.6)
    ]
    
    # ====================================================
    
    # 执行添加障碍物
    add_obstacles_to_map(input_image, obstacle_list, output_image)