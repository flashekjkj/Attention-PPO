#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
地图像素编辑工具：框选任意区域清除障碍物
支持PGM格式地图，框选区域像素置为255（无障碍物）
适配所有matplotlib版本，无兼容性报错
"""
import os
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import RectangleSelector
from PIL import Image

# 全局变量
img_np = None
fig, ax = None, None
selected_rects = []  # 存储框选的矩形区域
original_img = None  # 保存原始地图数据

def load_pgm_map(map_path):
    """
    加载PGM地图文件
    :param map_path: PGM地图文件路径
    :return: numpy数组（地图像素）、地图元数据
    """
    try:
        with open(map_path, 'rb') as f:
            # 解析PGM头部
            header = []
            while len(header) < 3:
                line = f.readline().decode('ascii').strip()
                if not line or line.startswith('#'):
                    continue
                header.append(line)
            
            # 解析头部信息
            magic = header[0]
            width, height = map(int, header[1].split())
            max_val = int(header[2])
            
            # 读取像素数据
            if magic == 'P2':  # ASCII格式
                data = np.fromfile(f, dtype=np.uint8, count=width*height, sep=' ')
            else:  # P5 RAW格式（主流）
                data = np.fromfile(f, dtype=np.uint8, count=width*height)
            
            # 重塑为二维数组并翻转坐标系
            img_np = data.reshape((height, width))
            img_np = np.flipud(img_np)
            
            print(f"✅ 地图加载成功：")
            print(f"  - 尺寸: {width}x{height} 像素")
            print(f"  - 最大像素值: {max_val}")
            print(f"  - 障碍物像素数: {np.sum(img_np == 0)}")
            print(f"  - 无障碍物像素数: {np.sum(img_np == 255)}")
            
            return img_np, (width, height, max_val)
    except Exception as e:
        print(f"❌ 加载地图失败: {e}")
        sys.exit(1)

def save_pgm_map(map_path, img_np, meta):
    """
    保存修改后的PGM地图
    """
    try:
        width, height, max_val = meta
        img_save = np.flipud(img_np)
        
        # 备份原地图
        backup_path = map_path.replace('.pgm', '_backup.pgm')
        if not os.path.exists(backup_path):
            os.rename(map_path, backup_path)
            print(f"📁 原地图已备份至: {backup_path}")
        
        # 写入PGM文件
        with open(map_path, 'wb') as f:
            f.write(b'P5\n')
            f.write(f"{width} {height}\n".encode('ascii'))
            f.write(f"{max_val}\n".encode('ascii'))
            f.write(img_save.tobytes())
        
        print(f"✅ 修改后的地图已保存至: {map_path}")
    except Exception as e:
        print(f"❌ 保存地图失败: {e}")
        sys.exit(1)

def line_select_callback(eclick, erelease):
    """
    矩形框选回调函数
    """
    global img_np
    # 获取框选坐标并转换为像素索引
    x1, y1 = int(round(eclick.xdata)), int(round(eclick.ydata))
    x2, y2 = int(round(erelease.xdata)), int(round(erelease.ydata))
    
    # 确保坐标在地图范围内
    x_min = max(0, min(x1, x2))
    x_max = min(img_np.shape[1]-1, max(x1, x2))
    y_min = max(0, min(y1, y2))
    y_max = min(img_np.shape[0]-1, max(y1, y2))
    
    # 记录原始像素用于撤销
    selected_rects.append((x_min, y_min, x_max, y_max, original_img[y_min:y_max+1, x_min:x_max+1].copy()))
    
    # 清除障碍物（置为255）
    img_np[y_min:y_max+1, x_min:x_max+1] = 255
    
    print(f"🟩 已清除区域障碍物: ({x_min},{y_min}) → ({x_max},{y_max})")
    
    # 刷新显示
    ax.clear()
    ax.imshow(img_np, cmap='gray')
    ax.set_title("地图编辑工具\n🖱️ 鼠标框选区域 | ⌨️ Enter保存 | ESC撤销", fontsize=12)
    fig.canvas.draw()

def toggle_selector(event):
    """
    键盘事件回调
    """
    global rs, img_np
    if event.key == 'enter':
        print("\n📝 开始保存修改...")
        rs.set_active(False)
        plt.close(fig)
    elif event.key == 'escape' and selected_rects:
        # 撤销最后一次操作
        x_min, y_min, x_max, y_max, original_pixels = selected_rects.pop()
        img_np[y_min:y_max+1, x_min:x_max+1] = original_pixels
        print(f"🔙 撤销最后一次框选: ({x_min},{y_min}) → ({x_max},{y_max})")
        # 刷新显示
        ax.clear()
        ax.imshow(img_np, cmap='gray')
        ax.set_title("地图编辑工具\n🖱️ 鼠标框选区域 | ⌨️ Enter保存 | ESC撤销", fontsize=12)
        fig.canvas.draw()

def main():
    # 地图路径
    # MAP_PATH = "/home/ysh/new/src/zxcar_rl/maps/astard.pgm"
    MAP_PATH = "/home/ysh/new/src/gazebo_ros_2Dmap_plugin-master/maps/map01121.pgm"
    # 检查文件
    if not os.path.exists(MAP_PATH):
        print(f"❌ 地图文件不存在: {MAP_PATH}")
        sys.exit(1)
    
    # 加载地图
    global img_np, fig, ax, original_img, rs
    img_np, meta = load_pgm_map(MAP_PATH)
    original_img = img_np.copy()  # 保存原始数据
    
    # 创建绘图窗口
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.imshow(img_np, cmap='gray')
    ax.set_title("地图编辑工具\n🖱️ 鼠标左键框选区域清除障碍物 | ⌨️ Enter保存 | ESC撤销最后一次框选", fontsize=12)
    ax.set_xlabel("像素X")
    ax.set_ylabel("像素Y")
    
    # 创建矩形选择器（仅保留必选参数，兼容所有版本）
    rs = RectangleSelector(
        ax, 
        line_select_callback,  # 唯一必选参数：回调函数
        button=[1]  # 仅左键框选（可选但实用）
    )
    
    # 绑定键盘事件
    fig.canvas.mpl_connect('key_press_event', toggle_selector)
    
    # 显示窗口
    plt.tight_layout()
    plt.show()
    
    # 保存修改
    if selected_rects:
        save_pgm_map(MAP_PATH, img_np, meta)
        print(f"\n🎉 操作完成！共清除 {len(selected_rects)} 个区域的障碍物")
    else:
        print("\nℹ️ 未进行任何框选操作，地图未修改")

if __name__ == '__main__':
    main()