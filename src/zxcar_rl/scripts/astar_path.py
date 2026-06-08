#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import cv2
import numpy as np
import math
import heapq
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import matplotlib.colors as mcolors

# ===================== 核心参数配置 =====================
# 地图配置（与你的yaml文件完全对齐）
MAP_CONFIG = {
    'image_path': '/home/ysh/new/src/zxcar_rl/maps/astard.pgm',
    'resolution': 0.1,          # 地图分辨率：0.1m/像素
    'origin': (-10.0, -10.0),   # 地图原点（像素(0,0)对应的实际坐标）
    'negate': 0,
    'occupied_thresh': 0.65,
    'free_thresh': 0.196,
    'inflation_radius': 0.3     # 膨胀半径0.3m
}

# 起点和终点（实际坐标，单位：米）
START_POINT = (-9.0, -9.0)       # 地图中心
GOAL_POINT = (9.0, 9.0)        # 目标点
SAMPLING_STEP = 20             # 每20个点取一个局部目标点

# 颜色配置（蓝色系渐变）
COLOR_CONFIG = {
    'obstacle': '#121212',      # 原始障碍物：深黑色
    'inflation_deep': '#003366',# 膨胀核心区：深蓝色
    'inflation_light': '#cce5ff',# 膨胀边缘区：浅蓝色
    'free_space': '#ffffff',    # 无障碍物：纯白色
    'path': '#ff6b6b',          # 路径：珊瑚红（对比蓝色更醒目）
    'local_goal': '#ffc107',    # 局部目标点：亮黄色
    'start': '#28a745',         # 起点：绿色
    'goal': '#dc3545'           # 终点：红色
}

# ===================== 地图工具函数 =====================
class MapProcessor:
    def __init__(self, config):
        self.config = config
        # 加载地图
        self.map_img = cv2.imread(config['image_path'], cv2.IMREAD_GRAYSCALE)
        if self.map_img is None:
            raise FileNotFoundError(f"无法加载地图文件: {config['image_path']}")
        
        self.map_height, self.map_width = self.map_img.shape
        self.resolution = config['resolution']
        self.origin_x, self.origin_y = config['origin']
        self.inflation_radius = config['inflation_radius']
        
        # 1. 二值化地图（区分占用/空闲）
        self.binary_map = self._binary_map()
        # 2. 生成距离变换图（用于渐变计算）
        self.distance_m = self._calculate_distance_transform()
        # 3. 创建RGB可视化地图（蓝色系渐变）
        self.visual_map = self._create_blue_gradient_map()

    def _binary_map(self):
        """将灰度图转为二值地图：0=空闲，255=占用"""
        binary_map = np.ones_like(self.map_img, dtype=np.uint8) * 255
        # 空闲区域：灰度值 > free_thresh*255
        free_mask = self.map_img > (self.config['free_thresh'] * 255)
        binary_map[free_mask] = 0
        # 占用区域：灰度值 < occupied_thresh*255
        occupied_mask = self.map_img < (self.config['occupied_thresh'] * 255)
        binary_map[occupied_mask] = 255
        return binary_map

    def _calculate_distance_transform(self):
        """计算每个像素到最近障碍物的实际距离（米）"""
        # 反转二值图：障碍物=0，空闲=255（适配distanceTransform）
        inverted_map = 255 - self.binary_map
        # 距离变换（像素距离）
        distance_pixel = cv2.distanceTransform(
            inverted_map, 
            cv2.DIST_L2,             # 欧氏距离
            cv2.DIST_MASK_5          # 5x5掩码（更精确）
        )
        # 转换为实际米数
        distance_m = distance_pixel * self.resolution
        return distance_m

    def _create_blue_gradient_map(self):
        """创建RGB可视化地图：
        - 无障碍物：纯白色
        - 原始障碍物：深黑色
        - 膨胀区域：深蓝色→浅蓝色渐变
        """
        # 初始化RGB地图（全白）
        visual_map = np.ones((self.map_height, self.map_width, 3), dtype=np.uint8) * 255
        
        # 1. 提取各类区域掩码
        obstacle_mask = self.binary_map == 255  # 原始障碍物
        inflation_mask = (self.distance_m > 0) & (self.distance_m <= self.inflation_radius)  # 膨胀区域
        free_mask = ~(obstacle_mask | inflation_mask)  # 无障碍物区域
        
        # 2. 转换颜色为RGB值
        def hex2rgb(hex_color):
            rgb = mcolors.hex2color(hex_color)
            return (int(rgb[0]*255), int(rgb[1]*255), int(rgb[2]*255))
        
        obstacle_rgb = hex2rgb(COLOR_CONFIG['obstacle'])
        deep_blue_rgb = hex2rgb(COLOR_CONFIG['inflation_deep'])
        light_blue_rgb = hex2rgb(COLOR_CONFIG['inflation_light'])
        free_rgb = hex2rgb(COLOR_CONFIG['free_space'])
        
        # 3. 填充无障碍物区域（白色）
        visual_map[free_mask] = free_rgb
        
        # 4. 填充原始障碍物（深黑色）
        visual_map[obstacle_mask] = obstacle_rgb
        
        # 5. 填充膨胀区域（蓝色渐变）
        if np.any(inflation_mask):
            # 归一化膨胀区域的距离到[0,1]
            normalized_dist = self.distance_m[inflation_mask] / self.inflation_radius
            # 计算渐变RGB值（深蓝色→浅蓝色）
            for i, (y, x) in enumerate(np.argwhere(inflation_mask)):
                t = normalized_dist[i]
                # 线性插值计算渐变颜色
                r = int(deep_blue_rgb[0] * (1 - t) + light_blue_rgb[0] * t)
                g = int(deep_blue_rgb[1] * (1 - t) + light_blue_rgb[1] * t)
                b = int(deep_blue_rgb[2] * (1 - t) + light_blue_rgb[2] * t)
                visual_map[y, x] = (r, g, b)
        
        return visual_map

    def world2pixel(self, x, y):
        """实际坐标(米)转像素坐标"""
        pixel_x = int((x - self.origin_x) / self.resolution)
        # 注意：图像坐标系y轴向下，需要翻转
        pixel_y = self.map_height - int((y - self.origin_y) / self.resolution)
        # 边界检查
        pixel_x = max(0, min(self.map_width-1, pixel_x))
        pixel_y = max(0, min(self.map_height-1, pixel_y))
        return (pixel_x, pixel_y)

    def pixel2world(self, pixel_x, pixel_y):
        """像素坐标转实际坐标(米)"""
        x = self.origin_x + pixel_x * self.resolution
        # 翻转y轴
        y = self.origin_y + (self.map_height - pixel_y) * self.resolution
        return (x, y)

    def is_occupied(self, pixel_x, pixel_y):
        """检查像素坐标是否为占用/膨胀区域（用于A*规划）"""
        # 原始障碍物 或 膨胀区域 都视为不可通行
        if self.binary_map[pixel_y, pixel_x] == 255:
            return True
        if 0 < self.distance_m[pixel_y, pixel_x] <= self.inflation_radius:
            return True
        return False

# ===================== A*路径规划 =====================
class AStarPlanner:
    def __init__(self, map_processor):
        self.map_processor = map_processor
        # 移动方向：8方向（上下左右+对角线）
        self.directions = [
            (0, 1), (1, 0), (0, -1), (-1, 0),
            (1, 1), (1, -1), (-1, 1), (-1, -1)
        ]

    class Node:
        """A*节点类"""
        def __init__(self, x, y, g=0, h=0, parent=None):
            self.x = x          # 像素x
            self.y = y          # 像素y
            self.g = g          # 起点到当前节点的代价
            self.h = h          # 当前节点到终点的估计代价
            self.f = g + h      # 总代价
            self.parent = parent

        def __lt__(self, other):
            """用于堆排序"""
            return self.f < other.f

    def heuristic(self, x1, y1, x2, y2):
        """启发函数：欧氏距离"""
        return math.hypot(x2 - x1, y2 - y1)

    def plan(self, start_world, goal_world):
        """
        A*路径规划
        :param start_world: 起点实际坐标 (x,y) 米
        :param goal_world: 终点实际坐标 (x,y) 米
        :return: 全局路径 [(x1,y1), (x2,y2), ...] （实际坐标，米）
        """
        # 转换为像素坐标
        start_p = self.map_processor.world2pixel(*start_world)
        goal_p = self.map_processor.world2pixel(*goal_world)

        # 检查起点/终点是否在障碍物上
        if self.map_processor.is_occupied(*start_p):
            raise ValueError(f"起点{start_world}位于障碍物/膨胀区域，请调整起点")
        if self.map_processor.is_occupied(*goal_p):
            raise ValueError(f"终点{goal_world}位于障碍物/膨胀区域，请调整终点")

        # 初始化开放列表和关闭列表
        open_list = []
        close_set = set()

        # 起点节点
        start_node = self.Node(*start_p, g=0, h=self.heuristic(*start_p, *goal_p))
        heapq.heappush(open_list, start_node)

        while open_list:
            # 取出f值最小的节点
            current_node = heapq.heappop(open_list)

            # 到达终点
            if (current_node.x, current_node.y) == goal_p:
                # 回溯路径
                path = []
                while current_node:
                    # 转换为实际坐标
                    world_x, world_y = self.map_processor.pixel2world(current_node.x, current_node.y)
                    path.append((round(world_x, 3), round(world_y, 3)))
                    current_node = current_node.parent
                # 反转路径（从起点到终点）
                return path[::-1]

            # 标记为已访问
            close_set.add((current_node.x, current_node.y))

            # 遍历所有方向
            for dx, dy in self.directions:
                nx = current_node.x + dx
                ny = current_node.y + dy

                # 边界检查
                if nx < 0 or nx >= self.map_processor.map_width or ny < 0 or ny >= self.map_processor.map_height:
                    continue

                # 障碍物检查
                if self.map_processor.is_occupied(nx, ny):
                    continue

                # 已访问检查
                if (nx, ny) in close_set:
                    continue

                # 计算代价
                g_cost = current_node.g + (math.hypot(dx, dy) if dx != 0 and dy != 0 else 1)
                h_cost = self.heuristic(nx, ny, *goal_p)
                new_node = self.Node(nx, ny, g_cost, h_cost, current_node)

                # 检查开放列表中是否已有该节点
                in_open = False
                for node in open_list:
                    if (node.x, node.y) == (nx, ny):
                        in_open = True
                        if node.g > g_cost:
                            # 更新代价
                            node.g = g_cost
                            node.f = g_cost + h_cost
                            node.parent = current_node
                        break

                if not in_open:
                    heapq.heappush(open_list, new_node)

        raise RuntimeError("A*算法未找到可行路径，请检查起点/终点或地图")

# ===================== 局部目标点采样 =====================
def sample_local_goals(global_path, step=20):
    """
    从全局路径中采样局部目标点（每step个点取一个）
    :param global_path: 全局路径列表 [(x1,y1), (x2,y2), ...]
    :param step: 采样步长
    :return: 局部目标点列表 [(x1,y1), (x2,y2), ...]
    """
    local_goals = []
    # 遍历路径，每step个点取一个
    for i in range(0, len(global_path), step):
        local_goals.append(global_path[i])
    # 确保最后一个点是终点
    if local_goals[-1] != global_path[-1]:
        local_goals.append(global_path[-1])
    return local_goals

# ===================== 可视化 =====================
def visualize_result(map_processor, global_path, local_goals):
    """可视化地图、全局路径、局部目标点（蓝色系渐变）"""
    plt.figure(figsize=(12, 12))
    
    # 显示RGB可视化地图
    plt.imshow(map_processor.visual_map, origin='upper')
    
    # 转换路径为像素坐标
    path_pixel = [map_processor.world2pixel(x, y) for x, y in global_path]
    path_x = [p[0] for p in path_pixel]
    path_y = [p[1] for p in path_pixel]
    
    # 绘制全局路径（珊瑚红）
    plt.plot(path_x, path_y, color=COLOR_CONFIG['path'], linewidth=2.5, 
             label='Global Path (A*)', zorder=3)
    
    # 绘制局部目标点（亮黄色）
    local_goals_pixel = [map_processor.world2pixel(x, y) for x, y in local_goals]
    local_x = [p[0] for p in local_goals_pixel]
    local_y = [p[1] for p in local_goals_pixel]
    plt.scatter(local_x, local_y, color=COLOR_CONFIG['local_goal'], s=60, 
                label='Local Goals (every 20 points)', zorder=5, edgecolors='black', linewidth=1)
    
    # 绘制起点（绿色）和终点（红色）
    start_p = map_processor.world2pixel(*START_POINT)
    goal_p = map_processor.world2pixel(*GOAL_POINT)
    plt.scatter(start_p[0], start_p[1], color=COLOR_CONFIG['start'], s=120, 
                label='Start (0,0)', zorder=6, edgecolors='black', linewidth=1)
    plt.scatter(goal_p[0], goal_p[1], color=COLOR_CONFIG['goal'], s=120, 
                label='Goal (9,9)', zorder=6, edgecolors='black', linewidth=1)
    
    # 设置坐标轴（显示实际坐标）
    tick_spacing = 100  # 每100像素（10米）标一个刻度
    plt.xticks(
        np.arange(0, map_processor.map_width+1, tick_spacing), 
        [f'{map_processor.pixel2world(x, 0)[0]:.0f}m' for x in np.arange(0, map_processor.map_width+1, tick_spacing)]
    )
    plt.yticks(
        np.arange(0, map_processor.map_height+1, tick_spacing), 
        [f'{map_processor.pixel2world(0, y)[1]:.0f}m' for y in np.arange(0, map_processor.map_height+1, tick_spacing)]
    )
    
    # 美化配置
    plt.xlabel('X (m)', fontsize=12)
    plt.ylabel('Y (m)', fontsize=12)
    plt.title('A* Global Path + Local Goals (Blue Gradient Inflation, R=0.3m)', fontsize=14, pad=20)
    plt.legend(loc='upper right', fontsize=10, framealpha=0.9)
    plt.grid(True, alpha=0.2, zorder=1, linestyle='--')
    
    # 保存图片（高分辨率）
    plt.savefig('/home/ysh/new/src/zxcar_rl/maps/astard_path_blue_gradient.png', 
                dpi=200, bbox_inches='tight', facecolor='white')
    plt.show()

# ===================== 主函数 =====================
def main():
    try:
        # 1. 加载并处理地图
        print("加载地图并构建蓝色系渐变代价地图...")
        map_processor = MapProcessor(MAP_CONFIG)
        print(f"地图尺寸：{map_processor.map_width}x{map_processor.map_height} 像素")
        print(f"实际范围：x∈[{MAP_CONFIG['origin'][0]}, {MAP_CONFIG['origin'][0]+map_processor.map_width*MAP_CONFIG['resolution']}]m")
        print(f"          y∈[{MAP_CONFIG['origin'][1]}, {MAP_CONFIG['origin'][1]+map_processor.map_height*MAP_CONFIG['resolution']}]m")

        # 2. A*路径规划
        print("\n开始A*路径规划...")
        global_path = AStarPlanner(map_processor).plan(START_POINT, GOAL_POINT)
        print(f"全局路径总点数：{len(global_path)}")
        print(f"全局路径前5个点：{global_path[:5]}")

        # 3. 采样局部目标点
        print("\n采样局部目标点（每20个点）...")
        local_goals = sample_local_goals(global_path, SAMPLING_STEP)
        print(f"局部目标点数量：{len(local_goals)}")
        print("局部目标点列表：")
        for i, (x, y) in enumerate(local_goals):
            print(f"  局部目标点{i+1}：({x}m, {y}m)")

        # 4. 可视化结果
        print("\n生成蓝色系渐变可视化图...")
        visualize_result(map_processor, global_path, local_goals)

    except Exception as e:
        print(f"错误：{e}")

if __name__ == '__main__':
    main()