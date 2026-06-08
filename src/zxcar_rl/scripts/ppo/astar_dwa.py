#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# ===================== 第一部分：A*全局规划模块 =====================
import cv2
import numpy as np
import math
import heapq
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import matplotlib.colors as mcolors
import os
from datetime import datetime

# ===================== A*核心参数配置 =====================
MAP_CONFIG = {
    'image_path': '/home/ysh/new/src/zxcar_rl/maps/astard.pgm',
    'resolution': 0.1,  # 每个像素代表0.1米
    'origin': (-10.0, -10.0),
    'negate': 0,
    'occupied_thresh': 0.65,
    'free_thresh': 0.196,
    # 【修改1】将A*膨胀半径从0.3提升至0.55。必须大于DWA的robot_radius，确保全局路径不会把车引向绝路
    'inflation_radius': 0.7 
}

START_POINT = (-9.0, -9.0)
GOAL_POINT = (9.0, 9.0)

# ===================== 图片保存配置 =====================
SAVE_PHOTOS = True  # 图片保存开关：True=保存，False=不保存
PHOTO_SAVE_PATH = '/home/ysh/new/src/zxcar_rl/photo'  # 图片保存路径

# 确保保存目录存在
if SAVE_PHOTOS:
    os.makedirs(PHOTO_SAVE_PATH, exist_ok=True)
# ============================================================

# 预计算理论直线距离（基准值）
STRAIGHT_LINE_DISTANCE = math.hypot(
    GOAL_POINT[0] - START_POINT[0],
    GOAL_POINT[1] - START_POINT[1]
)

COLOR_CONFIG = {
    'obstacle': '#121212',
    'inflation_deep': '#003366',
    'inflation_light': '#cce5ff',
    'free_space': '#ffffff',
    'path': '#ff6b6b',
    'local_goal': '#ffc107',
    'start': '#28a745',
    'goal': '#dc3545'
}

class MapProcessor:
    def __init__(self, config):
        self.config = config
        self.map_img = cv2.imread(config['image_path'], cv2.IMREAD_GRAYSCALE)
        if self.map_img is None:
            raise FileNotFoundError(f"无法加载地图文件: {config['image_path']}")
        
        self.map_height, self.map_width = self.map_img.shape
        self.resolution = config['resolution']  
        self.origin_x, self.origin_y = config['origin']
        self.inflation_radius = config['inflation_radius']
        
        self.binary_map = self._binary_map()
        self.distance_m = self._calculate_distance_transform()
        self.visual_map = self._create_blue_gradient_map()

    def _binary_map(self):
        binary_map = np.ones_like(self.map_img, dtype=np.uint8) * 255
        free_mask = self.map_img > (self.config['free_thresh'] * 255)
        binary_map[free_mask] = 0
        occupied_mask = self.map_img < (self.config['occupied_thresh'] * 255)
        binary_map[occupied_mask] = 255
        return binary_map

    def _calculate_distance_transform(self):
        inverted_map = 255 - self.binary_map
        distance_pixel = cv2.distanceTransform(inverted_map, cv2.DIST_L2, cv2.DIST_MASK_5)
        distance_m = distance_pixel * self.resolution
        return distance_m

    def _create_blue_gradient_map(self):
        visual_map = np.ones((self.map_height, self.map_width, 3), dtype=np.uint8) * 255
        
        obstacle_mask = self.binary_map == 255
        inflation_mask = (self.distance_m > 0) & (self.distance_m <= self.inflation_radius)
        free_mask = ~(obstacle_mask | inflation_mask)
        
        def hex2rgb(hex_color):
            rgb = mcolors.hex2color(hex_color)
            return (int(rgb[0]*255), int(rgb[1]*255), int(rgb[2]*255))
        
        obstacle_rgb = hex2rgb(COLOR_CONFIG['obstacle'])
        deep_blue_rgb = hex2rgb(COLOR_CONFIG['inflation_deep'])
        light_blue_rgb = hex2rgb(COLOR_CONFIG['inflation_light'])
        free_rgb = hex2rgb(COLOR_CONFIG['free_space'])
        
        visual_map[free_mask] = free_rgb
        visual_map[obstacle_mask] = obstacle_rgb
        
        if np.any(inflation_mask):
            normalized_dist = self.distance_m[inflation_mask] / self.inflation_radius
            for i, (y, x) in enumerate(np.argwhere(inflation_mask)):
                t = normalized_dist[i]
                r = int(deep_blue_rgb[0] * (1 - t) + light_blue_rgb[0] * t)
                g = int(deep_blue_rgb[1] * (1 - t) + light_blue_rgb[1] * t)
                b = int(deep_blue_rgb[2] * (1 - t) + light_blue_rgb[2] * t)
                visual_map[y, x] = (r, g, b)
        
        return visual_map

    def world2pixel(self, x, y):
        pixel_x = int((x - self.origin_x) / self.resolution)
        pixel_y = self.map_height - int((y - self.origin_y) / self.resolution)
        pixel_x = max(0, min(self.map_width-1, pixel_x))
        pixel_y = max(0, min(self.map_height-1, pixel_y))
        return (pixel_x, pixel_y)

    def pixel2world(self, pixel_x, pixel_y):
        x = self.origin_x + pixel_x * self.resolution
        y = self.origin_y + (self.map_height - pixel_y) * self.resolution
        return (x, y)

    def is_occupied(self, pixel_x, pixel_y):
        if self.binary_map[pixel_y, pixel_x] == 255:
            return True
        if 0 < self.distance_m[pixel_y, pixel_x] <= self.inflation_radius:
            return True
        return False

class AStarPlanner:
    def __init__(self, map_processor):
        self.map_processor = map_processor
        self.directions = [
            (0, 1), (1, 0), (0, -1), (-1, 0),
            (1, 1), (1, -1), (-1, 1), (-1, -1)
        ]

    class Node:
        def __init__(self, x, y, g=0, h=0, parent=None):
            self.x = x  
            self.y = y  
            self.g = g  
            self.h = h
            self.f = g + h
            self.parent = parent

        def __lt__(self, other):
            return self.f < other.f

    def heuristic(self, x1, y1, x2, y2):
        return math.hypot(x2 - x1, y2 - y1) * self.map_processor.resolution

    def plan(self, start_world, goal_world):
        start_p = self.map_processor.world2pixel(*start_world)
        goal_p = self.map_processor.world2pixel(*goal_world)

        if self.map_processor.is_occupied(*start_p):
            raise ValueError(f"起点{start_world}位于障碍物/膨胀区域")
        if self.map_processor.is_occupied(*goal_p):
            raise ValueError(f"终点{goal_world}位于障碍物/膨胀区域")

        open_list = []
        close_set = set()

        start_node = self.Node(*start_p, g=0, h=self.heuristic(*start_p, *goal_p))
        heapq.heappush(open_list, start_node)

        while open_list:
            current_node = heapq.heappop(open_list)

            if (current_node.x, current_node.y) == goal_p:
                path = []
                while current_node:
                    world_x, world_y = self.map_processor.pixel2world(current_node.x, current_node.y)
                    path.append((round(world_x, 4), round(world_y, 4))) 
                    current_node = current_node.parent
                return path[::-1]

            close_set.add((current_node.x, current_node.y))

            for dx, dy in self.directions:
                nx = current_node.x + dx
                ny = current_node.y + dy

                if nx < 0 or nx >= self.map_processor.map_width or ny < 0 or ny >= self.map_processor.map_height:
                    continue
                if self.map_processor.is_occupied(nx, ny):
                    continue
                if (nx, ny) in close_set:
                    continue

                step_cost = math.hypot(dx, dy) * self.map_processor.resolution
                g_cost = current_node.g + step_cost
                h_cost = self.heuristic(nx, ny, *goal_p)
                new_node = self.Node(nx, ny, g_cost, h_cost, current_node)

                in_open = False
                for node in open_list:
                    if (node.x, node.y) == (nx, ny):
                        in_open = True
                        if node.g > g_cost:
                            node.g = g_cost
                            node.f = g_cost + h_cost
                            node.parent = current_node
                        break

                if not in_open:
                    heapq.heappush(open_list, new_node)

        raise RuntimeError("A*未找到可行路径")

def calculate_path_length(path_points):
    if len(path_points) < 2:
        return 0.0
    total_length = 0.0
    for i in range(1, len(path_points)):
        x1, y1 = path_points[i-1]
        x2, y2 = path_points[i]
        segment_length = math.hypot(x2 - x1, y2 - y1)
        total_length += segment_length
    return round(total_length, 4)

def visualize_astar_result(map_processor, global_path):
    plt.figure(figsize=(12, 12))
    plt.imshow(map_processor.visual_map, origin='upper')
    
    path_pixel = [map_processor.world2pixel(x, y) for x, y in global_path]
    path_x = [p[0] for p in path_pixel]
    path_y = [p[1] for p in path_pixel]
    plt.plot(path_x, path_y, color=COLOR_CONFIG['path'], linewidth=2.5, label='Global Path (A*)', zorder=3)
    
    global_path_length = calculate_path_length(global_path)
    
    start_p = map_processor.world2pixel(*START_POINT)
    goal_p = map_processor.world2pixel(*GOAL_POINT)
    plt.scatter(start_p[0], start_p[1], color=COLOR_CONFIG['start'], s=120, label='Start', zorder=6, edgecolors='black', linewidth=1)
    plt.scatter(goal_p[0], goal_p[1], color=COLOR_CONFIG['goal'], s=120, label='Goal', zorder=6, edgecolors='black', linewidth=1)
    
    tick_spacing = 100
    plt.xticks(np.arange(0, map_processor.map_width+1, tick_spacing), 
               [f'{map_processor.pixel2world(x, 0)[0]:.0f}m' for x in np.arange(0, map_processor.map_width+1, tick_spacing)])
    plt.yticks(np.arange(0, map_processor.map_height+1, tick_spacing), 
               [f'{map_processor.pixel2world(0, y)[1]:.0f}m' for y in np.arange(0, map_processor.map_height+1, tick_spacing)])
    
    plt.xlabel('X (m)', fontsize=12)
    plt.ylabel('Y (m)', fontsize=12)
    plt.title(
        f'A* Global Path\n'
        f'A* Path Length: {global_path_length:.2f}m | Straight Line: {STRAIGHT_LINE_DISTANCE:.2f}m',
        fontsize=14, pad=20
    )
    plt.legend(loc='upper left', fontsize=10, framealpha=0.9)
    # plt.grid(True, alpha=0.2, zorder=1, linestyle='--')  # 已注释掉网格线
    
    # A*路径图保存机制
    if SAVE_PHOTOS:
        timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        save_filename = f'astar_path_{timestamp}.png'
        save_fullpath = os.path.join(PHOTO_SAVE_PATH, save_filename)
        plt.savefig(save_fullpath, dpi=200, bbox_inches='tight', facecolor='white')
        print(f"[可视化] A*路径图已保存至: {save_fullpath}")
    
    plt.show(block=False)
    plt.pause(3)
    plt.close()

# ===================== 第二部分：DWA + 纯追踪 + 避障模块 =====================
import sys
import rospkg
import rospy
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Point, Pose, Quaternion, Twist
from tf.transformations import quaternion_from_euler
from ppo_gazebo_env import GZ_RL_ENV

plt.rcParams['font.sans-serif'] = ['DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

# ===================== 核心参数配置 =====================
DWA_CONFIG = {
    'v_min': 0.0,
    'v_max': 1.5,          # 【维持不变】满足你不减小速度的需求
    'w_min': -1.5,
    'w_max': 1.5,
    'v_reso': 0.05,
    'w_reso': 0.1,
    'dt': 0.1,
    'predict_time': 2.5,   # 【修改2】增加预测时间(从2.0改为2.5)。高速状态下需要看向更远的地方，提前规划转向
    'heading_weight': 0.15,# 【修改3】稍微降低航向权重，防止小车为了强行回到路径上而忽略墙壁
    'velocity_weight': 0.4,# 【修改4】降低速度权重，在障碍物面前不要一味图快
    'obstacle_weight': 3.0,# 【修改5】大幅提升避障权重(从0.5提升到3.0)，强制其对障碍物保持敬畏
    'robot_radius': 0.4,   
    'v_accel_max': 0.8,    
    'w_accel_max': 1.5     
}

# 纯追踪前瞻距离 (米)
LOOKAHEAD_DISTANCE = 2.0 

# 激光雷达参数
LASER_CONFIG = {
    'max_range': 5.0,       
    'min_range': 0.2,       
    'angle_min': -math.pi,  
    'angle_max': math.pi,
    'angle_increment': 0.01745  
}

class DWAPlanner:
    def __init__(self, config):
        self.config = config

    def plan(self, x, goal, ob):
        dw = self._calc_dynamic_window(x)
        best_v, best_w, best_trajectory = self._calc_final_input(x, dw, goal, ob)
        return best_v, best_w, best_trajectory

    def _calc_dynamic_window(self, x):
        Vs = [self.config['v_min'], self.config['v_max'],
              self.config['w_min'], self.config['w_max']]
        Vd = [
            max(Vs[0], x[3] - self.config['v_accel_max'] * self.config['dt']),
            min(Vs[1], x[3] + self.config['v_accel_max'] * self.config['dt']),
            max(Vs[2], x[4] - self.config['w_accel_max'] * self.config['dt']),
            min(Vs[3], x[4] + self.config['w_accel_max'] * self.config['dt'])
        ]
        return Vd

    def _calc_final_input(self, x, dw, goal, ob):
        min_cost = float('inf')
        best_v = 0.0
        best_w = 0.0
        best_trajectory = [x]

        for v in np.arange(dw[0], dw[1], self.config['v_reso']):
            for w in np.arange(dw[2], dw[3], self.config['w_reso']):
                trajectory = self._predict_trajectory(x, v, w)
                
                heading_cost = self._calc_heading_cost(trajectory, goal)
                velocity_cost = self._calc_velocity_cost(v)
                obstacle_cost = self._calc_obstacle_cost(trajectory, ob)
                
                if obstacle_cost == float('inf'):
                    continue
                    
                total_cost = (self.config['heading_weight'] * heading_cost +
                              self.config['velocity_weight'] * velocity_cost +
                              self.config['obstacle_weight'] * obstacle_cost)

                if total_cost < min_cost:
                    min_cost = total_cost
                    best_v = v
                    best_w = w
                    best_trajectory = trajectory

        return best_v, best_w, best_trajectory

    def _predict_trajectory(self, x_init, v, w):
        trajectory = []
        x = np.array(x_init)
        time = 0.0
        while time <= self.config['predict_time']:
            x = self._motion_model(x, v, w)
            trajectory.append(x.copy())
            time += self.config['dt']
        return trajectory

    def _motion_model(self, x, v, w):
        x[0] += v * math.cos(x[2]) * self.config['dt']
        x[1] += v * math.sin(x[2]) * self.config['dt']
        x[2] += w * self.config['dt']
        x[3] = v
        x[4] = w
        return x

    def _calc_heading_cost(self, trajectory, goal):
        dx = goal[0] - trajectory[-1][0]
        dy = goal[1] - trajectory[-1][1]
        goal_angle = math.atan2(dy, dx)
        angle_diff = goal_angle - trajectory[-1][2]
        return abs(math.atan2(math.sin(angle_diff), math.cos(angle_diff)))

    def _calc_velocity_cost(self, v):
        return self.config['v_max'] - v

    def _calc_obstacle_cost(self, trajectory, ob):
        min_dist = float('inf')
        robot_radius = self.config['robot_radius']
        
        if len(ob) == 0:
            return 0.0
        
        for point in trajectory:
            for (ox, oy) in ob:
                dist = math.hypot(point[0] - ox, point[1] - oy)
                if dist <= robot_radius:
                    return float('inf')
                if dist < min_dist:
                    min_dist = dist
        
        if min_dist != float('inf'):
            # 【修改6】引入更平滑的安全边际计算，让代价在靠近墙体时呈指数爆发式增长
            safe_margin = min_dist - robot_radius
            if safe_margin < 0.1: # 离墙小于10cm时极度危险
                return 100.0 / (safe_margin + 0.001)
            return 1.0 / (safe_margin ** 2)
            
        return float('inf')

# ===================== 纯追踪目标点生成函数 =====================
def find_lookahead_point(current_pos, global_path, lookahead_dist):
    min_dist = float('inf')
    closest_idx = 0
    for i, (px, py) in enumerate(global_path):
        dist = math.hypot(current_pos[0] - px, current_pos[1] - py)
        if dist < min_dist:
            min_dist = dist
            closest_idx = i

    accumulated_dist = 0.0
    target_idx = closest_idx
    
    dist_to_final_goal = math.hypot(current_pos[0] - global_path[-1][0], 
                                      current_pos[1] - global_path[-1][1])
    
    if dist_to_final_goal < lookahead_dist:
        return global_path[-1], True

    for i in range(closest_idx, len(global_path) - 1):
        p_curr = global_path[i]
        p_next = global_path[i + 1]
        segment_dist = math.hypot(p_next[0] - p_curr[0], p_next[1] - p_curr[1])
        
        if accumulated_dist + segment_dist >= lookahead_dist:
            remaining_dist = lookahead_dist - accumulated_dist
            ratio = remaining_dist / segment_dist if segment_dist > 0 else 0
            tx = p_curr[0] + ratio * (p_next[0] - p_curr[0])
            ty = p_curr[1] + ratio * (p_next[1] - p_curr[1])
            return (tx, ty), False
        
        accumulated_dist += segment_dist
        target_idx = i + 1

    return global_path[-1], False

# ===================== 激光雷达数据处理函数 =====================
def get_obstacles_from_laser(env, car_pose):
    obstacles = []
    
    try:
        if hasattr(env, 'laser_data') and len(env.laser_data) > 0:
            laser_ranges = env.laser_data
            car_x, car_y, car_theta = car_pose
            
            # 【优化】为了降低计算量，可以隔点采样激光雷达数据（如果是几百线的）
            # 这里以步长3采样，能显著降低DWA的循环计算耗时，使得控制频率更高，反应更快
            for i in range(0, len(laser_ranges), 3):
                r = laser_ranges[i]
                if r < LASER_CONFIG['min_range'] or r > LASER_CONFIG['max_range']:
                    continue
                
                angle = LASER_CONFIG['angle_min'] + i * LASER_CONFIG['angle_increment']
                ox = car_x + r * math.cos(car_theta + angle)
                oy = car_y + r * math.sin(car_theta + angle)
                
                obstacles.append((ox, oy))
        
        obstacles = list(set(obstacles))
        return obstacles
    
    except Exception as e:
        rospy.logwarn(f"激光数据处理异常: {e}")
        return []

def get_car_real_position(env, car_name):
    try:
        if hasattr(env, 'abs_state') and len(env.abs_state) >= 5:
            x = round(env.abs_state[0], 4)
            y = round(env.abs_state[1], 4)
            theta = round(env.abs_state[4], 4)
            return (x, y, theta)
        else:
            return (0.0, 0.0, 0.0)
    except Exception as e:
        rospy.logwarn(f"获取小车位置异常: {e}")
        return (0.0, 0.0, 0.0)

def plot_car_path(episode_num, path_points, global_path, map_processor=None, save_path='/home/ysh/new/src/zxcar_rl/maps'):
    """绘制小车实际路径（含黑白障碍物地图背景）"""
    plt.figure(figsize=(12, 12))
    
    # ===================== 添加黑白障碍物地图背景 =====================
    if map_processor is not None:
        # 计算地图的世界坐标范围
        x_min = map_processor.origin_x
        x_max = map_processor.origin_x + map_processor.map_width * map_processor.resolution
        y_min = map_processor.origin_y
        y_max = map_processor.origin_y + map_processor.map_height * map_processor.resolution
        
        # 显示二值地图：使用 gray_r 反转灰度，使障碍物(255)显示为黑色，自由空间(0)显示为白色
        plt.imshow(
            map_processor.binary_map,
            cmap='gray_r',  # 反转灰度：255->黑, 0->白
            origin='upper',
            extent=[x_min, x_max, y_min, y_max],  # 对齐世界坐标
            zorder=0  # 放在最底层
        )
    # ====================================================================
    
    actual_path_length = calculate_path_length(path_points)
    global_path_length = calculate_path_length(global_path)
    
    if path_points:
        x_coords = [p[0] for p in path_points]
        y_coords = [p[1] for p in path_points]
        plt.plot(x_coords, y_coords, 'b-', linewidth=2, 
                 label='Actual Car Path', alpha=0.8, zorder=3)
        plt.scatter(x_coords, y_coords, c='blue', s=15, alpha=0.7, zorder=4)
        plt.scatter(x_coords[0], y_coords[0], c='green', s=120, label='Start', zorder=6, edgecolors='black')
        plt.scatter(x_coords[-1], y_coords[-1], c='orange', s=120, label='Final Position', zorder=6, edgecolors='black')
    
    if global_path:
        gx = [p[0] for p in global_path]
        gy = [p[1] for p in global_path]
        plt.plot(gx, gy, 'r--', linewidth=1.5, 
                 label='A* Global Path', alpha=0.6, zorder=2)
    
    plt.scatter(GOAL_POINT[0], GOAL_POINT[1], c='red', s=120, label='Final Goal', zorder=6, edgecolors='black')
    
    plt.xlim(-10.5, 10.5)
    plt.ylim(-10.5, 10.5)
    plt.xticks(np.arange(-10, 11, 2))
    plt.yticks(np.arange(-10, 11, 2))
    # plt.grid(True, linestyle='--', alpha=0.7)  # 已注释掉网格线
    
    plt.title(
        f'Car Path - Episode {episode_num} (A* + DWA + Pure Pursuit + Obstacle Avoidance)\n'
        f'Actual: {actual_path_length:.2f}m | A*: {global_path_length:.2f}m',
        fontsize=14
    )
    plt.xlabel('X Position (m)', fontsize=12)
    plt.ylabel('Y Position (m)', fontsize=12)
    plt.legend(loc='upper left', fontsize=10)
    
    # ===================== 小车路径图保存机制 =====================
    if SAVE_PHOTOS:
        timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        save_filename = f'car_path_episode_{episode_num}_dwa_{timestamp}.png'
        save_fullpath = os.path.join(PHOTO_SAVE_PATH, save_filename)
        plt.savefig(save_fullpath, dpi=150, bbox_inches='tight')
        print(f"[可视化] 小车路径图已保存至: {save_fullpath}")
    
    plt.show(block=True)

def main():
    print("="*60)
    print("Step 1: 运行A*全局规划")
    print("="*60)
    try:
        map_processor = MapProcessor(MAP_CONFIG)
        global_path = AStarPlanner(map_processor).plan(START_POINT, GOAL_POINT)
        print(f"全局路径总点数: {len(global_path)}")
        visualize_astar_result(map_processor, global_path)
    except Exception as e:
        print(f"A*规划失败: {e}")
        return

    print("\n" + "="*60)
    print("Step 2: 初始化环境")
    print("="*60)
    
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--car_name', type=str, default='car1', help='小车名称')
    opt, unknown = parser.parse_known_args()
    
    env = GZ_RL_ENV(opt.car_name)
    dwa_planner = DWAPlanner(DWA_CONFIG)
    
    cmd_vel_topic = '/{}/cmd_vel'.format(opt.car_name)
    cmd_vel_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=10)
    rospy.loginfo(f"速度控制话题已绑定: {cmd_vel_topic}")
    rospy.loginfo(f"使用纯追踪模式，前瞻距离: {LOOKAHEAD_DISTANCE}m")
    rospy.loginfo(f"DWA避障权重: {DWA_CONFIG['obstacle_weight']}, 机器人安全半径: {DWA_CONFIG['robot_radius']}m")
    
    print("\n" + "="*60)
    print("Step 3: 重置环境到起点")
    print("="*60)
    
    total_episode = 0
    MaxEpisodes = 1
    env.isReseting = True
    
    try:
        state_car = ModelState()
        state_car.model_name = env.ns
        init_x, init_y = START_POINT
        init_yaw = 0.0
        state_car.pose = Pose(
            Point(init_x, init_y, 0.0),
            Quaternion(*quaternion_from_euler(0, 0, init_yaw))
        )
        env.abs_state[0] = init_x
        env.abs_state[1] = init_y
        env.abs_state[4] = init_yaw
        env.set_state(state_car)
        rospy.loginfo(f"成功重置小车位置到: ({init_x:.4f}, {init_y:.4f})")

        state_goal = ModelState()
        state_goal.model_name = env.ns + '_tgt_point'
        goal_x, goal_y = GOAL_POINT
        state_goal.pose = Pose(
            Point(goal_x, goal_y, 0.0),
            Quaternion(0, 0, 0, 1)
        )
        env.abs_state[2] = goal_x
        env.abs_state[3] = goal_y
        env.set_state(state_goal)
    except Exception as e:
        rospy.logerr(f"环境重置失败: {str(e)}")

    env.isCollision = False
    env.isReach = False
    env.isOutRange = False
    env.stepNum = 0
    rospy.sleep(1.0)
    env.isReseting = False
    env._wait_for_data()

    print("\n" + "="*60)
    print("Step 4: 开始导航 (DWA+纯追踪+避障)")
    print("="*60)
    
    while total_episode < MaxEpisodes:
        done = False
        episode_steps = 0
        path_points = []
        
        x_real, y_real, theta_real = get_car_real_position(env, opt.car_name)
        current_state = np.array([x_real, y_real, theta_real, 0.0, 0.0]) 
        path_points.append((current_state[0], current_state[1]))

        rate = rospy.Rate(10)
        
        last_log_time = rospy.Time.now()
        
        while not done and not rospy.is_shutdown():
            episode_steps += 1
            
            x_real, y_real, theta_real = get_car_real_position(env, opt.car_name)
            current_state[0] = x_real
            current_state[1] = y_real
            current_state[2] = theta_real
            car_pose = (x_real, y_real, theta_real)
            
            current_pos = (x_real, y_real)
            local_goal, is_near_end = find_lookahead_point(current_pos, global_path, LOOKAHEAD_DISTANCE)
            
            obstacles = get_obstacles_from_laser(env, car_pose)
            
            v, w, trajectory = dwa_planner.plan(current_state, local_goal, obstacles)
            
            current_state[3] = v
            current_state[4] = w
            
            twist_cmd = Twist()
            twist_cmd.linear.x = v
            twist_cmd.angular.z = w
            cmd_vel_pub.publish(twist_cmd)
            
            path_points.append((x_real, y_real))
            
            if (rospy.Time.now() - last_log_time).to_sec() > 1.0:
                obstacle_count = len(obstacles)
                rospy.loginfo(
                    f"Pos: ({x_real:.2f}, {y_real:.2f}) | "
                    f"Target: ({local_goal[0]:.2f}, {local_goal[1]:.2f}) | "
                    f"v: {v:.2f} | w: {w:.2f} | "
                    f"Obstacles: {obstacle_count}"
                )
                last_log_time = rospy.Time.now()

            dist_to_final_goal = math.hypot(x_real - GOAL_POINT[0], y_real - GOAL_POINT[1])
            
            if env.isCollision:
                rospy.logerr("检测到碰撞！停止小车")
                cmd_vel_pub.publish(Twist())
                done = True
            
            if dist_to_final_goal < 0.5:
                rospy.loginfo("到达最终目标！")
                cmd_vel_pub.publish(Twist())
                done = True
            
            if episode_steps > 1500:
                rospy.logwarn("超时退出")
                cmd_vel_pub.publish(Twist())
                done = True

            rate.sleep()

        total_episode += 1
        # ===================== 传入 map_processor 以绘制地图背景 =====================
        plot_car_path(total_episode, path_points, global_path, map_processor)
        
        final_actual_length = calculate_path_length(path_points)
        print(f"\n=== Episode {total_episode} 结果 ===")
        print(f"总步数: {episode_steps}")
        print(f"实际行驶路径: {final_actual_length:.4f} 米")
        print(f"是否碰撞: {env.isCollision}")
        print(f"是否到达目标: {dist_to_final_goal < 0.5}")

    env.close()

if __name__ == '__main__':
    main()