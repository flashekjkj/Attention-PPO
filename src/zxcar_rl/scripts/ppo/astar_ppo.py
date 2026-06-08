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
    'inflation_radius': 0.6
}

START_POINT = (-9.0, -9.0)
GOAL_POINT = (9.0, 9.0)

# 【新增】纯追踪前瞻距离 (米)
LOOKAHEAD_DISTANCE = 2.5 

# ===================== 图片保存配置 =====================
SAVE_PHOTOS = False  # 图片保存开关：True=保存，False=不保存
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
        self.resolution = config['resolution']  # 米/像素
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
            self.x = x  # 像素坐标
            self.y = y  # 像素坐标
            self.g = g  # 代价（像素）
            self.h = h
            self.f = g + h
            self.parent = parent

        def __lt__(self, other):
            return self.f < other.f

    def heuristic(self, x1, y1, x2, y2):
        # 启发函数：像素距离转换为米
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
                    path.append((round(world_x, 4), round(world_y, 4)))  # 提高精度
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

                # 计算真实物理代价（米）：对角线移动是√2*0.1米，正交移动是0.1米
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
    """
    精确计算路径总长度（米）
    """
    if len(path_points) < 2:
        return 0.0
    total_length = 0.0
    for i in range(1, len(path_points)):
        x1, y1 = path_points[i-1]
        x2, y2 = path_points[i]
        segment_length = math.hypot(x2 - x1, y2 - y1)
        total_length += segment_length
    return round(total_length, 4)

# ===================== 纯追踪目标点生成函数 =====================
def find_lookahead_point(current_pos, global_path, lookahead_dist):
    """
    根据当前位置在全局路径上找到前瞻点
    :param current_pos: (x, y) 当前位置
    :param global_path: 全局路径点列表 [(x1,y1), (x2,y2)...]
    :param lookahead_dist: 前瞻距离 (米)
    :return: (target_x, target_y), is_near_end
    """
    # 1. 找到路径上离当前位置最近的点
    min_dist = float('inf')
    closest_idx = 0
    for i, (px, py) in enumerate(global_path):
        dist = math.hypot(current_pos[0] - px, current_pos[1] - py)
        if dist < min_dist:
            min_dist = dist
            closest_idx = i

    # 2. 检查是否离终点很近了
    dist_to_final_goal = math.hypot(current_pos[0] - global_path[-1][0], 
                                      current_pos[1] - global_path[-1][1])
    
    if dist_to_final_goal < lookahead_dist:
        return global_path[-1], True

    # 3. 从最近点开始，向前累积距离
    accumulated_dist = 0.0
    for i in range(closest_idx, len(global_path) - 1):
        p_curr = global_path[i]
        p_next = global_path[i + 1]
        segment_dist = math.hypot(p_next[0] - p_curr[0], p_next[1] - p_curr[1])
        
        if accumulated_dist + segment_dist >= lookahead_dist:
            # 目标点就在这个线段上
            remaining_dist = lookahead_dist - accumulated_dist
            ratio = remaining_dist / segment_dist if segment_dist > 0 else 0
            tx = p_curr[0] + ratio * (p_next[0] - p_curr[0])
            ty = p_curr[1] + ratio * (p_next[1] - p_curr[1])
            return (tx, ty), False
        
        accumulated_dist += segment_dist

    # 如果前瞻距离超过了路径剩余长度，返回终点
    return global_path[-1], False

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
    # plt.grid(True, alpha=0.2, zorder=1, linestyle='--')
    
    # A*路径图保存机制
    if SAVE_PHOTOS:
        timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        save_filename = f'astar_path_{timestamp}.png'
        save_fullpath = os.path.join(PHOTO_SAVE_PATH, save_filename)
        # plt.savefig(save_fullpath, dpi=200, bbox_inches='tight', facecolor='white')
        print(f"[可视化] A*路径图已保存至: {save_fullpath}")
    
    # plt.show(block=False)
    # plt.pause(3)
    # plt.close()

# ===================== 第二部分：PPO局部规划模块 =====================
import sys
import rospkg
rospack = rospkg.RosPack()
package_path = rospack.get_path('zxcar_rl')
sys.path.insert(0, package_path + "/scripts/ppo")
sys.path.insert(0, package_path + "/scripts")

model_path = package_path + "/scripts/ppo/model/"
runs_path = package_path + "/scripts/ppo/runs/"

from utils import str2bool
import utils
from ppo import PPO_agent
import shutil
import argparse
import torch
import rospy
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Point, Pose, Quaternion
from tf.transformations import quaternion_from_euler
from ppo_gazebo_env import GZ_RL_ENV

plt.rcParams['font.sans-serif'] = ['DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

parser = argparse.ArgumentParser()
parser.add_argument('--dvc', type=str, default='cuda', help='网络计算设备')
parser.add_argument('--write', type=str2bool, default=False, help='是否用tensorboard记录')
parser.add_argument('--Loadmodel', type=str2bool, default=True, help='是否载入模型')
parser.add_argument('--ModelIdex', type=int, default=1000, help='载入模型的回合数')
parser.add_argument('--ModelName', type=str, default='model', help='模型文件夹名称')
parser.add_argument('--ModelTime', type=str, default='2000-12-28_00_00', help='模型文件夹时间后缀')
parser.add_argument('--seed', type=int, default=2, help='随机数种子')
parser.add_argument('--Max_train_eps', type=int, default=int(1), help='最大测试回合数')
parser.add_argument('--Max_train_time', type=int, default=int(30), help='最大测试分钟数')
parser.add_argument('--end_mode', type=str2bool, default=True, help='true:回合数结束, false:时间结束')
parser.add_argument('--save_interval', type=int, default=int(200), help='模型保存间隔')
parser.add_argument('--gamma', type=float, default=0.99, help='agent的gamma参数')
parser.add_argument('--net_width', type=int, default=256, help='网络隐藏层宽度')
parser.add_argument('--net_depth', type=int, default=2, help='网络隐藏层深度')
parser.add_argument('--lr_critic', type=float, default=0.001, help='Critic网络学习率')
parser.add_argument('--lr_actor', type=float, default=0.001, help='Actor网络学习率')
parser.add_argument('--batch_size', type=int, default=64, help='经验回放采样个数')
parser.add_argument('--train_exp_num', type=int, default=1024, help='经验回放区大小')
parser.add_argument('--lambd', type=float, default=0.95, help='GAE计算参数')
parser.add_argument('--adv_normalization', type=str2bool, default=False, help='优势函数归一化')
parser.add_argument('--entropy_init', type=float, default=0.2, help='熵正则项初始值')
parser.add_argument('--entropy_min', type=float, default=0.00001, help='熵正则项最小值')
parser.add_argument('--entropy_decay', type=float, default=0.98, help='熵正则项衰减率')
parser.add_argument('--clip_rate', type=float, default=0.2, help='PPO裁减率')
parser.add_argument('--K_epochs', type=int, default=10, help='每次train训练次数')
parser.add_argument('--l2_reg', type=float, default=0, help='critic网络权重正则化')
parser.add_argument('--car_name', type=str, default='car1', help='小车名称')
opt = parser.parse_args()
opt.dvc = torch.device(opt.dvc)

def get_car_real_position(env, car_name):
    """精确获取小车的真实世界坐标（米）"""
    try:
        if hasattr(env, 'abs_state') and len(env.abs_state) >= 2:
            x = round(env.abs_state[0], 4)
            y = round(env.abs_state[1], 4)
            return (x, y)
        else:
            return (0.0, 0.0)
    except Exception as e:
        rospy.logwarn(f"获取小车位置异常: {e}")
        return (0.0, 0.0)

def plot_car_path(episode_num, path_points, global_path, map_processor=None, save_path=runs_path):
    """绘制小车实际路径（含黑白障碍物地图背景）"""
    plt.figure(figsize=(12, 12))
    
    # ===================== 【核心修改】添加黑白障碍物地图背景 =====================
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
    # ================================================================================
    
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
    # plt.grid(True, linestyle='--', alpha=0.7, zorder=1)
    
    plt.title(
        f'Car Path - Episode {episode_num} (A* + PPO + Pure Pursuit)\n'
        f'Actual: {actual_path_length:.2f}m | A*: {global_path_length:.2f}m',
        fontsize=14
    )
    plt.xlabel('X Position (m)', fontsize=12)
    plt.ylabel('Y Position (m)', fontsize=12)
    plt.legend(loc='upper left', fontsize=10)
    
    # 小车路径图保存机制
    if SAVE_PHOTOS:
        timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        save_filename = f'car_path_episode_{episode_num}_{timestamp}.png'
        save_fullpath = os.path.join(PHOTO_SAVE_PATH, save_filename)
        # plt.savefig(save_fullpath, dpi=150, bbox_inches='tight')
        # print(f"[可视化] 小车路径图已保存至: {save_fullpath}")
    
    # plt.show(block=True)

def main():
    # ===================== 1. 先运行A*全局规划 =====================
    print("="*60)
    print("Step 1: 运行A*全局规划 (纯追踪模式)")
    print("="*60)
    try:
        map_processor = MapProcessor(MAP_CONFIG)
        global_path = AStarPlanner(map_processor).plan(START_POINT, GOAL_POINT)
        print(f"全局路径总点数: {len(global_path)}")
        print(f"前瞻距离设置: {LOOKAHEAD_DISTANCE}m")
        visualize_astar_result(map_processor, global_path)
    except Exception as e:
        print(f"A*规划失败: {e}")
        return

    # ===================== 2. 初始化PPO环境 =====================
    print("\n" + "="*60)
    print("Step 2: 初始化PPO局部规划环境")
    print("="*60)
    env = GZ_RL_ENV(opt.car_name)
    opt.state_dim = env.state_dim
    opt.action_dim = env.action_dim
    MaxEpisodes = opt.Max_train_eps
    algo_name = 'ppo'
    model_name = opt.ModelName
    model_time = opt.ModelTime
    model_idex = opt.ModelIdex

    torch.manual_seed(opt.seed)
    torch.cuda.manual_seed(opt.seed)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False

    time_start = str(datetime.now())[0:-10].replace(' ', '_').replace(':', '_')
    print(f"Env: GZ_RL_ENV, Model: {model_name}")
    print("="*60)

    if opt.write:
        from torch.utils.tensorboard import SummaryWriter
        writepath = runs_path + 'test--{}--S{}--{}--{}'.format(algo_name, opt.seed, opt.ModelName, time_start)
        if os.path.exists(writepath):
            shutil.rmtree(writepath)
        writer = SummaryWriter(log_dir=writepath)

    agent = PPO_agent(time_start, model_name,** vars(opt))
    if opt.Loadmodel:
        agent.load(model_name, model_time, algo_name, model_idex)

    # ===================== 3. 重置环境和小车 =====================
    total_episode = 0
    env.isReseting = True
    
    try:
        # 重置小车到起点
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

        # 初始目标点设为起点附近的第一个前瞻点
        initial_lookahead, _ = find_lookahead_point(START_POINT, global_path, LOOKAHEAD_DISTANCE)
        state_goal = ModelState()
        state_goal.model_name = env.ns + '_tgt_point'
        state_goal.pose = Pose(
            Point(initial_lookahead[0], initial_lookahead[1], 0.0),
            Quaternion(0, 0, 0, 1)
        )
        env.abs_state[2] = initial_lookahead[0]
        env.abs_state[3] = initial_lookahead[1]
        env.set_state(state_goal)
        
    except Exception as e:
        rospy.logerr(f"环境重置失败: {str(e)}")

    env._ctr_robot_discrete_(7)
    env.isCollision = False
    env.isReach = False
    env.isOutRange = False
    env.isOutMaxStep = False
    env.stepNum = 0
    
    # 初始化距离和角度
    env.d2goal_now = utils.getDistance(
        Point(env.abs_state[0], env.abs_state[1], 0.0),
        Point(env.abs_state[2], env.abs_state[3], 0.0)
    )
    env.a2goal_now = utils.getTgtAgl(
        px=env.abs_state[0], py=env.abs_state[1],
        gx=env.abs_state[2], gy=env.abs_state[3],
        psi=env.abs_state[4]
    )
    
    rospy.sleep(1.0)
    env.isReseting = False
    env._wait_for_data()
    env._update_state_(7)
    s = env.relative_state.copy()

    eps_r = 0
    win_num = 0

    # ===================== 4. 主控制循环 =====================
    print("\n" + "="*60)
    print("Step 4: 开始导航 (纯追踪模式)")
    print("="*60)
    
    while total_episode < MaxEpisodes:
        done = False
        a_init = 7
        s, _1, _2, _3, _4 = env.step(a_init)

        episode_steps = 0
        path_points = []
        actual_path_length = 0.0

        # 记录初始位置
        current_position = get_car_real_position(env, opt.car_name)
        path_points.append(current_position)
        last_position = current_position

        rospy.loginfo(f"\nEpisode {total_episode+1} - 开始")

        while not done:
            episode_steps += 1

            # ============= 计算动态前瞻点 =============
            current_position = get_car_real_position(env, opt.car_name)
            lookahead_point, is_near_end = find_lookahead_point(
                current_position, global_path, LOOKAHEAD_DISTANCE
            )
            
            # ============= 更新环境内部的目标点 =============
            env.abs_state[2] = lookahead_point[0]
            env.abs_state[3] = lookahead_point[1]
            
            # 更新Gazebo里的可视化小球
            try:
                state_goal = ModelState()
                state_goal.model_name = env.ns + '_tgt_point'
                state_goal.pose = Pose(
                    Point(lookahead_point[0], lookahead_point[1], 0.0),
                    Quaternion(0, 0, 0, 1)
                )
                env.set_state(state_goal)
            except:
                pass

            # PPO选择动作
            a, pi_a = agent.select_action(s, deterministic=True)
            s_, r, dw, tr, info = env.step(a)

            # 记录路径
            current_position = get_car_real_position(env, opt.car_name)
            path_points.append(current_position)
            
            step_distance = math.hypot(
                current_position[0] - last_position[0],
                current_position[1] - last_position[1]
            )
            actual_path_length += step_distance
            last_position = current_position

            # 检查是否到达最终目标
            dist_to_final_goal = math.hypot(
                current_position[0] - GOAL_POINT[0],
                current_position[1] - GOAL_POINT[1]
            )
            
            done = (dw | tr)
            
            # 强制终止条件：如果离最终点很近了
            if dist_to_final_goal < 0.5:
                done = True
                win_num += 1
                rospy.loginfo(f"Episode {total_episode+1} - 到达最终目标！")

            eps_r += r
            s = s_

            if episode_steps % 50 == 0:
                rospy.loginfo(
                    f"Step {episode_steps} | Pos: ({current_position[0]:.2f}, {current_position[1]:.2f}) | "
                    f"Lookahead: ({lookahead_point[0]:.2f}, {lookahead_point[1]:.2f})"
                )

        total_episode += 1
        
        final_actual_length = calculate_path_length(path_points)
        global_path_length = calculate_path_length(global_path)

        # ===================== 【修改】传入 map_processor 以绘制地图背景 =====================
        plot_car_path(total_episode, path_points, global_path, map_processor)

        if opt.write:
            writer.add_scalar('ep_r', eps_r, global_step=total_episode)
            writer.add_scalar('episode_steps', episode_steps, global_step=total_episode)

        print(f"\n=== Episode {total_episode} 结果 ===")
        print(f"回合奖励: {int(eps_r)}")
        print(f"总步数: {episode_steps}")
        print(f"实际行驶路径: {final_actual_length:.4f} 米")
        print("="*60)

        eps_r = 0

    env.close()

    success_rate = round(win_num/total_episode*100, 3) if total_episode > 0 else 0.0
    print(f"\n===== 测试结束总结 =====")
    print(f"总测试回合数: {total_episode}")
    print(f"胜利次数: {win_num}")
    print(f"成功率: {success_rate}%")

if __name__ == '__main__':
    main()