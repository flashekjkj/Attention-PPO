#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# 路径相关设置
import sys
import rospkg
rospack = rospkg.RosPack()
package_path = rospack.get_path('zxcar_rl')
sys.path.insert(0,package_path + "/scripts/ppo")
sys.path.insert(0,package_path + "/scripts")

model_path = package_path+"/scripts/ppo/model/"
runs_path = package_path+"/scripts/ppo/runs/"

# 导入 Sparrow_V3 环境包
from utils import str2bool
import utils

# 导入其他功能包
from datetime import datetime
from ppo_att import PPO_agent
import os, shutil
import argparse
import torch
import rospy
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Point, Pose, Quaternion
import math
import matplotlib.pyplot as plt
import numpy as np
from tf.transformations import quaternion_from_euler
import cv2  # <-- 新增：用于读取PGM地图

from ppo_gazebo_env import GZ_RL_ENV

# 设置matplotlib中文显示
plt.rcParams['font.sans-serif'] = ['DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

parser = argparse.ArgumentParser()

'''PPO 算法 相关配置'''
parser.add_argument('--dvc', type=str, default='cuda', help='网络计算设备')
parser.add_argument('--write', type=str2bool, default=False, help='是否用tensorboard记录训练过程,是否保存模型')
parser.add_argument('--Loadmodel', type=str2bool, default=True, help='是否载入模型')
parser.add_argument('--ModelIdex', type=int, default=1000, help='载入哪一个模型(模型文件名称最后的表示训练回合数的整数值),必须指定')
parser.add_argument('--ModelName', type=str, default='model', help='模型文件夹名称，必须指定')
parser.add_argument('--ModelTime', type=str, default='2000-12-28_00_00', help='模型文件夹的时间后缀，必须指定')

parser.add_argument('--seed', type=int, default=2, help='随机数种子')
parser.add_argument('--Max_train_eps', type=int, default=int(1), help='最大训练回合数')
parser.add_argument('--Max_train_time', type=int, default=int(30), help='最大训练分钟数')
parser.add_argument('--end_mode', type=str2bool, default=True, help='按照最大训练时间来结束还是按照最大回合数来结束训练,true:回合数, false:时间')
parser.add_argument('--save_interval', type=int, default=int(200), help='多少回合保存一次模型')


parser.add_argument('--gamma', type=float, default=0.99, help='agent的gamma参数')
parser.add_argument('--net_width', type=int, default=256, help='网络隐藏层宽度')
parser.add_argument('--net_depth', type=int, default=2, help='网络隐藏层深度,默认隐藏层深度为1')
parser.add_argument('--lr_critic', type=float, default=0.001, help='Critic网络学习率')
parser.add_argument('--lr_actor', type=float, default=0.001, help='Actor网络学习率')


parser.add_argument('--batch_size', type=int, default=64, help='每次经验回放更新critic网络时,采样的个数')
parser.add_argument('--train_exp_num', type=int, default=1024, help='经验回放区的大小')
parser.add_argument('--lambd', type=float, default=0.95, help='用于GAE计算')
parser.add_argument('--adv_normalization', type=str2bool, default=False, help='adv优势函数是否归一化')
parser.add_argument('--entropy_init', type=float, default=0.2, help='熵正则项系数的初始值')
parser.add_argument('--entropy_min', type=float, default=0.00001, help='熵正则项系数的最小值')
parser.add_argument('--entropy_decay', type=float, default=0.98, help='熵正则项系数衰减率')
parser.add_argument('--clip_rate', type=float, default=0.2, help='PPO 裁减率')
parser.add_argument('--K_epochs', type=int, default=10, help='每次train,训练的次数')
parser.add_argument('--l2_reg', type=float, default=0, help='critic网络权重参数的正则化')


parser.add_argument('--car_name', type=str, default='car1', help='要训练的小车名称')


opt = parser.parse_args()
opt.dvc = torch.device(opt.dvc) # from str to torch.device
print("ppo_test_gazebo.py 运行参数: ")
print(opt)
print("===========================================================================")


def calculate_distance(pos1, pos2):
    """
    计算两个坐标点之间的欧氏距离（修复版）
    :param pos1: (x1, y1) 元组
    :param pos2: (x2, y2) 元组
    :return: 欧氏距离（保留4位小数）
    """
    try:
        # 确保输入是数值类型
        x1, y1 = float(pos1[0]), float(pos1[1])
        x2, y2 = float(pos2[0]), float(pos2[1])
        
        # 计算欧氏距离
        dx = x2 - x1
        dy = y2 - y1
        distance = math.sqrt(dx**2 + dy**2)
        
        # 过滤异常值（比如坐标跳变）
        if distance > 1.0:  # 单次步长超过1米视为异常，可能是坐标错误
            return 0.0
        return round(distance, 4)
    except (ValueError, TypeError) as e:
        rospy.logwarn(f"距离计算异常: {e}, pos1={pos1}, pos2={pos2}")
        return 0.0


def get_car_real_position(env, car_name):
    """
    统一获取小车真实位置（优先从环境获取，保证坐标一致性）
    :param env: 仿真环境实例
    :param car_name: 小车名称
    :return: (x, y) 元组，单位：米
    """
    try:
        # 优先使用环境的真实状态（而非观测值）
        if hasattr(env, 'abs_state') and len(env.abs_state) >= 2:
            x = env.abs_state[0]
            y = env.abs_state[1]
            return (x, y)
        elif hasattr(env, 'get_car_position'):
            return env.get_car_position(car_name)
        else:
            rospy.logwarn("无法获取小车真实位置，使用默认值(0,0)")
            return (0.0, 0.0)
    except Exception as e:
        rospy.logwarn(f"获取小车位置异常: {e}")
        return (0.0, 0.0)


def plot_car_path(episode_num, path_points, goal_pos=(9.0, 9.0), save_path=runs_path):
    """
    绘制小车运动路径 + 障碍物地图
    """
    # ===================== 【核心修改：加载并绘制PGM地图】 =====================
    map_path = "/home/ysh/new/src/zxcar_rl/maps/world_20_20_obs.pgm"
    map_img = cv2.imread(map_path, cv2.IMREAD_GRAYSCALE)
    
    # 地图是 20x20 米，原点在中心，翻转Y轴匹配gazebo坐标系
    # map_img = cv2.flip(map_img,)
    map_extent = [-10, 10, -10, 10]

    # 创建画布
    plt.figure(figsize=(10, 10))
    
    # 绘制障碍物地图（黑色=障碍，白色=可行驶）
    plt.imshow(map_img, cmap='gray', extent=map_extent, alpha=0.8)

    # 绘制路径
    if path_points:
        x_coords = [p[0] for p in path_points]
        y_coords = [p[1] for p in path_points]
        
        plt.plot(x_coords, y_coords, 'b-', linewidth=2.5, label='Car Path', alpha=0.9)
        plt.scatter(x_coords, y_coords, c='deepskyblue', s=12, alpha=0.7)
        
        plt.scatter(x_coords[0], y_coords[0], c='lime', s=120, 
                    label=f'Start ({x_coords[0]:.1f},{y_coords[0]:.1f})', zorder=5)
        plt.scatter(goal_pos[0], goal_pos[1], c='red', s=120, 
                    label=f'Goal ({goal_pos[0]:.1f},{goal_pos[1]:.1f})', zorder=5)
        plt.scatter(x_coords[-1], y_coords[-1], c='orange', s=100, 
                    label=f'Final ({x_coords[-1]:.1f},{y_coords[-1]:.1f})', zorder=5)
    
    # 坐标范围与网格（严格匹配20x20地图）
    plt.xlim(-10, 10)
    plt.ylim(-10, 10)
    plt.xticks(np.arange(-10, 11, 1))
    plt.yticks(np.arange(-10, 11, 1))
    plt.grid(True, linestyle='--', alpha=0.3, color='white')
    
    plt.title(f'Car Path + Obstacle Map - Episode {episode_num}', fontsize=14)
    plt.xlabel('X (m)', fontsize=12)
    plt.ylabel('Y (m)', fontsize=12)
    plt.legend(loc='upper left', fontsize=11)
    plt.tight_layout()
    plt.show(block=True)


def main():
    # 初始化ROS节点（关键：确保和Gazebo通信）
    
    START_POINT = (7.79,-1.60)      # 固定起点
    GOAL_POINT = (-2.21,-1.21)       # 固定终点
    START_YAW = 0.0               # 固定初始航向角
    env = GZ_RL_ENV(opt.car_name)              			# 创建同Gazebo环境交互的ros虚拟环境 GZ_RL_ENV
    opt.state_dim = env.state_dim           # opt的状态维数设置,以传递给agent
    opt.action_dim = env.action_dim         # opt的动作维度设置,以传递给agent
    MaxEpisodes = opt.Max_train_eps         # 保存最大的训练回合数
    MaxMinute = opt.Max_train_time          # 保存最大的训练时间
    algo_name = 'ppo'                       # 设置算法名称,用于保存模型和保存日志
    model_name = opt.ModelName              # 设置模型名称,用于保存模型和保存日志以及载入模型
    model_time = opt.ModelTime              # 设置模型时间后缀,用于载入模型
    model_idex = opt.ModelIdex              # 设置模型idex,用于载入模型

    # Seed Everything  设置随机种子和PyTorch的相关配置，以保证实验的可复现性。
    torch.manual_seed(opt.seed)  # 设置CPU上PyTorch的随机种子
    torch.cuda.manual_seed(opt.seed)  # 设置GPU上PyTorch的随机种子
    torch.backends.cudnn.deterministic = True  # 让cudnn的卷积算法确定性，保证每次结果一致
    torch.backends.cudnn.benchmark = False  # 禁用cudnn的自动优化，进一步保证结果可复现

    print(f"Env: {env.name}, Model: {model_name}, state_dim: {opt.state_dim}, action_dim: {opt.action_dim}, \
            Seed: {opt.seed}, max_eps: {MaxEpisodes}, max_time: {MaxMinute}, end_mode: {opt.end_mode}")

    print("===========================================================================")

    # 利用tensorboard对数据进行可视化，此处对tensorboard进行初始化， tensorboard日志文件在runs文件夹下
    # 使用 tensorboard --logdir=... 查看日志文件
    time_start = str()
    if opt.write:
        from torch.utils.tensorboard import SummaryWriter
        time_start = str(datetime.now())[0:-10]
        time_start = time_start[0:13] + '_' + time_start[-2::]
        time_start = time_start.replace(' ', '_')
        writepath = runs_path + 'test--{}--S{}--{}--{}'.format(algo_name,opt.seed,opt.ModelName,time_start)
        if os.path.exists(writepath): 
            shutil.rmtree(writepath)
        writer = SummaryWriter(log_dir=writepath)


    #创建agent模型
    agent = PPO_agent(time_start, model_name, **vars(opt))          
    # 若选择了加载模型，则agent通过本地模型载入
    if opt.Loadmodel:   
        agent.load(model_name, model_time, algo_name, model_idex)


    # 初始化
    total_episode = 0                                       # 当前总的回合数
    # ========== 修复：正确重置小车和目标点位置 ==========
    # 1. 设置重置标志位，防止重复重置
    env.isReseting = True                                       
    # 2. 手动重置小车位置（核心修复：正确设置ModelState的pose）
    try:
        state = ModelState()
        state.model_name = env.ns
        # 固定小车初始位置为(-9.0, -9.0)（可根据需要修改）
        init_x, init_y = START_POINT
        init_yaw = START_YAW
        
        # 关键：设置ModelState的pose属性（这是Gazebo识别的实际位置）
        state.pose = Pose(
            Point(init_x, init_y, 0.0),  # 位置(x,y,z)
            Quaternion(*quaternion_from_euler(0, 0, init_yaw))  # 姿态（四元数）
        )
        # 更新环境的绝对状态
        env.abs_state[0] = init_x
        env.abs_state[1] = init_y
        env.abs_state[4] = init_yaw  # 更新航向角
        
        # 发布位置重置指令
        env.set_state(state)
        rospy.loginfo(f"成功重置小车{env.ns}位置到: ({init_x}, {init_y})")
    except Exception as e:
        rospy.logerr(f"机器人{env.ns}位置重置失败: {str(e)}")
    
    # 3. 手动重置目标点位置（核心修复：正确设置目标点坐标和ModelState）
    try:
        state = ModelState()
        state.model_name = env.ns + '_tgt_point'  # 目标点模型名称
        # 固定目标点位置为(9.0, 9.0)
        goal_x, goal_y = GOAL_POINT
        
        # 关键：设置目标点的pose
        state.pose = Pose(
            Point(goal_x, goal_y, 0.0),
            Quaternion(0, 0, 0, 1)  # 无旋转
        )
        # 更新环境的绝对状态（目标点坐标）
        env.abs_state[2] = goal_x
        env.abs_state[3] = goal_y
        
        # 发布目标点重置指令
        env.set_state(state)
        rospy.loginfo(f"成功重置目标点{env.ns}_tgt_point位置到: ({goal_x}, {goal_y})")
    except Exception as e:
        rospy.logerr(f"机器人{env.ns}的目标点位置重置失败: {str(e)}")
    
    # 4. 发布停止指令
    env._ctr_robot_discrete_(7)                                
    # 5. 重置各类标志位
    env.isCollision = False                                    
    env.isReach = False                                        
    env.isOutRange = False                                     
    env.isOutMaxStep = False                                   
    env.stepNum = 0                                            
    # 6. 计算初始距离和角度
    env.d2goal_now = utils.getDistance(
        Point(env.abs_state[0], env.abs_state[1], 0.0), 
        Point(env.abs_state[2], env.abs_state[3], 0.0)
    ) 
    env.a2goal_now = utils.getTgtAgl(
        px=env.abs_state[0], py=env.abs_state[1],
        gx=env.abs_state[2], gy=env.abs_state[3],
        psi=env.abs_state[4]
    )
    # 7. 延时等待稳定（延长等待时间，确保Gazebo完成位置更新）
    rospy.sleep(1.0)                                             
    env.isReseting = False                                      
    # 8. 获取初始状态
    env._wait_for_data()
    env._update_state_(7)                                       
    # 9. 构造返回值（替代原 reset 的返回）
    s = env.relative_state.copy()
    info = dict(abs_state=env.abs_state,stp_cnt=env.stepNum)
    # ========== 重置逻辑修复结束 ==========
    eps_r = 0                                               # 回合总奖励
    win_num = 0												# 回合胜利次数
    episode_steps_list = []      # 存储每回合步数
    episode_length_list = []     # 存储每回合路径长度
    episode_reward_list = []     # 存储每回合奖励
    while total_episode < MaxEpisodes:                      # 未达到最大测试回合数时 
            # ====== 新增：每回合重置到固定起点 ======
        env.isReseting = True
        
        # 重置小车到固定起点
        state = ModelState()
        state.model_name = env.ns
        state.pose = Pose(Point(START_POINT[0], START_POINT[1], 0.0), 
                        Quaternion(*quaternion_from_euler(0, 0, START_YAW)))
        env.set_state(state)
        env.abs_state[0], env.abs_state[1] = START_POINT
        env.abs_state[4] = START_YAW
        
        # 重置目标点到固定终点
        state = ModelState()
        state.model_name = env.ns + '_tgt_point'
        state.pose = Pose(Point(GOAL_POINT[0], GOAL_POINT[1], 0.0), Quaternion(0, 0, 0, 1))
        env.set_state(state)
        env.abs_state[2], env.abs_state[3] = GOAL_POINT
        
        rospy.sleep(0.5)
        env.isReseting = False
        env._update_state_(7)
        # ======================================================
        done = False                                # 是否有机器人的回合结束了
        # 回合开始前，停止一步，获得初始状态
        a_init = 7             
        s,_1,_2,_3,_4 = env.step(a_init)
        
        # ====== 修复：初始化本回合的路径跟踪 ======
        episode_steps = 0                  # 本回合累计步数
        episode_path_length = 0.0          # 本回合累计路径长度（米）
        path_points = []                   # 存储本回合所有路径点
        last_position = None               # 上一步的位置（用于计算路径长度）
        
        # 获取初始位置（统一从环境真实状态获取）
        last_position = get_car_real_position(env, opt.car_name)
        path_points.append(last_position)  # 记录起点
        
        # 打印初始位置校验
        rospy.loginfo(f"Episode {total_episode+1} - 初始位置: {last_position}, 目标位置: ({goal_x}, {goal_y})")
        
        # 与环境交互
        while not done:
            episode_steps += 1  # 步数+1
            
            # 选择动作
            a,pi_a = agent.select_action(s,deterministic=True)            # 得出的a 和 pi_a 都是tensor数据类型,代表每个机器人的动作和pi_a
            # 在环境中采取策略给出的动作, 返回下一状态s_next,立即奖励r,done,truncated和其他信息  
            s_, r, dw, tr, info = env.step(a)
            
            # ====== 修复：计算路径长度和记录路径点 ======
            # 获取当前真实位置（保证坐标一致性）
            current_position = get_car_real_position(env, opt.car_name)
            path_points.append(current_position)  # 记录当前位置
            
            # 累加路径长度（过滤异常值）
            if last_position is not None:
                step_distance = calculate_distance(last_position, current_position)
                episode_path_length += step_distance
            
            # 更新上一位置
            last_position = current_position
            
            # 调试输出（可选）
            if episode_steps % 10 == 0:
                rospy.logdebug(f"Step {episode_steps} - 当前位置: {current_position}, 累计路径长度: {episode_path_length:.2f}m")
            
            # 是否done掉
            done = (dw | tr) 
            # 累加回合奖励
            eps_r += r 
            if dw == True and r == env.AWARD:  # 如果done掉了,并且奖励是胜利奖励
                win_num += 1                     # 胜利次数 + 1

            s = s_

        # 回合数 + 1 
        total_episode += 1
        episode_steps_list.append(episode_steps)
        episode_length_list.append(episode_path_length)
        episode_reward_list.append(eps_r)                               
        # 绘制并保存路径图
        # plot_car_path(total_episode, path_points, goal_pos=(goal_x, goal_y))
        
        # 日志记录 and 评估模型  
        if opt.write:
            writer.add_scalar('ep_r', eps_r, global_step=total_episode)
            writer.add_scalar('episode_steps', episode_steps, global_step=total_episode)
            writer.add_scalar('path_length', episode_path_length, global_step=total_episode)
        
        # ====== 优化：终端输出更精准的路径信息 ======
        # 计算理论最短路径
        shortest_path = math.hypot(goal_x - init_x, goal_y - init_y)
        print(f"\n=== Episode {total_episode} 结果 ===")
        print(f"回合奖励: {int(eps_r)}")
        print(f"总步数: {episode_steps}")
        print(f"理论最短路径: {shortest_path:.2f}m")
        print(f"实际路径长度: {episode_path_length:.2f}m")
        print("="*50)
        
        #将回合总奖励置0
        eps_r = 0

    env.close()         # 关闭sparrow环境
    success_rate = round(win_num/total_episode*100,3) if total_episode > 0 else 0.0
    if total_episode > 0:
        avg_steps = round(sum(episode_steps_list) / total_episode, 2)
        avg_length = round(sum(episode_length_list) / total_episode, 2)
        avg_reward = round(sum(episode_reward_list) / total_episode, 2)
        # std_steps = round(np.std(episode_steps_list), 2) if len(episode_steps_list) > 1 else 0
        # std_length = round(np.std(episode_length_list), 2) if len(episode_length_list) > 1 else 0
    else:
        avg_steps = avg_length = avg_reward = std_steps = std_length = 0
    print(f"\n测试结束总结:")
    print(f"总测试回合数: {total_episode}")
    print(f"胜利次数: {win_num}")
    print(f"成功率: {success_rate}%")
    print(f"平均步数: {avg_steps}")
    print(f"平均路径长度: {avg_length}")
    print(f"平均奖励: {avg_reward}")
    # print(f"步数标准差: {std_steps}")
    # print(f"路径长度标准差: {std_length}")


# main函数, 程序入口
if __name__ == '__main__':
    main()