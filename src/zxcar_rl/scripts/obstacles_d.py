#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import random
import math
from gazebo_msgs.srv import SpawnModel
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose, Point, Quaternion
from tf.transformations import quaternion_from_euler

def spawn_cylinder(model_name, x, y, radius=0.4, height=0.8, color="Red"):
    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    
    try:
        spawn_sdf = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        
        cylinder_sdf = f"""
        <sdf version="1.6">
          <model name="{model_name}">
            <static>false</static>
            <link name="link">
              <pose>0 0 {height/2} 0 0 0</pose>
              <collision name="collision">
                <geometry>
                  <cylinder>
                    <radius>{radius}</radius>
                    <length>{height}</length>
                  </cylinder>
                </geometry>
              </collision>
              <visual name="visual">
                <geometry>
                  <cylinder>
                    <radius>{radius}</radius>
                    <length>{height}</length>
                  </cylinder>
                </geometry>
                <material>
                  <ambient>1 0 0 1</ambient>
                  <diffuse>1 0 0 1</diffuse>
                  <specular>0.1 0.1 0.1 1</specular>
                  <emissive>0 0 0 1</emissive>
                </material>
              </visual>
            </link>
          </model>
        </sdf>
        """
        
        initial_pose = Pose()
        initial_pose.position = Point(x, y, 0)
        initial_pose.orientation = Quaternion(0,0,0,1)
        
        resp = spawn_sdf(model_name, cylinder_sdf, "/", initial_pose, "world")
        rospy.loginfo(f"成功生成动态障碍物: {model_name}")
        
    except rospy.ServiceException as e:
        rospy.logerr(f"生成障碍物失败: {e}")

def main():
    try:
        rospy.init_node('dynamic_cylinder_obstacles', anonymous=True)
        
        # ===================== 丝滑核心1：提高发布频率 =====================
        model_state_pub = rospy.Publisher('/gazebo/set_model_state', ModelState, queue_size=100)
        rate = rospy.Rate(40)  # 从10Hz → 40Hz，运动立刻丝滑
        
        obstacles_info = [
            ("obs_1_1", 1.0, 1.0),
            ("obs_5_5", 4.0, 7.0),
            ("obs_neg2_neg2", -2.0, -2.0),
            ("obs_neg5_neg5", -8.0, -5.0)
        ]
        
        rospy.loginfo("开始生成动态障碍物...")
        for name, x, y in obstacles_info:
            spawn_cylinder(name, x, y, radius=0.6, height=1.5)
        rospy.loginfo("所有动态障碍物生成完毕！")
        
        # ===================== 丝滑核心2：平滑运动参数 =====================
        obstacle_states = []
        max_offset = 1.2
        move_speed = 0.0015  # 更小、更稳定的步长
        
        for name, x0, y0 in obstacles_info:
            # 初始化平滑运动方向
            angle = random.uniform(0, 2*math.pi)
            obstacle_states.append({
                'name': name,
                'x0': x0, 'y0': y0,
                'x': x0, 'y': y0,
                'dx': math.cos(angle) * move_speed,
                'dy': math.sin(angle) * move_speed,
                'max_offset': max_offset,
                'move_speed': move_speed
            })
        
        rospy.loginfo("开始【丝滑】动态障碍物控制...")
        
        # ===================== 丝滑核心3：平滑方向变化，不突变 =====================
        while not rospy.is_shutdown():
            for obs in obstacle_states:
                # 平滑改变方向（小角度随机旋转）
                angle_change = random.uniform(-0.06, 0.06)
                new_dx = obs['dx'] * math.cos(angle_change) - obs['dy'] * math.sin(angle_change)
                new_dy = obs['dx'] * math.sin(angle_change) + obs['dy'] * math.cos(angle_change)
                
                obs['dx'] = new_dx
                obs['dy'] = new_dy

                # 更新位置
                new_x = obs['x'] + obs['dx']
                new_y = obs['y'] + obs['dy']

                # 边界限制：超出范围就反弹
                dist = math.hypot(new_x - obs['x0'], new_y - obs['y0'])
                if dist > obs['max_offset']:
                    # 反弹：反向运动
                    obs['dx'] *= -1
                    obs['dy'] *= -1
                    new_x = obs['x'] + obs['dx']
                    new_y = obs['y'] + obs['dy']

                obs['x'] = new_x
                obs['y'] = new_y

                # 发布位姿
                msg = ModelState()
                msg.model_name = obs['name']
                msg.pose.position.x = obs['x']
                msg.pose.position.y = obs['y']
                msg.pose.position.z = 0.0
                msg.pose.orientation = Quaternion(0,0,0,1)
                msg.reference_frame = "world"
                model_state_pub.publish(msg)

            rate.sleep()
        
    except rospy.ROSInterruptException:
        rospy.loginfo("动态障碍物节点已停止")

if __name__ == '__main__':
    main()