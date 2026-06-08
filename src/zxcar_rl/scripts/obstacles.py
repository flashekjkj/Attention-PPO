#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose, Point, Quaternion
from tf.transformations import quaternion_from_euler

def spawn_cylinder(model_name, x, y, radius=0.4, height=0.8, color="Red"):
    """
    在Gazebo中生成一个圆柱体
    :param model_name: 模型名称
    :param x: X坐标
    :param y: Y坐标
    :param radius: 圆柱体半径
    :param height: 圆柱体高度
    :param color: 颜色 (Red, Green, Blue等)
    """
    # 等待Gazebo服务
    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    
    try:
        spawn_sdf = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        
        # 定义圆柱体的SDF描述
        cylinder_sdf = f"""
        <sdf version="1.6">
          <model name="{model_name}">
            <static>true</static>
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
        
        # 设置初始位姿
        initial_pose = Pose()
        initial_pose.position = Point(x, y, 0)
        q = quaternion_from_euler(0, 0, 0)
        initial_pose.orientation = Quaternion(q[0], q[1], q[2], q[3])
        
        # 调用服务生成模型
        resp = spawn_sdf(model_name, cylinder_sdf, "/", initial_pose, "world")
        rospy.loginfo(f"成功生成障碍物: {model_name} 在 ({x}, {y})")
        
    except rospy.ServiceException as e:
        rospy.logerr(f"生成障碍物失败: {e}")

if __name__ == '__main__':
    try:
        # 初始化节点
        rospy.init_node('spawn_cylinder_obstacles', anonymous=True)
        
        # 定义障碍物列表 (名称, x, y)
        # 参考原代码的比例尺：起点(-9,-9)，终点(9,9)
        obstacles = [
            ("obs_1_1", 1.0, 1.0),
            ("obs_5_5", 4.0, 7.0),
            ("obs_neg2_neg2", -2.0, -2.0),
            ("obs_neg5_neg5", -8.0, -5.0)
        ]
        
        rospy.loginfo("开始生成障碍物...")
        
        # 循环生成所有障碍物
        for name, x, y in obstacles:
            # 你可以在这里修改 radius 和 height 来调整障碍物大小
            spawn_cylinder(name, x, y, radius=0.6, height=1.5)
            
        rospy.loginfo("所有障碍物生成完毕！")
        
    except rospy.ROSInterruptException:
        pass