# coding=utf-8

import logging, os
import yaml
import numpy as np
import cv2
import pyrealsense2 as rs

from libs.log_setting import CommonLog
from libs.auxiliary import create_folder_with_date, get_ip, popup_message

import sys 
from robot.dobot_api import *
import re
import time

# 创建存储目录
cam0_origin_path = create_folder_with_date()
logger_ = logging.getLogger(__name__)
logger_ = CommonLog(logger_)

def load_joint_angles(file_path):
    """从文件中加载关节角度数据"""
    if not os.path.exists(file_path):
        logger_.error(f"关节角度文件不存在: {file_path}")
        return []
    
    with open(file_path, 'r') as f:
        lines = f.readlines()
    
    joint_angles = []
    for line in lines:
        angles = [float(angle) for angle in line.strip().split(',')]
        joint_angles.append(angles)
    
    return joint_angles

def move_to_joint_angles(dashboard, move, joint_angles, index):
    """移动机械臂到指定关节角度"""
    if len(joint_angles) != 6:
        logger_.error(f"第{index}组关节角度数据无效，需要6个值")
        return False
    
    # 检查关节角度是否在安全范围内
    # safe_limits = [
    #     (-180, 180),    # J1
    #     (0, 120),       # J2
    #     (-120, 0),      # J3
    #     (0, 180),       # J4
    #     (-180, 180),    # J5
    #     (-180, 180)     # J6
    # ]
    
    # for i, (angle, (min_val, max_val)) in enumerate(zip(joint_angles, safe_limits)):
    #     if not min_val <= angle <= max_val:
    #         logger_.error(f"第{index}组数据的关节{i+1}角度{angle}超出安全范围({min_val}, {max_val})")
    #         return False
    
    # 发送移动指令
    try:
        # dashboard.ClearError()
        # dashboard.EnableRobot()
        # time.sleep(0.1)
        
        # 使用关节运动指令
        move.JointMovJ(*joint_angles)
        logger_.info(f"正在移动到第{index}组关节角度: {joint_angles}")
        
        # 等待运动完成
        move.Sync()
        
        return True
    except Exception as e:
        logger_.error(f"移动机械臂时出错: {e}")
        return False

def capture_data(pipeline, dashboard, count):
    """捕获当前位姿的数据"""
    # 获取图像帧
    frames = pipeline.wait_for_frames()
    color_frame = frames.get_color_frame()
    if not color_frame:
        logger_.warning("未获取到彩色帧")
        return False
    
    color_image = np.asanyarray(color_frame.get_data())
    
    # 获取当前位姿
    tool_base_str = dashboard.GetPose()
    pattern = r"{(.*?)}"
    matches = re.search(pattern, tool_base_str)
    pose = []
    if matches:
        values = matches.group(1).split(',')
        pose = [float(val) for val in values]
    
    # 获取关节角度
    joint_angles_str = dashboard.GetAngle()
    matches_joint = re.search(pattern, joint_angles_str)
    joint_angles = []
    if matches_joint:
        joint_values = matches_joint.group(1).split(',')
        joint_angles = [float(val) for val in joint_values]
    
    # 保存数据
    try:
        # 保存位姿
        pose_filename = os.path.join(cam0_origin_path, "poses.txt")
        with open(pose_filename, 'a+') as f:
            pose_str = [str(p) for p in pose]
            f.write(f'{",".join(pose_str)}\n')
        
        # 保存关节角度
        joint_filename = os.path.join(cam0_origin_path, "joint_angles.txt")
        with open(joint_filename, 'a+') as f_joint:
            joint_str = [str(j) for j in joint_angles]
            f_joint.write(f'{",".join(joint_str)}\n')
        
        # 保存图像
        image_path = os.path.join(cam0_origin_path, f"{str(count)}.jpg")
        cv2.imwrite(image_path, color_image)
        logger_.info(f"成功采集第{count}次数据！")
        
        return True
    except Exception as e:
        logger_.error(f"保存数据时出错: {e}")
        return False

def automated_data_collection(dashboard, move):
    """自动数据采集流程"""
    # 初始化相机
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    
    try:
        # 启动管道并获取设备
        profile = pipeline.start(config)
        
        # 获取颜色传感器
        color_sensor = profile.get_device().first_color_sensor()
        
        # 关闭自动曝光并设置手动曝光
        color_sensor.set_option(rs.option.enable_auto_exposure, 0)  # 0表示关闭
        color_sensor.set_option(rs.option.exposure, 200)  # 设置曝光值，可根据需要调整
        
        # 也可以设置其他参数，如白平衡
        # color_sensor.set_option(rs.option.enable_auto_white_balance, 0)  # 关闭自动白平衡
        # color_sensor.set_option(rs.option.white_balance, 4500)  # 设置白平衡值
        
        logger_.info("相机设置完成：自动曝光已关闭，手动曝光已设置")
        
    except Exception as e:
        logger_.error(f"相机设置异常：{e}")
        popup_message("提醒", "相机设置异常")
        sys.exit(1)

    
    
    # 加载之前保存的关节角度
    joint_file = "/home/rxx/hand_eye_calibration_success/eye_hand_data/data20250627113049/joint_angles.txt"
    joint_angles_list = load_joint_angles(joint_file)
    
    if not joint_angles_list:
        logger_.error("没有可用的关节角度数据")
        return
    
    logger_.info(f"开始自动数据采集，共{len(joint_angles_list)}个位姿")
    
    try:
        for i, joint_angles in enumerate(joint_angles_list, 1):
            # 移动到目标位姿
            if not move_to_joint_angles(dashboard, move, joint_angles, i):
                continue
            
            # 等待稳定
            time.sleep(2)
            
            # 捕获数据
            if not capture_data(pipeline, dashboard, i):
                continue
            
            # 显示图像
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if color_frame:
                color_image = np.asanyarray(color_frame.get_data())
                cv2.imshow("Capture_Video", color_image)
                cv2.waitKey(500)  # 显示500ms
            
            # 短暂暂停
            time.sleep(0.5)
            
    except KeyboardInterrupt:
        logger_.info("用户中断数据采集")
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()
        logger_.info("自动数据采集完成")
if __name__ == '__main__':
    robot_ip = "192.168.1.10"

    
    # 建立与机器人的连接
    robot = JakaApi(robot_ip)

    print("正在建立连接...")
    dashboard = robot
    move = robot
    print("完成使能:)")
    time.sleep(1)

    move.motion_abort()
    
    # 启动自动数据采集
    automated_data_collection(dashboard=robot,move=robot)
    
    # 关闭连接
    dashboard.close()
    move.close()