# coding=utf-8

import logging,os

import yaml
import numpy as np
import cv2
import pyrealsense2 as rs

from libs.log_setting import CommonLog
from libs.auxiliary import create_folder_with_date, get_ip, popup_message

import sys 
# from robot.dobot_api import *  #jaka  api
from robot.dobot_api_bak import *  # 越疆 api
import re

import time

cam0_origin_path = create_folder_with_date() # 提前建立好的存储照片文件的目录


logger_ = logging.getLogger(__name__)
logger_ = CommonLog(logger_)

def callback(frame,dashboard):
    # scaling_factor缩放因子
    # scaling_factor = 1.0
    global count

    cv_img = frame
    cv2.imshow("Capture_Video", cv_img)  # 窗口显示，显示名为 Capture_Video

    dashboard.StartDrag()
    k = cv2.waitKey(30) & 0xFF  # 每帧数据延时 1ms，延时不能为 0，否则读取的结果会是静态帧
    if k == ord('s'):  # 若检测到按键 's'，保存数据
        dashboard.StopDrag()
        time.sleep(1)  # 稳定机械臂
        
        # 1. 读取末端坐标
        tool_base_str = dashboard.GetPose()
        pattern = r"{(.*?)}"
        matches = re.search(pattern, tool_base_str)
        pose = []
        if matches:
            values = matches.group(1).split(',')
            pose = [float(val) for val in values]  # 解析为整数列表
        
        # 2. 新增：读取关节角度 [7](@ref)
        joint_angles_str = dashboard.GetAngle()  # 假设该函数返回关节角度
        matches_joint = re.search(pattern, joint_angles_str)
        joint_angles = []
        if matches_joint:
            joint_values = matches_joint.group(1).split(',')
            joint_angles = [float(val) for val in joint_values]  # 解析关节角度
        
        # 3. 保存数据
        state = 0
        logger_.info(f'获取状态：{"成功" if state == 0 else "失败"}，{f"当前位姿为{pose}" if state == 0 else None}')
        if state == 0:
            # 保存末端位姿
            pose_filename = os.path.join(cam0_origin_path, "poses.txt")
            with open(pose_filename, 'a+') as f:
                pose_str = [str(p) for p in pose]
                f.write(f'{",".join(pose_str)}\n')
            
            # 新增：保存关节角度到单独文件 [7](@ref)
            joint_filename = os.path.join(cam0_origin_path, "joint_angles.txt")
            with open(joint_filename, 'a+') as f_joint:
                joint_str = [str(j) for j in joint_angles]
                f_joint.write(f'{",".join(joint_str)}\n')
            
            # 保存图像
            image_path = os.path.join(cam0_origin_path, f"{str(count)}.jpg")
            cv2.imwrite(image_path, cv_img)
            logger_.info(f"===采集第{count}次数据！")
        count += 1
    else:
        pass

def displayD435(dashboard):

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
        color_sensor.set_option(rs.option.exposure, 300)  # 设置曝光值，可根据需要调整
        

        
        logger_.info("相机设置完成：自动曝光已关闭，手动曝光已设置")
        
    except Exception as e:
        logger_.error(f"相机设置异常：{e}")
        popup_message("提醒", "相机设置异常")
        sys.exit(1)
    global count
    count = 1

    logger_.info(f"开始手眼标定程序，当前程序版号V1.0.0")

    try:
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue
            color_image = np.asanyarray(color_frame.get_data())
            callback(color_image,dashboard)

    finally:

        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':

    robot_ip = get_ip()


    logger_.info(f'robot_ip:{robot_ip}')

    if robot_ip:
        # # 建立与jaka机器人的连接
        # # robot = JakaApi(robot_ip)  #jaka
        # print("正在建立连接...")
        # dashboard = robot
        # move = robot
        # print(">.<连接成功>!<")
        # print("开始上电等待10s...")

        # # dashboard.EnableRobot()
        # print("完成使能:)")
        # time.sleep(1)
        
        # 越疆

        dashboardPort = 29999
        movePort = 30003

        print("正在建立连接...")
        dashboard = DobotApiDashboard(robot_ip, dashboardPort)
        move = DobotApiMove(robot_ip, movePort)
        print(">.<连接成功>!<")
        print("开始上电等待10s...")

        dashboard.EnableRobot()
        print("完成使能:)")
        time.sleep(1)

    else:
        popup_message("提醒", "机械臂ip没有ping通")
        sys.exit(1)

    displayD435(dashboard)
