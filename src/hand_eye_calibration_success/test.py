# 拣选车：
'''

pick_car_01
2025-06-22 10:18:43 - __main__ - INFO: 相机到末端的平移向量: [-71.807771, 34.594460, 86.815004]
2025-06-22 10:18:43 - __main__ - INFO: 相机到末端的欧拉角: [-0.799163, -0.407842, -90.568776]



picl_car_02
2025-06-22 13:59:33 - __main__ - INFO: 相机到末端的平移向量: [-72.983920, 28.375780098644423, 58.164092,-0.458711, 0.115004, -90.560963]
2025-06-22 13:59:33 - __main__ - INFO: 相机到末端的欧拉角: [-0.190698, -0.170569, -90.594253]




'''

import logging,os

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

from robot.dobot_api import DobotApiDashboard, DobotApi, DobotApiMove,DobotApiFeedBack, MyType, alarmAlarmJsonFile
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
import re


import threading

from time import sleep
import numpy as np
import re


import time
import numpy as np
from scipy.spatial.transform import Rotation as R
import re

# from collsion import *

import socket




from robot.dobot_api import DobotApiDashboard, DobotApi, DobotApiMove,DobotApiFeedBack, MyType, alarmAlarmJsonFile
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
import re


import threading

from time import sleep
import numpy as np
import re


import time
import numpy as np
from scipy.spatial.transform import Rotation as R
import re



import socket
class dobot_controll:
    def __init__(self,ip):
        self.ip = ip 
        self.dashboard = None
        self.move = None
        self.feed = None
        self.feedFour = None
        self.num = 0

    def is_port_in_use(self,ip, port):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            return s.connect_ex((ip, port)) == 0  # 返回0表示端口已占用


    def connect(self):
        try:
            dashboardPort = 29999
            movePort = 30003
            feedPort = 30004
            print("正在机械臂建立连接...")
            # 示例：检查127.0.0.1的8080端口
            if self.is_port_in_use(self.ip, dashboardPort):
                print("dashboardPort,端口已被占用")


            if self.is_port_in_use(self.ip, movePort):
                print("movePort,端口已被占用")


            if self.is_port_in_use(self.ip, feedPort):
                print("feedPort,端口已被占用")



            dashboard = DobotApiDashboard(self.ip, dashboardPort)
            move = DobotApiMove(self.ip, movePort)
            feed = DobotApi(self.ip, feedPort)
            feedFour = DobotApiFeedBack(self.ip,feedPort)
            print(">.<连接成功>!<")
            self.dashboard = dashboard
            self.move = move
            self.feed = feed
            self.feedFour = feedFour
            
        except Exception as e:
                print(":(连接失败:(")
                raise e 
        # self.dashboard.PowerOn()
        # time.sleep(5)
        print("开始机械使能...")
        self.dashboard.EnableRobot()
        print("完成使能:)")
        time.sleep(0.5)

    def get_coords(self):
         # 读取末端坐标
        tool_base_str = self.dashboard.GetPose()
        pattern = r"{(.*?)}"
        matches = re.search(pattern, tool_base_str)
        if matches:
            values = matches.group(1).split(',')
            tool_base = [float(value) for value in values]  # 返回mm,degree
        return tool_base
    
    def get_angle(self):
        # 读取末端坐标
        tool_base_str = self.dashboard.GetAngle()
        pattern = r"{(.*?)}"
        matches = re.search(pattern, tool_base_str)
        if matches:
            values = matches.group(1).split(',')
            tool_base = [float(value) for value in values]  # 返回mm,degree
        return tool_base
    
    def RunPoint(self,point_list):
        self.dashboard.SpeedFactor(30)

        self.move.MovL(point_list[0], point_list[1], point_list[2],
                point_list[3], point_list[4], point_list[5],0,1,100,100)
        self.move.Sync()

        self.dashboard.SpeedFactor(100)



    def RunPoint_fast(self,point_list: list):
        self.dashboard.SpeedFactor(70)

        self.move.MovJ(point_list[0], point_list[1], point_list[2],
                point_list[3], point_list[4], point_list[5],0,1,100,100)
        self.move.Sync()

        self.dashboard.SpeedFactor(30)
    def disconnect(self):
        print("-------------------------------------断开机械臂的连接------------------------------------------")
        self.dashboard.close()
        self.move.close()
        self.feed.close()
        self.feedFour.close()

    





logger_ = logging.getLogger(__name__)
logger_ = CommonLog(logger_)
def Transformation_matrix(coord):
            position_robot = coord[:3]
            pose_robot = coord[3:]

            # ----------------将欧拉角转为旋转矩阵-----------------------
            # 创建旋转对象
            rotation = R.from_euler('xyz', pose_robot,degrees=True)
            # 获取旋转矩阵
            RBT = rotation.as_matrix()
            #---------------------------------------------------------
            PBT = np.array([[position_robot[0]],
                            [position_robot[1]],
                            [position_robot[2]]])
            temp = np.concatenate((RBT, PBT), axis=1)
            array_1x4 = np.array([[0, 0, 0, 1]])
            matrix = np.concatenate((temp, array_1x4), axis=0)  # 将两个数组按行拼接起来
            return matrix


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
        color_sensor.set_option(rs.option.exposure, 100)  # 设置曝光值，可根据需要调整
        

        
        logger_.info("相机设置完成：自动曝光已关闭，手动曝光已设置")
        
    except Exception as e:
        logger_.error(f"相机设置异常：{e}")
        popup_message("提醒", "相机设置异常")
        sys.exit(1)
    global count
    count = 1

    logger_.info(f"开始手眼标定程序，当前程序版号V1.0.0")

    if 1:
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue
            color_image = np.asanyarray(color_frame.get_data())

            pipeline.stop()
            cv2.destroyAllWindows()
            return callback(color_image,dashboard)
            # break







def callback(frame,dashboard):
    # scaling_factor缩放因子
    # scaling_factor = 1.0
    global count

    cv_img = frame
    cv2.imshow("Capture_Video", cv_img)  # 窗口显示，显示名为 Capture_Video

    # dashboard.StartDrag()
    # k = cv2.waitKey(30) & 0xFF  # 每帧数据延时 1ms，延时不能为 0，否则读取的结果会是静态帧

            
    gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
    size = gray.shape[::-1]
        
    ret, corners = cv2.findChessboardCorners(gray, (11, 8), None)
    obj_points = []
    img_points = []
    if ret:
            # 亚像素优化
            XX = 11
            YY = 8
            L = 21
            winSize = (11, 11)
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.0001)
            objp = np.zeros((XX * YY, 3), np.float32)
            objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2) * L

            corners_subpix = cv2.cornerSubPix(gray, corners, winSize, (-1, -1), criteria)
            
            # 保存优化前后的对比图像
            img_corners = cv_img.copy()
            cv2.drawChessboardCorners(img_corners, (XX, YY), corners, ret)
            cv2.drawChessboardCorners(img_corners, (XX, YY), corners_subpix, ret)
            cv2.putText(img_corners, "Green: Initial | Red: Subpix", (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            # validation_images.append(img_corners)
            
            obj_points.append(objp)
            img_points.append(corners_subpix)
            # valid_indices.append(idx)  # 记录有效图像索引
            logger_.info(f"图像  角点检测成功")    
    # 相机标定
    size = gray.shape[::-1]  # 获取图像尺寸 (width, height)
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, size, None, None)

    # 获取第一个标定板的位姿
    rvec = rvecs[0]  # 旋转向量 (3x1)
    tvec = tvecs[0]  # 平移向量 (3x1)
    print("-----------------------------------------------------，平移向量:", tvec)
    # 将旋转向量转为旋转矩阵 (3x3)
    R_target2cam = cv2.Rodrigues(rvec)[0]  

    # 构建4x4齐次变换矩阵 [R|t]
    transform_matrix = np.eye(4)  # 创建单位矩阵
    transform_matrix[:3, :3] = R_target2cam  # 填充旋转部分
    transform_matrix[:3, 3] = tvec.ravel()  # 填充平移部分

    # 保存或使用 transform_matrix
    print("标定板到相机的变换矩阵:\n", transform_matrix)
    if 1:  # 若检测到按键 's'，保存数据
        # dashboard.StopDrag()
        time.sleep(1)  # 稳定机械臂
        
        # 1. 读取末端坐标
        tool_base_str = dashboard.GetPose()
        pattern = r"{(.*?)}"
        matches = re.search(pattern, tool_base_str)
        pose = []
        if matches:
            values = matches.group(1).split(',')
            pose = [float(val) for val in values]  # 解析为整数列表 mm/deg


    return pose,transform_matrix
def matrix_to_coords(matrix):
     # 提取物体在基座坐标系中的平移向量和旋转矩阵
        translation_obj_base = matrix[:3, 3]
        rotation_obj_base = matrix[:3, :3]

        # 将旋转矩阵转换为欧拉角
        # euler_angles = self.CvtRotationMatrixToEulerAngle(rotation_obj_base)
        # 创建旋转对象
        rotation = R.from_matrix(rotation_obj_base)
        # 获取欧拉角（单位：弧度）
        euler_angles = rotation.as_euler('xyz')

        # 转换为角度
        euler_angles = np.degrees(euler_angles)


        # 将平移向量和角度结合成一个行向量
        target_coords = np.concatenate((translation_obj_base , euler_angles),axis=0)
        return target_coords
def point_to_point(base_point,target_point):
            T_base_obj = Transformation_matrix(base_point)


            pre_coords = target_point
            T_pre_coords = Transformation_matrix(pre_coords)
            T_pre_coords_obj = np.dot(T_base_obj,T_pre_coords)
            return  matrix_to_coords(T_pre_coords_obj)


if __name__ == "__main__":
        
        robot_ip = get_ip()
        logger_.info(f'robot_ip:{robot_ip}')
        
        if not robot_ip:
            popup_message("提醒", "机械臂ip没有ping通")
            sys.exit(1)

        dobot = dobot_controll(robot_ip)
        dobot.connect()
        
        # 建立与机器人的连接
        # dashboardPort = 29999
        # movePort = 30003
        
        print("正在建立连接...")
        dashboard = dobot.dashboard
        move = dobot.move
        dashboard.User(0)
        dashboard.Tool(0)
        move.JointMovJ(191.72261,-101.099083,131.747406,-112.983841,-90.984406,71.499382)
        move.Sync()
        print(">.<连接成功>!<")
        
        base_tool_pose,camera_obj_matrix = displayD435(dashboard=dashboard)
        T_camera_obj =   camera_obj_matrix

  

        # 标定得到：相机在夹爪下的 

        # tool_camera =  [-71.807771, 34.594460, 86.815004,-0.799163, -0.407842, -90.568776]  
        tool_camera =  [-71.062452, 34.713893, 54.268790,-0.458711, 0.115004, -90.560963]  


        T_tool_camera = Transformation_matrix(tool_camera)


        # 机械臂末端到基座坐标系下的齐次矩阵 单位mm ,degree
        T_base_tool = Transformation_matrix(base_tool_pose)
        
        # 坐标转换:相机在基座下的齐次矩阵
        T_base_camera = np.dot(T_base_tool,T_tool_camera)

        # 物체在基座表下的坐标的齐次矩阵
        T_base_obj = np.dot(T_base_camera,T_camera_obj)
        base_obj = matrix_to_coords(T_base_obj)
        # 延z轴后退20cmm
        tool_lenth  = [0,0,-240,0,0,0]
        coords = point_to_point(base_obj,tool_lenth)
        dobot.RunPoint([*coords])
