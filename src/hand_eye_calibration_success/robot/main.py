import threading
# from dobot_api import DobotApiDashboard, DobotApi, DobotApiMove,DobotApiFeedBack, MyType, alarmAlarmJsonFile
from jaka_api import *
from time import sleep
import numpy as np
import re

# 全局变量(当前坐标)
current_actual = [-1]
algorithm_queue = -1
enableStatus_robot = -1
robotErrorState = False
robotMode = 0   
globalLockValue = threading.Lock()


def ConnectRobot():
    try:
        ip = "10.5.5.100"
        print("正在建立连接...")
        jaka = JakaApi(ip)
        dashboard = jaka
        move = jaka
        feed = jaka
        feedFour = jaka
        print(">.<连接成功>!<")
        return dashboard, move, feed,feedFour
    except Exception as e:
        print(":(连接失败:(")
        raise e


def RunPoint(move,point_list):
    move.MovL(point_list[0], point_list[1], point_list[2],
              point_list[3], point_list[4], point_list[5])





if __name__ == '__main__':
    dashboard, move, feed,feedFour = ConnectRobot()
    print("开始使能...")
    dashboard.EnableRobot()
    print("完成使能:)")
    point_ = dashboard.GetPose()
    print(len(point_))
    pattern = r"{(.*?)}"
    matches = re.search(pattern, point_)

    if matches:
        values = matches.group(1).split(',')
        numeric_values = [float(value) for value in values]
        print(numeric_values)
    
    # point_a = [148.021667, -325.570190, 1461.586304, -
    #            87.462433, 23.257524, -114.395256]
    # point_b = [46.395420, -345.765656, 1463.996338, -
    #            87.583336, 22.516230, -133.578445]
    # point_a = [-550,-30,700, -
    #            180,0,60]
    # point_b = [-550,-30,400, -
    #            180,0,60]

               

        
    # while True:
    #     RunPoint(move, point_a)
    #     WaitArrive(point_a)
    #     RunPoint(move, point_b)
    #     WaitArrive(point_b)
    #     # break
