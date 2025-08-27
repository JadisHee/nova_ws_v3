import socket
import threading
from tkinter import Text, END
import datetime
import numpy as np
import os
import json
import time
import jkrc  # 导入JAKA SDK
import math

# 常量定义
COORD_BASE = 0
COORD_JOINT = 1
COORD_TOOL = 2
ABS = 0
INCR = 1
IO_CABINET = 0
IO_TOOL = 1
IO_EXTEND = 2
PI = math.pi
DEG_TO_RAD = PI / 180.0  # 角度转弧度系数
RAD_TO_DEG = 180.0 / PI  # 弧度转角度系数

class JakaApi:
    def __init__(self, ip, port=29999, text_log=None):
        """
        统一的Dobot API适配类
        :param ip: 机器人IP地址
        :param port: 端口（仅用于兼容，实际不使用）
        :param text_log: 日志文本框（可选）
        """
        self.ip = ip
        self.port = port
        self.text_log = text_log
        self.robot = jkrc.RC(ip)  # 创建JAKA机器人对象
        self.connected = False
        self.connect()
    
    def connect(self):
        """连接机器人控制器"""
        try:
            ret = self.robot.login()
            if ret[0] == 0:
                self.connected = True
                self.log(f"成功连接到机器人 {self.ip}")
                return "0,{};Connect()"
            else:
                self.log(f"连接失败，错误代码: {ret[0]}")
                return f"{ret[0]},Connection failed;Connect()"
        except Exception as e:
            self.log(f"连接异常: {str(e)}")
            return f"-1,{str(e)};Connect()"
    
    def log(self, text):
        """记录日志"""
        if self.text_log:
            date = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S ")
            self.text_log.insert(END, date + text + "\n")
        else:
            print(text)
    
    def is_connected(self):
        """检查是否已连接"""
        return self.connected
    
    def close(self):
        """关闭连接"""
        if self.connected:
            self.robot.logout()
            self.connected = False
            self.log("已断开与机器人的连接")
            return "0,{};Close()"
        return "0,{};Close()"
    
    def __del__(self):
        self.close()
    
    # ================== 仪表板功能 ==================
    
    def EnableRobot(self, load=0.0, centerX=0.0, centerY=0.0, centerZ=0.0):
        """
        使能机器人
        :param load: 负载重量(kg)
        :param centerX: 负载质心X(mm)
        :param centerY: 负载质心Y(mm)
        :param centerZ: 负载质心Z(mm)
        """
        if not self.connected:
            return "-1,Not connected;EnableRobot()"
        
        try:
            # 设置负载
            if load > 0:
                centroid = [centerX, centerY, centerZ]
                self.robot.set_payload(load, centroid)
            
            # 使能机器人
            ret = self.robot.enable_robot()
            if ret[极狐0] == 0:
                return "0,{};EnableRobot()"
            return f"{ret[0]},Enable failed;EnableRobot()"
        except Exception as e:
            return f"-1,{str(e)};EnableRobot()"
    
    def DisableRobot(self):
        """禁用机器人"""
        if not self.connected:
            return "-1,Not connected;DisableRobot()"
        
        ret = self.robot.disable_robot()
        if ret[0] == 0:
            return "0,{};DisableRobot()"
        return f"{ret[0]},Disable failed;DisableRobot()"
    
    def ClearError(self):
        """清除错误"""
        if not self.connected:
            return "-1,Not connected;ClearError()"
        
        ret = self.robot.clear_error()
        if ret[0] == 0:
            return "0,{};ClearError()"
        return f"{ret[0]},Clear error failed;ClearError()"
    
    def ResetRobot(self):
        """重置机器人"""
        if not self.connected:
            return "-1,Not connected;ResetRobot()"
        
        ret = self.robot.reset_robot()
        if ret[0] == 0:
            return "0,{};ResetRobot()"
        return f"{ret[0]},Reset failed;ResetRobot()"
    
    def SpeedFactor(self, speed):
        """
        设置全局速度比例
        :param speed: 速度比例(1-100)
        """
        if not self.connected:
            return "-1,Not connected;SpeedFactor()"
        
        # JAKA速度范围为0-1，Dobot为1-100，需要转换
        rapidrate = max(0.01, min(1.0, speed / 100.0))
        ret = self.robot.set_rapidrate(rapidrate)
        if ret[0] == 0:
            return "0,{};SpeedFactor()"
        return f"{ret[0]},Set speed failed;SpeedFactor()"
    
    def User(self, index):
        """
        设置用户坐标系
        :param index: 坐标系索引(0-15)
        """
        if not self.connected:
            return "-1,Not connected;User()"
        
        ret = self.robot.set_user_frame_id(index)
        if ret[0] == 0:
            return "0,{};User()"
        return f"{ret[0]},Set user frame failed;User()"
    
    def Tool(self, index):
        """
        设置工具坐标系
        :param index: 工具坐标系索引(0-15)
        """
        if not self.connected:
            return "-1,Not connected;Tool()"
        
        ret = self.robot.set_tool_id(index)
        if ret[0] == 0:
            return "0,{};Tool()"
        return f"{ret[0]},Set tool frame failed;Tool()"
    
    def RobotMode(self):
        """获取机器人模式"""
        if not self.connected:
            return "-1,Not connected;RobotMode()"
        
        # 0: 禁用, 1: 使能, 2: 暂停, 3: 错误
        status = self.robot.get_robot_status_simple()
        if status[0] == 0:
            # 报警的优先 ，最高
            if not  status[1]['errcode']:
                return "0,{9};RobotMode()"  # 错误状态

            
            
            if not  status[1]['powered_on']:
                return "0,{3};RobotMode()"  # 上电但未使能
            


            if  not status[1]['enabled']:
                return "0,{4};RobotMode()"  # 未使能状态

        return f"{status[0]},Get mode failed;RobotMode()"
    
    def PayLoad(self, weight, inertia):
        """
        设置机器人负载
        :param weight: 负载重量
        :param inertia: 负载惯量
        """
        if not self.connected:
            return "-1,Not connected;PayLoad()"
        
        try:
            # 设置负载 - 假设质心为原点
            centroid = [0, 0, 0]
            ret = self.robot.set_payload(weight, centroid)
            if ret[0] == 0:
                return "0,{};PayLoad()"
            return f"{ret[0]},Set payload failed;PayLoad()"
        except Exception as e:
            return f"-1,{str(e)};PayLoad()"
  
    def GetErrorID(self):
        """获取错误ID"""
        if not self.connected:
            return "-1,Not connected;GetErrorID()"
        
        ret = self.robot.get_last_error()
        if ret[0] == 0:
            return f"0,{{{ret[1]}}};GetErrorID()"
        return f"{ret[0]},Get error failed;GetErrorID()"
    
    def GetAngle(self):
        """获取关节角度（返回角度值）"""
        if not self.connected:
            return "-1,Not connected;GetAngle()"
        
        ret = self.robot.get_joint_position()
        if ret[0] == 0:
            # 将弧度转换为角度
            angles_deg = [round(a * RAD_TO_DEG, 4) for a in ret[1]]
            angles_str = ",".join([f"{a:.4f}" for a in angles_deg])
            return f"0,{{{angles_str}}};GetAngle()"
        return f"{ret[0]},Get angles failed;GetAngle()"
    
    def GetPose(self):
        """获取TCP位姿（返回角度值）"""
        if not self.connected:
            return "-1,Not connected;GetPose()"
        
        ret = self.robot.get_tcp_position()
        if ret[0] == 0:
            # 位置部分保持毫米单位
            x, y, z = ret[1][:3]
            # 旋转部分转换为角度
            rx, ry, rz = [r * RAD_TO_DEG for r in ret[1][3:]]
            pose = [x, y, z, rx, ry, rz]
            pose_str = ",".join([f"{p:.4f}" for p in pose])
            return f"0,{{{pose_str}}};GetPose()"
        return f"{ret[0]},Get pose failed;GetPose()"
    
    def EmergencyStop(self):
        """紧急停止"""
        if not self.connected:
            return "-1,Not connected;EmergencyStop()"
        
        ret = self.robot.emergency_stop()
        if ret[0] == 0:
            return "0,{};EmergencyStop()"
        return f"{ret[0]},Emergency stop failed;EmergencyStop()"
    
    def PowerOn(self):
        """上电"""
        if not self.connected:
            return "-1,Not connected;PowerOn()"
        
        ret = self.robot.power_on()
        if ret[0] == 0:
            return "0,{};PowerOn()"
        return f"{ret[0]},Power on failed;PowerOn()"
    
    def PowerOff(self):
        """下电"""
        if not self.connected:
            return "-1,Not connected;PowerOff()"
        
        ret = self.robot.power_off()
        if ret[0] == 0:
            return "0,{};PowerOff()"
        return f"{ret[0]},Power off failed;PowerOff()"
    
    def SetCollisionLevel(self, level):
        """
        设置碰撞检测等级
        :param level: 碰撞等级(0-5)
        """
        if not self.connected:
            return "-1,Not connected;SetCollisionLevel()"
        
        ret = self.robot.set_collision_level(level)
        if ret[0] == 0:
            return "0,{};SetCollisionLevel()"
        return f"{ret[0]},Set collision level failed;SetCollisionLevel()"
    
    def StartDrag(self):
        """进入拖拽模式"""
        if not self.connected:
            return "-1,Not connected;StartDrag()"
        
        ret = self.robot.drag_mode_enable(True)
        if ret[0] == 0:
            return "0,{};StartDrag()"
        return f"{ret[0]},Start drag failed;StartDrag()"
    
    def StopDrag(self):
        """退出拖拽模式"""
        if not self.connected:
            return "-1,Not connected;StopDrag()"
        
        ret = self.robot.drag_mode_enable(False)
        if ret[0] == 0:
            return "0,{};StopDrag()"
        return f"{ret[0]},Stop drag failed;StopDrag()"
    
    def wait(self, ms):
        """等待指定时间"""
        time.sleep(ms / 1000.0)
        return "0,{};wait()"
    
    # ================== 运动控制功能 ==================
    
    def MovJ(self, x, y, z, rx, ry, rz, *dynParams):
        """
        关节运动到目标点位
        :param x,y,z: 位置(mm)
        :param rx,ry,rz: 欧拉角(角度)
        :param dynParams: 可选参数[速度比例(1-100), 加速度比例(1-100), 容差(mm)]
        """
        if not self.connected:
            return "-1,Not connected;MovJ()"
        
        try:
            # 将欧拉角从角度转换为弧度
            rx_rad = rx * DEG_TO_RAD
            ry_rad = ry * DEG_TO_RAD
            rz_rad = rz * DEG_TO_RAD
            
            # 解析可选参数
            speed = dynParams[0] if len(dynParams) > 0 else 50
            
            # 转换为实际速度
            max_speed = 3.14  # rad/s (约180度/秒)
            actual_speed = max_speed * (speed / 100.0)
            
            # 执行关节运动
            ret = self.robot.joint_move([x, y, z, rx_rad, ry_rad, rz_rad], ABS, True, actual_speed)
            if ret[0] == 0:
                return "0,{};MovJ()"
            return f"{ret[0]},Move failed;MovJ()"
        except Exception as e:
            return f"-1,{str(e)};MovJ()"
    
    def MovL(self, x, y, z, rx, ry, rz, *dynParams):
        """
        直线运动到目标点位
        :param x,y,z: 位置(mm)
        :param rx,ry,rz: 欧拉角(角度)
        :param dynParams: 可选参数[速度比例(1-100), 加速度比例(1-100), 容差(mm)]
        """
        if not self.connected:
            return "-1,Not connected;MovL()"
        
        try:
            # 将欧拉角从角度转换为弧度
            rx_rad = rx * DEG_TO_RAD
            ry_rad = ry * DEG_TO_RAD
            rz_rad = rz * DEG_TO_RAD
            
            # 解析可选参数
            speed = dynParams[0] if len(dynParams) > 0 else 50
            
            # 转换为实际速度
            max_speed = 1000  # mm/s
            actual_speed = max_speed * (speed / 100.0)
            
            # 执行直线运动
            ret = self.robot.linear_move([x, y, z, rx_rad, ry_rad, rz_rad], ABS, True, actual_speed)
            if ret[0] == 0:
                return "0,{};MovL()"
            return f"{ret[0]},Move failed;MovL()"
        except Exception as e:
            return f"-1,{str(e)};MovL()"
    
    def JointMovJ(self, j1, j2, j3, j4, j5, j6, *dynParams):
        """
        关节运动到目标关节位置
        :param j1-j6: 关节目标角度(角度)
        :param dynParams: 可选参数[速度比例(1-100), 加速度比例(1-100), 容差(角度)]
        """
        if not self.connected:
            return "-1,Not connected;JointMovJ()"
        
        try:
            # 将关节角度从角度转换为弧度
            joints_rad = [j * DEG_TO_RAD for j in [j1, j2, j3, j4, j5, j6]]
            
            # 解析可选参数
            speed = dynParams[0] if len(dynParams) > 0 else 50
            
            # 转换为实际速度
            max_speed = 3.14  # rad/s (约180度/秒)
            actual_speed = max_speed * (speed / 100.0)
            
            # 执行关节运动
            ret = self.robot.joint_move(joints_rad, ABS, True, actual_speed)
            if ret[0] == 0:
                return "0,{};JointMovJ()"
            return f"{ret[0]},Move failed;JointMovJ()"
        except Exception as e:
            return f"-1,{str(e)};JointMovJ()"
    
    def Sync(self):
        """等待运动完成"""
        if not self.connected:
            return "-1,Not connected;Sync()"
        
        try:
            while True:
                ret = self.robot.is_in_pos()
                if ret[0] != 0:
                    return f"{ret[0]},Check position failed;Sync()"
                if ret[1]:
                    return "0,{};Sync()"
                time.sleep(0.1)
        except Exception as e:
            return f"-1,{str(e)};Sync()"
    
    def motion_abort(self):
        """终止当前运动"""
        if not self.connected:
            return "-1,Not connected;motion_abort()"
        
        try:
            ret = self.robot.motion_abort()
            if ret[0] == 0:
                return "0,{};motion_abort()"
            return f"{ret[0]},Motion abort failed;motion_abort()"
        except Exception as e:
            return f"-1,{str(e)};motion_abort()"