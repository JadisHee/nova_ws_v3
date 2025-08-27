# coding=utf-8
import os
import logging
import yaml
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R
from datetime import datetime
import shutil  # 新增：用于校验失败时清理文件夹

from libs.auxiliary import find_latest_data_folder
from libs.log_setting import CommonLog
from save_poses import poses_main

np.set_printoptions(precision=8, suppress=True)
logger_ = logging.getLogger(__name__)
logger_ = CommonLog(logger_)

current_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "eye_hand_data")
images_path = os.path.join("eye_hand_data", find_latest_data_folder(current_path))
file_path = os.path.join(images_path, "poses.txt")

with open("config.yaml", 'r', encoding='utf-8') as file:
    data = yaml.safe_load(file)

XX = data.get("checkerboard_args").get("XX")
YY = data.get("checkerboard_args").get("YY")
L = data.get("checkerboard_args").get("L")

# 将旋转向量转换为欧拉角（XYZ顺序）
def rotation_vector_to_euler(rvec):
    rmat = cv2.Rodrigues(rvec)[0]  # 旋转向量转旋转矩阵
    euler_angles = np.degrees(R.from_matrix(rmat).as_euler('xyz'))  # 转换为XYZ欧拉角[1,6](@ref)
    return euler_angles
def draw_pose_on_chessboard(img, rvec, tvec, mtx, dist):
    """
    在棋盘格图像上绘制相机坐标系并显示位姿信息
    :param img: 原始图像 (BGR格式)
    :param rvec: 旋转向量 (来自solvePnP)
    :param tvec: 平移向量 (来自solvePnP)
    :param mtx: 相机内参矩阵
    :param dist: 畸变系数
    :param euler_angles: 可选的欧拉角显示 (度)
    :param translation: 可选的平移向量显示 (米/毫米)
    :return: 带标注的图像
    """
    # 定义坐标系三轴 (长度=3倍棋盘格方格尺寸)
    axis_length = 3 * L
    axis_points = np.float32([[0, 0, 0], 
                             [axis_length, 0, 0], 
                             [0, axis_length, 0], 
                             [0, 0, -axis_length]]).reshape(-1, 3)
    
    # 投影坐标系到图像平面
    imgpts, _ = cv2.projectPoints(axis_points, rvec, tvec, mtx, dist)
    imgpts = imgpts.astype(int)
    
    # 绘制坐标轴 (RGB=XYZ)
    origin = tuple(imgpts[0].ravel())
    cv2.line(img, origin, tuple(imgpts[1].ravel()), (0, 0, 255), 3)  # X轴 (红)
    cv2.line(img, origin, tuple(imgpts[2].ravel()), (0, 255, 0), 3)  # Y轴 (绿)
    cv2.line(img, origin, tuple(imgpts[3].ravel()), (255, 0, 0), 3)  # Z轴 (蓝)
    translation = tvec
    euler_angles = rvec
    # 修改文本标注部分
    if translation is not None:
        t_text = f"T: [{translation[0,0]:.2f}, {translation[1,0]:.2f}, {translation[2,0]:.2f}] mm"  # 确保访问列向量元素[3](@ref)
        cv2.putText(img, t_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

    if euler_angles is not None:
        euler = rotation_vector_to_euler(rvec)  # 转换旋转向量为欧拉角
        r_text = f"R: [{euler[0]:.1f}, {euler[1]:.1f}, {euler[2]:.1f}] deg"  # XYZ顺序[6](@ref)
        cv2.putText(img, r_text, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
    
    return img
def func():
    path = os.path.dirname(__file__)
    
    # 创建校验结果保存目录
    validation_dir = os.path.join(images_path, f"validation_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(validation_dir, exist_ok=True)
    logger_.info(f"校验结果将保存在: {validation_dir}")

    # 亚像素检测参数优化
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.0001)
    
    objp = np.zeros((XX * YY, 3), np.float32)
    objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2) * L
    
    obj_points = []
    img_points = []
    validation_images = []
    valid_indices = []  # 新增：记录有效图像的索引

    # 获取并排序图像文件
    images_num = [f for f in os.listdir(images_path) if f.endswith('.jpg')]
    images_num = sorted(images_num, key=lambda x: int(x.split('.')[0]))
    
    # ================= 关键修复1：建立有效图像索引机制 =================
    for idx, img_file in enumerate(images_num):
        image_path = os.path.join(images_path, img_file)
        logger_.info(f'处理图像 [{idx+1}/{len(images_num)}]: {image_path}')
        
        img = cv2.imread(image_path)
        if img is None:
            logger_.warning(f"图像读取失败: {image_path}")
            continue
            
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        
        ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
        
        if ret:
            # 亚像素优化
            winSize = (11, 11)
            corners_subpix = cv2.cornerSubPix(gray, corners, winSize, (-1, -1), criteria)
            
            # 保存优化前后的对比图像
            img_corners = img.copy()
            cv2.drawChessboardCorners(img_corners, (XX, YY), corners, ret)
            cv2.drawChessboardCorners(img_corners, (XX, YY), corners_subpix, ret)
            cv2.putText(img_corners, "Green: Initial | Red: Subpix", (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            validation_images.append(img_corners)
            
            obj_points.append(objp)
            img_points.append(corners_subpix)
            valid_indices.append(idx)  # 记录有效图像索引
            logger_.info(f"图像 {img_file} 角点检测成功")
            


        else:
            logger_.warning(f"未在 {img_file} 中检测到棋盘格角点")
    logger_.info(f"总共图像数量是 {len(images_num)} ;亚像素点的图像数量是 {len(validation_images)}")
    # ================= 关键修复2：同步处理位姿数据 =================
    # 检查有效图像数量
    N = len(img_points)
    if N < 5:
        logger_.error(f"有效图像数量不足: {N}/5, 标定终止")
        shutil.rmtree(validation_dir)  # 清理无效校验目录
        return None, None, None  # 返回三个None避免解包错误
    
    # 生成位姿数据 (仅处理有效图像)
    poses_main(file_path)  # 生成原始位姿文件
    csv_file = os.path.join(path, "RobotToolPose.csv")
    
    if not os.path.exists(csv_file):
        logger_.error(f"位姿文件不存在: {csv_file}")
        return None, None, None
    
    # 读取原始位姿数据
    tool_pose = np.loadtxt(csv_file, delimiter=',')
    
    # 创建仅包含有效位姿的新文件
    valid_pose_file = os.path.join(path, "RobotToolPose_Valid.csv")
    valid_poses = []
    
    # 筛选有效位姿
    for idx in valid_indices:
        pose_col_start = 4 * idx
        pose_col_end = pose_col_start + 4
        pose_slice = tool_pose[0:3, pose_col_start:pose_col_end]
        valid_poses.append(pose_slice)
    
    # 保存有效位姿
    valid_pose_data = np.hstack(valid_poses)
    np.savetxt(valid_pose_file, valid_pose_data, delimiter=',')
    logger_.info(f"有效位姿已保存至: {valid_pose_file}")

    # 相机标定
    size = gray.shape[::-1]
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, size, None, None)
    logger_.info(f"内参矩阵:\n{mtx}")
    logger_.info(f"畸变系数:\n{dist}")
    
    # 重投影误差校验
    mean_error = 0
    for i in range(N):
        img_points_repro, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
        error = cv2.norm(img_points[i], img_points_repro, cv2.NORM_L2) / len(img_points_repro)
        mean_error += error
        
        # 创建校验图像
        img_val = validation_images[i].copy()
        for j in range(len(img_points[i])):
            orig_pt = tuple(img_points[i][j].ravel().astype(int))
            repro_pt = tuple(img_points_repro[j].ravel().astype(int))
            cv2.circle(img_val, orig_pt, 5, (0, 255, 0), -1)
            cv2.circle(img_val, repro_pt, 3, (0, 0, 255), 2)
            cv2.line(img_val, orig_pt, repro_pt, (255, 0, 0), 1)
        
        cv2.putText(img_val, f"Reproj Error: {error:.4f} px", (10, 70), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        points_vis_dir = os.path.join(validation_dir, "point_visualization")
        os.makedirs(points_vis_dir, exist_ok=True)  
        cv2.imwrite(os.path.join(points_vis_dir, f"point_{i+1}.jpg"), img_val)
    
    mean_error /= N
    logger_.info(f"平均重投影误差: {mean_error:.4f} 像素")
    
    # ================= 关键修复3：使用有效位姿数据 =================
    R_tool = []
    t_tool = []
    
    # 从有效位姿文件读取数据
    valid_pose_data = np.loadtxt(valid_pose_file, delimiter=',')
    num_poses = valid_pose_data.shape[1] // 4
    
    for i in range(num_poses):
        R_tool.append(valid_pose_data[0:3, 4*i:4*i+3])
        t_tool.append(valid_pose_data[0:3, 4*i+3])
    
    # 确保位姿数量与图像匹配
    if len(R_tool) != N:
        logger_.error(f"位姿-图像数量不匹配: 位姿={len(R_tool)}, 图像={N}")
        return None, None, None
    
    # 转换旋转向量为旋转矩阵
    R_target2cam = [cv2.Rodrigues(rvec)[0] for rvec in rvecs]
    
    # 手眼标定
    R_, t = cv2.calibrateHandEye(
        R_gripper2base=R_tool,
        t_gripper2base=t_tool,
        R_target2cam=R_target2cam,
        t_target2cam=tvecs,
        method=cv2.CALIB_HAND_EYE_HORAUD
    )
    # 返回一个旋转矩阵和平移向量

    pose_vis_dir = os.path.join(validation_dir, "pose_visualization")
    os.makedirs(pose_vis_dir, exist_ok=True)

    for i in range(N):
        # 读取原始图像
        img_file = images_num[valid_indices[i]]
        img_path = os.path.join(images_path, img_file)
        img = cv2.imread(img_path)
        
        # 计算当前帧的欧拉角
        rmat = cv2.Rodrigues(rvecs[i])[0]
        euler_angles = np.degrees(R.from_matrix(rmat).as_euler('xyz'))
        
        # 绘制位姿信息 (tvec单位转换为毫米)
        img_pose = draw_pose_on_chessboard(
            img.copy(), 
            rvecs[i], 
            tvecs[i], 
            mtx, 
            dist

        )
        
        # 保存可视化结果
        output_path = os.path.join(pose_vis_dir, f"pose_{i+1}.jpg")
        cv2.imwrite(output_path, img_pose)
        logger_.info(f"位姿可视化结果已保存: {output_path}")

    return R_, t, validation_dir, pose_vis_dir  # 修改返回值为4个元素

if __name__ == '__main__':
    try:
        result = func()
        if result[0] is None:
            logger_.error("标定失败，请检查错误日志")
        else:
            res, t, validation_dir, pose_vis_dir = result  # 解包新增返回值
            # 转换并输出结果
            x, y, z = t.flatten()
            euler_angles = R.from_matrix(res).as_euler('xyz', degrees=True)
            rx, ry, rz = euler_angles.flatten()

            logger_.info(f"相机到末端的平移向量: [{x:.6f}, {y:.6f}, {z:.6f}]")
            logger_.info(f"相机到末端的欧拉角: [{rx:.6f}, {ry:.6f}, {rz:.6f}]")
            
            # 生成标定结果报告
            report = {
                "translation_vector": [float(x), float(y), float(z)],
                "euler_angles": [float(rx), float(ry), float(rz)],
                "validation_dir": validation_dir,
                "pose_visualization_dir": pose_vis_dir
            }
            with open(os.path.join(validation_dir, "calibration_report.yaml"), 'w') as f:
                yaml.dump(report, f)
            
    except ValueError as e:
        logger_.error(f"数据解包错误: {str(e)}")
        logger_.error("可能原因: 有效图像与位姿数据数量不匹配")
    except Exception as e:
        logger_.error(f"标定过程异常: {str(e)}")