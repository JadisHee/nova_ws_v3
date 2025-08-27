import rclpy
# from rclpy.node import Node
from calibration_srv.srv import CalibrationEyeInHand

import os
import cv2
import yaml

import numpy as np
from tqdm import tqdm
from scipy.spatial.transform import Rotation as R

from functools import partial

class Tools():
    def __init__(self):
        pass


    def from_rot_mat_to_euler(self, rot_mat):
        euler = R.from_matrix(rot_mat).as_euler('xyz', degrees=True)
        return euler

    def from_rot_vec_to_euler(self, rot_vec):
        rot_vec = rot_vec.reshape(3,)
        euler = R.from_rotvec(rot_vec).as_euler('xyz', degrees=True)
        return euler


    def from_euler_to_rot_mat(self, euler, deg=True):
        '''
        * description: 欧拉角->旋转矩阵
        * params:
           euler: 欧拉角, [rx,ry,rz]
           deg: 是否为角度制, 默认为True
        * return: 
            rot_mat: 旋转矩阵
        '''
        rot_mat = R.from_euler('xyz',euler, degrees=deg).as_matrix()
        return rot_mat
    
    def from_pose_vec_to_trans_mat(self, pose_vec):
        '''
        * description: 六维姿态->变换矩阵
        * params:
           pose_vec: 六维姿态, [x, y, z, rx, ry, rz], 单位: mm, deg
        * return: 
            trans_mat: 变换矩阵
        '''
        x, y, z, rx, ry, rz = pose_vec

        # 构建旋转矩阵
        euler = [rx, ry, rz]
        rot_mat = self.from_euler_to_rot_mat(euler)
        
        t = np.array([x, y, z]).reshape(3, 1)

        # 构建齐次矩阵
        trans_mat = np.eye(4)
        trans_mat[:3, :3] = rot_mat
        trans_mat[:3, 3] = t[:, 0]

        return trans_mat



tools = Tools()
np.set_printoptions(precision=8, suppress=True)


class eye_in_hand_cali():
    def __init__(self):
        
        # 标定源数据文件路径
        self.source_file_path = os.path.join("/home/rxx/hmx/nova_ws_v3/src/calibration/hand_eye_cali/cali_source_data")
        # 源图片路径
        self.images_path = os.path.join(self.source_file_path,"images")
        # 姿态数据文件路径
        self.poses_data_path = os.path.join(self.source_file_path,"poses.csv")

        with open("/home/rxx/hmx/nova_ws_v3/src/calibration/hand_eye_cali/config/config.yaml", "r", encoding='utf-8') as config_file:
            self.cali_board = yaml.safe_load(config_file)
        
        self.XX = self.cali_board.get("checkerboard_args").get("XX")
        self.YY = self.cali_board.get("checkerboard_args").get("YY")
        self.L = self.cali_board.get("checkerboard_args").get("L")
        
        pass

    def draw_pose_on_chessboard(self, img, rvec, tvec, mtx, dist):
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
        axis_length = 3 * self.L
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
            euler = tools.from_rot_vec_to_euler(rvec)  # 转换旋转向量为欧拉角
            r_text = f"R: [{euler[0]:.1f}, {euler[1]:.1f}, {euler[2]:.1f}] deg"  # XYZ顺序[6](@ref)
            cv2.putText(img, r_text, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        
        return img


    def func(self):
        try: 
            # 设置寻找亚像素角点的参数, 采用的停止准则是最大循环次数30和最大误差容限0.001
            criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)

            objp = np.zeros((self.XX * self.YY, 3), np.float32)
            objp[:, :2] = np.mgrid[0:self.XX, 0:self.YY].T.reshape(-1, 2) * self.L
            
            obj_points = []
            img_points = []
            validation_images = []
            valid_indices = []  # 新增：记录有效图像的索引

            # 获取并排序图像文件
            images_num = [f for f in os.listdir(self.images_path) if f.endswith('.jpg')]
            images_num = sorted(images_num, key=lambda x: int(x.split('.')[0]))

            # =======================================
            # 关键修复1: 建立有效图像索引机制
            # =======================================
            # tqdm 的 total=总数，desc=任务描述
            for idx, img_file in enumerate(tqdm(images_num, desc="处理图像", unit="img")):
                image_path = os.path.join(self.images_path, img_file)

                img = cv2.imread(image_path)
                if img is None:
                    tqdm.write(f"图像读取失败: {image_path}")
                    continue
                
                # 转为灰度图
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                size = gray.shape[::-1]

                ret, corners = cv2.findChessboardCorners(gray, (self.XX, self.YY), None)

                if ret:
                    winSize = (11, 11)
                    corners_subpix = cv2.cornerSubPix(gray, corners, winSize, (-1, -1), criteria)

                    img_corners = img.copy()
                    cv2.drawChessboardCorners(img_corners, (self.XX, self.YY), corners, ret)
                    cv2.drawChessboardCorners(img_corners, (self.XX, self.YY), corners_subpix, ret)
                    cv2.putText(
                        img_corners, "Green: Initial | Red: Subpix", (10, 30), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
                        )
                    
                    validation_images.append(img_corners)
                    obj_points.append(objp)
                    img_points.append(corners_subpix)
                    valid_indices.append(idx)

                    # tqdm.write(f"图像 {img_file} 角点检测成功")

                else:
                    # tqdm.write(f"未在 {img_file} 中检测到棋盘格角点")
                    warn_0 = f"未在 {img_file} 中检测到棋盘格角点"
            
            result_0 = f"总共图像数量是 {len(images_num)} ;亚像素点的图像数量是 {len(validation_images)}"
            # print(f"总共图像数量是 {len(images_num)} ;亚像素点的图像数量是 {len(validation_images)}")

            # =======================================
            # 关键修复2: 同步处理位姿数据
            # =======================================
            N_valid = len(img_points)
            if N_valid < 5:
                # print(f"有效图像数量不足: {N_valid}/5, 标定终止")
                # 返回三个None避免解包错误
                return -2, [None, None, None, None]

            # 相机标定
            size = gray.shape[::-1]
            ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, size, None, None)

            result_1 = f"内参矩阵：\n{mtx}"
            result_2 = f"畸变系数：\n{dist}"
            # print(f"内参矩阵：\n{mtx}")
            # print(f"畸变系数：\n{dist}")

            # 重投影误差校验
            mean_error = 0
            for i in range(N_valid):
                img_points_repro, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], mtx, dist)
                error = cv2.norm(img_points[i], img_points_repro, cv2.NORM_L2) / len(img_points_repro)
                mean_error += error

                img_val = validation_images[i].copy()
                for j in range(len(img_points[i])):
                    orig_pt = tuple(img_points[i][j].ravel().astype(int))
                    repro_pt = tuple(img_points_repro[j].ravel().astype(int))
                    cv2.circle(img_val, orig_pt, 5, (0, 255, 0), -1)
                    cv2.circle(img_val, repro_pt, 3, (0, 0, 255), 2)
                    cv2.line(img_val, orig_pt, repro_pt, (255, 0, 0), 1)
                
                cv2.putText(img_val, f"Reproj Error: {error:.4f} px", (10, 70), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                
                validation_dir = os.path.join(self.source_file_path , f"validation" )
                os.makedirs(validation_dir, exist_ok=True)
                points_vis_dir = os.path.join(validation_dir, "point_visualization")
                os.makedirs(points_vis_dir, exist_ok=True)
                cv2.imwrite(os.path.join(points_vis_dir, f"point_{i+1}.jpg"), img_val)

            mean_error /= N_valid 
            result_3 = f"平均重投影误差: {mean_error:.4f} 像素"
            # print(f"平均重投影误差: {mean_error:.4f} 像素")

            # =======================================
            # 关键修复3: 使用有效位姿数据
            # =======================================

            # 获取变换矩阵
            flange_pose = np.loadtxt(self.poses_data_path, delimiter=',')

            # 计算出有效位姿变换矩阵
            valid_pose_mat = []
            for idx in valid_indices:
                pose_temp = flange_pose[idx,:]
                valid_pose_mat.append(tools.from_pose_vec_to_trans_mat(pose_temp))

            R_flange = []
            t_flange = []

            for i in range(len(valid_pose_mat)):
                R_flange.append(valid_pose_mat[i][0:3,0:3])
                t_flange.append(valid_pose_mat[i][0:3,3])
            
            if len(R_flange) != N_valid:
                # print(f"位姿-图像数量不匹配: 位姿={len(R_flange)}, 图像={N_valid}")
                return -1,[None,None,None,None]

            R_target2cam = [cv2.Rodrigues(rvec)[0] for rvec in rvecs]
            
            R, t = cv2.calibrateHandEye(
                R_gripper2base=R_flange,
                t_gripper2base=t_flange,
                R_target2cam=R_target2cam,
                t_target2cam=tvecs,
                method=cv2.CALIB_HAND_EYE_HORAUD
            )
            

            # 绘制位姿可视化结果
            pose_vis_dir = os.path.join(validation_dir, "pose_visualization")
            os.makedirs(pose_vis_dir, exist_ok=True)

            for i in tqdm(range(N_valid), desc="保存位姿可视化t图像进度", unit="img"):
                img_file = images_num[valid_indices[i]]
                img_path = os.path.join(self.images_path, img_file)
                img = cv2.imread(img_path)

                img_pose = self.draw_pose_on_chessboard(
                    img=img.copy(),
                    rvec=rvecs[i],
                    tvec=tvecs[i],
                    mtx=mtx,
                    dist=dist
                )
                
                output_path = os.path.join(pose_vis_dir, f"pose_{i+1}.jpg")
                cv2.imwrite(output_path, img_pose)

                # tqdm.write 不会破坏进度条显示
                # tqdm.write(f"位姿可视化结果已保存: {output_path}")


            # result = [
            #     [result_0],
            #     [result_1],
            #     [result_2],
            #     [result_3]
            # ]
            # result = np.asarray(result)
            # np.savetxt(os.path.join(self.source_file_path, "result.txt"), result, fmt="%s")


            # trans_mat = np.eye(4)
            # trans_mat[:3, :3] = R
            # trans_mat[:3, 3] = t.reshape(3,)
            # np.set_printoptions(precision=8, suppress=True)
            # np.savetxt(os.path.join(self.source_file_path, "trans_mat.csv"), trans_mat, delimiter=',',fmt='%.8f')
            

            return 0,[R, t, validation_dir, pose_vis_dir]
        except ValueError as e:
            # logger_.error(f"数据解包错误: {str(e)}")
            # logger_.error("可能原因: 有效图像与位姿数据数量不匹配")
            return 1,[None, None, None, None]
        except Exception as e:
            # logger_.error(f"标定过程异常: {str(e)}")
            return 2,[None, None, None, None]
        

def cali_eye_in_hand_srv(request, response, node):
    node.get_logger().info(f"开始标定!!!")
    cali = eye_in_hand_cali()
    err_code, result = cali.func()
    if err_code == 0:
        euler = tools.from_rot_mat_to_euler(result[0])   
        report = {
            "euler_angles": [float(euler[0]), float(euler[1]), float(euler[2])],
            "trans_vector": [float(result[1][0]), float(result[1][1]), float(result[1][2])],
            "validation_dir": result[2],
            "pose_visualization_dir": result[3]
        }
        with open(os.path.join(cali.source_file_path, "calibration_report.yaml"), 'w') as f:
            yaml.dump(report, f)

        trans_mat = np.eye(4)
        trans_mat[:3, :3] = result[0]
        trans_mat[:3, 3] = result[1].reshape(3,)
        np.set_printoptions(precision=8, suppress=True)
        np.savetxt(os.path.join(cali.source_file_path, "trans_mat.csv"), trans_mat, delimiter=',',fmt='%.8f')
            
        node.get_logger().info(f"标定完成!!!\n")

    response.err_code = err_code
    return response
def main():
    rclpy.init()
    eye_in_hand_cali_node = rclpy.create_node('Calibration')
    cali_eye_in_hand_srv_cb = partial(cali_eye_in_hand_srv,node=eye_in_hand_cali_node)
    eye_in_hand_cali_node.create_service(
        CalibrationEyeInHand,
        'Calibration/EyeInHand',
        cali_eye_in_hand_srv_cb
    )
    eye_in_hand_cali_node.get_logger().info("服务节点已启动: /Calibration/EyeInHand")
    try:
        rclpy.spin(eye_in_hand_cali_node)
    except KeyboardInterrupt:
        pass
    eye_in_hand_cali_node.destroy_node()
    rclpy.shutdown()

    


if __name__ == "__main__":
    main()
    # print(t)

    