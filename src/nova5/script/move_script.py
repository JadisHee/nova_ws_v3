import rclpy
import time
from rclpy.node import Node
import numpy as np

from tf_transformations import quaternion_from_euler
from dobot_msgs_v3.srv import PlanExec, GripperCommand, MovL, CP, Sync
# from dobot_msgs_v3.srv import GripperCommand

def sync_api(node, client):
    request = Sync.Request()
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future,timeout_sec=300.0)
    res = future.result()
    node.get_logger().info(f"收到反馈 response={res}")


def cp_api(node, client, cp):
    request = CP.Request()
    request.r = cp
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future,timeout_sec=300.0)
    res = future.result()
    node.get_logger().info(f"收到反馈 response={res}")

def movel_api(node, client, target_pose, speed=None):
    request = MovL.Request()
    request.x = target_pose[0] * 1000
    request.y = target_pose[1] * 1000
    request.z = target_pose[2] * 1000
    request.rx = np.rad2deg(target_pose[3])
    request.ry = np.rad2deg(target_pose[4])
    request.rz = np.rad2deg(target_pose[5])

    request.param_value = []
    if speed is not None:
        speed_str = "SpeedL="+str(speed)
        request.param_value.append(speed_str)
    else:
        speed_str = "SpeedL=10"

    
    # request.param_value = ["coordinateMode=0",speed_str,r_str]
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future,timeout_sec=300.0)
    
    response = future.result()
    node.get_logger().info(f"收到反馈 response={response}")


def gripper_api(node: Node, client, comand = -1):
    request = GripperCommand.Request()
    request.part_id = comand

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future,timeout_sec=300.0)

    if future.result() is not None:
        response = future.result()
        success = response.success
        # node.get_logger().info(f"收到反馈 status={status}")
        if success:
            node.get_logger().info(f'执行成功 ✅') 
            return 1
        else:
            node.get_logger().info(f'执行失败 ❌')
            return 0
    else:
        node.get_logger().error(f"调用服务失败: {future.exception()}")
        return 0

def moveit_api(node: Node, client,target_pose):

    request = PlanExec.Request()
    request.x = target_pose[0]
    request.y = target_pose[1]
    request.z = target_pose[2]
    request.rx = target_pose[3]
    request.ry = target_pose[4]
    request.rz = target_pose[5]

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future,timeout_sec=300.0)
    
    if future.result() is not None:
        response = future.result()
        status = response.status
        # node.get_logger().info(f"收到反馈 status={status}")
        if status == 1:
            node.get_logger().info(f'执行成功 ✅')
            return 1
        else:
            node.get_logger().info(f'执行失败 ❌')
            return 0
    else:
        node.get_logger().error(f"调用服务失败: {future.exception()}")
        return 0


    

def main():
    rclpy.init()

    node = rclpy.create_node("test_node")

    client_moveit = node.create_client(PlanExec, "/plan_exec_srv")
    client_gripper_open = node.create_client(GripperCommand, "/gripper/open")
    client_gripper_close = node.create_client(GripperCommand, "/gripper/close")


    if not client_moveit.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /plan_exec_srv")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /plan_exec_srv")

    if not client_gripper_open.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /gripper/open")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /gripper/open")

    if not client_gripper_close.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /gripper/close")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /gripper/close")


    client_MovL = node.create_client(MovL, '/dobot_bringup_v3/srv/MovL')
    client_CP = node.create_client(CP, '/dobot_bringup_v3/srv/CP')
    if not client_MovL.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /dobot_bringup_v3/srv/MovL")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /dobot_bringup_v3/srv/MovL")

    if not client_CP.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /dobot_bringup_v3/srv/CP")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /dobot_bringup_v3/srv/CP")

    client_Sync = node.create_client(Sync, '/dobot_bringup_v3/srv/Sync')
    if not client_Sync.wait_for_service(timeout_sec=5.0):
        node.get_logger().error("服务节点未启动: /dobot_bringup_v3/srv/Sync")
        return 0
    else:
        node.get_logger().info("服务节点已启动: /dobot_bringup_v3/srv/Sync")


    flange_target_photo_pose = [-0.364, 0.023, 0.4, 0.000, 0.000, 0.002]
    flange_target_get_it_ready_in = [-0.455, 0.022, 0.537, 0.000, 0.000, 0.003]
    flange_target_get_it = [-0.455, 0.022, 0.737, 0.000, 0.000, 0.003]
    # flange_target_get_it_ready_out = []
    flange_target_waypoint_0 = [-0.276, -0.239, 0.400, 0.000, 0.000, 0.003]
    flange_target_waypoint_1 = [-0.025, -0.364, 0.400, 0.000, 0.000, 0.003]
    
    flange_target_waypoint_2 = [0.321, -0.297, 0.400, 0.000, 0.000, 0.003]
    flange_target_put_it_ready = [0.437, 0.015, 0.4, 0.000, 0.000, 0.003]
    flange_target_put_it = [0.437, 0.015, 0.762, 0.000, 0.000, 0.003]

    gripper_api(node,client_gripper_open,-1)
    time.sleep(1)
    moveit_api(node,client_moveit,flange_target_photo_pose)
    moveit_api(node,client_moveit,flange_target_get_it_ready_in)
    moveit_api(node,client_moveit,flange_target_get_it)

    time.sleep(1)
    gripper_api(node,client_gripper_close,-1)
    time.sleep(1)

    moveit_api(node,client_moveit,flange_target_get_it_ready_in)
    moveit_api(node,client_moveit,flange_target_photo_pose)

    cp_api(node,client_CP, 100)
    movel_api(node,client_MovL,flange_target_photo_pose,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_0,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_1,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_2,speed=50)
    movel_api(node,client_MovL,flange_target_put_it_ready,speed=50)
    sync_api(node,client_Sync)

    moveit_api(node,client_moveit,flange_target_put_it)

    time.sleep(1)
    gripper_api(node,client_gripper_open,-1)
    time.sleep(1)

    moveit_api(node,client_moveit,flange_target_put_it_ready)
    movel_api(node,client_MovL,flange_target_put_it_ready,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_2,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_1,speed=50)
    movel_api(node,client_MovL,flange_target_waypoint_0,speed=50)
    movel_api(node,client_MovL,flange_target_photo_pose,speed=50)
    sync_api(node,client_Sync)

    client_moveit.destroy()
    client_gripper_open.destroy()
    client_gripper_close.destroy()
    client_CP.destroy()
    client_moveit.destroy()
    client_Sync.destroy()


    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()  