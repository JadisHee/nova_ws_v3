import rclpy
import time
from rclpy.node import Node
import numpy as np

from dobot_msgs_v3.srv import MovL,CP, Sync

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
    # if future.result() is not None:
    #     response = future.result()
    #     status = response.status
    #     # node.get_logger().info(f"收到反馈 status={status}")
    #     if status == 1:
    #         node.get_logger().info(f'执行成功 ✅')
    #         return 1
    #     else:
    #         node.get_logger().info(f'执行失败 ❌')
    #         return 0
    # else:
    #     node.get_logger().error(f"调用服务失败: {future.exception()}")
    #     return 0


    # response = client.call_async(request)
    # rclpy.spin_until_future_complete(response)  # 等待响应
    # node.get_logger().info(f"收到反馈 response={response}")
def main():
    rclpy.init()
    node = Node('dobot_move_api')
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

    print('测试开始')
    flange_target_photo_pose = [-0.364, 0.023, 0.4, 0.000, 0.000, 0.002]
    flange_target_get_it_ready_in = [-0.455, 0.022, 0.537, 0.000, 0.000, 0.003]
    flange_target_get_it = [-0.455, 0.022, 0.737, 0.000, 0.000, 0.003]
    flange_target_waypoint_0 = [-0.276, -0.239, 0.400, 0.000, 0.000, 0.003]
    flange_target_waypoint_1 = [-0.025, -0.364, 0.400, 0.000, 0.000, 0.003]
    
    flange_target_waypoint_2 = [0.321, -0.297, 0.400, 0.000, 0.000, 0.003]
    flange_target_put_it_ready = [0.437, 0.015, 0.4, 0.000, 0.000, 0.003]


    cp_api(node=node,client=client_CP,cp=100)
    
    movel_api(node=node,client=client_MovL,target_pose=flange_target_photo_pose,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_0,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_1,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_2,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_put_it_ready,speed=50)
    sync_api(node,client_Sync)


    time.sleep(1)

    # movel_api(node=node,client=client_MovL,target_pose=flange_target_put_it_ready,speed=10)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_2,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_1,speed=50)
    movel_api(node=node,client=client_MovL,target_pose=flange_target_waypoint_0,speed=50)

    movel_api(node=node,client=client_MovL,target_pose=flange_target_photo_pose,speed=50)
    sync_api(node,client_Sync)
    # time.sleep(2)
    # movel_api(node=node,client=client_MovL,target_pose=flange_target_get_it_ready_in,speed=10)
    # movel_api(node=node,client=client_MovL,target_pose=flange_target_photo_pose,speed=10)

if __name__ == '__main__':
    main()