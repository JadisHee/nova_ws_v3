import rclpy
import time
from rclpy.node import Node
from tf_transformations import quaternion_from_euler
from dobot_msgs_v3.srv import PlanExec
from dobot_msgs_v3.srv import GripperCommand

def gripper_loop(node: Node, client, comand = -1):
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

def arm_loop(node: Node, client,target_pose):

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

    client_arm = node.create_client(PlanExec, "/plan_exec_srv")
    client_gripper_open = node.create_client(GripperCommand, "/gripper/open")
    client_gripper_close = node.create_client(GripperCommand, "/gripper/close")


    if not client_arm.wait_for_service(timeout_sec=5.0):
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

    flange_target_photo_pose = [-0.364, 0.023, 0.4, 0.000, 0.000, 0.002]
    flange_target_get_it_ready_in = [-0.455, 0.022, 0.537, 0.000, 0.000, 0.003]
    flange_target_get_it = [-0.455, 0.022, 0.737, 0.000, 0.000, 0.003]
    # flange_target_get_it_ready_out = []
    flange_target_waypoint_1 = [-0.363, -0.442, 0.4, 0.000, 0.000, 0.003]
    flange_target_waypoint_2 = [0.439, -0.440, 0.4, 0.000, 0.000, 0.003]
    flange_target_put_it_ready = [0.437, 0.015, 0.4, 0.000, 0.000, 0.003]
    flange_target_put_it = [0.437, 0.015, 0.762, 0.000, 0.000, 0.003]
    # target_poses = [
    #     flange_target_photo_pose,
    #     flange_target_get_it_ready_in,
    #     flange_target_get_it,

    #     flange_target_get_it_ready_in,
    #     flange_target_photo_pose,


    #     flange_target_waypoint_1,
    #     flange_target_waypoint_2,
    #     flange_target_put_it_ready,
    #     flange_target_put_it,

    #     flange_target_put_it_ready,

    #     flange_target_waypoint_2,
    #     flange_target_waypoint_1,
    #     flange_target_photo_pose
    # ]
    

    target_poses_1 = [
        flange_target_photo_pose,
        flange_target_get_it_ready_in,
        flange_target_get_it
    ]

    target_poses_2 = [
        flange_target_get_it_ready_in,
        flange_target_photo_pose,


        flange_target_waypoint_1,
        flange_target_waypoint_2,
        flange_target_put_it_ready,
        flange_target_put_it
    ]

    target_poses_3 = [
        flange_target_put_it_ready,

        flange_target_waypoint_2,
        flange_target_waypoint_1,
        flange_target_photo_pose
    ]
    
    gripper_loop(node,client_gripper_open,-1)
    time.sleep(2)
    

    for i in range(len(target_poses_1)):
        status = arm_loop(node,client_arm,target_poses_1[i])
        if status == 1:
            continue
        if status == 0:
            break
    
    time.sleep(1)
    gripper_loop(node,client_gripper_close,-1)
    time.sleep(1)

    for j in range(len(target_poses_2)):
        status = arm_loop(node,client_arm,target_poses_2[j])
        if status == 1:
            continue
        if status == 0:
            break

    time.sleep(1)
    gripper_loop(node,client_gripper_open,-1)
    time.sleep(1)

    for k in range(len(target_poses_3)):
        status = arm_loop(node,client_arm,target_poses_3[k])
        if status == 1:
            continue
        if status == 0:
            break

    client_arm.destroy()
    client_gripper_open.destroy()
    client_gripper_close.destroy()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()  