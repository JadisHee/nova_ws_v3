import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
from moveit_msgs.srv import GetCartesianPath
from geometry_msgs.msg import PoseStamped, Pose
from shape_msgs.msg import SolidPrimitive
import tf_transformations
from tf_transformations import quaternion_from_euler
import sys, termios, tty, time
from functools import partial
# import numpy as np
from dobot_msgs_v3.srv import PlanExec


def wait_for_space():
    print("\n按下空格执行规划路径...")
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while True:
            ch = sys.stdin.read(1)
            if ch == ' ':
                break
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

class MoveIt2Planner(Node):
    def __init__(self):
        super().__init__('moveit2_planner')

        # self.mode = mode
        self._action_client = ActionClient(self, MoveGroup, '/move_action')
        self.execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')

    def wait_for_servers(self):
        self.get_logger().info('等待 action servers 和 services...')
        self._action_client.wait_for_server()
        self.execute_client.wait_for_server()
        self.cartesian_client.wait_for_service()
        self.get_logger().info('全部就绪')

    def plan_normal(self, pose_goal: PoseStamped, attempts=10):
        best_trajectory = None
        best_point_count = float('inf')
        best_time = float('inf')

        for i in range(attempts):
            goal_msg = MoveGroup.Goal()
            goal_msg.request.group_name = 'nova5_arm'
            goal_msg.planning_options.plan_only = True
            goal_msg.request.num_planning_attempts = 10
            goal_msg.request.allowed_planning_time = 2.0

            constraints = Constraints()
            pc = PositionConstraint()
            pc.header = pose_goal.header
            pc.link_name = 'Link6'
            pc.constraint_region.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.001]*3))
            pc.constraint_region.primitive_poses.append(pose_goal.pose)
            pc.weight = 1.0

            oc = OrientationConstraint()
            oc.header = pose_goal.header
            oc.link_name = 'Link6'
            oc.orientation = pose_goal.pose.orientation
            oc.absolute_x_axis_tolerance = 0.001
            oc.absolute_y_axis_tolerance = 0.001
            oc.absolute_z_axis_tolerance = 0.001
            oc.weight = 1.0

            constraints.position_constraints.append(pc)
            constraints.orientation_constraints.append(oc)
            goal_msg.request.goal_constraints.append(constraints)

            # self.get_logger().info(f'普通规划第 {i+1}/{attempts} 次...')
            future = self._action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, future)
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().warn(f'普通规划第 {i+1} 次被拒绝')
                continue

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            result = result_future.result().result

            if result.error_code.val != 1:
                self.get_logger().warn(f'普通规划第 {i+1} 次失败')
                continue

            traj = result.planned_trajectory
            point_count = len(traj.joint_trajectory.points)
            total_time = traj.joint_trajectory.points[-1].time_from_start.sec + \
                         traj.joint_trajectory.points[-1].time_from_start.nanosec * 1e-9

            # self.get_logger().info(f'普通规划第 {i+1} 次: 路径点={point_count}, 用时={total_time:.3f}s')

            if point_count < best_point_count or (point_count == best_point_count and total_time < best_time):
                best_trajectory = traj
                best_point_count = point_count
                best_time = total_time

        if best_trajectory:
            self.get_logger().info(f'普通规划最优路径: 路径点={best_point_count}, 用时={best_time:.3f}s')
            return best_trajectory,best_point_count,best_time
        else:
            self.get_logger().info('普通规划所有尝试失败')
            return 0

    def plan_cartesian(self, waypoints, attempts=10):
        best_trajectory = None
        best_point_count = float('inf')
        best_time = float('inf')

        req = GetCartesianPath.Request()
        req.group_name = 'nova5_arm'
        req.link_name = 'Link6'
        req.max_step = 0.1
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.header.frame_id = 'base_link'

        for i in range(attempts):
            req.waypoints = waypoints

            future = self.cartesian_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            resp = future.result()
            if not resp:
                self.get_logger().warn(f'笛卡尔规划第 {i+1} 次无响应')
                continue

            traj = resp.solution
            fraction = resp.fraction
            if fraction < 1.0:
                self.get_logger().warn(f'笛卡尔规划第 {i+1} 次部分成功 fraction={fraction:.2f}')
            # else:
                # self.get_logger().info(f'笛卡尔规划第 {i+1} 次成功 fraction=1.0')

            point_count = len(traj.joint_trajectory.points)
            total_time = traj.joint_trajectory.points[-1].time_from_start.sec + \
                         traj.joint_trajectory.points[-1].time_from_start.nanosec * 1e-9

            # self.get_logger().info(f'笛卡尔规划第 {i+1} 次: 路径点={point_count}, 用时={total_time:.3f}s')

            if fraction == 1.0 and (point_count < best_point_count or (point_count == best_point_count and total_time < best_time)):
                best_trajectory = traj
                best_point_count = point_count
                best_time = total_time

        if best_trajectory:
            self.get_logger().info(f'笛卡尔规划最优路径: 路径点={best_point_count}, 用时={best_time:.3f}s')
            return best_trajectory,best_point_count,best_time
        else:
            self.get_logger().info('笛卡尔规划所有尝试失败或未完全成功')
            return 0

    def execute_trajectory(self, trajectory):
        goal_msg = ExecuteTrajectory.Goal()
        goal_msg.trajectory = trajectory
        send_goal_future = self.execute_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("执行目标被拒绝 ❌")
            return 0

        self.get_logger().info("开始执行轨迹...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info("执行完成 ✅")
        print('\n')
        return 1

def plan_exec_service(request, response, node):
    
    response.status = 0

    node.wait_for_servers()
    
    start_t = time.time()
    
    target = PoseStamped()
    target.header.frame_id = 'base_link'
    target.pose.position.x = request.x
    target.pose.position.y = request.y
    target.pose.position.z = request.z
    q = quaternion_from_euler(request.rx, request.ry, request.rz)
    target.pose.orientation.x = q[0]
    target.pose.orientation.y = q[1]
    target.pose.orientation.z = q[2]
    target.pose.orientation.w = q[3]

    traj_cartesian = node.plan_cartesian([target.pose], attempts=10)
    if traj_cartesian != 0:
        traj = traj_cartesian[0]
        node.get_logger().info(f'存在直线路径，优先执行笛卡尔直线规划')
    else:
        traj_normal = node.plan_normal(target, attempts=10)
        if traj_normal != 0:
            traj = traj_normal[0]
            node.get_logger().info(f'不存在直线路径，使用普通规划')
        else:
            traj = None
            node.get_logger().error(f'没有找到有效路径 ❌')
            
    end_t = time.time()
    dt = end_t - start_t
    node.get_logger().info(f'规划总耗时: {dt:.3f}s')

    # node.get_logger().info(f'按空格执行规划')
    # wait_for_space()
    exec_result = node.execute_trajectory(traj)
    if exec_result == 1:
        response.status = 1
    else:
        response.status = 0
    return response

def main():
    
    rclpy.init()

    noder = MoveIt2Planner()
    plan_exec_service_cb = partial(plan_exec_service,node=noder)

    plan_exec_srv_node = rclpy.create_node('plan_exec_srv_node')
    plan_exec_srv_node.create_service(PlanExec,'plan_exec_srv',plan_exec_service_cb)

    plan_exec_srv_node.get_logger().info("服务节点已启动: /plan_exec_srv")
    try:
        rclpy.spin(plan_exec_srv_node)
    except KeyboardInterrupt:
        pass

    plan_exec_srv_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()  