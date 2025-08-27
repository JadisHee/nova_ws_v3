import dobot_api
import re
import numpy as np


def translater(recv_data):
    try:
        value_list = list(map(float, recv_data.split('{')[1].split('}')[0].split(',')))
        return value_list
    except Exception as e:
        print('err: ',e)
        return 0
    
def movel_api(arm_status,arm_move,target_pose, speedl=None):
    if speedl is not None:
        SpeedL = "SpeedL=" + str(speedl)
    else:
        SpeedL = "SpeedL=" + str(10)
    

    target = [
        target_pose[0]*1000, 
        target_pose[1]*1000, 
        target_pose[2]*1000, 
        np.rad2deg(target_pose[3]), 
        np.rad2deg(target_pose[4]), 
        np.rad2deg(target_pose[5])
        ]
    arm_move.MovL(target[0],target[1],target[2],target[3],target[4],target[5],SpeedL)
    # arm_move.Sync()
    arm_status.RobotMode()
    # arm_move.wait_reply()

if __name__ == '__main__':
    arm_status = dobot_api.DobotApiDashboard('192.168.5.1',30003)
    arm_move = dobot_api.DobotApiMove('192.168.5.1',29999)
    
    flange_target_photo_pose = [-0.364, 0.023, 0.4, 0.000, 0.000, 0.002]
    flange_target_get_it_ready_in = [-0.455, 0.022, 0.537, 0.000, 0.000, 0.003]
    flange_target_get_it = [-0.455, 0.022, 0.737, 0.000, 0.000, 0.003]
    # flange_target_get_it_ready_out = []
    flange_target_waypoint_1 = [-0.363, -0.442, 0.4, 0.000, 0.000, 0.003]
    flange_target_waypoint_2 = [0.439, -0.440, 0.4, 0.000, 0.000, 0.003]
    flange_target_put_it_ready = [0.437, 0.015, 0.4, 0.000, 0.000, 0.003]
    flange_target_put_it = [0.437, 0.015, 0.762, 0.000, 0.000, 0.003]
    arm_status.CP(100)
    movel_api(
        arm_status=arm_status,
        arm_move=arm_move,
        target_pose=flange_target_photo_pose,
        speedl=10,
        # cp=100
        )

    # movel_api(
    #     arm_status=arm_status,
    #     arm_move=arm_move,
    #     target_pose=flange_target_get_it_ready_in,
    #     speedl=10,
    #     # cp=100
    #     )
    
    # movel_api(
    #     arm_status=arm_status,
    #     arm_move=arm_move,
    #     target_pose=flange_target_get_it,
    #     speedl=10,
    #     # cp=100
    #     )

    # print(arm_status.SpeedL(speed=10))
    # arm_status.close()

    # print(arm_move.MovL(float(-0.364*1000), 0.023*1000, 0.4*1000, 0.000, 0.000, 0.002))

    

