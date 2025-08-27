import rclpy
from rclpy.node import Node
from calibration_srv.srv import CalibrationEyeInHand
def call_srv(client):
    req = CalibrationEyeInHand.Request()
    return client.call_async(req)


def main():
    rclpy.init()
    node = rclpy.create_node('cali_test')
    client = node.create_client(CalibrationEyeInHand, '/Calibration/EyeInHand')
    future = call_srv(client)
    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        err_code = future.result().err_code

        node.get_logger().info(f'err_code: {err_code}')
    else:
        node.get_logger().error('Service call failed')
    
    rclpy.shutdown()


if __name__ == '__main__':
    main()