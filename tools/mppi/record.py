"""Record critic time, aligned sample count and ROS time outside the controller."""
from pathlib import Path
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray


def main():
    rclpy.init()
    node = rclpy.create_node('record_risk')
    try:
        with (Path(sys.argv[1]) / 'critic.csv').open('x', buffering=1) as output:
            node.create_subscription(Float64MultiArray, 'predictive_risk/stats',
                                     lambda msg: print(*msg.data, sep=',', file=output), 100)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
