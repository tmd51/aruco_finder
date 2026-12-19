"""Start a node, and always shut it down so motors and sensors are released."""
import sys

import rclpy
from rclpy.executors import ExternalShutdownException


def run(cls):
    rclpy.init()
    node = None
    try:
        node = cls()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        rclpy.logging.get_logger(cls.__name__).fatal(str(e))
        sys.exit(1)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
