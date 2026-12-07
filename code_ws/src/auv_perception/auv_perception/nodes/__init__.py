"""ROS 2 nodes for `auv_perception`."""


def spin_node(node_factory, args=None) -> None:
    """Init rclpy, spin one node, and exit quietly on Ctrl-C / launch shutdown.

    On Humble, SIGINT shuts the context down asynchronously: spin then raises
    ExternalShutdownException, or (if it was mid-wait) an RCLError about an invalid context,
    and a bare `rclpy.shutdown()` raises "rcl_shutdown already called".
    """
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = node_factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise  # a real failure, not the shutdown race
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
