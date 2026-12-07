"""Read-only discovery of processes already publishing to a velocity topic."""
import time


def command_publishers(topic, discovery_seconds=5.0):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('sentry_command_owner_check', context=context,
                             enable_rosout=False, start_parameter_services=False)
    # The default executor belongs to the uninitialized default context.
    # Discovery must spin the same private context as this node.
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        deadline = time.monotonic() + discovery_seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        owners = {endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
                  for endpoint in node.get_publishers_info_by_topic(topic)}
        return sorted(owners)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
