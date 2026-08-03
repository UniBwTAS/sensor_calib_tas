# coding=utf-8
import os
import threading

ROS_VERSION = os.environ.get("ROS_VERSION", "1")

if ROS_VERSION == "1":
    import rospy
    import rospkg

    from sensor_calib_msgs.msg import (
        Residuals,
        UseResiduals,
        UseResidual,
        EstimatedPoses,
        OptimizeSensorPoses,
        OptimizeSensorPose,
        Reset,
        DetectionStati,
        DetectionStatus,
        MeasurementIndex,
        MeasurementIndices,
        CameraIntrinsicsStates,
        UtmPoint,
        OptimizeIntrinsics,
        OptimizeIntrinsicsArray,
        ResetIntrinsics,
    )
    from std_msgs.msg import String, Empty, Bool

    def create_publisher(topic, msg_type, queue_size=1):
        return rospy.Publisher(topic, msg_type, queue_size=queue_size)

    def create_subscriber(topic, msg_type, callback, queue_size=1, latched=False):
        return rospy.Subscriber(topic, msg_type, callback, queue_size=queue_size)

    def loginfo(msg, *args):
        if args:
            rospy.loginfo(msg, *args)
            return
        rospy.loginfo(msg)

    def logwarn(msg, *args):
        if args:
            rospy.logwarn(msg, *args)
            return
        rospy.logwarn(msg)

    def publish(pub, msg):
        pub.publish(msg)

    def now_sec():
        return rospy.Time.now().to_sec()

    def stamp_to_sec(stamp):
        return stamp.to_sec()

    def get_package_path(package_name):
        return rospkg.RosPack().get_path(package_name)

    def get_remote_parameter(node_name, param_name, default):
        try:
            return rospy.get_param(node_name.rstrip("/") + "/" + param_name, default)
        except Exception:
            return default

    def get_topic_names():
        try:
            return [name for name, _ in rospy.get_published_topics()]
        except Exception:
            return []

elif ROS_VERSION == "2":
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor

    from ament_index_python.packages import get_package_share_directory

    from sensor_calib_msgs.msg import (
        Residuals,
        UseResiduals,
        UseResidual,
        EstimatedPoses,
        OptimizeSensorPoses,
        OptimizeSensorPose,
        Reset,
        DetectionStati,
        DetectionStatus,
        MeasurementIndex,
        MeasurementIndices,
        CameraIntrinsicsStates,
        UtmPoint,
        OptimizeIntrinsics,
        OptimizeIntrinsicsArray,
        ResetIntrinsics,
    )
    from std_msgs.msg import String, Empty, Bool

    _node = None
    _executor = None
    _spin_thread = None

    def _ensure_node(node_name="rqt_sensor_calib"):
        global _node, _executor, _spin_thread
        if _node is not None:
            return

        if not rclpy.ok():
            rclpy.init()

        # Probe-Node, um zu prüfen ob /clock veröffentlicht wird
        # (sim_time-Setup) — dann use_sim_time aktivieren, sonst wall clock.
        from rclpy.parameter import Parameter
        _probe = Node(node_name + "_probe")
        clock_pubs = _probe.get_publishers_info_by_topic("/clock")
        use_sim_time = len(clock_pubs) > 0
        _probe.destroy_node()

        _node = Node(node_name, parameter_overrides=[
            Parameter('use_sim_time', value=use_sim_time)])
        _executor = SingleThreadedExecutor()
        _executor.add_node(_node)

        def _spin():
            while rclpy.ok():
                _executor.spin_once(timeout_sec=0.1)

        _spin_thread = threading.Thread(target=_spin, daemon=True)
        _spin_thread.start()

    def init_node(node_name):
        _ensure_node(node_name)

    def create_publisher(topic, msg_type, queue_size=1):
        _ensure_node()
        return _node.create_publisher(msg_type, topic, queue_size)

    def create_subscriber(topic, msg_type, callback, queue_size=1, latched=False):
        _ensure_node()
        if latched:
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            qos = QoSProfile(depth=queue_size,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            return _node.create_subscription(msg_type, topic, callback, qos)
        return _node.create_subscription(msg_type, topic, callback, queue_size)

    def loginfo(msg, *args):
        _ensure_node()
        _node.get_logger().info(str(msg) % args if args else str(msg))

    def logwarn(msg, *args):
        _ensure_node()
        _node.get_logger().warn(str(msg) % args if args else str(msg))

    def publish(pub, msg):
        pub.publish(msg)

    def now_sec():
        _ensure_node()
        return _node.get_clock().now().nanoseconds * 1e-9

    def stamp_to_sec(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def get_package_path(package_name):
        return get_package_share_directory(package_name)

    def get_remote_parameter(node_name, param_name, default):
        _ensure_node()
        import time
        from rcl_interfaces.srv import GetParameters
        client = _node.create_client(GetParameters, node_name.rstrip("/") + "/get_parameters")
        try:
            if not client.wait_for_service(timeout_sec=0.5):
                return default
            request = GetParameters.Request()
            request.names = [param_name]
            future = client.call_async(request)
            deadline = time.time() + 1.0
            while not future.done() and time.time() < deadline:
                time.sleep(0.02)
            result = future.result() if future.done() else None
            if result is not None and result.values:
                value = result.values[0]
                if value.type == 3:  # PARAMETER_DOUBLE
                    return value.double_value
                if value.type == 2:  # PARAMETER_INTEGER
                    return float(value.integer_value)
            return default
        finally:
            _node.destroy_client(client)

    def get_topic_names():
        _ensure_node()
        try:
            return [name for name, _ in _node.get_topic_names_and_types()]
        except Exception:
            return []

else:
    raise RuntimeError("ROS_VERSION must be 1 or 2")
