"""
ROS 2 status publisher for the URB mecanum base.

Publishes the robot's status as JSON (std_msgs/String) on /urb/base/status,
ONLY when it changes (e.g. stopped -> forward, speeding up -> steady):
    {"motion": "forward + turning right", "translation": "forward",
     "rotation": "right", "phase": "speeding up", "lift": "stopped",
     "source": "web"}

The topic is latched (transient local): a script that starts listening
later still gets the current status straight away.

The control scripts start this automatically when ROS 2 is available
(run `source /opt/ros/jazzy/setup.bash` in the terminal first).
Without ROS 2 they print a note and work as before.

Read it from another terminal (also sourced):
    ros2 topic echo /urb/base/status
"""

import json
import threading

NODE_NAME = "urb_base"
STATUS_TOPIC = "/urb/base/status"


class RosStatus:
    def __init__(self, robot):
        import rclpy
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._String = String
        self._lock = threading.Lock()
        self._last = None
        # Leave Ctrl-C to the control script so it can ramp down and brake properly
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._node = rclpy.create_node(NODE_NAME)
        latched = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub = self._node.create_publisher(String, STATUS_TOPIC, latched)
        self._publish(robot.status())          # starting status, kept for late listeners
        robot.on_change(self._publish)         # then only on changes

    def _publish(self, status):
        data = json.dumps(status)
        with self._lock:
            if self._pub is None or data == self._last:
                return                         # shutting down, or nothing new
            self._last = data
            msg = self._String()
            msg.data = data
            try:
                self._pub.publish(msg)
            except Exception:
                pass                           # ROS is shutting down

    def close(self):
        with self._lock:
            pub, self._pub = self._pub, None
        try:
            if pub is not None:
                self._node.destroy_publisher(pub)
            self._node.destroy_node()
        finally:
            self._rclpy.try_shutdown()


def start_ros_status(robot):
    """Start publishing robot status to ROS 2. Returns an object with .close(),
    or None if ROS 2 isn't available (the robot works fine without it)."""
    try:
        import rclpy  # noqa: F401
        import std_msgs.msg  # noqa: F401
    except ImportError:
        print("ROS 2 not found: running without ROS status. "
              "(To enable: source /opt/ros/jazzy/setup.bash, then start this script again.)")
        return None
    try:
        ros = RosStatus(robot)
    except Exception as exc:
        print(f"ROS 2 status could not start ({exc!r}): running without it.")
        return None
    print(f"ROS 2: publishing status on {STATUS_TOPIC} (on change only)")
    return ros
