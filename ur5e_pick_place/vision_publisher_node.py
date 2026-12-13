"""Simulated vision: candidate poses in `camera_link` + static TF base_link -> camera_link."""
import json
import random

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

CAM = np.array([0.4, 0.0, 0.8])  # camera origin in base_link, looking straight down (quat 1,0,0,0 => R=diag(1,-1,-1))
# id: (x, y, z in base_link [m], confidence, valid)   -> several are deliberately bad
OBJECTS = {
    "obj_1": (0.45, 0.10, 0.025, 0.95, True),
    "obj_2": (0.35, -0.15, 0.025, 0.90, True),
    "obj_3": (0.40, 0.25, 0.025, 0.30, True),    # low confidence
    "obj_4": (1.20, 0.00, 0.025, 0.92, True),    # out of reach
    "obj_5": (0.50, -0.05, 0.025, 0.88, False),  # validity flag false
    "obj_6": (0.55, 0.20, 0.025, 0.85, True),
}


class Vision(Node):
    def __init__(self):
        super().__init__("vision_publisher_node")
        self.objs = dict(OBJECTS)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.get_clock().now().to_msg(), "base_link", "camera_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, CAM)
        t.transform.rotation.x, t.transform.rotation.w = 1.0, 0.0  # 180 deg about x (looking down); msg default w=1 is NOT unit here
        self.tfb = StaticTransformBroadcaster(self)
        self.tfb.sendTransform(t)
        self.pub = self.create_publisher(String, "/vision/detections", 10)
        self.create_subscription(String, "/vision/picked", lambda m: self.objs.pop(m.data, None), 10)
        self.create_timer(0.5, self.tick)

    def tick(self):
        dets = []
        for oid, (x, y, z, conf, valid) in self.objs.items():
            cam = [x - CAM[0], -(y - CAM[1]), -(z - CAM[2])]  # base -> camera coordinates
            dets.append({"id": oid, "frame": "camera_link", "position": [round(float(v), 4) for v in cam],
                         "confidence": round(min(1.0, conf + random.uniform(-0.02, 0.02)), 3), "valid": valid})
        self.pub.publish(String(data=json.dumps(dets)))


def main():
    rclpy.init()
    n = Vision()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
