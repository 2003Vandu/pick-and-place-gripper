"""IODD-driven gripper node: parses the IODD at startup and bridges PD/params to MQTT."""
import json
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import UInt8

from .gripper_model import Gripper
from .iodd import Iodd
from .mqtt_util import connect, pub


def _val(payload):
    try:
        return json.loads(payload)
    except ValueError:
        return payload


class GripperNode(Node):
    def __init__(self):
        super().__init__("gripper_iodd_node")
        self.declare_parameter("iodd_path", os.environ.get("IODD_PATH", "iodd/TwoGrip-TG200-IODD1.1.xml"))
        self.declare_parameter("travel_s", float(os.environ.get("GRIPPER_TRAVEL_S", "1.0")))
        self.dev = Iodd(self.get_parameter("iodd_path").value)
        self.g = Gripper(self.dev, self.get_parameter("travel_s").value)
        self.lock, self.last_key, self.last_pub, self.t = threading.Lock(), None, 0.0, time.monotonic()
        self.ros_pub = self.create_publisher(UInt8, "/gripper/pd_in", 10)
        self.mq = connect("gripper_iodd", ["gripper/pdout/set", "gripper/pdout/raw", "gripper/param/+/set",
                                           "gripper/sim/part_present"], self.on_msg)
        pub(self.mq, "gripper/info", self.dev.describe(), retain=True)
        for n in self.g.vals:
            if self.g.read(n)[0]:
                pub(self.mq, f"gripper/param/{n}", self.g.vals[n], retain=True)
        self.create_timer(0.02, self.tick)
        self.get_logger().info(f"IODD loaded: PD-in {self.dev.pd['in']['items']} PD-out {self.dev.pd['out']['items']}")

    def on_msg(self, _c, _u, m):  # paho thread
        t, body = m.topic.split("/"), m.payload.decode(errors="replace").strip()
        with self.lock:
            if m.topic in ("gripper/pdout/set", "gripper/pdout/raw"):
                try:
                    bits = _val(body) if t[-1] == "set" else self.dev.unpack("out", int(body))
                    ok = self.g.set_pdo(bits if isinstance(bits, dict) else {})
                except (ValueError, TypeError, AttributeError):
                    ok = False
                    self.g.events.append({"type": "bad_payload", "msg": f"bad PD-out payload: {body}"})
                pub(self.mq, "gripper/pdout", {**self.g.pdout, "raw": self.dev.pack("out", self.g.pdout), "accepted": ok}, True)
            elif t[:2] == ["gripper", "param"] and t[-1] == "set":
                ok, res = self.g.write(t[2], _val(body))
                pub(self.mq, "gripper/ack", {"param": t[2], "value": _val(body), "ok": ok, **({"error": res} if not ok else {})})
                if not ok:
                    self.g.events.append({"type": "param_rejected", "msg": f"write {t[2]}={body}: {res}"})
                else:
                    for n in self.g.vals:
                        if self.g.read(n)[0]:
                            pub(self.mq, f"gripper/param/{n}", self.g.vals[n], True)
            elif m.topic == "gripper/sim/part_present":
                self.g.part = body.lower() in ("1", "true")

    def tick(self):
        with self.lock:
            now = time.monotonic()
            self.g.step(now - self.t)
            self.t = now
            st, ev = self.g.status(), self.g.events[:]
            self.g.events.clear()
            raw, cnt, pos = self.dev.pack("in", st), self.g.vals["CycleCounter"], self.g.pos
        for e in ev:
            self.get_logger().warning(e["msg"])
            pub(self.mq, "gripper/event", {**e, "ts": time.time()})
        key = (raw, cnt, round(pos, 1))
        if key != self.last_key or now - self.last_pub > 1.0:
            if key[:2] != (self.last_key or (None, None))[:2]:
                self.ros_pub.publish(UInt8(data=raw))
            if self.last_key is None or cnt != self.last_key[1]:
                pub(self.mq, "gripper/param/CycleCounter", cnt, True)
            pub(self.mq, "gripper/pdin", {**st, "raw": raw, "pos": round(pos, 2), "cycles": cnt}, True)
            self.last_key, self.last_pub = key, now


def main():
    rclpy.init()
    n = GripperNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.mq.loop_stop()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
