"""UR5e pick-and-place orchestrator (simulated arm: analytic FK/IK, joint-space motion, /joint_states + TF)."""
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from . import ur5e_kin as K
from .mqtt_util import connect, pub

E = os.environ.get
SPEED = float(E("SPEED", "1"))                 # >1 = faster simulation
INJECT_MISS = int(E("INJECT_MISS", "1"))       # first N close attempts see no part (missed grasp)
INJECT_DROP = int(E("INJECT_DROP", "2"))       # drop the part during the Nth carry (0 = never)
MAX_RETRIES = int(E("MAX_RETRIES", "2"))
MIN_CONF, R_MIN, R_MAX = 0.6, 0.25, 0.85       # confidence gate and reachable radius from the base (m)
Z_PRE, Z_OFF, PLACE = 0.20, 0.025, (0.0, -0.45)  # pre-grasp height, grasp = object centre + Z_OFF, bin xy
Z_PLACE = 0.12


class Abort(Exception): pass
class Fail(Exception): pass
class MissedGrasp(Fail): pass       # closed, nothing in the fingers
class GripLost(Fail): pass          # PartGripped dropped while carrying
class GripTimeout(Fail): pass
class Unreachable(Fail): pass


def qmat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mquat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1) * 2
        return (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(R[i, i] - R[j, j] - R[k, k] + 1) * 2
    q = [0.0] * 4
    q[i], q[3], q[j], q[k] = s / 4, (R[k, j] - R[j, k]) / s, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return tuple(q)


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place_node")
        self.q = K.HOME.copy()
        self.js = self.create_publisher(JointState, "/joint_states", 10)
        self.st_pub = self.create_publisher(String, "/pick_place/state", 10)
        self.picked_pub = self.create_publisher(String, "/vision/picked", 10)
        self.tfb, self.buf = TransformBroadcaster(self), Buffer()
        TransformListener(self.buf, self)
        self.create_subscription(String, "/vision/detections", lambda m: setattr(self, "dets", json.loads(m.data)), 10)
        self.dets, self.pin, self.ctx = [], {}, {}
        self.stop, self.done = threading.Event(), threading.Event()
        self.picked, self.failed, self.misses, self.retries = [], set(), 0, 0
        self.close_n = self.carry_n = self.steps = 0
        self.dropped, self.logged, self.cache = False, set(), {}
        self.mq = connect("pick_place", ["gripper/pdin"], lambda c, u, m: setattr(self, "pin", json.loads(m.payload)))
        threading.Thread(target=self.run, daemon=True).start()

    # ---- helpers ---------------------------------------------------------------------------
    def log(self, lvl, msg):
        lg = self.get_logger()
        if lvl == "info":
            lg.info(msg)
        elif lvl == "warning":
            lg.warning(msg)
        else:
            lg.error(msg)
        pub(self.mq, "pickplace/event", {"level": lvl, "msg": msg, "ts": time.time()})

    def state(self, s):
        self.get_logger().info(f"STATE {s} {self.ctx}")
        self.st_pub.publish(String(data=s))
        pub(self.mq, "pickplace/state", {"state": s, **self.ctx, "picked": len(self.picked), "failed": len(self.failed),
                                        "misses": self.misses, "retries": self.retries}, retain=True)

    def sleep(self, t):
        if self.stop.wait(t):
            raise Abort()

    def publish_js(self):
        now = self.get_clock().now().to_msg()
        self.js.publish(JointState(header=Header(stamp=now, frame_id="base_link"), name=K.JOINTS,
                                   position=list(map(float, self.q))))
        T = K.fk(self.q)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, "base_link", "tool0"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, T[:3, 3])
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = mquat(T[:3, :3])
        self.tfb.sendTransform(t)

    # ---- motion ----------------------------------------------------------------------------
    def joint_move(self, q1, guard=None):
        q0 = self.q.copy()
        dur = max(0.6, float(np.abs(q1 - q0).max()) / 1.2) / SPEED
        n = max(2, int(dur * 50))
        for i in range(1, n + 1):
            s = i / n
            self.q = q0 + (q1 - q0) * s * s * (3 - 2 * s)
            self.publish_js()
            if guard and not guard():
                raise GripLost("PartGripped lost while moving")
            self.sleep(dur / n)

    def move(self, xyz, guard=None):
        q1 = K.ik(xyz, self.q)
        if q1 is None:
            raise Unreachable(f"no IK for {np.round(xyz, 3)}")
        self.joint_move(q1, guard)

    # ---- gripper over MQTT -----------------------------------------------------------------
    def grip(self, close, timeout=6.0):
        pub(self.mq, "gripper/pdout/set", {"CmdClose": int(close), "CmdOpen": int(not close)})
        ok = (lambda s: s.get("PartGripped") or s.get("GripperClosed")) if close else (lambda s: s.get("GripperOpen"))
        t0 = time.monotonic()
        while not ok(self.pin):
            if time.monotonic() - t0 > timeout:
                raise GripTimeout("gripper did not settle")
            self.sleep(0.02)

    def part(self, present):  # simulated world: is an object between the fingers?
        pub(self.mq, "gripper/sim/part_present", int(present), retain=False)

    def carry_guard(self):
        self.steps += 1
        if INJECT_DROP and self.carry_n == INJECT_DROP and not self.dropped and self.steps > 40:
            self.dropped = True
            self.log("warning", "[fault injection] part slips out of the gripper during transport")
            self.part(False)
        return self.pin.get("PartGripped") == 1 or self.steps < 3  # grace for the first status update

    # ---- perception ------------------------------------------------------------------------
    def to_base(self, d):
        tf = self.buf.lookup_transform("base_link", d["frame"], Time())
        r, t = tf.transform.rotation, tf.transform.translation
        return qmat(r.x, r.y, r.z, r.w) @ np.array(d["position"]) + np.array([t.x, t.y, t.z])

    def skip(self, d, why):
        if (d["id"], why) not in self.logged:
            self.logged.add((d["id"], why))
            self.log("info", f"skip {d['id']}: {why}")

    def candidates(self):
        out = []
        for d in self.dets:
            if d["id"] in self.failed or d["id"] in self.picked:
                continue
            if not d["valid"]:
                self.skip(d, "validity flag false"); continue
            if d["confidence"] < MIN_CONF:
                self.skip(d, f"low confidence {d['confidence']:.2f} < {MIN_CONF}"); continue
            try:
                p = self.to_base(d)
            except Exception as e:  # TF not available yet
                self.get_logger().warning(f"TF lookup failed: {e}"); continue
            if not R_MIN <= math.hypot(p[0], p[1]) <= R_MAX:
                self.skip(d, f"out of reach (radius {math.hypot(p[0], p[1]):.2f} m)"); continue
            key = (d["id"], tuple(np.round(p, 2)))
            if key not in self.cache:
                self.cache[key] = all(K.ik((p[0], p[1], z), K.HOME) is not None for z in (Z_PRE, p[2] + Z_OFF))
            if not self.cache[key]:
                self.skip(d, "no IK solution"); continue
            out.append((d["confidence"], d["id"], p))
        return out

    # ---- task ------------------------------------------------------------------------------
    def recover(self):
        """Safe state from ANY point: reopen, lift straight up, forget the part."""
        self.state("RECOVER")
        self.grip(False)
        self.part(False)
        c = K.tcp(self.q)[0]
        try:
            self.move((c[0], c[1], max(c[2], Z_PRE)))
        except Fail:
            self.joint_move(K.HOME)

    def attempt(self, oid, p):
        x, y, zg = float(p[0]), float(p[1]), float(p[2]) + Z_OFF
        self.state("HOME"); self.joint_move(K.HOME); self.grip(False)
        self.state("PRE_GRASP"); self.move((x, y, Z_PRE))
        self.state("GRASP"); self.move((x, y, zg))
        self.close_n += 1
        self.part(self.close_n > INJECT_MISS)  # world: object is under the TCP unless a miss is injected
        self.state("CLOSE"); self.grip(True)
        self.state("VERIFY_GRIP")
        if not self.pin.get("PartGripped"):
            raise MissedGrasp(f"GripperClosed={self.pin.get('GripperClosed')} PartGripped=0")
        self.carry_n += 1
        self.steps = 0
        self.state("LIFT"); self.move((x, y, Z_PRE), self.carry_guard)
        self.state("PLACE"); self.move((PLACE[0], PLACE[1], Z_PRE), self.carry_guard)
        self.move((PLACE[0], PLACE[1], Z_PLACE), self.carry_guard)
        self.state("OPEN"); self.grip(False); self.part(False)
        self.state("RETREAT"); self.move((PLACE[0], PLACE[1], Z_PRE)); self.joint_move(K.HOME)

    def pick(self, oid, p):
        for n in range(1, MAX_RETRIES + 2):
            self.ctx = {"object": oid, "attempt": n}
            try:
                self.attempt(oid, p)
                self.picked.append(oid)
                self.picked_pub.publish(String(data=oid))
                self.log("info", f"{oid} placed (attempt {n})")
                return
            except Fail as e:
                self.misses += isinstance(e, MissedGrasp)
                self.log("warning", f"{type(e).__name__} on {oid} attempt {n}: {e} -> abort, reopen, retry")
                self.recover()
                self.retries += 1
        self.failed.add(oid)
        self.log("error", f"{oid} given up after {MAX_RETRIES + 1} attempts")

    def run(self):
        try:
            self.publish_js()
            self.state("WAITING_FOR_PERCEPTION")
            t0 = time.monotonic()
            while not (self.dets and self.pin):
                if time.monotonic() - t0 > 40:
                    raise RuntimeError("vision / gripper not available")
                self.sleep(0.2)
            idle = 0
            while idle < 6:
                c = self.candidates()
                if not c:
                    idle += 1; self.state("IDLE"); self.sleep(0.5); continue
                idle = 0
                _, oid, p = max(c, key=lambda t: t[0])
                self.pick(oid, p)
            self.ctx = {}
            self.state("DONE")
            self.log("info", f"DONE picked={self.picked} failed={sorted(self.failed)} misses={self.misses} retries={self.retries}")
        except Abort:
            pass
        except Exception as e:
            self.log("error", f"FAULT: {type(e).__name__}: {e}")
            self.state("FAULT")
        finally:
            self.done.set()


def main():
    rclpy.init()
    n = PickPlace()
    try:
        while rclpy.ok() and not n.done.is_set():
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.stop.set()
        try:
            pub(n.mq, "gripper/pdout/set", {"CmdClose": 0, "CmdOpen": 1})
        except Exception:
            pass
        time.sleep(0.2)
        n.mq.loop_stop(); n.mq.disconnect()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0)


if __name__ == "__main__":
    main()
