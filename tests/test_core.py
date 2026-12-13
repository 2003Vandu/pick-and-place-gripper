"""Broker-free unit tests: python3 -m unittest -v tests.test_core   (run from the repo root)"""
import os
import unittest

import numpy as np

from ur5e_pick_place import ur5e_kin as K
from ur5e_pick_place.gripper_model import MIN_FORCE, PART_POS, Gripper
from ur5e_pick_place.iodd import Iodd

XML = os.path.join(os.path.dirname(__file__), "..", "iodd", "TwoGrip-TG200-IODD1.1.xml")


def run(g, secs, dt=0.02):
    for _ in range(int(secs / dt)):
        g.step(dt)


class T(unittest.TestCase):
    def setUp(self):
        self.dev = Iodd(XML)
        self.g = Gripper(self.dev, travel=1.0)

    def test_iodd_mapping_is_parsed_not_hardcoded(self):
        self.assertEqual(self.dev.pd["in"]["items"], {"PartGripped": (0, 1, 1), "GripperOpen": (1, 1, 2), "GripperClosed": (2, 1, 3)})
        self.assertEqual(self.dev.pd["out"]["items"], {"CmdClose": (0, 1, 1), "CmdOpen": (1, 1, 2)})
        f, c = self.dev.params["GrippingForce"], self.dev.params["CycleCounter"]
        self.assertEqual((f.index, f.access, f.default, f.bits), (64, "rw", 50, 8))
        self.assertEqual((c.index, c.access, c.bits), (65, "ro", 32))
        self.assertEqual(self.dev.pack("out", {"CmdOpen": 1}), 0b10)
        self.assertEqual(self.dev.unpack("in", 0b100)["GripperClosed"], 1)

    def test_conflicting_commands_rejected(self):
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 0.3)
        self.assertFalse(self.g.set_pdo({"CmdClose": 1, "CmdOpen": 1}))
        pos = self.g.pos; run(self.g, 0.5)
        self.assertEqual(self.g.pos, pos)  # motion stopped
        self.assertEqual(self.g.events[-1]["type"], "conflict")

    def test_settling_delay(self):
        self.assertEqual(self.g.status(), {"PartGripped": 0, "GripperOpen": 1, "GripperClosed": 0})
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 0.5)
        self.assertEqual(self.g.status(), {"PartGripped": 0, "GripperOpen": 0, "GripperClosed": 0})  # travelling
        run(self.g, 0.6)
        self.assertEqual(self.g.status()["GripperClosed"], 1)

    def test_missed_grasp_closed_without_part(self):
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 1.2)
        s = self.g.status()
        self.assertEqual((s["GripperClosed"], s["PartGripped"]), (1, 0))

    def test_part_gripped_and_released(self):
        self.g.part = True
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 1.2)
        self.assertEqual(self.g.status(), {"PartGripped": 1, "GripperOpen": 0, "GripperClosed": 0})
        self.assertAlmostEqual(self.g.pos, PART_POS)
        self.g.part = False; run(self.g, 0.1)  # part lost while carrying -> detectable
        self.assertEqual(self.g.status()["PartGripped"], 0)
        self.g.set_pdo({"CmdOpen": 1}); run(self.g, 1.2)
        self.assertEqual(self.g.status()["GripperOpen"], 1)

    def test_access_rights_and_ranges(self):
        self.assertEqual(self.g.write("CycleCounter", 5), (False, "read-only parameter"))
        self.assertFalse(self.g.write(65, 5)[0])  # by index too
        self.assertFalse(self.g.write("GrippingForce", 300)[0])
        self.assertEqual(self.g.write(64, 80), (True, 80))
        self.assertEqual(self.g.read("GrippingForce"), (True, 80))
        self.assertTrue(self.g.write("SystemCommand", 130)[0])  # restore factory
        self.assertEqual(self.g.read("GrippingForce"), (True, 50))
        self.assertFalse(self.g.write("SystemCommand", 7)[0])

    def test_cycle_counter_and_weak_force(self):
        self.g.part = True
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 1.2)
        self.assertEqual(self.g.read("CycleCounter"), (True, 1))
        self.g.set_pdo({"CmdOpen": 1}); run(self.g, 1.2)
        self.g.write("GrippingForce", MIN_FORCE - 1)
        self.g.set_pdo({"CmdClose": 1}); run(self.g, 1.5)
        self.assertEqual(self.g.status()["PartGripped"], 0)  # too weak: part slips

    def test_kinematics_reach(self):
        for xyz in [(0.45, 0.10, 0.05), (0.35, -0.15, 0.05), (0.55, 0.20, 0.05), (0.0, -0.45, 0.12)]:
            q = K.ik(xyz, K.HOME)
            self.assertIsNotNone(q)
            self.assertLess(np.linalg.norm(K.tcp(q)[0] - xyz), 1e-3)
        self.assertIsNone(K.ik((1.2, 0, 0.05), K.HOME))


if __name__ == "__main__":
    unittest.main()
