"""Physics-free model of the TG-200: travel delay, part contact, conflict handling, access rights."""
PART_POS = 0.6   # finger position (0 open .. 1 closed) where a part stops the fingers
MIN_FORCE = 10   # below this GrippingForce (%) the part slips out (simulated)


class Gripper:
    def __init__(self, dev, travel=1.0):
        self.dev, self.travel = dev, travel          # travel = seconds for full stroke
        self.pos, self.cmd, self.part = 0.0, None, False  # part = simulated object between fingers
        self.vals = {n: p.default for n, p in dev.params.items()}
        self.pdout = {n: 0 for n in dev.pd["out"]["items"]}
        self.events, self._pending = [], False

    # ---- cyclic process data -------------------------------------------------------------
    def set_pdo(self, bits):
        self.pdout = {n: int(bits.get(n, 0)) & 1 for n in self.dev.pd["out"]["items"]}
        close, op = self.pdout["CmdClose"], self.pdout["CmdOpen"]
        if close and op:  # conflicting commands: reject, stop motion, keep last status
            self.cmd = None
            self.events.append({"type": "conflict", "msg": "CmdClose and CmdOpen both set - rejected, motion stopped"})
            return False
        new = "close" if close else "open" if op else None
        if new == "close" and self.cmd != "close":
            self._pending = True
        self.cmd = new
        return True

    def step(self, dt):
        f = self.vals["GrippingForce"]
        holds = self.part and f >= MIN_FORCE
        if self.cmd == "close":
            lim = PART_POS if holds else 1.0
            self.pos = min(lim, self.pos + dt / self.travel) if self.pos < lim else self.pos
            if self._pending and self.pos >= lim:   # one cycle = one completed close stroke
                self.vals["CycleCounter"] += 1
                self._pending = False
        elif self.cmd == "open":
            self.pos = max(0.0, self.pos - dt / self.travel)

    def status(self):
        holds = self.part and self.vals["GrippingForce"] >= MIN_FORCE
        gripped = holds and self.cmd != "open" and abs(self.pos - PART_POS) < 1e-6
        return {"PartGripped": int(gripped), "GripperOpen": int(self.pos <= 1e-6), "GripperClosed": int(self.pos >= 1 - 1e-6)}

    # ---- acyclic parameters ----------------------------------------------------------------
    def read(self, key):
        p = self.dev.find(key)
        if not p:
            return False, "unknown parameter"
        if p.access == "wo":
            return False, "write-only"
        return True, self.vals[p.name]

    def write(self, key, raw):
        p = self.dev.find(key)
        if not p:
            return False, "unknown parameter"
        if p.access == "ro":
            return False, "read-only parameter"
        try:
            v = int(raw) if p.bits else str(raw)
        except (TypeError, ValueError):
            return False, "bad value"
        if p.bits and not 0 <= v < (1 << p.bits):
            return False, f"out of range 0..{(1 << p.bits) - 1}"
        if p.commands:  # SystemCommand
            if v not in p.commands:
                return False, "unsupported system command"
            for q in self.dev.params.values():  # 130 = restore factory defaults of rw params
                if q.access == "rw" and q.default is not None:
                    self.vals[q.name] = q.default
            return True, v
        self.vals[p.name] = v
        return True, v
