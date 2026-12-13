"""Minimal IODD 1.1 parser: process-data bit layout + acyclic parameters, read from the XML."""
import xml.etree.ElementTree as ET

XSI = "{http://www.w3.org/2001/XMLSchema-instance}type"
# IO-Link *standard* variables have spec-fixed indexes that the IODD only references by id.
STD = {"V_SystemCommand": (2, "wo"), "V_VendorName": (16, "ro"), "V_ProductName": (18, "ro"),
       "V_SerialNumber": (21, "ro"), "V_ApplicationSpecificTag": (24, "rw"), "V_DeviceStatus": (36, "ro")}


def _t(e):
    return e.tag.split("}")[-1]


class Param:
    def __init__(self, name, index, access, default, bits):
        self.name, self.index, self.access, self.bits = name, index, access, bits  # bits None => string
        self.default = default
        self.commands = []  # allowed values for SystemCommand

    def info(self):
        return {"index": self.index, "access": self.access, "bits": self.bits, "default": self.default}


class Iodd:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.text = {e.get("id"): e.get("value") for e in root.iter() if _t(e) == "Text"}
        self.params, self.pd = {}, {}
        for e in root.iter():
            t = _t(e)
            if t == "Variable":  # custom variable
                dt = next(c for c in e if _t(c) == "Datatype")
                bits = int(dt.get("bitLength")) if dt.get(XSI) == "UIntegerT" else None
                d = e.get("defaultValue")
                p = Param(e.get("id")[2:], int(e.get("index")), e.get("accessRights"),
                          int(d) if (d is not None and bits) else d, bits)
                self.params[p.name] = p
            elif t == "StdVariableRef" and e.get("id") in STD:
                idx, acc = STD[e.get("id")]
                name = e.get("id")[2:]
                cmds = [int(v.get("value")) for v in e.iter() if _t(v) == "StdSingleValueRef"]
                p = Param(name, idx, acc, e.get("defaultValue"), 8 if cmds else None)
                p.commands = cmds
                self.params[name] = p
            elif t in ("ProcessDataIn", "ProcessDataOut"):
                items = {}
                for r in e.iter():
                    if _t(r) == "RecordItem":
                        nm = next(c for c in r if _t(c) == "Name").get("textId").split("_", 1)[1]
                        sd = next(c for c in r if _t(c) == "SimpleDatatype")
                        items[nm] = (int(r.get("bitOffset")), int(sd.get("bitLength", 1)), int(r.get("subindex")))
                self.pd["in" if t == "ProcessDataIn" else "out"] = {"bits": int(e.get("bitLength")), "items": items}
        for p in self.params.values():  # counters etc. start at 0
            if p.bits and p.default is None:
                p.default = 0

    def find(self, key):
        key = str(key)
        for p in self.params.values():
            if p.name == key or str(p.index) == key:
                return p

    def unpack(self, d, raw):
        return {n: (raw >> o) & ((1 << l) - 1) for n, (o, l, _) in self.pd[d]["items"].items()}

    def pack(self, d, vals):
        raw = 0
        for n, (o, l, _) in self.pd[d]["items"].items():
            raw |= (int(vals.get(n, 0)) & ((1 << l) - 1)) << o
        return raw

    def describe(self):
        return {"pd": self.pd, "params": {n: p.info() for n, p in self.params.items()}}
