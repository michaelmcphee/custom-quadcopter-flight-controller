"""The circuit of our flight controller board: every part, its JLCPCB number and its connections.

Run from the repo root, with any Python. It needs KiCad 10 for the checks:  python hardware/board/circuit.py
Writes drone.kicad_sch and drone.kicad_sym, then lets KiCad check the circuit, print schematic.pdf and read the
connections back. PARTS below and the drawn wires are two separate descriptions, and they must agree.

Reasons for the circuit are in docs/DESIGN.md, Circuit. It follows github.com/AmeyaUpalanchi/xiao-s3-drone.
Pin numbers come from the datasheets named next to each part, not from a library.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import uuid
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).parent
KICAD = Path(os.environ.get("KICAD", Path(os.environ.get("LOCALAPPDATA", "")) / "Programs/KiCad/10.0"))
CLI = KICAD / "bin" / "kicad-cli.exe"
SYMBOLS = KICAD / "share/kicad/symbols"
OUT = HERE.parents[1] / "out" / "board"  # reports and pictures, not in git


@dataclass(frozen=True)
class Part:
    value: str
    symbol: str
    footprint: str
    jlc: str  # JLCPCB number. Empty for bare copper, such as the holes for wires
    nets: dict = field(default_factory=dict)  # pin: net. Pins left out stay unconnected on purpose


def r(value, jlc, a, b):
    return Part(value, "Device:R", "Resistor_SMD:R_0805_2012Metric", jlc, {"1": a, "2": b})


def c(value, jlc, a, b, size="0805_2012"):
    return Part(value, "Device:C", f"Capacitor_SMD:C_{size}Metric", jlc, {"1": a, "2": b})


def diode(cathode, anode):
    return Part("SS34", "Device:D_Schottky", "Diode_SMD:D_SMA", "C8678", {"1": cathode, "2": anode})


def socket(symbol, *nets):
    return Part("Socket 1x7, 8.5 mm", symbol, "Connector_PinSocket_2.54mm:PinSocket_1x07_P2.54mm_Vertical", "C2897370",
                {str(i): n for i, n in enumerate(nets, 1) if n})


def pad(net):
    return Part(net.strip("+"), "Connector:TestPoint", "TestPoint:TestPoint_Pad_D1.5mm", "", {"1": net})


GND, VBAT, V5, V3 = "GND", "VBAT", "+5V", "+3V3"
MOTORS = {1: "front right", 2: "back right", 3: "back left", 4: "front left"}

PARTS = {
    # Battery. AON7423 datasheet: 1 to 3 source, 4 gate, 5 to 8 and the pad drain (all called 5 here)
    "J1": Part("Battery, + and -", "Connector_Generic:Conn_01x02", "Connector_Wire:SolderWire-1sqmm_1x02_P5.4mm_D1.4mm_OD2.7mm", "",
               {"1": "BAT_IN", "2": GND}),
    "Q5": Part("AON7423", "drone:AON7423", "drone:AON7423", "C99711",
               {"1": VBAT, "2": VBAT, "3": VBAT, "4": "PGATE", "5": "BAT_IN"}),
    "R1": r("4.7k", "C17673", "PGATE", GND),
    **{f"C{i}": c("47u 10V", "C96123", VBAT, GND, "1206_3216") for i in (1, 2, 3)},
    "C4": c("100n", "C49678", VBAT, GND),
    # 5 V supply. TPS61023 datasheet, section 5: 1 FB, 2 EN, 3 VIN, 4 GND, 5 SW, 6 VOUT
    "U2": Part("TPS61023", "drone:TPS61023", "Package_TO_SOT_SMD:SOT-563", "C919459",
               {"1": "FB", "2": VBAT, "3": VBAT, "4": GND, "5": "SW", "6": "5V_RAW"}),
    "L1": Part("1u 5.7A", "Device:L", "Inductor_SMD:L_Sunlord_SWPA4030S", "C42193", {"1": VBAT, "2": "SW"}),
    "C21": c("10u 25V", "C15850", VBAT, GND),
    "C22": c("22u 25V", "C45783", "5V_RAW", GND),
    "C23": c("22u 25V", "C45783", "5V_RAW", GND),
    "R21": r("100k", "C149504", "5V_RAW", "FB"),
    "R22": r("13k", "C17455", "FB", GND),
    "D5": diode(V5, "5V_RAW"),
    # Seeed XIAO ESP32-S3 on two sockets, seen from above with USB at the front
    "J2": socket("drone:XIAO_left", "MOTOR4", "VBAT_SENSE", "MOTOR3", "MOTOR1", "SDA", "SCL", None),
    "J3": socket("drone:XIAO_right", V5, GND, V3, "FLOW_RX", "FLOW_TX", "IMU_INT", "MOTOR2"),
    # IMU. MPU-6000 datasheet, sections 7.1 and 7.2. An MPU-6050 (C24112) fits too: there pin 8 is its logic supply
    "U1": Part("MPU-6000", "drone:MPU-6000", "Sensor_Motion:InvenSense_QFN-24_4x4mm_P0.5mm", "C92401",
               {"1": GND, "8": V3, "9": GND, "10": "REGOUT", "11": GND, "12": "IMU_INT", "13": V3, "18": GND,
                "20": "CPOUT", "23": "SCL", "24": "SDA"}),
    "C31": c("100n", "C49678", V3, GND),
    "C32": c("10n", "C1710", V3, GND),
    "C33": c("100n", "C49678", "REGOUT", GND),
    "C34": c("2.2n", "C28260", "CPOUT", GND),
    "R31": r("4.7k", "C17673", V3, "SDA"),
    "R32": r("4.7k", "C17673", V3, "SCL"),
    # Flow sensor MTF-02P: its own pins are Tx, Rx, 5 V, ground. Measure the real cable before ordering boards
    "J4": Part("Flow sensor", "Connector_Generic_MountingPin:Conn_01x04_MountingPin",
               "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal", "C160404",
               {"1": "FLOW_RX", "2": "FLOW_TX", "3": V5, "4": GND, "MP": GND}),
    # Battery voltage, halved for the ESP32
    "R41": r("100k", "C149504", VBAT, "VBAT_SENSE"),
    "R42": r("100k", "C149504", "VBAT_SENSE", GND),
    "C41": c("100n", "C49678", "VBAT_SENSE", GND),
    # Bare pads to measure at the first power-up
    **{f"TP{i}": pad(net) for i, net in enumerate((VBAT, V5, V3, GND, "SDA", "SCL"), 1)},
    **{f"H{i}": Part("Hole 4.0", "Mechanical:MountingHole", "MountingHole:MountingHole_4mm", "") for i in range(1, 5)},
}
# Four motor switches. IRLML6244 datasheet: 1 gate, 2 source, 3 drain
for n, place in MOTORS.items():
    PARTS |= {
        f"J1{n}": Part(f"M{n} {place}", "Connector_Generic:Conn_01x02", "Connector_Wire:SolderWire-0.25sqmm_1x02_P4.2mm_D0.65mm_OD1.7mm", "",
                       {"1": VBAT, "2": f"DRAIN{n}"}),
        f"Q{n}": Part("IRLML6244", "drone:IRLML6244", "Package_TO_SOT_SMD:SOT-23", "C143946",
                      {"1": f"GATE{n}", "2": GND, "3": f"DRAIN{n}"}),
        f"D{n}": diode(VBAT, f"DRAIN{n}"),
        f"R1{n}": r("100", "C17408", f"MOTOR{n}", f"GATE{n}"),
        f"R5{n}": r("4.7k", "C17673", f"GATE{n}", GND),
        f"C1{n}": c("100n", "C49678", VBAT, f"DRAIN{n}"),
    }
POWER = {GND: "power:GND", VBAT: "power:+BATT", V5: "power:+5V", V3: "power:+3V3"}


# KiCad files are nested lists in brackets. Quoted words keep their quotes.
def parse(text):
    stack = [[]]
    for token in re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', text):
        if token == "(":
            stack.append([])
        elif token == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(token)
    return stack[0][0]


def dump(node, depth=0):
    if isinstance(node, str):
        return node
    flat = "(" + " ".join(dump(n) for n in node) + ")"
    if len(flat) < 110:
        return flat
    pad = "\n" + "  " * (depth + 1)
    return "(" + dump(node[0]) + "".join(pad + dump(n, depth + 1) if isinstance(n, list) else " " + n for n in node[1:]) + ")"


def find(node, name):
    return [n for n in node if isinstance(n, list) and n and n[0] == name]


def q(text):
    return '"' + str(text).replace('"', '\\"').replace("\n", "\\n") + '"'


def uid(*key):
    """The same id on every run, so that a rebuild changes nothing that did not change."""
    return q(uuid.uuid5(uuid.NAMESPACE_URL, "drone/" + "/".join(map(str, key))))


def effects(size=1.27, justify=None, hide=False):
    return ["effects", ["font", ["size", str(size), str(size)]]] + ([["justify", *justify.split()]] if justify else []) + ([["hide", "yes"]] if hide else [])


def box_symbol(name, half_width, half_height, pins, edges="lrtb"):
    """A box with pins: (number, name, type, x, y, direction in degrees), in steps of 1.27 mm, y up."""
    def mm(v):
        return f"{1.27 * v:.2f}"
    x, y = mm(half_width), mm(half_height)
    sides = {"l": (f"-{x}", f"-{y}", f"-{x}", y), "r": (x, f"-{y}", x, y), "t": (f"-{x}", y, x, y), "b": (f"-{x}", f"-{y}", x, f"-{y}")}
    lines = [["polyline", ["pts", ["xy", a, b], ["xy", c_, d]], ["stroke", ["width", "0.254"], ["type", "default"]], ["fill", ["type", "none"]]]
             for a, b, c_, d in (sides[e] for e in edges)]
    return ["symbol", q(name), ["pin_names", ["offset", "1.016"]], ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"],
            ["property", q("Reference"), q("U"), ["at", "0", "0", "0"], effects()],
            ["property", q("Value"), q(name), ["at", "0", "0", "0"], effects()],
            ["symbol", q(f"{name}_0_1"), *lines],
            ["symbol", q(f"{name}_1_1"), *[["pin", kind, "line", ["at", mm(px), mm(py), str(a)], ["length", "5.08"],
                                           ["name", q(pname), effects()], ["number", q(num), effects()]]
                                          for num, pname, kind, px, py, a in pins]]]


# KiCad's own symbols that we change a little, see library()
CHANGED = {"AON7423": "Device:Q_PMOS", "IRLML6244": "Transistor_FET:IRLML6244", "MPU-6000": "Sensor_Motion:MPU-6000"}


def own_symbols():
    left = ("D0/GPIO1", "D1/GPIO2", "D2/GPIO3", "D3/GPIO4", "D4/GPIO5", "D5/GPIO6", "D6/GPIO43")
    right = (("5V", "power_in"), ("GND", "power_in"), ("3V3", "power_out"), ("D10/GPIO9", "bidirectional"),
             ("D9/GPIO8", "bidirectional"), ("D8/GPIO7", "bidirectional"), ("D7/GPIO44", "bidirectional"))
    return {
        "XIAO_left": box_symbol("XIAO_left", 13, 16, [(i + 1, n, "bidirectional", -17, 12 - 4 * i, 0) for i, n in enumerate(left)], "ltb"),
        "XIAO_right": box_symbol("XIAO_right", 13, 16, [(i + 1, n, kind, 17, 12 - 4 * i, 180) for i, (n, kind) in enumerate(right)], "rtb"),
        "TPS61023": box_symbol("TPS61023", 8, 8, [(3, "VIN", "power_in", -12, 4, 0), (2, "EN", "input", -12, 0, 0), (4, "GND", "power_in", -12, -4, 0),
                                                  (5, "SW", "passive", 12, 4, 180), (6, "VOUT", "power_out", 12, 0, 180), (1, "FB", "input", 12, -4, 180)]),
        **dict.fromkeys(CHANGED),
    }


def library(name):
    """One symbol as KiCad stores it in a schematic. Symbols that extend another one are merged with it."""
    lib, symbol = name.split(":")
    if lib == "drone" and symbol not in CHANGED:
        found = own_symbols()[symbol]
    else:
        source = CHANGED[symbol].split(":") if lib == "drone" else (lib, symbol)
        everything = {s[1].strip('"'): s for s in find(parse((SYMBOLS / f"{source[0]}.kicad_sym").read_text("utf-8")), "symbol")}
        found = everything[source[1]]
        for base in find(found, "extends"):
            parent = everything[base[1].strip('"')]
            mine = {p[1]: p for p in find(found, "property")}
            found = [mine.get(n[1], n) if isinstance(n, list) and n[0] == "property" else n for n in parent]
        old = found[1].strip('"')
        found = ["symbol", q(symbol)] + [["symbol", q(symbol + n[1].strip('"')[len(old):]), *n[2:]] if isinstance(n, list) and n[0] == "symbol" else n
                                         for n in found[2:]]
        if symbol == "AON7423":  # source on 1, 2 and 3, one above the other. Gate 4, drain 5
            unit = find(found, "symbol")[-1]
            pins = {find(p, "number")[0][1].strip('"'): p for p in find(unit, "pin")}
            unit[:] = [n for n in unit if not (isinstance(n, list) and n[0] == "pin")]
            for number, old_pin in (("1", "S"), ("2", "S"), ("3", "S"), ("4", "G"), ("5", "D")):
                pin = parse(dump(pins[old_pin]))
                find(pin, "number")[0][1] = q(number)
                if number in "23":
                    pin.insert(3, ["hide", "yes"])
                unit.append(pin)
        if symbol == "MPU-6000":  # over I2C, pin 9 is only an input: the address. KiCad's symbol also covers SPI, where it talks back
            for unit in find(found, "symbol"):
                for pin in find(unit, "pin"):
                    if find(pin, "number")[0][1] == q("9"):
                        pin[1] = "input"
    return [found[0], q(name), *found[2:]]


def pins_of(symbol):
    """Pin number to (x, y) in steps of 1.27 mm, y up."""
    return {find(p, "number")[0][1].strip('"'): tuple(round(float(v) / 1.27) for v in find(p, "at")[0][1:3])
            for unit in find(symbol, "symbol") for p in find(unit, "pin")}


class Sheet:
    """Draws in steps of 1.27 mm, x right and y down."""

    def __init__(self):
        self.libs, self.items, self.wires, self.pins, self.ends, self.count = {}, [], [], {}, [], 0
        self.root = uid("sheet")

    def at(self, x, y, angle=0):
        return ["at", f"{1.27 * x:.2f}", f"{1.27 * y:.2f}", str(angle)]

    def symbol(self, lib, ref, value, x, y, angle=0, mirror=False, footprint="", jlc="", ref_at=(0, 0), value_at=(0, 0), just=None,
               hide_ref=False, hide_value=False):
        if lib not in self.libs:
            self.libs[lib] = library(lib)
        turn = {0: lambda a, b: (a, b), 90: lambda a, b: (-b, a), 180: lambda a, b: (-a, -b), 270: lambda a, b: (b, -a)}[angle]
        for number, (px, py) in pins_of(self.libs[lib]).items():
            a, b = turn(px, py)
            a = -a if mirror else a
            self.pins[ref, number] = (x + a, y - b)
            self.ends.append((x + a, y - b))
        text_angle = 90 if angle in (90, 270) else 0  # KiCad turns the text with the symbol, this turns it back
        self.items.append([
            "symbol", ["lib_id", q(lib)], self.at(x, y, angle), *([["mirror", "y"]] if mirror else []), ["unit", "1"], ["exclude_from_sim", "no"],
            ["in_bom", "yes" if jlc else "no"], ["on_board", "no" if ref.startswith("#") else "yes"], ["dnp", "no"], ["uuid", uid(ref)],
            ["property", q("Reference"), q(ref), self.at(x + ref_at[0], y + ref_at[1], text_angle), effects(justify=just, hide=hide_ref)],
            ["property", q("Value"), q(value), self.at(x + value_at[0], y + value_at[1], text_angle), effects(justify=just, hide=hide_value)],
            ["property", q("Footprint"), q(footprint), self.at(x, y), effects(hide=True)],
            *([["property", q("LCSC"), q(jlc), self.at(x, y), effects(hide=True)]] if jlc else []),
            ["instances", ["project", q("drone"), ["path", '"/' + self.root.strip('"') + '"', ["reference", q(ref)], ["unit", "1"]]]]])

    def part(self, ref, x, y, angle=0, mirror=False, ref_at=None, value_at=None, just=None):
        """Without a place for its name and value, they go right of an upright part and above a lying one."""
        p = PARTS[ref]
        upright = (angle in (90, 270)) == (p.symbol == "Device:D_Schottky")
        if ref_at is None:
            ref_at, value_at, just = ((2, -1), (2, 1), "left") if upright else ((0, -4), (0, -2.4), None)
        self.symbol(p.symbol, ref, p.value, x, y, angle, mirror, p.footprint, p.jlc, ref_at, value_at, just)

    def power(self, net, x, y, angle=0):
        """Supply symbols point up and ground points down. The angle turns them, and their name follows."""
        self.count += 1
        reach = -3.2 if net == GND else 3
        value_at = {0: (0, -reach), 90: (-reach - 0.6 * (reach > 0), 0), 180: (0, reach), 270: (reach + 0.6 * (reach > 0), 0)}[angle]
        self.symbol(POWER[net], f"#PWR{self.count:02d}", net, x, y, angle, value_at=value_at, hide_ref=True)

    def flag(self, x, y):
        """Tells KiCad's check that this net gets its power from outside."""
        self.count += 1
        self.symbol("power:PWR_FLAG", f"#FLG{self.count:02d}", "PWR_FLAG", x, y, hide_ref=True, hide_value=True)

    def pin(self, ref, number):
        return self.pins[ref, str(number)]

    def wire(self, *points):
        for a, b in zip(points, points[1:]):
            assert a[0] == b[0] or a[1] == b[1], (a, b)
            if a != b:
                self.wires.append((a, b))
                self.ends += [a, b]

    def label(self, net, x, y, angle=0):
        self.items.append(["label", q(net), self.at(x, y, angle), effects(justify="right bottom" if angle == 180 else "left bottom"), ["uuid", uid("label", net, x, y)]])

    def unused(self, ref, number):
        x, y = self.pin(ref, number)
        self.items.append(["no_connect", self.at(x, y)[:3], ["uuid", uid("nc", ref, number)]])

    def text(self, text, x, y, size=1.5, bold=False):
        e = effects(size, "left top")
        if bold:
            e[1].append(["bold", "yes"])
        self.items.append(["text", q(text), ["exclude_from_sim", "no"], self.at(x, y), e, ["uuid", uid("text", x, y)]])

    def frame(self, title, note, x, y, w, h):
        self.items.append(["rectangle", ["start", *self.at(x, y)[1:3]], ["end", *self.at(x + w, y + h)[1:3]],
                           ["stroke", ["width", "0.15"], ["type", "dash"], ["color", "130", "130", "130", "1"]], ["fill", ["type", "none"]], ["uuid", uid("frame", x, y)]])
        self.text(title, x + 2, y + 2, 2.2, True)
        self.text(note, x + 2, y + 6, 1.4)

    def junctions(self):
        def inside(p, w):
            (x1, y1), (x2, y2) = w
            return min(x1, x2) <= p[0] <= max(x1, x2) and min(y1, y2) <= p[1] <= max(y1, y2) and p not in w
        for p in sorted(set(self.ends)):
            if self.ends.count(p) + 2 * sum(inside(p, w) for w in self.wires) >= 3:
                yield ["junction", self.at(*p)[:3], ["diameter", "0"], ["color", "0", "0", "0", "0"], ["uuid", uid("dot", *p)]]

    def write(self, path):
        wires = [["wire", ["pts", ["xy", *self.at(*a)[1:3]], ["xy", *self.at(*b)[1:3]]], ["stroke", ["width", "0"], ["type", "default"]], ["uuid", uid("wire", *a, *b)]]
                 for a, b in dict.fromkeys(self.wires)]
        sheet = ["kicad_sch", ["version", "20250114"], ["generator", q("circuit.py")], ["generator_version", q("9.0")], ["uuid", self.root], ["paper", q("A3")],
                 ["title_block", ["title", q("Drone flight controller")], ["date", q("2027-01-01")], ["rev", q("1")], ["company", q("Michael McPhee")],
                  ["comment", "1", q("Drawn by hardware/board/circuit.py. Change that file, not this one")],
                  ["comment", "2", q("License CERN-OHL-S-2.0. Circuit follows AmeyaUpalanchi/xiao-s3-drone")]],
                 ["lib_symbols", *self.libs.values()], *self.junctions(), *wires, *self.items,
                 ["sheet_instances", ["path", q("/"), ["page", q("1")]]]]
        path.write_text(dump(sheet) + "\n", encoding="utf-8", newline="\n")


def battery(s, x, y):
    s.frame("Battery input", "If the plug is soldered backwards, Q5 stays off and nothing burns.", x, y, 104, 46)
    s.part("J1", x + 12, y + 18, mirror=True, ref_at=(0, -4), value_at=(0, -2.4))
    s.part("Q5", x + 34, y + 16, 90, ref_at=(0, -7), value_at=(0, -5.4))
    d, source, gate = s.pin("Q5", 5), s.pin("Q5", 1), s.pin("Q5", 4)
    s.wire(s.pin("J1", 1), (d[0], s.pin("J1", 1)[1]), d)
    s.label("BAT_IN", s.pin("J1", 1)[0] + 1, s.pin("J1", 1)[1])
    s.part("R1", gate[0], gate[1] + 7)
    s.wire(gate, s.pin("R1", 1))
    s.label("PGATE", gate[0], gate[1] + 2)
    s.power(GND, *s.pin("R1", 2))
    gx, gy = s.pin("J1", 2)
    s.wire((gx, gy), (gx + 2, gy), (gx + 2, gy + 10))
    s.power(GND, gx + 2, gy + 10)
    s.wire((gx + 2, gy + 8), (gx + 7, gy + 8))
    s.flag(gx + 7, gy + 8)
    rail = source[1]
    xs = [x + 54, x + 65, x + 76, x + 87]
    s.wire(source, (xs[-1], rail))
    s.power(VBAT, x + 47, rail)
    s.flag(x + 51, rail)
    for cap, cx in zip(("C1", "C2", "C3", "C4"), xs):
        s.part(cap, cx, rail + 7)
        s.wire((cx, rail), s.pin(cap, 1))
        s.power(GND, *s.pin(cap, 2))


def supply(s, x, y):
    s.frame("5 V supply", "Keeps the ESP32 alive when the motors pull the battery down. 0.595 V x (1 + 100k / 13k) = 5.17 V.\nD5 stops USB power from running back.", x, y, 114, 76)
    u = (x + 36, y + 42)
    s.part("U2", *u, ref_at=(0, 10), value_at=(0, 11.8))
    vin, en, gnd, sw, out, fb = (s.pin("U2", n) for n in (3, 2, 4, 5, 6, 1))
    top = u[1] - 13
    s.part("L1", u[0], top, 90)
    left, right = s.pin("L1", 1), s.pin("L1", 2)
    left, right = sorted((left, right))
    feed = vin[0] - 6
    s.wire(vin, (feed, vin[1]), (feed, top), left)
    s.wire(en, (feed, en[1]), (feed, vin[1]))
    s.wire(right, (sw[0] + 3, top), (sw[0] + 3, sw[1]), sw)
    s.label("SW", right[0] + 2, top)
    s.power(VBAT, feed, top)
    s.power(GND, gnd[0], gnd[1] + 4)
    s.wire(gnd, (gnd[0], gnd[1] + 4))
    s.part("C21", feed - 12, vin[1] + 5)
    s.wire((feed, vin[1]), (feed - 12, vin[1]), s.pin("C21", 1))
    s.power(GND, *s.pin("C21", 2))
    rail, fx = out[1], out[0] + 10
    s.part("R21", fx, rail + 3)
    s.part("R22", fx, rail + 12)
    s.wire(out, (fx + 32, rail))
    s.label("5V_RAW", out[0] + 2, rail)
    s.wire(s.pin("R21", 2), s.pin("R22", 1))
    s.wire(fb, (fb[0] + 4, fb[1]), (fb[0] + 4, rail + 7), (fx, rail + 7))
    s.label("FB", fb[0] + 5, rail + 7)
    s.power(GND, *s.pin("R22", 2))
    for cap, cx in (("C22", fx + 14), ("C23", fx + 25)):
        s.part(cap, cx, rail + 7)
        s.wire((cx, rail), s.pin(cap, 1))
        s.power(GND, *s.pin(cap, 2))
    s.part("D5", fx + 35, rail, 180)
    end = s.pin("D5", 1)
    s.wire(end, (end[0] + 8, rail))
    s.power(V5, end[0] + 3, rail)
    s.flag(end[0] + 8, rail)


def processor(s, x, y):
    s.frame("Processor: Seeed XIAO ESP32-S3 on two sockets", "Seen from above, USB at the top, which is the front of the drone.\nD6 sends text at startup, so nothing hangs on it.", x, y, 86, 76)
    u = (x + 43, y + 42)
    s.part("J2", *u, ref_at=(-12, -17.5), value_at=(-12, 17.5), just="left")
    s.part("J3", *u, ref_at=(12, -17.5), value_at=(12, 19.5), just="right")
    for number in range(1, 8):
        for ref, side in (("J2", -1), ("J3", 1)):
            px, py = s.pin(ref, number)
            net = PARTS[ref].nets.get(str(number))
            if net is None:
                s.unused(ref, number)
            elif net in POWER:
                s.wire((px, py), (px + 5 * side + (5 if net == V3 else 0), py))
                s.power(net, px + 5 * side + (5 if net == V3 else 0), py, 90 if net == GND else 270)
            else:
                s.wire((px, py), (px + 14 * side, py))
                s.label(net, px + 14 * side, py, 180 if side > 0 else 0)


def imu(s, x, y):
    s.frame("IMU", "Middle of the board, X forward and Y left. An MPU-6050 fits the same pads.\nNothing may be soldered or routed under it (datasheet 11.4).", x, y, 105, 76)
    u = (x + 54, y + 46)
    s.part("U1", *u, ref_at=(6, -13), value_at=(6, -11), just="left")
    pin = {n: s.pin("U1", n) for n in PARTS["U1"].nets}
    rail = pin["13"][1] - 6
    s.wire(pin["13"], (u[0], rail), (u[0] + 31, rail))
    s.power(V3, u[0], rail)
    for cap, cx in (("C31", u[0] + 20), ("C32", u[0] + 31)):
        s.part(cap, cx, rail + 5)
        s.wire((cx, rail), s.pin(cap, 1))
        s.power(GND, *s.pin(cap, 2))
    s.power(GND, *pin["18"])
    # Data and clock with their pull-ups, both drawn above the lines
    for net, number, res, rx in (("SDA", "24", "R31", -36), ("SCL", "23", "R32", -25)):
        px, py = pin[number]
        s.part(res, u[0] + rx, u[1] - 15)
        s.wire((px, py), (u[0] - 44, py))
        s.wire((u[0] + rx, py), s.pin(res, 2))
        s.power(V3, *s.pin(res, 1))
        s.label(net, u[0] - 44, py)
    px, py = pin["8"]
    s.wire((px, py), (px - 8, py))
    s.power(V3, px - 8, py, 90)
    bus = px - 3
    s.power(GND, *pin["9"], 270)
    s.wire(pin["11"], (bus, pin["11"][1]), (bus, pin["1"][1] + 4))
    s.wire(pin["1"], (bus, pin["1"][1]))
    s.power(GND, bus, pin["1"][1] + 4)
    px, py = pin["12"]
    s.wire((px, py), (px + 14, py))
    s.label("IMU_INT", px + 14, py, 180)
    s.unused("U1", 6)
    s.unused("U1", 7)
    for cap, number, cx, net in (("C34", "20", 14, "CPOUT"), ("C33", "10", 4, "REGOUT")):
        px, py = pin[number]
        s.part(cap, px + cx, pin["10"][1] + 6)
        s.wire((px, py), (px + cx, py), s.pin(cap, 1))
        s.label(net, px + (6 if cap == "C34" else 0), py)
        s.power(GND, *s.pin(cap, 2))


def flow(s, x, y):
    s.frame("Flow and range sensor", "MicoAir MTF-02P, 115200 baud. Its pins are Tx, Rx, 5 V, ground.\nMeasure the real cable before ordering: it may swap the order.", x, y, 67, 46)
    s.part("J4", x + 42, y + 24, ref_at=(4, -2), value_at=(4, 0), just="left")
    for number, net in PARTS["J4"].nets.items():
        px, py = s.pin("J4", number)
        if number == "MP":
            s.power(GND, px, py)
        elif net in POWER:
            bx = px - (4 if net == GND else 12)
            s.wire((px, py), (bx, py))
            s.power(net, bx, py, 0 if net == GND else 90)
        else:
            s.wire((px, py), (px - 16, py))
            s.label(net, px - 16, py)


def sense(s, x, y):
    s.frame("Battery voltage", "Half of it, because the ESP32 measures up to 3.1 V.", x, y, 66, 46)
    cx, top = x + 14, y + 16
    s.part("R41", cx, top + 3)
    s.part("R42", cx, top + 15)
    s.power(VBAT, *s.pin("R41", 1))
    s.wire(s.pin("R41", 2), s.pin("R42", 1))
    s.power(GND, *s.pin("R42", 2))
    mid = top + 9
    s.part("C41", cx + 16, mid + 6)
    s.wire((cx, mid), (cx + 34, mid))
    s.wire((cx + 16, mid), s.pin("C41", 1))
    s.power(GND, *s.pin("C41", 2))
    s.label("VBAT_SENSE", cx + 34, mid, 180)


def motor(s, n, x, y):
    s.frame(f"Motor {n}, {MOTORS[n]}", "D: carries the motor current when Q turns off.\n4.7k: keeps it off while the ESP32 starts.", x, y, 75, 50)
    qx, rail = x + 36, y + 18
    low = rail + 10
    s.part(f"Q{n}", qx, low + 4, ref_at=(4.5, -1), value_at=(4.5, 1), just="left")
    s.part(f"D{n}", qx + 2, rail + 5, 270)
    s.part(f"C1{n}", qx + 15, rail + 5)
    s.part(f"J1{n}", qx + 30, rail + 4, ref_at=(-2, -4), value_at=(-2, 6), just="left")
    drain, gate, source = s.pin(f"Q{n}", 3), s.pin(f"Q{n}", 1), s.pin(f"Q{n}", 2)
    j1, j2 = s.pin(f"J1{n}", 1), s.pin(f"J1{n}", 2)
    s.wire(s.pin(f"D{n}", 1), (drain[0], rail), (j1[0], rail), j1)
    s.wire(drain, (j2[0], low), j2)
    s.wire(s.pin(f"D{n}", 2), drain)
    s.wire((qx + 15, rail), s.pin(f"C1{n}", 1))
    s.wire((qx + 15, low), s.pin(f"C1{n}", 2))
    s.power(VBAT, drain[0], rail)
    s.label(f"DRAIN{n}", qx + 17, low)
    s.power(GND, *source)
    node = gate[0] - 3
    s.part(f"R5{n}", node, gate[1] + 6)
    s.wire(gate, (node, gate[1]), s.pin(f"R5{n}", 1))
    s.power(GND, *s.pin(f"R5{n}", 2))
    s.part(f"R1{n}", node - 11, gate[1], 90)
    a, b = sorted((s.pin(f"R1{n}", 1), s.pin(f"R1{n}", 2)))
    s.wire(b, (node, gate[1]))
    s.wire(a, (a[0] - 13, a[1]))
    s.label(f"MOTOR{n}", a[0] - 13, a[1])
    s.label(f"GATE{n}", b[0] + 1, b[1])


def extras(s, x, y):
    s.frame("Test pads and holes", "For the first power-up, before any propeller is on.", x, y, 66, 46)
    for i in range(1, 7):
        ref = f"TP{i}"
        px, py = x + 8 + 10 * ((i - 1) % 6), y + 18
        net = PARTS[ref].nets["1"]
        s.part(ref, px, py, ref_at=(0, -7), value_at=(0, -5.2))
        s.wire((px, py), (px, py + 4))
        if net in POWER:
            s.power(net, px, py + 4, 0 if net == GND else 180)
        else:
            s.wire((px, py + 4), (px, py + 8))
            s.label(net, px, py + 8, 90)
    for i in range(1, 5):
        s.part(f"H{i}", x + 8 + 14 * (i - 1), y + 38, ref_at=(0, -3.5), value_at=(0, 4))


def draw():
    s = Sheet()
    battery(s, 10, 10)
    sense(s, 116, 10)
    extras(s, 184, 10)
    flow(s, 252, 10)
    supply(s, 10, 58)
    processor(s, 126, 58)
    imu(s, 214, 58)
    for n in MOTORS:
        motor(s, n, 10 + 78 * (n - 1), 136)
    return s


def netlist(path):
    """Net name to the set of (part, pin), as KiCad reads it from the drawing."""
    nets = defaultdict(set)
    for net in ET.parse(path).iter("net"):
        for node in net.iter("node"):
            nets[net.get("name").lstrip("/")].add((node.get("ref"), node.get("pin")))
    return dict(nets)


def table():
    """The same, from PARTS."""
    nets = defaultdict(set)
    for ref, part in PARTS.items():
        for number, net in part.nets.items():
            nets[net].add((ref, number))
    return dict(nets)


def kicad(*args):
    """Runs KiCad without a window. It gets its own settings folder, because KiCad has no library list until its first start."""
    settings = OUT / "kicad_settings" / "10.0"
    settings.mkdir(parents=True, exist_ok=True)
    for name in ("sym-lib-table", "fp-lib-table"):
        shutil.copy(KICAD / "share/kicad/template" / name, settings)
    done = subprocess.run([str(CLI), *map(str, args)], capture_output=True, text=True, env=os.environ | {"KICAD_CONFIG_HOME": str(settings.parent)})
    if done.returncode:
        sys.exit(f"kicad-cli {' '.join(map(str, args))}\n{done.stdout}{done.stderr}")
    return done.stdout


# What the board may look like, in mm. JLCPCB can make finer boards, so nothing here costs extra
RULES = {"min_clearance": 0.15, "min_track_width": 0.2, "min_via_diameter": 0.6, "min_through_hole_diameter": 0.3, "min_via_annular_width": 0.15,
         "min_hole_to_hole": 0.5, "min_hole_clearance": 0.28, "min_copper_edge_clearance": 0.5, "min_silk_clearance": 0.15,
         "min_text_height": 1.0, "min_text_thickness": 0.15, "solder_mask_to_copper_clearance": 0.0}


def project():
    """The settings file that KiCad opens. It also makes KiCad read the two library lists next to it."""
    wire = {"name": "Default", "clearance": 0.15, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3, "microvia_diameter": 0.3, "microvia_drill": 0.1,
            "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "priority": 2147483647}
    return {"meta": {"filename": "drone.kicad_pro", "version": 3}, "board": {"design_settings": {"meta": {"version": 2}, "rules": RULES}},
            "net_settings": {"meta": {"version": 4}, "classes": [wire]}}


def main():
    (HERE / "drone.kicad_pro").write_text(json.dumps(project(), indent=2) + "\n", encoding="utf-8", newline="\n")
    draw().write(HERE / "drone.kicad_sch")
    own = [library(f"drone:{name}") for name in own_symbols()]
    for symbol in own:
        symbol[1] = symbol[1].replace("drone:", "")
    (HERE / "drone.kicad_sym").write_text(dump(["kicad_symbol_lib", ["version", "20241209"], ["generator", q("circuit.py")], *own]) + "\n", encoding="utf-8", newline="\n")
    for kind, file in (("sym", "drone.kicad_sym"), ("fp", "drone.pretty")):
        (HERE / f"{kind}-lib-table").write_text(f'({kind}_lib_table\n  (version 7)\n  (lib (name "drone")(type "KiCad")(uri "${{KIPRJMOD}}/{file}")(options "")(descr "Our own"))\n)\n',
                                                encoding="utf-8", newline="\n")
    sheet = HERE / "drone.kicad_sch"
    kicad("sch", "export", "netlist", "--format", "kicadxml", "-o", OUT / "drone.xml", sheet)
    drawn, listed = netlist(OUT / "drone.xml"), table()
    drawn = {net: pins for net, pins in drawn.items() if not net.startswith("unconnected-")}
    for net in sorted(drawn.keys() | listed.keys()):
        if drawn.get(net) != listed.get(net):
            print(f"{net}: drawn {sorted(drawn.get(net, []))}, table {sorted(listed.get(net, []))}")
    assert drawn == listed, "the drawing and PARTS disagree"
    kicad("sch", "export", "pdf", "-o", HERE / "schematic.pdf", sheet)
    kicad("sch", "erc", "--severity-all", "--exit-code-violations", "-o", OUT / "erc.txt", sheet)
    print(f"{len(PARTS)} parts, {sum(bool(p.jlc) for p in PARTS.values())} to solder, {len(listed)} nets. Drawing and table agree, circuit check is clean")


if __name__ == "__main__":
    main()
