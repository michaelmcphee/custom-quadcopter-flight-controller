"""Checks the circuit board files in hardware/board against the datasheets, the parts list of the drone and the order rules.

Reads the files themselves, so most of this runs without KiCad. The last test needs it and is skipped without.
"""
import csv
import re
import sys
import zipfile
from pathlib import Path

import numpy as np
import pytest

from sim.design_check import BOARD_OHM
from sim.parts import HOLES, PARTS as DRONE

ROOT = Path(__file__).parents[1]
FOLDER = ROOT / "hardware" / "board"
sys.path.append(str(FOLDER))
import circuit  # noqa: E402
import copper  # noqa: E402

PARTS = circuit.PARTS
# Written down from the datasheets, not from the drawing: what each pin is called, and where that name has to go
DATASHEETS = {
    # MPU-6000/6050 product specification, section 7.1. Pins 2 to 5 and 14 to 17 are not connected, 6 and 7 are for a second
    # sensor, 19, 21 and 22 are reserved: "do not connect"
    "U1": {"1 CLKIN": "GND", "8 /CS": "+3V3", "9 AD0": "GND", "10 REGOUT": "REGOUT", "11 FSYNC": "GND", "12 INT": "IMU_INT", "13 VDD": "+3V3",
           "18 GND": "GND", "20 CPOUT": "CPOUT", "23 SCL": "SCL", "24 SDA": "SDA"},
    # TPS61023, section 5
    "U2": {"1 FB": "FB", "2 EN": "VBAT", "3 VIN": "VBAT", "4 GND": "GND", "5 SW": "SW", "6 VOUT": "5V_RAW"},
    # AON7423: P-channel, drain at the battery, so that its diode points to the drone and the gate at ground turns it on
    "Q5": {"1 S": "VBAT", "2 S": "VBAT", "3 S": "VBAT", "4 G": "PGATE", "5 D": "BAT_IN"},
    # IRLML6244, N-channel
    **{f"Q{n}": {"1 G": f"GATE{n}", "2 S": "GND", "3 D": f"DRAIN{n}"} for n in range(1, 5)},
    # SS34: KiCad's pad 1 is the cathode, the end with the stripe
    **{f"D{n}": {"1 K": "VBAT", "2 A": f"DRAIN{n}"} for n in range(1, 5)},
    "D5": {"1 K": "+5V", "2 A": "5V_RAW"},
    # Seeed XIAO ESP32-S3, seen from above with USB at the front
    "J2": {"1 D0": "MOTOR4", "2 D1": "VBAT_SENSE", "3 D2": "MOTOR3", "4 D3": "MOTOR1", "5 D4": "SDA", "6 D5": "SCL"},
    "J3": {"1 5V": "+5V", "2 GND": "GND", "3 3V3": "+3V3", "4 D10": "FLOW_RX", "5 D9": "FLOW_TX", "6 D8": "IMU_INT", "7 D7": "MOTOR2"},
    # MicoAir MTF-02P: its Tx, Rx, 5 V, ground. Its Tx talks to our receiving pin
    "J4": {"1 Tx": "FLOW_RX", "2 Rx": "FLOW_TX", "3 5V": "+5V", "4 GND": "GND", "MP case": "GND"},
}


@pytest.fixture(scope="module")
def board():
    return copper.parse((FOLDER / "drone.kicad_pcb").read_text("utf-8"))


@pytest.fixture(scope="module")
def pads(board):
    """Pads with a number: part, pin, net, x to the right, y to the front, width, height. From the middle of the board."""
    return [(ref, pin, (net or "").lstrip("/"), x - 100, 100 - y, w, h, layers) for ref, pin, net, x, y, w, h, layers in copper.pads(board) if pin]


def centre(pads, ref):
    x, y = np.array([p[3:5] for p in pads if p[0] == ref]).T
    return np.array([x.min() + x.max(), y.min() + y.max()]) / 2


def test_every_pin_is_wired_as_its_datasheet_says(pads):
    for ref, pins in DATASHEETS.items():
        wanted = {name.split()[0]: net for name, net in pins.items()}
        real = {pin: net for part, pin, net, *_ in pads if part == ref and net and not net.startswith("unconnected-")}
        assert real == wanted, ref


def test_board_has_the_wiring_of_the_schematic(pads):
    wanted = {(ref, pin): net for ref, part in PARTS.items() for pin, net in part.nets.items()}
    real = {(ref, pin): net for ref, pin, net, *_ in pads if net and not net.startswith("unconnected-")}
    assert real == wanted


def test_pin_map_is_the_one_in_the_design():
    text = (ROOT / "docs" / "DESIGN.md").read_text("utf-8")
    design = dict(re.findall(r"^\| (D\d+) \| \d+ \| (.+?) \|$", text, re.M))
    ours = {name.split()[1]: net for ref in ("J2", "J3") for name, net in DATASHEETS[ref].items()}
    for pin in ("D0", "D2", "D3", "D7"):
        assert design[pin].startswith("M" + ours[pin][-1]), pin
    assert "Battery voltage" in design["D1"] and "D6" not in ours
    assert "| D4, D5 | 5, 6 | IMU SDA, SCL |" in text and "| D9, D10 | 8, 9 | Flow sensor TX, RX |" in text and "interrupt" in design["D8"]


def test_values_give_the_voltages_we_want():
    ohm = {ref: float(re.sub("k", "e3", PARTS[ref].value)) for ref in ("R21", "R22", "R41", "R42")}
    assert 0.595 * (1 + ohm["R21"] / ohm["R22"]) == pytest.approx(5.17, abs=0.01)  # 0.595 V: TPS61023 datasheet, section 6.5
    assert 4.35 * ohm["R42"] / (ohm["R41"] + ohm["R42"]) < 3.1  # what the ESP32 can measure, on a full high-voltage cell


def test_size_holes_and_places(board, pads):
    outline = np.array([copper.point(line, key) for line in copper.find(board, "gr_line") if copper.value(line, "layer") == "Edge.Cuts" for key in ("start", "end")])
    assert np.ptp(outline, axis=0) == pytest.approx([50, 50]) and outline.mean(0) == pytest.approx([100, 100])
    assert DRONE["circuit board"][2] == (50, 50, 1) and float(copper.value(copper.find(board, "general")[0], "thickness")) == 1.0
    holes = []
    for part in copper.find(board, "footprint"):
        if "MountingHole" in part[1]:
            holes.append(copper.point(part, "at"))
            assert float(copper.value(copper.find(part, "pad")[0], "drill")) == 4.0
    assert np.sort(np.abs(np.array(holes) - 100).ravel()) == pytest.approx(np.full(8, HOLES), abs=1e-3)

    imu_x, imu_y = centre(pads, "U1")
    assert np.hypot(imu_x, imu_y) < 1.0
    for ref, pin, _, x, y, w, h, _ in pads:
        gap = np.hypot(max(HOLES - abs(x) - w / 2, 0), max(HOLES - abs(y) - h / 2, 0))
        assert gap > 4.0, f"{ref} pin {pin} is {gap:.1f} mm from the middle of a screw hole"


def test_imu_axes_point_forward_and_left(pads):
    """Datasheet section 9.1: with the pin 1 corner at the top left, X points right and Y up."""
    at = {pin: np.array([x, y]) for ref, pin, _, x, y, *_ in pads if ref == "U1"}
    x_axis = (at["13"] + at["18"]) / 2 - (at["1"] + at["6"]) / 2  # from the side of pins 1 to 6 to the side of 13 to 18
    y_axis = (at["19"] + at["24"]) / 2 - (at["7"] + at["12"]) / 2
    assert x_axis / np.linalg.norm(x_axis) == pytest.approx([0, 1], abs=1e-3)  # to the front
    assert y_axis / np.linalg.norm(y_axis) == pytest.approx([-1, 0], abs=1e-3)  # to the left


def test_parts_fit_under_the_esp32(pads):
    """The socket holds the module up by 8.5 mm. Only flat parts may sit below it."""
    _, _, (length, width, _), _ = DRONE["ESP32"]
    tall = {"R_0805": 0.7, "C_0805": 1.45, "InvenSense_QFN": 0.95}  # mm, from the datasheets of these sizes
    below = {ref for ref, _, _, x, y, *_ in pads if abs(x) < width / 2 and abs(y) < length / 2} - {"J2", "J3"}
    assert "U1" in below
    for ref in below:
        name = PARTS[ref].footprint.split(":")[1]
        assert next(h for start, h in tall.items() if name.startswith(start)) < 8, ref


def test_nothing_runs_under_the_imu(board):
    """Datasheet section 11.4: no tracks or holes under the chip on its own side, and a ground plane below it."""
    for track in copper.find(board, "segment"):
        ends = np.array([copper.point(track, key) for key in ("start", "end")]) - 100
        for share in np.linspace(0, 1, 50):
            x, y = np.abs(ends[0] + share * (ends[1] - ends[0]))
            assert max(x, y) > (1.3 if copper.value(track, "layer") == "F.Cu" else 2.8), copper.value(track, "net")
    for via in copper.find(board, "via"):
        assert np.abs(np.array(copper.point(via, "at")) - 100).max() > 2.3
    ground = copper.Net(board, "GND")
    middle = slice(ground.n // 2 - 25, ground.n // 2 + 25)  # 5 x 5 mm
    assert ground.copper[1][middle, middle].all()
    under = slice(ground.n // 2 - 12, ground.n // 2 + 12)
    for net in ("GND", "VBAT"):
        assert not copper.Net(board, net).copper[0][under, under].any()


def test_copper_resistance_is_what_the_thrust_numbers_assume():
    worst = max(sum(parts) for parts in copper.motor_ohms().values())
    assert 0.8 * BOARD_OHM < worst <= BOARD_OHM


def test_order_files_match_the_board(board, pads):
    with open(FOLDER / "fab" / "parts.csv", encoding="utf-8") as f:
        listed = {ref: row["LCSC Part #"] for row in csv.DictReader(f) for ref in row["Designator"].split(",")}
    assert listed == {ref: part.jlc for ref, part in PARTS.items() if part.jlc}
    assert len(listed) == 47 and all(re.fullmatch(r"C\d+", number) for number in listed.values())
    bare = {ref for ref in PARTS if ref not in listed}
    assert {re.sub(r"\d+$", "", ref) for ref in bare} == {"J", "TP", "H"}  # only holes for wires, test pads and screw holes

    with open(FOLDER / "fab" / "positions.csv", encoding="utf-8") as f:
        rows = {row["Designator"]: row for row in csv.DictReader(f)}
    assert rows.keys() == listed.keys() and {row["Layer"] for row in rows.values()} == {"Top"}
    for ref, row in rows.items():
        place = np.array([float(row["Mid X"][:-2]) - 100, float(row["Mid Y"][:-2]) + 100])
        slack = 0.6 if ref in ("J4", "Q5") else 0.02  # their middle is that of the body, not of the pads
        assert np.abs(place - centre(pads, ref)).max() < slack, ref

    with zipfile.ZipFile(FOLDER / "fab" / "gerbers.zip") as z:
        names = {name.split("-", 1)[1] for name in z.namelist()}
        assert {"F_Cu.gtl", "B_Cu.gbl", "F_Mask.gts", "B_Mask.gbs", "F_Paste.gtp", "F_Silkscreen.gto", "B_Silkscreen.gbo", "Edge_Cuts.gm1", "PTH.drl", "NPTH.drl"} <= names
        holes = len(re.findall(r"^X", z.read("drone-PTH.drl").decode(), re.M))
    drilled = {(ref, pin) for ref, pin, *_, layers in pads if len(layers) == 2 and not ref.startswith("H")}
    assert holes == len(drilled) + len(copper.find(board, "via"))


@pytest.mark.skipif(not circuit.CLI.exists(), reason="KiCad is not installed")
def test_kicad_finds_no_fault(tmp_path):
    circuit.kicad("sch", "erc", "--severity-all", "--exit-code-violations", "-o", tmp_path / "erc.txt", FOLDER / "drone.kicad_sch")
    circuit.kicad("pcb", "drc", "--severity-all", "--schematic-parity", "--exit-code-violations", "-o", tmp_path / "drc.txt", FOLDER / "drone.kicad_pcb")
