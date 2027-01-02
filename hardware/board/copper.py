"""Resistance of the copper on our board, from the battery wires to each motor and back.

Run from the repo root:  python hardware/board/copper.py
Reads the real copper shapes from drone.kicad_pcb, cuts them into small squares and solves the currents (Ohm's and
Kirchhoff's laws) on that grid. Transistors, wires and solder are not included, sim/design_check.py has those.
"""
import re
from math import cos, pi, radians, sin
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import spsolve

BOARD = Path(__file__).parent / "drone.kicad_pcb"
SIDE, MIDDLE = 50.0, 100.0  # mm: board, and where its middle sits on KiCad's page
SHEET = 1.72e-8 / 35e-6  # ohm per square: copper at 20 C, and JLCPCB's standard 1 oz, which is 35 um
VIA = 1.72e-8 * 1e-3 / (pi * 0.318e-3 * 18e-6)  # ohm: 1 mm long, 0.3 mm wide, 18 um of plating (ESTIMATE)
LAYERS = ("F.Cu", "B.Cu")


def parse(text):
    """KiCad files are nested lists in brackets."""
    stack = [[]]
    for token in re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', text):
        if token == "(":
            stack.append([])
        elif token == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(token.strip('"'))
    return stack[0][0]


def find(node, key):
    return [n for n in node if isinstance(n, list) and n and n[0] == key]


def value(node, key):
    return find(node, key)[0][1]


def point(node, key):
    return tuple(float(v) for v in find(node, key)[0][1:3])


def on_layers(node):
    names = find(node, "layers")[0][1:]
    return [i for i, name in enumerate(LAYERS) if name in names or "*.Cu" in names]


def pads(board):
    """Every pad: part, number, net, x, y, width, height, layers. Our parts only sit at multiples of 90 degrees."""
    for part in find(board, "footprint"):
        ref = next(p[2] for p in find(part, "property") if p[1] == "Reference")
        place = [float(v) for v in find(part, "at")[0][1:]] + [0]
        turn = radians(place[2])
        for pad in find(part, "pad"):
            at = [float(v) for v in find(pad, "at")[0][1:]] + [0]
            x, y = place[0] + at[0] * cos(turn) + at[1] * sin(turn), place[1] - at[0] * sin(turn) + at[1] * cos(turn)
            size = point(pad, "size")
            size = size[::-1] if round(at[2]) % 180 == 90 else size  # KiCad stores the angle on the page
            yield ref, pad[1], value(pad, "net") if find(pad, "net") else None, x, y, *size, on_layers(pad)


class Net:
    """All copper of one net as a grid of squares."""

    def __init__(self, board, name, step=0.1):
        self.n = n = round(SIDE / step)
        self.pixel = lambda p: ((p[0] - MIDDLE + SIDE / 2) / step - 0.5, (p[1] - MIDDLE + SIDE / 2) / step - 0.5)
        images = [Image.new("1", (n, n)) for _ in LAYERS]
        draw = [ImageDraw.Draw(i) for i in images]
        for zone in find(board, "zone"):
            for shape in find(zone, "filled_polygon") if find(zone, "net") and value(zone, "net") == name else ():
                draw[LAYERS.index(value(shape, "layer"))].polygon([self.pixel(p[1:3]) for p in ([0, float(q[1]), float(q[2])] for q in find(shape, "pts")[0][1:])], fill=1)
        for track in find(board, "segment"):
            if value(track, "net") == name:
                draw[LAYERS.index(value(track, "layer"))].line([self.pixel(point(track, k)) for k in ("start", "end")], 1, round(float(value(track, "width")) / step))
        self.pads = {}
        for ref, number, net, x, y, w, h, layers in pads(board):
            if net == name:
                (x0, y0), (x1, y1) = self.pixel((x - w / 2, y - h / 2)), self.pixel((x + w / 2, y + h / 2))
                for layer in layers:
                    draw[layer].rectangle((x0, y0, x1, y1), fill=1)
                    self.pads.setdefault((ref, number), []).append((layer, slice(round(y0), round(y1) + 1), slice(round(x0), round(x1) + 1)))
        self.copper = np.array([np.array(i) for i in images])
        self.index = np.arange(2 * n * n).reshape(2, n, n)
        links = [(self.index[:, :-1][s], self.index[:, 1:][s]) for s in [self.copper[:, :-1] & self.copper[:, 1:]]]
        links += [(self.index[:, :, :-1][s], self.index[:, :, 1:][s]) for s in [self.copper[:, :, :-1] & self.copper[:, :, 1:]]]
        a, b = np.hstack(links)
        g = np.full(len(a), 1 / SHEET)
        ring = [(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)]
        for via in find(board, "via"):
            if value(via, "net") == name:
                x, y = (round(v) for v in self.pixel(point(via, "at")))
                cells = [(y + dy, x + dx) for dx, dy in ring if self.copper[:, y + dy, x + dx].all()]
                a, b = np.append(a, [self.index[0][c] for c in cells]), np.append(b, [self.index[1][c] for c in cells])
                g = np.append(g, np.full(len(cells), 1 / VIA / max(len(cells), 1)))
        self.a, self.b, self.g = a, b, g

    def volts(self, source, sinks):
        """Voltage drop from a pin to each sink when 1 A goes to each of them at the same time. A pin is one piece of metal.

        "123" means that pins 1, 2 and 3 are joined inside the part.
        """
        where = {(ref, numbers): [p for number in numbers for p in self.pads[ref, number]] for ref, numbers in (source, *sinks)}
        same = self.index.ravel().copy()
        for pin in (source, *sinks):
            cells = np.concatenate([self.index[layer, y, x].ravel() for layer, y, x in where[pin]])
            same[cells] = cells.min()
        pin_cell = {pin: min(self.index[layer, y, x].min() for layer, y, x in where[pin]) for pin in (source, *sinks)}
        a, b = same[self.a], same[self.b]
        used, small = np.unique(np.concatenate([a, b]), return_inverse=True)
        a, b, size = small[:len(a)], small[len(a):], len(used)
        m = coo_matrix((np.concatenate([self.g, self.g, -self.g, -self.g]), (np.concatenate([a, b, a, b]), np.concatenate([a, b, b, a]))), (size, size)).tocsr()
        cell = {pin: int(np.searchsorted(used, c)) for pin, c in pin_cell.items()}
        # Only the piece of copper that hangs together with the source
        piece = connected_components(m, directed=False)[1]
        for pin in sinks:
            assert piece[cell[pin]] == piece[cell[source]], f"{source} and {pin} are not connected"
        keep = np.flatnonzero((piece == piece[cell[source]]) & (np.arange(size) != cell[source]))
        load = np.zeros(size)
        for pin in sinks:
            load[cell[pin]] += 1
        solved = np.zeros(size)
        solved[keep] = spsolve(csr_matrix(m[keep][:, keep]), load[keep])
        return {pin: solved[cell[pin]] for pin in sinks}


def motor_ohms(path=BOARD, step=0.1):
    """Motor number to ohms there and back, with all four motors pulling the same current at the same time."""
    board = parse(path.read_text("utf-8"))
    motors = range(1, 5)
    battery = 4 * Net(board, "/BAT_IN", step).volts(("J1", "1"), [("Q5", "5")])["Q5", "5"]  # carries all four
    plus = Net(board, "VBAT", step).volts(("Q5", "123"), [(f"J1{n}", "1") for n in motors])
    back = Net(board, "GND", step).volts(("J1", "2"), [(f"Q{n}", "2") for n in motors])
    switch = {n: Net(board, f"/DRAIN{n}", step).volts((f"J1{n}", "2"), [(f"Q{n}", "3")])[f"Q{n}", "3"] for n in motors}
    return {n: (battery, plus[f"J1{n}", "1"], switch[n], back[f"Q{n}", "2"]) for n in motors}


if __name__ == "__main__":
    print("mohm with all four motors on: battery pad, VBAT, motor to switch, ground, together")
    for n, parts in motor_ohms().items():
        print(f"M{n}: " + ", ".join(f"{1000 * p:.2f}" for p in (*parts, sum(parts))))
