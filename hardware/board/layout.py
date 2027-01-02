"""The layout of our circuit board: where every part sits, and all the copper. Writes drone.kicad_pcb.

Run circuit.py first, then this with KiCad's own Python:
    & "$env:LOCALAPPDATA\\Programs\\KiCad\\10.0\\bin\\python.exe" hardware/board/layout.py

Millimetres, seen from above: u to the right of the drone, v to its front. The origin is the middle of the board.
In body axes that is x = v and y = -u.

Top: VBAT fills whatever is free, because it feeds four motors. Ground fills the quiet part under the ESP32.
Bottom: ground everywhere. Thin signals are found by a small path search (A*), which may use both sides.
"""
import csv
import heapq
import sys
import xml.etree.ElementTree as ET
import zipfile
from concurrent.futures import ThreadPoolExecutor
from math import ceil, cos, hypot, pi, sin
from pathlib import Path

import numpy as np
import pcbnew

HERE = Path(__file__).parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
from circuit import KICAD, MOTORS, OUT, PARTS, kicad  # noqa: E402

SIDE, HOLE = 50.0, 42.27 / 2  # board, and its screw holes as HOLES in sim/parts.py
TOP, BOTTOM = pcbnew.F_Cu, pcbnew.B_Cu
STEP, CLEAR = 0.125, 0.2  # grid of the path search, and the air between copper of different nets
VIA, DRILL = 0.6, 0.3
GND, VBAT = "GND", "VBAT"
SOURCE = "github.com/michaelmcphee/", "custom-quadcopter-flight-controller"  # the license asks for this on the board

# Where the parts sit: u, v of the footprint's own origin, and its rotation in degrees, counterclockwise
PLACES = {
    "J2": (-7.62, 7.62, 0), "J3": (7.62, 7.62, 0),
    # IMU in the middle. Turned by 90 degrees its X axis points to the front and its Y axis to the left
    "U1": (0, 0, 90), "C31": (2.2, 4.0, 0), "C32": (2.2, 6.0, 0), "C33": (4.3, -0.7, 270), "C34": (-4.3, 1.7, 90),
    "R31": (-2.7, -4.4, 180), "R32": (-2.7, -6.6, 180),
    # Battery on the right
    "J1": (22.3, 2.7, 270), "Q5": (17.6, 2.7, 270), "R1": (17.5, -0.6, 0), "C4": (17.5, -2.8, 0),
    "C1": (17.5, -5.2, 0), "C2": (17.5, -7.8, 0), "C3": (17.5, 6.6, 0),
    # 5 V supply on the left. C21 and C22 touch the chip, and the switching track runs between the pads of C22
    "U2": (-21.3, 0, 0), "C21": (-21.65, -2.05, 0), "C22": (-18.9, 0, 270), "L1": (-14.9, 0, 180), "C23": (-18.9, 3.6, 90),
    "D5": (-13.3, 4.4, 180), "R21": (-21.4, 2.7, 90), "R22": (-23.5, 2.7, 90),
    # Battery voltage. The 5 V track passes under R41
    "R41": (-4.75, 10.0, 270), "R42": (-2.7, 7.9, 270), "C41": (-0.65, 7.9, 270),
    "J4": (0, -21.3, 0),
    "TP1": (-8, 17, 0), "TP2": (-8, 13.5, 0), "TP3": (8, 13.5, 0), "TP4": (8, 17, 0), "TP5": (-11.8, -5.0, 0), "TP6": (-11.8, -8.0, 0),
    **{f"H{i}": (HOLE * a, HOLE * b, 0) for i, (a, b) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1)), 1)},
}
# One motor corner. M1 is drawn as it is and M3 is the same turned by half a turn. So are M2 and M4.
# The transistor always looks inwards. Only the two gate resistors differ, because a transistor cannot be mirrored.
CORNER = {
    1: {"J1{}": (10.9, 22.6, 0), "D{}": (13.1, 19.2, 0), "C1{}": (13.0, 16.3, 0), "Q{}": (17.3, 14.0, 180), "R5{}": (20.9, 13.9, 90), "R1{}": (23.0, 12.1, 90)},
    2: {"J1{}": (10.9, -22.6, 0), "D{}": (13.1, -19.2, 0), "C1{}": (13.0, -16.3, 0), "Q{}": (17.3, -14.0, 180), "R5{}": (20.9, -14.2, 90), "R1{}": (23.0, -14.2, 270)},
}
for n in MOTORS:
    half_turn = n > 2
    for name, (u, v, angle) in CORNER[n - 2 if half_turn else n].items():
        PLACES[name.format(n)] = (-u, -v, (angle + 180) % 360) if half_turn else (u, v, angle)


def turned(points, n):
    """Points drawn for motor 1 or 2, for motor n."""
    return [(-u, -v) for u, v in points] if n > 2 else list(points)


def box(u0, v0, u1, v1):
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]


# Copper areas on top, on VBAT: net, corners, whether pads in it get a solid connection
AREAS = [
    ("GND", box(-9.2, -9.4, 9.2, 9.6), False),  # quiet ground around the IMU
    ("BAT_IN", box(17.1, 1.3, 24.3, 5.2), True),
    ("GND", box(18.0, -9.1, 24.3, 0.6), False),
    ("GND", box(18.0, 5.4, 22.5, 8.6), False),
    ("GND", box(-21.2, -3.9, -17.6, -0.3), True),
    ("5V_RAW", [(-22.1, 1.15), (-20.95, 1.15), (-20.95, 0.3), (-17.6, 0.3), (-17.6, 2.7), (-14.0, 2.7), (-14.0, 5.5), (-17.6, 5.5), (-17.6, 3.3), (-22.1, 2.7)], True),
]
GROUND_VIAS = [(x, y) for x in (20.6, 21.6) for y in (-8.3, -7.3, -6.3, -5.3, -4.4)] + [(x, y) for x in (20.4, 21.4) for y in (6.1, 7.1)]
GROUND_VIAS += [(-19.6, -2.2), (-18.6, -2.2), (-19.6, -3.1), (-18.6, -3.1), (-20.6, -3.4)]
for n in MOTORS:
    first = n % 2 == 1  # M1 and M3
    AREAS.append((f"DRAIN{n}", turned(box(13.2, 12.6, 17.15, 24.3) if first else box(13.2, -24.3, 17.15, -12.6), n), True))
    AREAS.append(("GND", turned(box(17.45, 14.3, 24.3, 18.5) if first else box(17.45, -13.6, 21.9, -9.6), n), True))
    GROUND_VIAS += turned([(18.2, 16.2), (19.2, 16.2), (18.2, 17.2), (19.2, 17.2), (20.2, 16.4), (21.2, 16.3), (22.4, 15.6), (23.4, 15.6)] if first else
                          [(x, y) for x in (18.2, 19.2, 20.2, 21.2) for y in (-10.6, -11.7)], n)


def at(u, v):
    return pcbnew.VECTOR2I(pcbnew.FromMM(100 + float(u)), pcbnew.FromMM(100 - float(v)))


def where(point):
    return pcbnew.ToMM(point.x) - 100, 100 - pcbnew.ToMM(point.y)


class Search:
    """Finds room for thin tracks on a grid, both sides, with A*. Costs are in mm of track on a quiet part of the top."""

    def __init__(self):
        self.n = round(SIDE / STEP) + 1
        self.things = []  # net, layers, window in the grid, distance to its copper in that window, kind
        self.u = np.arange(self.n) * STEP - SIDE / 2
        u, v = self.u[:, None], self.u[None, :]
        # On top, keep out of the way of VBAT from the battery to the motors. Below, out of the way of the ground current.
        free = (abs(u) < 9.2) & (abs(v) < 9.4) | (u < -9.2) & (v > 0) & (v < 9.6) | (abs(u) > 17.4) & (abs(v) > 8.7)
        self.cost = [np.where(free, 1.0, 3.5), np.where(abs(u) > 17.4, 2.5, 1.3) * np.ones_like(v)]
        edge = SIDE / 2 - 0.6
        self.shut = (abs(self.u)[:, None] > edge) | (abs(self.u)[None, :] > edge)
        for net, corners, _ in AREAS:
            u, v = zip(*corners)
            inside = (self.u[:, None] > min(u)) & (self.u[:, None] < max(u)) & (self.u[None, :] > min(v)) & (self.u[None, :] < max(v))
            if (net, min(u)) != (GND, -9.2):
                self.cost[0][inside] = 4 if net == GND else 40

    def add(self, net, layers, a, b, radius, half=(0, 0), via=False, smd=False):
        """Copper: a line from a to b with a radius, or a box with half sizes around a."""
        reach = 1.3 + radius
        low = [max(0, int((min(a[k], b[k]) - half[k] - reach + SIDE / 2) / STEP)) for k in (0, 1)]
        high = [min(self.n, ceil((max(a[k], b[k]) + half[k] + reach + SIDE / 2) / STEP) + 1) for k in (0, 1)]
        u, v = self.u[low[0]:high[0], None], self.u[None, low[1]:high[1]]
        if half != (0, 0):
            d = np.hypot(np.maximum(abs(u - a[0]) - half[0], 0), np.maximum(abs(v - a[1]) - half[1], 0))
        else:
            along = np.array(b, float) - a
            t = np.clip(((u - a[0]) * along[0] + (v - a[1]) * along[1]) / max(along @ along, 1e-9), 0, 1)
            d = np.hypot(u - a[0] - t * along[0], v - a[1] - t * along[1]) - radius
        self.things.append((net, [(TOP, BOTTOM).index(x) for x in layers], (slice(low[0], high[0]), slice(low[1], high[1])), d, via, smd))

    def maps(self, net, width):
        """For one net: where a track may run on each side, and where a via may go."""
        track, via = [self.shut.copy(), self.shut.copy()], self.shut.copy()
        for other, layers, window, d, is_via, smd in self.things:
            if other != net:
                for layer in layers:
                    track[layer][window] |= d < width / 2 + CLEAR + 0.01
                via[window] |= d < VIA / 2 + CLEAR + 0.01
            elif smd:
                via[window] |= d < VIA / 2 + 0.1  # solder would run into it
            else:
                via[window] |= d < (VIA / 2 + 0.2 if is_via else 0) - 1e-6
        return track, via

    def cell(self, pad):
        u, v = where(pad.GetPosition())
        return 0, round((u + SIDE / 2) / STEP), round((v + SIDE / 2) / STEP)

    def go(self, starts, goal, near, track, via):
        """A* from a set of cells to the first cell for which goal is true. near is a box (low, high) that holds all goals."""
        moves = [(a, b, hypot(a, b) * STEP) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]

        def rest(i, j):
            if near is None:
                return 0
            x = max(near[0] - i, 0, i - near[2])
            y = max(near[1] - j, 0, j - near[3])
            return STEP * (max(x, y) + 0.41 * min(x, y))

        cost = [c.tolist() for c in self.cost]
        track, via = [t.tolist() for t in track], via.tolist()
        best = {s: 0.0 for s in starts}
        came = {s: None for s in starts}
        queue = [(rest(s[1], s[2]), s) for s in starts]
        heapq.heapify(queue)
        done = set()
        while queue:
            _, here = heapq.heappop(queue)
            if here in done:
                continue
            done.add(here)
            if goal(here):
                path = [here]
                while came[path[-1]]:
                    path.append(came[path[-1]])
                return path[::-1]
            layer, i, j = here
            last = came[here]
            heading = (i - last[1], j - last[2]) if last and last[0] == layer else None
            options = [((layer, i + a, j + b), c * cost[layer][i + a][j + b] + (0.15 if heading and heading != (a, b) else 0))
                       for a, b, c in moves if 0 <= i + a < self.n and 0 <= j + b < self.n and not track[layer][i + a][j + b]]
            if not via[i][j] and not track[1 - layer][i][j]:
                options.append(((1 - layer, i, j), 1.5))
            for there, price in options:
                total = best[here] + price
                if there not in done and total < best.get(there, 1e9):
                    best[there], came[there] = total, here
                    heapq.heappush(queue, (total + rest(there[1], there[2]), there))
        return None

    def join(self, net, pads, width):
        ends = [[(layer, *self.cell(pad)[1:]) for layer in ((0, 1) if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH else (0,))] for pad in pads]
        tree, left = set(ends[0]), ends[1:]
        while left:
            track, via = self.maps(net, width)
            i, j = [t[1] for t in tree], [t[2] for t in tree]
            left.sort(key=lambda e: min(hypot(e[0][1] - a, e[0][2] - b) for a, b in zip(i, j)))
            end = left.pop(0)
            path = self.go(end, tree.__contains__, (min(i), min(j), max(i), max(j)), track, via)
            assert path, f"no way for {net} from {end}"
            tree |= set(path) | set(end)
            yield path

    def to_plane(self, net, pad, width):
        track, via = self.maps(net, width)
        path = self.go([self.cell(pad)], lambda c: not via[c[1], c[2]] and not track[1][c[1], c[2]], None, [track[0], np.ones_like(track[1])], np.ones_like(via))
        assert path, f"no room for a ground via at {pad.GetParentFootprint().GetReference()}"
        return path


class Board:
    def __init__(self):
        pcbnew.KIID.SeedGenerator(1)  # the same ids on every run, so that git only shows real changes
        self.b = pcbnew.BOARD()
        self.b.SetCopperLayerCount(2)
        self.b.GetDesignSettings().SetBoardThickness(pcbnew.FromMM(1.0))
        self.search = Search()
        self.nets, self.pads = {}, {}  # pads: (ref, pin) to the pads with that number
        root = ET.parse(OUT / "drone.xml").getroot()
        self.net_of = {(node.get("ref"), node.get("pin")): net.get("name") if net.get("name").startswith("/") else net.get("name").replace("/", "{slash}")
                       for net in root.iter("net") for node in net.iter("node")}
        for name in sorted(set(self.net_of.values())):
            self.nets[name] = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(self.nets[name])
        self.ids = {c.get("ref"): c.find("tstamps").text for c in root.iter("comp")}

    def name(self, net):
        return net if net in self.nets else "/" + net

    def place(self, ref, part):
        lib, name = part.footprint.split(":")
        folder = HERE / "drone.pretty" if lib == "drone" else KICAD / "share/kicad/footprints" / f"{lib}.pretty"
        f = pcbnew.FootprintLoad(str(folder), name)
        f.SetFPID(pcbnew.LIB_ID(lib, name))
        f.SetReference(ref)
        f.SetValue(part.value)
        f.SetPath(pcbnew.KIID_PATH("/" + self.ids[ref]))
        u, v, angle = PLACES[ref]
        f.SetPosition(at(u, v))
        f.SetOrientationDegrees(angle)
        f.Reference().SetVisible(False)  # parts.pdf shows the names, there is no room for them on the board
        f.Value().SetVisible(False)
        if ref == "U1":  # KiCad's picture for this footprint is missing
            f.Models()[0].m_Filename = f.Models()[0].m_Filename.replace("QFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.6mm", "QFN-24_4x4mm_P0.5mm")
        if part.jlc:
            f.SetField("LCSC", part.jlc)
            f.GetField("LCSC").SetVisible(False)
        self.b.Add(f)
        for pad in f.Pads():
            self.pads.setdefault((ref, pad.GetNumber()), []).append(pad)
            if (ref, pad.GetNumber()) in self.net_of:
                pad.SetNet(self.nets[self.net_of[ref, pad.GetNumber()]])
            self.avoid(ref, pad)
        return f

    def avoid(self, ref, pad):
        """Tells the path search about a pad."""
        size, turned_by = pad.GetSize(), round(pad.GetOrientation().AsDegrees()) % 180
        half = (pcbnew.ToMM(size.x) / 2, pcbnew.ToMM(size.y) / 2)
        half = half[::-1] if turned_by == 90 else half
        drilled = pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD
        net, layers, place = self.net_of.get((ref, pad.GetNumber())), [TOP, BOTTOM] if drilled else [TOP], where(pad.GetPosition())
        if ref.startswith("H"):
            self.search.add(None, layers, place, place, 3.7)
        elif pad.GetNumber():  # the nameless ones are only solder paste
            self.search.add(net, layers, place, place, 0, half, smd=not drilled)

    def line(self, layer, width, *points):
        for a, b in zip(points, points[1:]):
            s = pcbnew.PCB_SHAPE(self.b, pcbnew.SHAPE_T_SEGMENT)
            s.SetStart(at(*a)), s.SetEnd(at(*b)), s.SetLayer(layer), s.SetWidth(pcbnew.FromMM(width))
            self.b.Add(s)

    def outline(self, radius=3.0):
        e, k = SIDE / 2, SIDE / 2 - radius
        for a, b in (((-k, e), (k, e)), ((e, k), (e, -k)), ((k, -e), (-k, -e)), ((-e, -k), (-e, k))):
            self.line(pcbnew.Edge_Cuts, 0.1, a, b)
        for x, y in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            arc = pcbnew.PCB_SHAPE(self.b, pcbnew.SHAPE_T_ARC)
            d = radius * (1 - 0.5**0.5)
            arc.SetArcGeometry(at(k * x, e * y), at((e - d) * x, (e - d) * y), at(e * x, k * y))
            arc.SetLayer(pcbnew.Edge_Cuts), arc.SetWidth(pcbnew.FromMM(0.1))
            self.b.Add(arc)

    def text(self, words, u, v, size=1.0, layer=pcbnew.F_SilkS, angle=0):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(words), t.SetPosition(at(u, v)), t.SetLayer(layer), t.SetTextAngleDegrees(angle)
        t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size))), t.SetTextThickness(pcbnew.FromMM(0.15 * size))
        t.SetMirrored(layer == pcbnew.B_SilkS)
        self.b.Add(t)

    def track(self, net, width, *points, layer=TOP):
        for a, b in zip(points, points[1:]):
            t = pcbnew.PCB_TRACK(self.b)
            t.SetStart(at(*a)), t.SetEnd(at(*b)), t.SetWidth(pcbnew.FromMM(width)), t.SetLayer(layer), t.SetNet(self.nets[self.name(net)])
            self.b.Add(t)
            self.search.add(self.name(net), [layer], a, b, width / 2)

    def via(self, net, u, v):
        t = pcbnew.PCB_VIA(self.b)
        t.SetPosition(at(u, v)), t.SetWidth(pcbnew.FromMM(VIA)), t.SetDrill(pcbnew.FromMM(DRILL)), t.SetNet(self.nets[self.name(net)])
        self.b.Add(t)
        self.search.add(self.name(net), [TOP, BOTTOM], (u, v), (u, v), VIA / 2, via=True)

    def area(self, net, corners, layer=TOP, priority=0, solid=False):
        z = pcbnew.ZONE(self.b)
        z.SetLayer(layer), z.SetNet(self.nets[self.name(net)]), z.SetAssignedPriority(priority)
        z.Outline().NewOutline()
        for corner in corners:
            z.Outline().Append(at(*corner))
        z.SetLocalClearance(pcbnew.FromMM(CLEAR)), z.SetMinThickness(pcbnew.FromMM(0.25))
        z.SetThermalReliefGap(pcbnew.FromMM(0.25)), z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.5))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if solid else pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        self.b.Add(z)

    def no_copper(self, u, v, radius):
        z = pcbnew.ZONE(self.b)
        z.SetIsRuleArea(True), z.SetLayerSet(pcbnew.LSET.AllCuMask(2))
        z.SetDoNotAllowZoneFills(True), z.SetDoNotAllowTracks(True), z.SetDoNotAllowVias(True), z.SetDoNotAllowPads(False), z.SetDoNotAllowFootprints(False)
        z.Outline().NewOutline()
        for k in range(48):
            z.Outline().Append(at(u + radius * cos(k * pi / 24), v + radius * sin(k * pi / 24)))
        self.b.Add(z)

    def route(self, net, width):
        """Joins all pads of a net with thin tracks."""
        net = self.name(net)
        ends = [(ref, pin) for (ref, pin), name in self.net_of.items() if name == net]
        for layer_path in self.search.join(net, [self.pads[end][0] for end in ends], width):
            self.lay(net, width, layer_path)

    def lay(self, net, width, path):
        corner = [path[0]]
        for before, here, after in zip(path, path[1:], path[2:]):
            if here[0] != after[0] or before[0] != here[0] or (here[1] - before[1], here[2] - before[2]) != (after[1] - here[1], after[2] - here[2]):
                corner.append(here)
        corner.append(path[-1])
        place = [(layer, i * STEP - SIDE / 2, j * STEP - SIDE / 2) for layer, i, j in corner]
        for a, b in zip(place, place[1:]):
            if a[0] != b[0]:
                self.via(net, *a[1:])
            elif a != b:
                self.track(net, width, a[1:], b[1:], layer=(TOP, BOTTOM)[a[0]])

    def ground(self, ref, pin, width=0.4):
        """A via to the ground plane right next to a pad."""
        for pad in self.pads[ref, pin]:
            path = self.search.to_plane(GND, pad, width)
            self.lay(GND, width, path + [(1 - path[-1][0], *path[-1][1:])])

    def save(self, path):
        pcbnew.SaveBoard(str(path), self.b, True)


def copper(board):
    edge = SIDE / 2 - 0.5
    board.area(VBAT, box(-edge, -edge, edge, edge))
    board.area(GND, box(-edge, -edge, edge, edge), BOTTOM)
    for priority, (net, corners, solid) in enumerate(AREAS, 1):
        board.area(net, corners, priority=priority, solid=solid)
    for i in range(1, 5):
        board.no_copper(*PLACES[f"H{i}"][:2], 3.6)
    board.search.add(None, [TOP], (0, 0), (0, 0), 0, (1.4, 1.4))  # nothing under the IMU, datasheet 11.4
    board.search.add(None, [BOTTOM], (0, 0), (0, 0), 0, (3, 3))  # and unbroken ground below it
    for ref in ("Q1", "Q2", "Q3", "Q4", "Q5", "L1", "D1", "D2", "D3", "D4", "D5"):  # these carry the current and the heat
        for (owner, _), pads in board.pads.items():
            for pad in pads if owner == ref else ():
                pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    for ref in ("J1", "J11", "J12", "J13", "J14"):  # wide spokes: little resistance, but a hand iron can still heat the pad. J1 pin 1 has only a small area
        for pin in "12":
            pad = board.pads[ref, pin][0]
            pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL if (ref, pin) == ("J1", "1") else pcbnew.ZONE_CONNECTION_THERMAL)
            pad.SetLocalThermalSpokeWidthOverride(pcbnew.FromMM(2.0 if ref == "J1" else 1.0))

    # 5 V chip, drawn by hand as in section 10 of its datasheet: short switching track, capacitors against the pins
    board.track("SW", 0.35, (-20.59, 0), (-16.4, 0))
    board.track(VBAT, 0.35, (-22.6, -2.05), (-22.01, -0.5), (-22.01, 0))
    for u, v in GROUND_VIAS:
        board.via(GND, u, v)
    board.track(GND, 0.25, (1.95, -0.25), (3.0, -0.25), (3.5, -0.75))  # IMU pin 9, drawn so that pin 8 keeps its way out
    board.via(GND, 3.5, -0.75)
    for pin in ("18", "1", "11"):
        board.ground("U1", pin, 0.25)
    for ref, pin in (("C31", "2"), ("C32", "2"), ("C33", "2"), ("C34", "2"), ("R42", "2"), ("C41", "2"), ("C23", "2"), ("R22", "2"), ("R1", "2"),
                     ("J4", "4"), ("J4", "MP"), ("TP4", "1")):
        board.ground(ref, pin)
    for net, width in (("REGOUT", 0.25), ("CPOUT", 0.25), ("IMU_INT", 0.25), ("FB", 0.25), ("PGATE", 0.25), ("SDA", 0.25), ("SCL", 0.25), ("+3V3", 0.25),
                       *((f"GATE{n}", 0.25) for n in MOTORS), ("+5V", 0.4), ("FLOW_TX", 0.25), ("FLOW_RX", 0.25), ("VBAT_SENSE", 0.25),
                       *((f"MOTOR{n}", 0.25) for n in (2, 4, 3, 1))):
        board.route(net, width)
    pcbnew.ZONE_FILLER(board.b).Fill(board.b.Zones())


def labels(board):
    top, bottom = pcbnew.F_SilkS, pcbnew.B_SilkS
    for n in MOTORS:
        (u, v), (left, _), (right, _) = turned([(13.0, 22.6), (9.2, 0), (16.8, 0)] if n % 2 else [(13.0, -22.6), (9.2, 0), (16.8, 0)], n)
        for side in (top, bottom):
            board.text(f"M{n}", u, v, layer=side)
        board.text("+", left, v)
        board.text("-", right, v)
    board.text("BAT", 22.35, 0, size=1.0)
    board.text("+", 20.4, 4.7)
    board.text("-", 22.3, -4.9)
    for ref, words, u in (("TP1", "VBAT", -4.9), ("TP2", "5V", -5.9), ("TP3", "3V3", 5.6), ("TP4", "GND", 4.9), ("TP5", "SDA", -14.5), ("TP6", "SCL", -14.5)):
        board.text(words, u, PLACES[ref][1])
    board.text("FRONT", 0, 20.6)
    board.line(top, 0.15, (-0.8, 23.2), (0, 24), (0.8, 23.2))
    board.line(top, 0.15, (0, 24), (0, 21.7))
    board.text("USB", 1.5, 12.2)
    board.text("FLOW", 0, -15.2)
    for i, words in enumerate(("Drone flight controller, rev 1", "License CERN-OHL-S-2.0", "Circuit follows xiao-s3-drone", "Source: " + SOURCE[0], SOURCE[1])):
        board.text(words, 0, 14.0 - 1.8 * i - (19 if i > 2 else 0), layer=bottom)


# JLCPCB counts the rotation of some parts from another start than KiCad. Worked out from the order files of xiao-s3-drone,
# which uses the same parts, and from the list in JLCKicadTools. JLCPCB's preview has the last word.
TURN = {"SOT-23": 180, "SOT-563": 180, "InvenSense_QFN-24_4x4mm_P0.5mm": 270, "PinSocket_1x07_P2.54mm_Vertical": 270}


def order_files(board):
    """What JLCPCB wants: the board as Gerber and drill files in one zip, a list of parts, and where each one goes."""
    fab, raw = HERE / "fab", OUT / "gerber"
    for folder in (fab, raw):
        folder.mkdir(parents=True, exist_ok=True)
    source = HERE / "drone.kicad_pcb"
    jobs = [("gerbers", "--layers", "F.Cu,B.Cu,F.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts", "--subtract-soldermask", "-o", f"{raw}/", source),
            ("drill", "--excellon-separate-th", "-o", f"{raw}/", source),
            ("pdf", "--mode-single", "--scale", "1", "-l", "F.Mask,F.Silkscreen,Edge.Cuts", "--black-and-white", "--drill-shape-opt", "2", "-o", HERE / "paper_1to1.pdf", source),
            ("pdf", "--mode-single", "--scale", "3", "-l", "F.Mask,F.Fab,Edge.Cuts", "-o", HERE / "parts.pdf", source)]
    with ThreadPoolExecutor() as pool:
        list(pool.map(lambda job: kicad("pcb", "export", *job), jobs))
    with zipfile.ZipFile(fab / "gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for file in sorted(raw.glob("drone*")):
            z.writestr(zipfile.ZipInfo(file.name, (2027, 1, 1, 0, 0, 0)), file.read_bytes())

    groups = {}
    for ref, part in PARTS.items():
        if part.jlc:
            groups.setdefault((part.value, part.footprint.split(":")[1], part.jlc), []).append(ref)
    with open(fab / "parts.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([("Comment", "Designator", "Footprint", "LCSC Part #"), *((v, ",".join(refs), name, jlc) for (v, name, jlc), refs in groups.items())])
    with open(fab / "positions.csv", "w", newline="", encoding="utf-8") as f:
        rows = [("Designator", "Mid X", "Mid Y", "Layer", "Rotation")]
        for ref, part in PARTS.items():
            if part.jlc:
                u, v, angle = PLACES[ref]
                v -= 7.62 if "PinSocket" in part.footprint else 0  # its origin is pin 1, JLCPCB wants the middle
                rows.append((ref, f"{100 + u:.3f}mm", f"{v - 100:.3f}mm", "Top", (angle + TURN.get(part.footprint.split(":")[1], 0)) % 360))
        csv.writer(f).writerows(rows)


def main():
    board = Board()
    board.outline()
    for ref, part in PARTS.items():
        board.place(ref, part)
    copper(board)
    labels(board)
    board.save(HERE / "drone.kicad_pcb")
    kicad("pcb", "drc", "--severity-all", "--schematic-parity", "--exit-code-violations", "-o", OUT / "drc.txt", HERE / "drone.kicad_pcb")
    order_files(board)
    print(f"{len(PARTS)} parts placed, {len(board.b.GetTracks())} tracks and vias. Board check is clean, order files are in hardware/board/fab")


if __name__ == "__main__":
    main()
