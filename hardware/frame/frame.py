"""The three prints: drone frame, motor fit gauge, and thrust stand for the motor test. Writes the files next to it.

Run from the repo root, in the CAD environment (set up as in docs/DESIGN.md, Frame):  python hardware/frame/frame.py
Then check the result in the normal environment:  python -m pytest -q tests/test_frame.py

Millimetres. Frame axes: x forward, y left, z up, z = 0 level with the top of the arms. The origin is the middle
of the four motors. Sizes that other code needs, such as the motor hole BORE, come from sim/parts.py.
Every part lies on the print bed as drawn, and needs no supports.
"""
import sys
from math import sqrt
from pathlib import Path

from build123d import (Align, Axis, Circle, Cylinder, FontStyle, Plane, Polygon, Pos, Rectangle, RectangleRounded, Rot,
                       Text, Vector, export_step, export_stl, extrude, mirror, revolve)

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parents[1]))
from sim.parts import BORE, GRIP, GRIP_TOP, HOLES, LEG, PARTS, PROP, M  # noqa: E402

PLA = 1.24e-3  # g/mm^3
Q = sqrt(0.5)
MOTOR_LENGTH = PARTS["motor 1"][2][2]
BATTERY_WIDTH = PARTS["battery"][2][0]
SENSOR_LENGTH, SENSOR_WIDTH = PARTS["flow sensor"][2][:2]
BOARD = PARTS["circuit board"][1][2] - PARTS["circuit board"][2][2] / 2  # underside of the board

# Frame
WEB, THIN = 1.2, 0.9  # walls of the arms and the battery bay, and of the smaller parts
FLOOR, ROOF, LID = 0.8, 1.0, 1.0  # floor under arms and battery, roof over the battery, lids on the arm roots
SEAT = -2.0  # bottom of the motors
CEILING = -2.0  # top of the battery, and of the foam tape on the flow sensor
FOAM = 3.0  # soft foam ring between post and board, keeps motor vibration away from the IMU
PILOT = 2.8  # M3 screws cut their own thread in this hole
SLIT, WIRES = 1.6, 5.0  # slit that lets a grip open, and the wider window for the motor wires below it


def outline(*points):
    return Polygon(*points, align=None)


def prism(shape, low, high):
    """A flat shape in x and y, filled from one height to another."""
    return extrude(Pos(0, 0, low) * shape, high - low, dir=(0, 0, 1))


def turned(*points):
    """Solid of revolution about z from points (radius, height)."""
    return revolve(Plane.XZ * outline(*points), Axis.Z)


def wall(points, width):
    """A wall seen from above, along a line of points, with sharp corners and square ends."""
    points = [Vector(*p) for p in points]
    along = [(b - a).normalized() for a, b in zip(points, points[1:])]
    sides = []
    for p, before, after in zip(points, along[:1] + along, along + along[-1:]):
        normal = (before + after).normalized().rotate(Axis.Z, 90)
        sides.append(normal * (width / 2 / normal.dot(before.rotate(Axis.Z, 90))))
    edge = [p + s for p, s in zip(points, sides)] + [p - s for p, s in reversed(list(zip(points, sides)))]
    return outline(*[(p.X, p.Y) for p in edge])


def left_right(shape):
    return shape + mirror(shape, Plane.XZ)


def four(shape):
    """The same shape in all four quarters."""
    half = left_right(shape)
    return half + mirror(half, Plane.YZ)


def grip_hole(bore, bottom, top):
    """Hole for a motor: seat, 2 mm of slack where the arms make the grip stiff, tight part, and a wider mouth."""
    r = bore / 2
    return [(r + 0.15, bottom), (r + 0.15, bottom + 1.85), (r, bottom + 2), (r, top - 0.6), (r + 0.4, top + 0.1), (0, top + 0.1)]


def frame():
    bay = BATTERY_WIDTH / 2 + 0.5  # half the inside of the battery bay
    bay_wall = bay + WEB / 2
    side, spread = BORE / 2 + 0.05, 2.5  # half the distance between the two walls of an arm, at the grip and at the screw
    # The two walls of one arm: from the grip, past the board screw, to the battery bay
    outer = [(M - side * Q, M + side * Q), (HOLES - spread * Q, HOLES + spread * Q), (bay_wall, HOLES + spread * Q)]
    inner = [(M + side * Q, M - side * Q), (HOLES + spread * Q, HOLES - spread * Q), (bay_wall, 12.6)]

    def inner_wall_y(x):
        (x1, y1), (x0, y0) = inner[:2]
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0)

    back = -(bay + WEB + SENSOR_LENGTH + 0.6 + THIN / 2)  # middle of the back wall, 0.3 mm of air on both sides of the sensor
    front = 30.5  # middle of the front wall, which carries the antenna
    stub = SENSOR_WIDTH / 2 + 0.3 + THIN / 2

    body = prism(four(wall(outer, WEB) + wall(inner, WEB)), LEG, 0)
    # Floors join the two walls of an arm, so they do not fold. Lids close the arm roots, which a landing bends most.
    body += prism(four(outline(*outer, *reversed(inner))), LEG, LEG + FLOOR)
    body += prism(four(outline(*outer[1:], *reversed(inner[1:]))), -LID, 0)
    # The battery bay is a closed tube. Open walls twist far too easily when one foot lands first.
    body += prism(Pos(bay_wall, 0) * Rectangle(WEB, 48) + Pos(-bay_wall, 0) * Rectangle(WEB, 48), LEG, 0)
    body += prism(Rectangle(2 * (bay + WEB), 48), LEG, LEG + FLOOR)
    body += prism(Rectangle(2 * (bay + WEB), 48), CEILING, CEILING + ROOF)
    # Front and back wall tie two arms together. Four stubs keep the flow sensor from sliding sideways.
    body += prism(Pos(front, 0) * Rectangle(THIN, 2 * inner_wall_y(front)), LEG, -1.2)
    body += prism(Pos(back, 0) * Rectangle(THIN, 2 * inner_wall_y(-back)), LEG, -1.2)
    body += prism(left_right(Pos(-bay - WEB - 1.5, stub) * Rectangle(3, THIN) + Pos(back + 1.5, stub) * Rectangle(3, THIN)), LEG, CEILING)
    # Two shelves. The flow sensor sticks under them with foam tape, lenses down.
    length = THIN / 2 - back - bay_wall
    body += prism(left_right(Pos(-bay_wall - length / 2, 6.75) * Rectangle(length, 5.5)), CEILING, CEILING + 0.8)
    # Posts for the board go down to the bed, which also ties the arm walls together. The grips are the legs.
    body += prism(four(Pos(HOLES, HOLES) * Circle(3)), LEG, BOARD - FOAM)
    body += prism(four(Pos(M, M) * Circle(GRIP)), LEG, GRIP_TOP)

    # Inside a grip, from the floor up: hollow leg, cone, seat for the motor, then the hole that holds it
    leg = BORE / 2 + 0.4
    motor = turned((0, LEG - 1), (leg, LEG - 1), (leg, SEAT - 1.15), (BORE / 2 - 0.75, SEAT), *grip_hole(BORE, SEAT, GRIP_TOP))
    # Slit towards the middle. The foot below it stays a closed ring, because a landing would tear an open one.
    w, s, step = WIRES / 2, SLIT / 2, -5.6
    slot = outline((-w, LEG + 2), (w, LEG + 2), (w, step), (s, step + w - s), (s, GRIP_TOP + 1), (-s, GRIP_TOP + 1), (-s, step + w - s), (-w, step))
    inward = Plane(origin=(0, 0, 0), x_dir=(1, -1, 0), z_dir=(-1, -1, 0))
    body -= four(Pos(M, M) * (motor + extrude(inward * slot, GRIP + 1)))
    body -= four(Pos(HOLES, HOLES) * Cylinder(PILOT / 2, 60))
    # Two holes to tie the antenna cable down, clear of the propellers
    body -= left_right(Pos(front, 19, -4.5) * Rot(0, 90, 0) * Cylinder(1.1, 3))
    return body


def fit_gauge():
    """Three grips like the ones on the frame. Push a motor into each and set BORE to the one that holds it best."""
    base, top = 2.0, 2.0 + GRIP_TOP - SEAT
    body = prism(Pos(0, -3.5) * RectangleRounded(49, 22, 3), 0, base)
    for x, bore in ((-17, 8.4), (0, 8.5), (17, 8.6)):
        body += prism(Pos(x, 0) * Circle(bore / 2 + GRIP - BORE / 2), base, top)
        push_out = bore / 2 - 0.75  # hole in the base, to push the motor out again
        body -= Pos(x, 0) * turned((0, -1), (push_out, -1), (push_out, base), *grip_hole(bore, base, top))
        body -= prism(Pos(x, 4) * Rectangle(SLIT, 8), base, top + 1)
        body += prism(Pos(x, -12.6) * Text(f"{bore}", 7, font="Arial", font_style=FontStyle.BOLD, align=(Align.CENTER, Align.MIN)), base, base + 0.6)
    return body


def thrust_stand():
    """Holds one motor upside down over a kitchen scale. Drawn as it prints, so turn it over to use it.

    The propeller blows up and away from the scale, so its thrust pushes the stand down and the reading rises.
    Blowing down would push air onto the scale and hide part of the thrust.
    """
    height, web = 104, 1.8
    leg = PROP / 2 + 9  # the legs stand 9 mm outside the propeller
    r = (PARTS["motor 1"][2][0] + 0.2) / 2  # 0.2 mm of slack, closed by the cable tie
    outside = r + 1.6

    # One arm with its leg and foot, along y. The foot is wide enough to tape down.
    arm = prism(Pos(0, (leg + web + 8) / 2) * Rectangle(web, leg + web + 8), 0, 12)
    arm += prism(Pos(0, leg + web / 2) * Rectangle(14, web) + Pos(0, leg + web + 4) * Rectangle(web, 8), 0, height)
    foot = outline((leg, height - 15), (leg + web, height - 15), (leg + web + 13.4, height - 1.6), (leg + web + 13.4, height), (leg, height))
    arm += extrude(Plane.YZ * foot, 7, both=True)
    body = arm + Rot(0, 0, 120) * arm + Rot(0, 0, 240) * arm + prism(Circle(outside), 0, MOTOR_LENGTH + 1)

    # The motor goes in from the bed side onto a closed ledge. Thrust pulls it against that ledge, not out of the holder.
    end = MOTOR_LENGTH
    body -= turned((0, -0.1), (r + 0.5, -0.1), (r, 0.5), (r, end), (r - 0.8, end + 0.8), (r - 0.8, end + 2), (0, end + 2))
    # Slit, and a groove for a 2.5 mm cable tie that closes it
    body -= prism(Pos(0, -5) * Rectangle(2, 10), -1, end + 3)
    body -= turned((outside - 0.6, 13.4), (outside + 1, 13.4), (outside + 1, 17), (outside - 0.6, 16.4))
    # Tie the motor wires to an arm here, so that the supply leads cannot tug on the motor
    for y in (18, 28):
        body -= Pos(0, y, 6) * Rot(0, 90, 0) * Cylinder(1.8, 4)
    return body


def main():
    for make in (frame, fit_gauge, thrust_stand):
        part = make()
        solids = part.solids()
        assert len(solids) == 1 and solids[0].is_valid, f"{make.__name__}: {len(solids)} solids"
        export_stl(solids[0], str(HERE / f"{make.__name__}.stl"), tolerance=0.01, angular_tolerance=0.15)
        size = solids[0].bounding_box().size
        print(f"{make.__name__}: {PLA * solids[0].volume:.1f} g if solid PLA, {size.X:.1f} x {size.Y:.1f} x {size.Z:.1f} mm")
        if make is frame:
            export_step(solids[0], str(HERE / "frame.step"))


if __name__ == "__main__":
    main()
