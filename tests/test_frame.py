"""The printed frame, checked on the STL file that goes to the printer, against the parts in sim/parts.py.

Millimetres and grams. Body axes: x forward, y left, z up, z = 0 level with the top of the arms.
"""
import numpy as np
import pytest

from sim.parts import BORE, CORNERS, GRIP_TOP, HOLES, LEG, PARTS, read_stl

PLA = 1.24e-3  # g/mm^3, Prusament PLA datasheet
MOTOR_R = PARTS["motor 1"][2][0] / 2
# Bought parts that must not touch the frame. The others are wires, screws and solder, or sit in the frame on purpose.
CLEAR = ("battery", "flow sensor", "circuit board", "ESP32", "IMU", "5 V supply")


def cross(a, b):
    """The z part of the cross product, for points seen from above."""
    return a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]


def inside(mesh, points) -> np.ndarray:
    """True for every point inside the solid: a line straight up from it crosses the surface an odd number of times."""
    points = np.atleast_2d(points) + [1.3e-4, 2.7e-4, 0]  # off any edge that lies on a round number
    a, b, c = mesh.transpose(1, 0, 2)
    area = cross(b - a, c - a)
    a, b, c, area = (v[np.abs(area) > 1e-9] for v in (a, b, c, area))
    result = np.empty(len(points), bool)
    for i, p in enumerate(points):
        u = cross(b - p, c - p) / area
        v = cross(c - p, a - p) / area
        hit = (u >= 0) & (v >= 0) & (u + v <= 1)
        height = u * a[:, 2] + v * b[:, 2] + (1 - u - v) * c[:, 2]
        result[i] = np.count_nonzero(hit & (height > p[2])) % 2
    return result


def volume(mesh) -> float:
    a, b, c = mesh.transpose(1, 0, 2)
    return float(np.einsum("ij,ij->", a, np.cross(b, c)) / 6)


def ring(x, y, r, heights, n=24):
    angle = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.array([(x + r * np.cos(t), y + r * np.sin(t), z) for z in heights for t in angle])


def grid(name, step=2.0, shrink=0.1):
    """Points that fill the box of a part, a hair inside its surface."""
    _, centre, size, _ = PARTS[name]
    axes = [np.linspace(c - s / 2 + shrink, c + s / 2 - shrink, max(2, int(s / step) + 1)) for c, s in zip(centre, size)]
    return np.stack(np.meshgrid(*axes), -1).reshape(-1, 3)


@pytest.fixture(scope="module")
def frame():
    return read_stl()


def test_inside_and_volume_on_a_known_box():
    """The box runs from 0 to (1, 2, 3)."""
    q = [((0, 0, 0), (0, 2, 0), (1, 2, 0), (1, 0, 0)), ((0, 0, 3), (1, 0, 3), (1, 2, 3), (0, 2, 3)),
         ((0, 0, 0), (1, 0, 0), (1, 0, 3), (0, 0, 3)), ((0, 2, 0), (0, 2, 3), (1, 2, 3), (1, 2, 0)),
         ((0, 0, 0), (0, 0, 3), (0, 2, 3), (0, 2, 0)), ((1, 0, 0), (1, 2, 0), (1, 2, 3), (1, 0, 3))]
    box = np.array([t for a, b, c, d in q for t in ((a, b, c), (a, c, d))], float)
    assert volume(box) == pytest.approx(6)
    assert inside(box, [(0.5, 1, 1.5), (0.5, 1, 3.5), (0.5, 1, -0.5), (1.5, 1, 1.5)]).tolist() == [True, False, False, False]


def test_surface_is_closed(frame):
    """Every edge belongs to two triangles that run along it in opposite directions, or a slicer has to guess."""
    corners = np.unique(np.round(frame.reshape(-1, 3), 4), axis=0, return_inverse=True)[1].reshape(-1, 3)
    edges = np.concatenate([corners[:, [0, 1]], corners[:, [1, 2]], corners[:, [2, 0]]])
    edges = edges[edges[:, 0] != edges[:, 1]]
    there, back = (sorted(map(tuple, e.tolist())) for e in (edges, edges[:, ::-1]))
    assert there == back
    assert volume(frame) > 0


def test_weight_matches_the_parts_list(frame):
    """The walls are so thin that the slicer fills them completely, so solid plastic is the right weight."""
    grams, centre, _, _ = PARTS["printed frame"]
    assert grams <= 18
    assert grams == pytest.approx(PLA * volume(frame), rel=0.03)
    six_volumes = np.einsum("ij,ij->i", frame[:, 0], np.cross(frame[:, 1], frame[:, 2]))
    assert np.allclose(six_volumes @ frame.sum(1) / 4 / six_volumes.sum(), centre, atol=0.2)


def test_motor_hole_is_the_one_in_the_parts_list(frame):
    """Fails after a change of BORE until hardware/frame/frame.py has written a new frame.stl."""
    for x, y in CORNERS:
        assert not inside(frame, ring(x, y, BORE / 2 - 0.02, (3, 8))).any()
        assert inside(frame, ring(x, y, BORE / 2 + 0.02, (3, 8))).mean() > 0.7  # apart from the slit


def test_motors_fit_and_are_held(frame):
    for x, y in CORNERS:
        assert not inside(frame, ring(x, y, MOTOR_R - 0.3, (0, 6, GRIP_TOP))).any()  # the bore is empty
        assert inside(frame, ring(x, y, MOTOR_R + 0.6, (1, 6, GRIP_TOP - 1))).mean() > 0.7  # and has a wall, apart from the slit


def test_board_screws_cut_into_the_posts(frame):
    """M3 screws cut their own thread in a 2.8 mm hole, so there are no nuts. 6 mm of thread at least.

    An M3 x 12 that stops 0.5 mm above the board ends at z = -6.5. The posts end at 1, with 3 mm of foam up to the board.
    """
    for x, y in ((HOLES, HOLES), (-HOLES, HOLES), (-HOLES, -HOLES), (HOLES, -HOLES)):
        assert not inside(frame, ring(x, y, 1.3, np.arange(-7, 6, 0.5))).any()
        assert inside(frame, ring(x, y, 2.2, np.arange(-5.5, 1, 0.5))).all()
        assert not inside(frame, ring(x, y, 2.2, (1.1, 2.5, 3.9))).any()  # room for the foam


@pytest.mark.parametrize("name", CLEAR)
def test_bought_parts_do_not_touch_the_frame(name, frame):
    assert not inside(frame, grid(name)).any()


def test_flow_sensor_sees_the_floor(frame):
    points = grid("flow sensor")
    points[:, 2] = np.linspace(LEG, PARTS["flow sensor"][1][2], len(points))
    assert not inside(frame, points).any()


def test_stands_on_its_legs_and_stays_below_the_propellers(frame):
    assert frame[..., 2].min() == pytest.approx(LEG, abs=0.05)
    blade_bottom = PARTS["propeller 1"][1][2] - PARTS["propeller 1"][2][2] / 2
    assert frame[..., 2].max() <= blade_bottom - 2
    lowest = min(PARTS[n][1][2] - PARTS[n][2][2] / 2 for n in CLEAR)
    assert lowest >= LEG + 2  # nothing we bought touches the floor first
