"""Our four-motor model: weight balance, torque signs and sizes, motor lag."""
import mujoco
import numpy as np
import pytest

from control.params import OWN_DRONE as P
from control.params import GRAVITY
from sim.parts import GRIP, M
from sim.plant import REST_HEIGHT, build_model


def fresh(motors):
    model = build_model()
    data = mujoco.MjData(model)
    data.qpos[2] = 1.0
    data.ctrl[:] = data.act[:] = motors
    mujoco.mj_forward(model, data)
    return model, data


def test_parameters_reach_the_model():
    model = build_model()
    assert model.body("quad").mass[0] == pytest.approx(P.mass)
    assert sorted(model.body("quad").inertia) == pytest.approx(sorted(P.inertia))


def test_drone_stands_on_its_legs():
    """The lowest visible part touches the floor at REST_HEIGHT, and the drone stays there."""
    model, data = fresh(0.0)
    lowest = []
    for g in (g for g in map(model.geom, range(model.ngeom)) if g.group[0] == 2):
        if g.type[0] == mujoco.mjtGeom.mjGEOM_MESH:  # the frame. MuJoCo moves and turns its corners, so turn them back
            corners = model.mesh_vert @ data.geom_xmat[g.id].reshape(3, 3).T + data.geom_xpos[g.id] - data.qpos[:3]
            lowest.append(corners[:, 2].min())
            assert np.allclose(np.abs(corners[:, :2]).max(0), (M + GRIP) / 1000, atol=1e-4)
        else:
            lowest.append(g.pos[2] - (g.size[1] if g.type[0] == mujoco.mjtGeom.mjGEOM_CYLINDER else g.size[2]))
    assert REST_HEIGHT + min(lowest) == pytest.approx(0, abs=1e-4)
    data.qpos[2] = REST_HEIGHT
    while data.time < 1.0:
        mujoco.mj_step(model, data)
    assert data.qpos[2] == pytest.approx(REST_HEIGHT, abs=1e-3)


def test_hover_thrust_balances_weight():
    model, data = fresh(P.hover_thrust)
    while data.time < 1.0:
        mujoco.mj_step(model, data)
    assert data.qpos[2] == pytest.approx(1.0, abs=1e-3)
    assert np.allclose(data.qvel, 0, atol=1e-3)


def test_thrust_to_weight_leaves_margin():
    assert 4 * P.thrust_max / (P.mass * GRAVITY) > 1.5


@pytest.mark.parametrize("axis, raised", [(0, (2, 3)), (1, (1, 2)), (2, (1, 3))])
def test_sign_and_size_of_roll_pitch_yaw(axis, raised):
    """Left motors up: +roll. Back motors up: +pitch (nose down). M2 and M4 up: +yaw."""
    df = 0.01
    motors = np.full(4, P.hover_thrust)
    motors[list(raised)] += df
    motors[[i for i in range(4) if i not in raised]] -= df
    _, data = fresh(motors)
    lever = P.torque_per_thrust if axis == 2 else P.arm / np.sqrt(2)
    expected = np.zeros(3)
    expected[axis] = 4 * df * lever / P.inertia[axis]
    assert np.allclose(data.qacc[3:6], expected, rtol=1e-3, atol=1e-2)


def test_motor_lag_reaches_63_percent_after_one_time_constant():
    model, data = fresh(0.0)
    data.ctrl[:] = 0.1
    for _ in range(round(P.motor_tau / model.opt.timestep)):
        mujoco.mj_step(model, data)
    assert np.allclose(data.act, 0.1 * (1 - np.exp(-1)), rtol=0.01)
