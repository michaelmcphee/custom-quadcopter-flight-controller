"""Setup check: the simulator installs, loads the drone model and behaves as documented in CLAUDE.md."""
from pathlib import Path

import mujoco
import numpy as np
import pytest

SCENE = Path(__file__).parents[1] / "sim" / "models" / "bitcraze_crazyflie_2" / "scene.xml"


@pytest.fixture
def sim():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("hover").id)
    data.qpos[2] = 1.0  # m, clear of the floor
    return model, data


def test_mass(sim):
    model, _ = sim
    assert model.body("cf2").mass[0] == pytest.approx(0.027)


def test_hover_thrust_balances_weight(sim):
    model, data = sim
    data.ctrl[0] = model.body("cf2").mass[0] * -model.opt.gravity[2]
    while data.time < 1.0:
        mujoco.mj_step(model, data)
    assert data.qpos[2] == pytest.approx(1.0, abs=1e-3)


def test_falls_without_thrust(sim):
    model, data = sim
    data.ctrl[:] = 0
    while data.time < 0.2:
        mujoco.mj_step(model, data)
    assert data.qpos[2] == pytest.approx(1.0 - 0.5 * 9.81 * 0.2**2, abs=0.01)


def test_stock_moment_authority_is_a_placeholder(sim):
    """Records the trap in CLAUDE.md: full roll command gives under 1 rad/s^2, with a negative sign."""
    model, data = sim
    data.ctrl[1] = 1.0
    mujoco.mj_forward(model, data)
    assert -1.0 < data.qacc[3] < 0.0
    assert np.allclose(data.qacc[4:6], 0, atol=1e-6)
