"""Wind and rotor drag. SI units. World frame: x forward, y left, z up."""
from dataclasses import dataclass

import numpy as np

from control.params import QuadParams


@dataclass(frozen=True)
class Wind:
    """Steady wind plus gusts. All values are ESTIMATES of a draughty room, not measurements.

    Each gust axis is white noise through a first-order lag (a Gauss-Markov process).
    """
    mean: tuple[float, float, float] = (1.0, 0.5, 0.0)  # m/s
    gust: tuple[float, float, float] = (0.5, 0.5, 0.25)  # m/s, standard deviation
    gust_time: float = 1.0  # s, how long a gust lasts

    def series(self, steps: int, dt: float, seed: int) -> np.ndarray:
        """Wind velocity at every step. Depends only on the seed, never on the controller."""
        # A stream of its own, so the wind does not depend on how the sensor noise is drawn.
        noise = np.random.default_rng([seed, 1]).normal(size=(steps, 3))
        keep = np.exp(-dt / self.gust_time)
        x = noise.copy()
        for k in range(1, steps):  # exact discrete form, starts at its steady spread
            x[k] = keep * x[k - 1] + np.sqrt(1 - keep**2) * noise[k]
        return np.array(self.mean) + np.array(self.gust) * x


def drag_force(p: QuadParams, body_to_world: np.ndarray, vel: np.ndarray, wind: np.ndarray) -> np.ndarray:
    """Force in the world frame, N. Linear in air speed, with coefficients along the body axes."""
    return body_to_world @ (np.array(p.drag) * (body_to_world.T @ (wind - vel)))
