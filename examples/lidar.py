"""
A simulated 2D lidar for the TurtleBot3, using MuJoCo ray casting.

Typical use:

    lidar = Lidar2D(model)
    ranges = lidar.scan(data)      # distances in metres, one per angle in lidar.angles
    points = lidar.points(ranges)  # where that scan hit, in world coordinates
"""

import mujoco
import numpy as np


class Lidar2D:
    """Defaults match the TurtleBot3 Burger lidar (LDS-01) in the ROBOTIS Gazebo model."""

    def __init__(
        self,
        model: mujoco.MjModel,
        body: str = "tb3_base",
        # Lidar position on the robot, m.
        offset: tuple[float, float, float] = (-0.032, 0.0, 0.182),
        num_rays: int = 360,
        min_range: float = 0.12,  # m
        max_range: float = 3.5,  # m
        noise: float = 0.01,  # standard deviation, m
        rate: float = 5.0,  # scans per second, for the caller to respect
        seed: int | None = None,
    ) -> None:
        """Set up a lidar mounted at `offset` on `body`."""
        self.model = model
        self.body_id = model.body(body).id
        self.offset = np.array(offset)
        self.min_range = min_range
        self.max_range = max_range
        self.noise = noise
        self.rate = rate
        self.rng = np.random.default_rng(seed)

        # 0 is straight ahead; angles grow counterclockwise (to the left).
        self.angles = np.arange(num_rays) * 2 * np.pi / num_rays
        self._rays = np.column_stack(
            [np.cos(self.angles), np.sin(self.angles), np.zeros(num_rays)]
        )
        self._origin = np.zeros(3)
        self._directions = self._rays

    def scan(self, data: mujoco.MjData) -> np.ndarray:
        """Return one distance per angle: inf if nothing is in range, -inf if too close."""
        rotation = data.xmat[self.body_id].reshape(3, 3)
        self._origin = data.xpos[self.body_id] + rotation @ self.offset
        self._directions = self._rays @ rotation.T

        n = len(self.angles)
        ranges = np.zeros(n)
        geom_ids = np.zeros(n, dtype=np.int32)
        # Rays ignore the robot's own body. Leave some margin past max_range for noise.
        mujoco.mj_multiRay(
            self.model, data, self._origin, self._directions.ravel(), None, True, self.body_id,
            geom_ids, ranges, None, n, self.max_range + 5 * self.noise,
        )  # fmt: skip

        missed = geom_ids < 0
        ranges += self.rng.normal(0, self.noise, n)
        ranges[ranges < self.min_range] = -np.inf
        ranges[missed | (ranges > self.max_range)] = np.inf
        return ranges

    def points(self, ranges: np.ndarray) -> np.ndarray:
        """Return the valid hits of the latest scan as an (N, 3) array of world positions."""
        hit = np.isfinite(ranges)
        return self._origin + ranges[hit, None] * self._directions[hit]
