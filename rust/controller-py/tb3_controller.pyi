"""Types of the Rust module, for ty and editors. Keep in step with src/lib.rs."""

import numpy as np
from numpy.typing import NDArray

class Controller:
    """Drives the robot to a goal point."""

    def __new__(cls, goal: tuple[float, float]) -> Controller:
        """Set the goal position (x, y) in world coordinates, in metres."""

    def update(
        self, pose: tuple[float, float, float], scan: NDArray[np.float64]
    ) -> tuple[float, float]:
        """Return the next (linear, angular) speed for a pose (x, y, heading) and lidar scan."""
