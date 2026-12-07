"""
Let the Rust controller drive the TurtleBot3 to a goal point.

Usage: goto.py [x y] [--world world.xml]    (default: no goal yet, in the empty world)
Double-click the floor to choose a goal, shown as a green dot. Red dots show what the
lidar sees.

R           reset           Esc         quit
Mouse: drag to rotate the camera, scroll to zoom.
"""

import argparse
from pathlib import Path

import mujoco
import numpy as np
from robot_window import DEFAULT_WORLD, RobotWindow, draw_points
from tb3_controller import Controller


def robot_pose(data: mujoco.MjData) -> tuple[float, float, float]:
    """Return the robot's x, y (m) and heading (rad) in the world."""
    base = data.body("tb3_base")
    return base.xpos[0], base.xpos[1], np.arctan2(base.xmat[3], base.xmat[0])


class Goto(RobotWindow):
    """Lets the Rust controller drive the robot to the latest goal."""

    help = (("New goal", "Double-click the floor"), *RobotWindow.help)

    def __init__(self, world: str | Path = DEFAULT_WORLD) -> None:
        """Open the window, without a goal."""
        super().__init__(world, "TurtleBot3 goto")
        self.goal: tuple[float, float] | None = None
        self.controller: Controller | None = None

    def set_goal(self, x: float, y: float) -> None:
        """Send the robot to a point in the world (m)."""
        self.goal = x, y
        self.controller = Controller(self.goal)

    def on_floor_double_click(self, x: float, y: float) -> None:
        """Make the clicked point the new goal."""
        self.set_goal(x, y)

    def on_scan(self) -> None:
        """Ask the controller for the next speed."""
        if self.controller:
            self.target = self.controller.update(robot_pose(self.data), self.ranges)

    def draw(self, scene: mujoco.MjvScene) -> None:
        """Show the goal as a green dot."""
        if self.goal:
            point = np.array([[*self.goal, 0.0]])
            draw_points(scene, point, 0.05, (0.1, 0.8, 0.1, 1))

    def status(self) -> list[tuple[str, str]]:
        """Add the goal to the status."""
        goal = f"{self.goal[0]:+.2f}, {self.goal[1]:+.2f} m" if self.goal else "-"
        return [*super().status(), ("Goal", goal)]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Drive the TurtleBot3 to a goal.")
    parser.add_argument("goal", type=float, nargs="*", help="x and y, in metres")
    parser.add_argument("--world", type=Path, default=DEFAULT_WORLD)
    args = parser.parse_args()
    if len(args.goal) not in (0, 2):
        parser.error("the goal needs both x and y")

    goto = Goto(args.world)
    if args.goal:
        goto.set_goal(*args.goal)
    goto.run()
