"""
Drive the TurtleBot3 with the keyboard: hold a key to move, release it to stop.

Usage: teleop.py [world.xml]    (default: the empty world)
Red dots show what the lidar sees.

W / Up      forward         A / Left    turn left
S / Down    backward        D / Right   turn right
R           reset           Esc         quit
Mouse: drag to rotate the camera, scroll to zoom.
"""

import sys
from pathlib import Path

import glfw
from robot_window import DEFAULT_WORLD, MAX_ANGULAR, MAX_LINEAR, RobotWindow


class Teleop(RobotWindow):
    """Drives the robot with the keys that are held down."""

    help = (
        ("Forward / back", "W S  or  Up Down"),
        ("Turn", "A D  or  Left Right"),
        *RobotWindow.help,
    )

    def __init__(self, world: str | Path = DEFAULT_WORLD) -> None:
        """Open the window."""
        super().__init__(world, "TurtleBot3 teleop")

    def on_frame(self) -> None:
        """Set the speed for the keys held right now."""

        def held(*keys: int) -> bool:
            return any(glfw.get_key(self.window, key) == glfw.PRESS for key in keys)

        forward = held(glfw.KEY_W, glfw.KEY_UP) - held(glfw.KEY_S, glfw.KEY_DOWN)
        left = held(glfw.KEY_A, glfw.KEY_LEFT) - held(glfw.KEY_D, glfw.KEY_RIGHT)
        self.target = forward * MAX_LINEAR, left * MAX_ANGULAR


if __name__ == "__main__":
    Teleop(*sys.argv[1:2]).run()
