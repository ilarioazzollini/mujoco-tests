"""
Drive the TurtleBot3 with the keyboard: hold a key to move, release it to stop.

Usage: teleop.py [world.xml]    (default: the empty world)
Red dots show what the lidar sees.

W / Up      forward         A / Left    turn left
S / Down    backward        D / Right   turn right
R           reset           Esc         quit
Mouse: drag to rotate the camera, scroll to zoom.
"""

import ctypes
import sys
import time
from pathlib import Path

import glfw
import mujoco
import numpy as np
from lidar import Lidar2D

type Window = ctypes._Pointer[glfw._GLFWwindow]  # what glfw.create_window returns

DEFAULT_WORLD = Path(__file__).parents[1] / "models" / "turtlebot3" / "world.xml"

# Limits of the real TurtleBot3 Burger. To go faster, also raise the wheel
# ctrlrange in turtlebot3_burger.xml.
MAX_LINEAR = 0.22  # m/s
MAX_ANGULAR = 2.84  # rad/s

# How quickly the command ramps up and down, for smooth starts and stops.
LINEAR_ACCEL = 0.5  # m/s^2
ANGULAR_ACCEL = 8.0  # rad/s^2

WHEEL_RADIUS = 0.033  # m
WHEEL_SEPARATION = 0.16  # m

HELP = (
    "Forward / back\nTurn\nReset\nQuit",
    "W S  or  Up Down\nA D  or  Left Right\nR\nEsc",
)


def wheel_speeds(linear: float, angular: float, limit: float) -> np.ndarray:
    """Convert robot speeds (m/s, rad/s) to left and right wheel speeds (rad/s)."""
    turn = angular * WHEEL_SEPARATION / 2
    wheels = np.array([linear - turn, linear + turn]) / WHEEL_RADIUS
    # If a wheel would be too fast, slow both down so the robot keeps the same path.
    return wheels / max(1.0, np.abs(wheels).max() / limit)


def move_towards(value: float, target: float, max_change: float) -> float:
    """Move value towards target, by at most max_change."""
    return value + np.clip(target - value, -max_change, max_change)


def read_keys(window: Window) -> tuple[float, float]:
    """Return the requested (linear, angular) speed for the keys held right now."""

    def held(*keys: int) -> bool:
        return any(glfw.get_key(window, key) == glfw.PRESS for key in keys)

    forward = held(glfw.KEY_W, glfw.KEY_UP) - held(glfw.KEY_S, glfw.KEY_DOWN)
    left = held(glfw.KEY_A, glfw.KEY_LEFT) - held(glfw.KEY_D, glfw.KEY_RIGHT)
    return forward * MAX_LINEAR, left * MAX_ANGULAR


def draw_points(scene: mujoco.MjvScene, points: np.ndarray) -> None:
    """Add a small red dot to the scene for each point."""
    for point in points:
        if scene.ngeom >= scene.maxgeom:
            break
        mujoco.mjv_initGeom(
            scene.geoms[scene.ngeom],
            mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.015, 0, 0],
            pos=point,
            mat=np.eye(3).ravel(),
            rgba=[1, 0.1, 0.1, 1],
        )
        scene.ngeom += 1


def main(world: str | Path = DEFAULT_WORLD) -> None:
    """Open a window and drive the robot in the given world until it is closed."""
    model = mujoco.MjModel.from_xml_path(str(world))
    data = mujoco.MjData(model)
    lidar = Lidar2D(model)
    wheel_limit = model.actuator("tb3_wheel_left").ctrlrange[1]

    if not glfw.init():
        raise SystemExit("Could not initialise GLFW (is a display available?)")
    window = glfw.create_window(1200, 800, "TurtleBot3 teleop", None, None)
    if not window:
        glfw.terminate()
        raise SystemExit("Could not open a window")
    glfw.make_context_current(window)
    glfw.swap_interval(1)

    # The camera follows the robot, starting behind it.
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    camera.trackbodyid = model.body("tb3_base").id
    camera.azimuth, camera.elevation, camera.distance = 0, -45, 2.5

    option = mujoco.MjvOption()
    scene = mujoco.MjvScene(model, maxgeom=1000)
    context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)

    linear = angular = 0.0
    next_scan = 0.0
    ranges = points = np.empty(0)
    cursor = glfw.get_cursor_pos(window)

    def on_key(window: Window, key: int, scancode: int, action: int, mods: int) -> None:
        nonlocal linear, angular, next_scan
        if action == glfw.PRESS and key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif action == glfw.PRESS and key == glfw.KEY_R:
            mujoco.mj_resetData(model, data)
            linear = angular = next_scan = 0.0

    def on_cursor(window: Window, x: float, y: float) -> None:
        nonlocal cursor
        dx, dy = x - cursor[0], y - cursor[1]
        cursor = x, y
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            camera.azimuth -= 0.3 * dx
            camera.elevation = np.clip(camera.elevation - 0.3 * dy, -90, -5)

    def on_scroll(window: Window, dx: float, dy: float) -> None:
        camera.distance = np.clip(camera.distance * 0.9**dy, 0.4, 20)

    glfw.set_key_callback(window, on_key)
    glfw.set_cursor_pos_callback(window, on_cursor)
    glfw.set_scroll_callback(window, on_scroll)

    dt = model.opt.timestep
    last = time.perf_counter()
    pending = 0.0  # real time not simulated yet

    while not glfw.window_should_close(window):
        glfw.poll_events()
        target_linear, target_angular = read_keys(window)

        # Simulate as much time as has really passed (at most 0.1 s, after a stall).
        now = time.perf_counter()
        pending = min(pending + now - last, 0.1)
        last = now
        while pending >= dt:
            linear = move_towards(linear, target_linear, LINEAR_ACCEL * dt)
            angular = move_towards(angular, target_angular, ANGULAR_ACCEL * dt)
            data.ctrl[:] = wheel_speeds(linear, angular, wheel_limit)
            mujoco.mj_step(model, data)
            pending -= dt

            if data.time >= next_scan:
                ranges = lidar.scan(data)
                points = lidar.points(ranges)
                next_scan = data.time + 1 / lidar.rate

        viewport = mujoco.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
        mujoco.mjv_updateScene(
            model, data, option, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene
        )
        draw_points(scene, points)
        mujoco.mjr_render(viewport, scene, context)

        # Measured motion: ground speed along the robot's heading, and turn rate.
        heading = data.body("tb3_base").xmat.reshape(3, 3)[:, 0]
        x, y = data.qpos[:2]
        nearest = ranges.min(initial=np.inf)
        nearest = {np.inf: "-", -np.inf: f"< {lidar.min_range} m"}.get(
            nearest, f"{nearest:.2f} m"
        )
        status = f"{data.qvel[:3] @ heading:+.2f} m/s\n{data.qvel[5]:+.2f} rad/s\n{x:+.2f}, {y:+.2f} m\n{nearest}"
        font = mujoco.mjtFont.mjFONT_NORMAL
        mujoco.mjr_overlay(
            font, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport, *HELP, context
        )
        mujoco.mjr_overlay(
            font,
            mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
            viewport,
            "Speed\nTurn rate\nPosition\nNearest",
            status,
            context,
        )
        glfw.swap_buffers(window)

    context.free()
    glfw.terminate()


if __name__ == "__main__":
    main(*sys.argv[1:2])
