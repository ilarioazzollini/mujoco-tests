"""
The window and simulation loop that teleop.py and goto.py share.

R           reset           Esc         quit
Mouse: drag to rotate the camera, scroll to zoom.
"""

import ctypes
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

DOUBLE_CLICK = 0.3  # longest time between the two clicks, s


def wheel_speeds(linear: float, angular: float, limit: float) -> np.ndarray:
    """Convert robot speeds (m/s, rad/s) to left and right wheel speeds (rad/s)."""
    turn = angular * WHEEL_SEPARATION / 2
    wheels = np.array([linear - turn, linear + turn]) / WHEEL_RADIUS
    # If a wheel would be too fast, slow both down so the robot keeps the same path.
    return wheels / max(1.0, np.abs(wheels).max() / limit)


def move_towards(value: float, target: float, max_change: float) -> float:
    """Move value towards target, by at most max_change."""
    return value + np.clip(target - value, -max_change, max_change)


def draw_points(
    scene: mujoco.MjvScene,
    points: np.ndarray,
    radius: float = 0.015,
    rgba: tuple[float, float, float, float] = (1, 0.1, 0.1, 1),
) -> None:
    """Add a dot to the scene for each point, small and red by default."""
    for point in points:
        if scene.ngeom >= scene.maxgeom:
            break
        mujoco.mjv_initGeom(
            scene.geoms[scene.ngeom],
            mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[radius, 0, 0],
            pos=point,
            mat=np.eye(3).ravel(),
            rgba=rgba,
        )
        scene.ngeom += 1


class RobotWindow:
    """
    Simulates the TurtleBot3 in a window, with lidar hits drawn as red dots.

    Subclasses drive the robot by setting `target` in one of the `on_` methods.
    """

    # Keys and what they do, shown in the top left corner.
    help = (("Reset", "R"), ("Quit", "Esc"))

    def __init__(self, world: str | Path, title: str) -> None:
        """Load the world and open the window."""
        self.model = mujoco.MjModel.from_xml_path(str(world))
        self.data = mujoco.MjData(self.model)
        self.lidar = Lidar2D(self.model)
        self.ranges = np.empty(0)
        self._hits = np.empty((0, 3))  # where the latest scan hit, in the world
        self.target = (0.0, 0.0)  # requested linear (m/s) and angular (rad/s) speed
        self._linear = self._angular = 0.0  # the same, after ramping
        self._next_scan = 0.0

        if not glfw.init():
            raise SystemExit("Could not initialise GLFW (is a display available?)")
        self.window = glfw.create_window(1200, 800, title, None, None)
        if not self.window:
            glfw.terminate()
            raise SystemExit("Could not open a window")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)

        # The camera follows the robot, starting behind it.
        self._camera = mujoco.MjvCamera()
        self._camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self._camera.trackbodyid = self.model.body("tb3_base").id
        self._camera.azimuth, self._camera.elevation = 0, -45
        self._camera.distance = 2.5

        self._option = mujoco.MjvOption()
        self._scene = mujoco.MjvScene(self.model, maxgeom=1000)
        self._context = mujoco.MjrContext(
            self.model, mujoco.mjtFontScale.mjFONTSCALE_150
        )

        self._cursor = glfw.get_cursor_pos(self.window)
        self._last_click = -np.inf
        glfw.set_key_callback(self.window, self._on_key)
        glfw.set_cursor_pos_callback(self.window, self._on_cursor)
        glfw.set_mouse_button_callback(self.window, self._on_mouse_button)
        glfw.set_scroll_callback(self.window, self._on_scroll)

    def on_frame(self) -> None:
        """Run before every frame."""

    def on_scan(self) -> None:
        """Run after every lidar scan, which is in `ranges`."""

    def on_floor_double_click(self, x: float, y: float) -> None:
        """Run when the floor is double-clicked, with the position in the world (m)."""

    def draw(self, scene: mujoco.MjvScene) -> None:
        """Add things to the scene."""

    def status(self) -> list[tuple[str, str]]:
        """Return the labels and values shown in the bottom left corner."""
        # Measured motion: ground speed along the robot's heading, and turn rate.
        heading = self.data.body("tb3_base").xmat.reshape(3, 3)[:, 0]
        x, y = self.data.qpos[:2]
        nearest = self.ranges.min(initial=np.inf)
        nearest = {np.inf: "-", -np.inf: f"< {self.lidar.min_range} m"}.get(
            nearest, f"{nearest:.2f} m"
        )
        return [
            ("Speed", f"{self.data.qvel[:3] @ heading:+.2f} m/s"),
            ("Turn rate", f"{self.data.qvel[5]:+.2f} rad/s"),
            ("Position", f"{x:+.2f}, {y:+.2f} m"),
            ("Nearest", nearest),
        ]

    def run(self) -> None:
        """Simulate in real time until the window is closed."""
        last = time.perf_counter()
        pending = 0.0  # real time not simulated yet

        while not glfw.window_should_close(self.window):
            glfw.poll_events()
            self.on_frame()

            # Simulate as much time as has really passed (at most 0.1 s, after a stall).
            now = time.perf_counter()
            pending = min(pending + now - last, 0.1)
            last = now
            while pending >= self.model.opt.timestep:
                self._step()
                pending -= self.model.opt.timestep

            self._render()
            glfw.swap_buffers(self.window)

        self._context.free()
        glfw.terminate()

    def _step(self) -> None:
        dt = self.model.opt.timestep
        linear = np.clip(self.target[0], -MAX_LINEAR, MAX_LINEAR)
        angular = np.clip(self.target[1], -MAX_ANGULAR, MAX_ANGULAR)
        self._linear = move_towards(self._linear, linear, LINEAR_ACCEL * dt)
        self._angular = move_towards(self._angular, angular, ANGULAR_ACCEL * dt)
        wheel_limit = self.model.actuator("tb3_wheel_left").ctrlrange[1]
        self.data.ctrl[:] = wheel_speeds(self._linear, self._angular, wheel_limit)
        mujoco.mj_step(self.model, self.data)

        if self.data.time >= self._next_scan:
            self.ranges = self.lidar.scan(self.data)
            self._hits = self.lidar.points(self.ranges)
            self._next_scan = self.data.time + 1 / self.lidar.rate
            self.on_scan()

    def _render(self) -> None:
        viewport = mujoco.MjrRect(0, 0, *glfw.get_framebuffer_size(self.window))
        mujoco.mjv_updateScene(
            self.model,
            self.data,
            self._option,
            None,
            self._camera,
            mujoco.mjtCatBit.mjCAT_ALL,
            self._scene,
        )
        draw_points(self._scene, self._hits)
        self.draw(self._scene)
        mujoco.mjr_render(viewport, self._scene, self._context)

        for corner, rows in (
            (mujoco.mjtGridPos.mjGRID_TOPLEFT, self.help),
            (mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, self.status()),
        ):
            labels, values = ("\n".join(column) for column in zip(*rows, strict=True))
            font = mujoco.mjtFont.mjFONT_NORMAL
            mujoco.mjr_overlay(font, corner, viewport, labels, values, self._context)

    def _floor_point(self, cursor: tuple[float, float]) -> np.ndarray | None:
        """Return the point on the floor under the cursor, or None if it isn't there."""
        width, height = glfw.get_window_size(self.window)
        point = np.zeros(3)
        geom, flex, skin = (np.full((1, 1), -1, dtype=np.int32) for _ in range(3))
        mujoco.mjv_select(
            self.model,
            self.data,
            self._option,
            width / height,
            cursor[0] / width,
            1 - cursor[1] / height,
            self._scene,
            point,
            geom,
            flex,
            skin,
        )
        geom_id = geom.item()
        plane = mujoco.mjtGeom.mjGEOM_PLANE
        on_floor = geom_id >= 0 and self.model.geom_type[geom_id] == plane
        return point if on_floor else None

    def _on_key(
        self, window: Window, key: int, scancode: int, action: int, mods: int
    ) -> None:
        if action == glfw.PRESS and key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif action == glfw.PRESS and key == glfw.KEY_R:
            mujoco.mj_resetData(self.model, self.data)
            self.target = (0.0, 0.0)
            self._linear = self._angular = self._next_scan = 0.0

    def _on_cursor(self, window: Window, x: float, y: float) -> None:
        dx, dy = x - self._cursor[0], y - self._cursor[1]
        self._cursor = x, y
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            self._camera.azimuth -= 0.3 * dx
            self._camera.elevation = np.clip(self._camera.elevation - 0.3 * dy, -90, -5)

    def _on_mouse_button(
        self, window: Window, button: int, action: int, mods: int
    ) -> None:
        if button != glfw.MOUSE_BUTTON_LEFT or action != glfw.PRESS:
            return
        now = time.perf_counter()
        if now - self._last_click > DOUBLE_CLICK:
            self._last_click = now
            return
        self._last_click = -np.inf
        point = self._floor_point(glfw.get_cursor_pos(window))
        if point is not None:
            self.on_floor_double_click(float(point[0]), float(point[1]))

    def _on_scroll(self, window: Window, dx: float, dy: float) -> None:
        self._camera.distance = np.clip(self._camera.distance * 0.9**dy, 0.4, 20)
