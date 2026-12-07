# MuJoCo playground

[MuJoCo](https://mujoco.readthedocs.io) in a reproducible [pixi](https://pixi.sh) environment, for Ubuntu, macOS and Windows.

| System | Processor | Status |
| --- | --- | --- |
| Ubuntu | amd64 (x86_64) | Tested on 26.04 |
| Ubuntu, 64-bit | arm64 (aarch64) | **Not tested yet**; see [Platform notes](#platform-notes) |
| macOS | Apple Silicon (M1 or later, arm64) | Tested on a MacBook |
| macOS | Intel (x86_64) | **Not tested yet** |
| Windows 10 or 11, 64-bit | amd64 (x86_64) only, not ARM | Tested; see [Platform notes](#platform-notes) |

## Setup

1. Install pixi (once per machine), then open a new terminal:

   ```sh
   # Ubuntu and macOS
   curl -fsSL https://pixi.sh/install.sh | sh
   ```

   ```powershell
   # Windows (PowerShell)
   powershell -ExecutionPolicy Bypass -c "irm -useb https://pixi.sh/install.ps1 | iex"
   ```

   Check it with `pixi --version`.

   This setup was made with pixi 0.86.0. If an older pixi complains, run `pixi self-update`.

2. Get this folder onto the machine (`git clone` or copy). Leave out `.pixi/`: it is specific to each machine, and pixi recreates it.

3. From this folder, install the environment and check it:

   ```sh
   pixi install --locked
   pixi run check
   ```

   A warning about a skipped `pyopengl` post-link script is harmless (it only tests for an OpenGL driver on Linux). The check should end with `OK`. Python and MuJoCo come from pixi; nothing else needs installing, apart from working graphics drivers on Ubuntu and Windows.

## Run

| Command | What it does |
| --- | --- |
| `pixi run check` | Simulates a falling box without a window and checks the result |
| `pixi run demo` | Runs the same box in a live viewer, from a Python loop |
| `pixi run turtlebot` | Opens a TurtleBot3 Burger in an empty grid world (1 m x 1 m cells) |
| `pixi run teleop` | Drives the TurtleBot with the keyboard |
| `pixi run arena` | Opens the TurtleBot in an arena with walls and pillars |
| `pixi run teleop-arena` | Drives it around the arena with the keyboard |
| `pixi run viewer` | Opens MuJoCo's standalone viewer; drag a model XML into it |
| `pixi run viewer --mjcf=examples/falling_box.xml` | Opens the viewer with a model loaded |
| `pixi run lint` | Checks the code with [ruff](https://docs.astral.sh/ruff/) (rules in `ruff.toml`); add `--fix` to apply safe fixes |
| `pixi run format` | Formats the code with ruff; add `--check` to only check |
| `pixi run typecheck` | Checks types with [ty](https://docs.astral.sh/ty/) (settings in `ty.toml`); MuJoCo has no type stubs, so calls to it are not checked |
| `pixi shell` | Opens a shell inside the environment (`exit` to leave) |

In the viewer: left-drag rotates, right-drag pans, scroll zooms. Double-click a body to select it, then Ctrl + right-drag to push it around.

With `pixi run teleop` or `teleop-arena`, hold W/A/S/D or the arrow keys to drive and release to stop. R resets, Esc quits, drag rotates the camera, scroll zooms. Red dots show what the lidar sees. Speeds are capped at the real Burger's limits (0.22 m/s, 2.84 rad/s). To go slower, lower them at the top of `examples/teleop.py`; to go faster, also raise the wheel limit (`ctrlrange`) in `turtlebot3_burger.xml`.

With `pixi run turtlebot` or `arena`, use the `tb3_wheel_left` and `tb3_wheel_right` sliders in the viewer's **Control** panel (right side). They set wheel speeds in rad/s: equal values go straight, different values turn. The worlds are `world.xml` (empty) and `arena.xml` in `models/turtlebot3/`; add obstacles there. The arena is the `turtlebot3_world` from the TurtleBot3 navigation tutorials, with the same coordinates and start pose. The robot model comes from [ROBOTIS](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie) (Apache-2.0), with small fixes listed at the top of `turtlebot3_burger.xml`.

### Lidar

`examples/lidar.py` simulates the Burger's 2D lidar: 360 rays, 0.12 to 3.5 m, 1 cm noise, meant to be read 5 times per second.

```python
from lidar import Lidar2D

lidar = Lidar2D(model)
ranges = lidar.scan(data)  # metres; index 0 is straight ahead, 90 is left
```

`inf` means nothing in range, `-inf` means closer than 0.12 m (the same convention as ROS).

## Change the environment

```sh
pixi add matplotlib     # add a package
pixi remove matplotlib  # remove it
pixi update             # move to newer versions allowed by pixi.toml
```

Commit both `pixi.toml` (what we ask for) and `pixi.lock` (the exact versions for every platform).

## Platform notes

- **macOS:** scripts that use `mujoco.viewer.launch_passive` must be run with `mjpython` instead of `python`, e.g. `pixi run mjpython my_script.py`. `pixi run demo` already does this.
- **Ubuntu on Wayland:** `pixi.toml` sets `XDG_SESSION_TYPE=x11` inside the environment, because the native Wayland viewer window has no title bar and logs an OpenGL error.
- **Ubuntu without a display (e.g. SSH):** set `MUJOCO_GL=egl` to render images offscreen with `mujoco.Renderer`.
- **Ubuntu on ARM:** the environment resolves for arm64, but nothing has been run there yet. It assumes a 64-bit Ubuntu (32-bit ARM is not supported) and, for the 3D windows, a graphics driver with desktop OpenGL support. The windows may be slow or not open on small boards such as a Raspberry Pi, or in a virtual machine; `pixi run check` needs no graphics.
- **Windows:** the setup assumes:
  - An Intel or AMD 64-bit processor (amd64). Windows on ARM (e.g. Snapdragon laptops) is not supported.
  - Windows 10 or 11, as required by Python 3.13.
  - A graphics driver with OpenGL support from the GPU maker (NVIDIA, AMD or Intel). The 3D windows may not open over Remote Desktop or in a virtual machine; `pixi run check` needs no graphics.
  - Native Windows (PowerShell), not WSL. WSL would use the Linux environment, and is not tested.
- **MuJoCo version:** 3.x from conda-forge. MuJoCo 4 is on PyPI, but was not on conda-forge as of December 2026.
