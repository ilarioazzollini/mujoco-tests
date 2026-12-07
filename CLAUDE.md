# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

A personal playground for learning pixi, MuJoCo and robot navigation with a simulated TurtleBot3 Burger. It must work on Ubuntu (amd64 and arm64), macOS (Apple Silicon and Intel) and native Windows 10/11 (amd64 only, not ARM). Ubuntu arm64 and Intel Macs are not tested yet: update the status table in the README once they have been. `README.md` is the setup guide for new machines: update it whenever commands, setup steps or worlds change.

## Commands

Run everything through pixi; `pixi task list` shows all tasks.

```sh
pixi install --locked   # set up the environment
pixi run check          # headless install check (no Python test suite)
pixi run format         # format everything: ruff, rustfmt
pixi run lint           # check everything: ruff, ty, clippy (warnings fail)
pixi run test           # Rust tests
pixi run lint-python --fix  # one language: {format,lint}-{python,rust}, typecheck-python; only these take options
pixi run teleop-arena   # drive the robot around the arena, with lidar hits drawn
pixi run arena          # same arena in MuJoCo's viewer
pixi run goto 1 0.5     # build the Rust controller and let it drive to x y
pixi run python examples/<script>.py
pixi add <package>      # updates pixi.toml and pixi.lock; must resolve for every platform in `pixi.toml`
```

The window tasks run until closed. To smoke-test one, use `timeout 8 pixi run <task>`: exit code 124 with no warnings means it ran. To check how something looks, render offscreen on Linux with `MUJOCO_GL=egl` and `mujoco.Renderer`.

## Architecture

- **Worlds** (`models/turtlebot3/world.xml`, `arena.xml`) include `floor.xml` (floor, light, sky) and attach `turtlebot3_burger.xml` inside a `<frame>` that sets the start pose. The `tb3_` attach prefix applies to every robot name, so Python uses `tb3_base`, `tb3_wheel_left` and so on. An empty prefix makes MuJoCo warn on every load. A new world should follow the same pattern so that `robot_window.py` and `lidar.py` work with it.
- **`turtlebot3_burger.xml`** is a ROBOTIS model with local fixes, listed in its header. Keep them if it is ever updated from upstream: without them the caster and body drag on the floor and turning is wrong.
- **`arena.xml`** matches the floor plan and coordinates of Gazebo's `turtlebot3_world`, so existing maps of it should line up. Don't move its walls or pillars; make a new world instead.
- **`examples/robot_window.py`** (`RobotWindow`) is the window and simulation loop for `teleop.py` and `goto.py`, which subclass it and set `target` (linear and angular speed). It limits and ramps the target and turns it into wheel speeds. It uses GLFW instead of `mujoco.viewer` on purpose: the user prefers the plain window, the viewer's shortcuts clash with the driving keys, and it doesn't report key releases.
- **`examples/lidar.py`** (`Lidar2D`) casts rays with `mj_multiRay`. Angles are counterclockwise from straight ahead; `inf` is nothing in range, `-inf` is too close. `scan()` doesn't limit its own rate: the caller should scan at `lidar.rate`.
- **`rust/controller`** is the go-to-goal controller in plain Rust. Keep Python and MuJoCo out of it, so that it can also be used from C++ later. It is reactive: no map or memory.
- **`rust/controller-py`** wraps it with PyO3 as the Python module `tb3_controller`. When its API changes, update `tb3_controller.pyi` too: ty reads that stub (`extra-paths` in `ty.toml`), so type checks work without building. ty treats `mujoco` as `Any`, because it has no type stubs.
- **`examples/goto.py`** calls the controller once per lidar scan. Double-clicking the floor sets a new goal.
- **`.envrc` and `.vscode/`** give VS Code the pixi environment through direnv, with ruff, ty, rustfmt and clippy. After `pixi.toml` or `pixi.lock` changes, the user must run `direnv allow` again: remind them. Keep `rust-src` (for rust-analyzer) at the same version as `rust`.

## Gotchas

- Tasks and scripts must also run on Windows: keep task commands to plain program calls (`python ...`, `cargo ...`), without shell features, and use `pathlib` for paths.
- MuJoCo is pinned to 3.x from conda-forge (`mujoco-python`). PyPI's 4.x is packaged differently; don't mix the two.
- On macOS, scripts using `mujoco.viewer.launch_passive` need `mjpython`. Give their tasks an override under `[target.osx.tasks]`, as `demo` has.
- On Linux, `pixi.toml` sets `XDG_SESSION_TYPE=x11` because MuJoCo windows misbehave on native Wayland.
- Plain task names (`format`, `lint`, `test`, `build`) cover the whole project; add a language suffix only for a task that covers one of several languages.
- Only simulation tasks that use the Rust controller may depend on `build`: compiling needs a system compiler on macOS and Windows, and the other simulation tasks must work without it.
- MuJoCo collides meshes as their convex hull, so build hollow or concave shapes from several convex pieces.
- Contacts use the larger friction of the two geoms unless one has a higher `priority`.
- The compiler `angle` setting is per file: radians in `turtlebot3_burger.xml`, degrees (the default) in the worlds.
