# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

A personal playground for learning pixi, MuJoCo and robot navigation with a simulated TurtleBot3 Burger. It must work on Ubuntu (amd64 and arm64), macOS (Apple Silicon and Intel) and native Windows 10/11 (amd64 only, not ARM). Ubuntu arm64 and Intel Macs are not tested yet: update the status table in the README once they have been. `README.md` is the setup guide for new machines: update it whenever commands, setup steps or worlds change.

## Commands

Run everything through pixi; `pixi task list` shows all tasks.

```sh
pixi install --locked   # set up the environment
pixi run check          # headless install check (no test suite)
pixi run lint           # ruff check, rules in ruff.toml; add --fix for safe fixes
pixi run format         # ruff format; add --check to only check
pixi run typecheck      # ty check; mujoco counts as Any (ty.toml) because it has no type stubs
pixi run teleop-arena   # drive the robot around the arena, with lidar hits drawn
pixi run arena          # same arena in MuJoCo's viewer
pixi run python examples/<script>.py
pixi add <package>      # updates pixi.toml and pixi.lock; must resolve for every platform in `pixi.toml`
```

The window tasks run until closed. To smoke-test one, use `timeout 8 pixi run <task>`: exit code 124 with no warnings means it ran. To check how something looks, render offscreen on Linux with `MUJOCO_GL=egl` and `mujoco.Renderer`.

## Architecture

- **Worlds** (`models/turtlebot3/world.xml`, `arena.xml`) include `floor.xml` (floor, light, sky) and attach `turtlebot3_burger.xml` inside a `<frame>` that sets the start pose. The `tb3_` attach prefix applies to every robot name, so Python uses `tb3_base`, `tb3_wheel_left` and so on. An empty prefix makes MuJoCo warn on every load. A new world should follow the same pattern so that `teleop.py` and `lidar.py` work with it.
- **`turtlebot3_burger.xml`** is a ROBOTIS model with local fixes, listed in its header. Keep them if it is ever updated from upstream: without them the caster and body drag on the floor and turning is wrong.
- **`arena.xml`** matches the floor plan and coordinates of Gazebo's `turtlebot3_world`, so existing maps of it should line up. Don't move its walls or pillars; make a new world instead.
- **`examples/teleop.py`** has its own GLFW window instead of `mujoco.viewer`, on purpose: the viewer's shortcuts clash with the driving keys, and it doesn't report key releases. It takes a world path as an optional argument, and turns linear and angular speed into wheel speeds.
- **`examples/lidar.py`** (`Lidar2D`) casts rays with `mj_multiRay`. Angles are counterclockwise from straight ahead; `inf` is nothing in range, `-inf` is too close. `scan()` doesn't limit its own rate: the caller should scan at `lidar.rate`.

## Gotchas

- Tasks and scripts must also run on Windows: keep task commands to plain `python ...` calls, and use `pathlib` for paths.
- MuJoCo is pinned to 3.x from conda-forge (`mujoco-python`). PyPI's 4.x is packaged differently; don't mix the two.
- On macOS, scripts using `mujoco.viewer.launch_passive` need `mjpython`. Give their tasks an override under `[target.osx.tasks]`, as `demo` has.
- On Linux, `pixi.toml` sets `XDG_SESSION_TYPE=x11` because MuJoCo windows misbehave on native Wayland.
- MuJoCo collides meshes as their convex hull, so build hollow or concave shapes from several convex pieces.
- Contacts use the larger friction of the two geoms unless one has a higher `priority`.
- The compiler `angle` setting is per file: radians in `turtlebot3_burger.xml`, degrees (the default) in the worlds.
