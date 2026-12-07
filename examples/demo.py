"""
Run a simulation loop with a live viewer.

On macOS this must be started with `mjpython`; `pixi run demo` takes care of it.
"""

import time
from pathlib import Path

import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("falling_box.xml")))
data = mujoco.MjData(model)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        start = time.perf_counter()

        mujoco.mj_step(model, data)
        viewer.sync()

        # Keep the simulation close to real time.
        time.sleep(max(0.0, model.opt.timestep - (time.perf_counter() - start)))
