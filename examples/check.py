"""Check the install without opening a window: step the physics and print the result."""

import platform
from pathlib import Path

import mujoco

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("falling_box.xml")))
data = mujoco.MjData(model)

while data.time < 3.0:
    mujoco.mj_step(model, data)

height = data.body("box").xpos[2]
print(
    f"MuJoCo {mujoco.__version__}, Python {platform.python_version()}, {platform.system()} {platform.machine()}"
)
print(f"Box height after {data.time:.1f} s: {height:.3f} m")
assert abs(height - 0.1) < 0.01, "the box should be resting on the floor"
print("OK")
