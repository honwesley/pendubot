import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

# Load the physical model.
xml_path = Path(__file__).with_name("pendubot.xml")

model = mujoco.MjModel.from_xml_path(str(xml_path))
data = mujoco.MjData(model)

# Test the three required poses.
poses = [
    ("Upright", [0, 0]),
    ("Hanging", [np.pi, 0]),
    ("Leaning", [0.3, 0])
]

with mujoco.viewer.launch_passive(model, data) as viewer:

    # Use the front-facing camera.
    with viewer.lock():
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        viewer.cam.fixedcamid = model.camera("front").id

    while viewer.is_running():

        for name, pose in poses:

            if not viewer.is_running():
                break

            with viewer.lock():
                data.qpos[:] = pose
                data.qvel[:] = 0

                mujoco.mj_forward(model, data)

            print(f"Pose: {name} | qpos: {data.qpos}")

            start = time.monotonic()

            while viewer.is_running() and time.monotonic() - start < 4:
                viewer.sync()
                time.sleep(0.02)