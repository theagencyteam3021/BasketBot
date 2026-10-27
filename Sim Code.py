import mujoco
import mujoco.viewer
import time

# Load your scene XML file
model = mujoco.MjModel.from_xml_path("scene.xml")
data = mujoco.MjData(model)

# Launch the interactive viewer directly from Python
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        step_start = time.time()

        # Step physics forward
        mujoco.mj_step(model, data)

        # Running code
        pass

        # Sync the viewer with current state
        viewer.sync()

        # Rough time sync to match real-time simulation
        time_until_next_step = model.opt.timestep - (time.time() - step_start)
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)