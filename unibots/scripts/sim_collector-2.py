# --- IMPORTS --------------------------------------------------------------------------------------
import time
import math
import numpy as np
import mujoco
import mujoco.viewer


# --- VARIABLES ------------------------------------------------------------------------------------
model = mujoco.MjModel.from_xml_path("../collector-2_mujoco/scene.xml")
data  = mujoco.MjData(model)


# --- STATE FOR KEYPRESS & SEQUENCER ---------------------------------------------------------------
apply_y_boost = False
active_sequence = []  # Stores current running instruction steps

def parse_rotation_string(seq_str):
    """Parses a string like '1:180:1000, 2:-90:1000, 3:360:2000' into a structured list."""
    steps = []
    parts = seq_str.split(',')
    for part in parts:
        part = part.strip()
        if not part:
            continue
        tokens = part.split(':')
        if len(tokens) == 3:
            wheel_idx = int(tokens[0].strip())
            target_deg = float(tokens[1].strip())
            duration_ms = float(tokens[2].strip())
            steps.append({
                "wheel": wheel_idx,
                "target_deg": target_deg,
                "duration_s": duration_ms / 1000.0
            })
    return steps

def key_callback(keycode):
    global apply_y_boost, active_sequence
    
    if keycode == ord('y') or keycode == ord('Y'):
        apply_y_boost = True
        print("Key 'y' pressed: Nudging compound_30mm along Y-axis.")
        
    elif keycode == ord('r') or keycode == ord('R'):
        # Example sequence string format: "[wheel]:[angle_deg]:[time_ms]"
        # Wheel 1 rotates 180 degrees over 1000ms, then Wheel 2 rotates -90 degrees over 500ms
        command_str = "1:270:300, 2:180:200, 2:-180:150, 1:-270:225"
        print(f"Key 'r' pressed: Initiating rotation sequence -> {command_str}")
        active_sequence = parse_rotation_string(command_str)


# --- VISUALISER -----------------------------------------------------------------------------------
with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
    
    # Get the body ID and its starting velocity index (DoF address) in qvel
    body_id = model.body("compound_30mm").id
    dof_adr = model.body_dofadr[body_id]
    
    # Track sequence state variables
    current_step = None
    step_start_time = 0.0
    start_angle = 0.0
    target_angle_rad = 0.0
    
    while viewer.is_running():
        step_start = time.time()

        # Apply a direct velocity impulse when 'y' is pressed
        if apply_y_boost:
            data.qvel[dof_adr + 3] += -3.0
            apply_y_boost = False

        # Handle Sequence Logic
        if not current_step and active_sequence:
            current_step = active_sequence.pop(0)
            wheel_id = current_step["wheel"]
            
            # Dynamically look up the actuator name (e.g., "wheel-1", "wheel-2", "wheel-3")
            actuator_name = f"wheel-{wheel_id}"
            act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
            
            if act_id != -1:
                # Get the corresponding joint ID driven by this actuator
                trnid = model.actuator_trnid[act_id, 0]
                qpos_adr = model.jnt_qposadr[trnid]
                
                start_angle = data.qpos[qpos_adr]
                target_angle_rad = start_angle + np.radians(current_step["target_deg"])
                step_start_time = data.time
            else:
                print(f"Warning: Actuator '{actuator_name}' not found in model XML!")
                current_step = None

        if current_step:
            wheel_id = current_step["wheel"]
            actuator_name = f"wheel-{wheel_id}"
            act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
            
            if act_id != -1:
                trnid = model.actuator_trnid[act_id, 0]
                qpos_adr = model.jnt_qposadr[trnid]
                
                elapsed = data.time - step_start_time
                duration = current_step["duration_s"]
                
                if elapsed < duration:
                    progress = elapsed / duration
                    data.ctrl[act_id] = start_angle + (target_angle_rad - start_angle) * progress
                else:
                    # Keep commanding the final target while the wheel catches up.
                    data.ctrl[act_id] = target_angle_rad

                    angle_error = abs(data.qpos[qpos_adr] - target_angle_rad)
                    if angle_error < np.radians(2):  # within 2 degrees
                        current_step = None


        # step physics forward
        mujoco.mj_step(model, data)

        # refresh viewer each step
        viewer.sync()

        # real-time sim sleep
        time_until_next_step = model.opt.timestep - (time.time() - step_start)
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)